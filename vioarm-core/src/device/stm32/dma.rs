//! The STM32F1 DMA controller (`DMA1`/`DMA2`), driven by the SVD-generated
//! register tables.
//!
//! The register layout is pure SVD; the transfer engine is not, so
//! `DmaBehavior` runs it. A channel enabled with `MEM2MEM` set copies
//! `CNDTR` units from `CPAR` to `CMAR` (the reference manual's
//! memory-to-memory direction, `DIR = 0`), honoring `PINC`/`MINC` stepping and
//! the `PSIZE`/`MSIZE` unit widths. A peripheral-request channel (`MEM2MEM`
//! clear) transfers one unit per request-line assertion: a `to_periph` request
//! reads memory (`CMAR`) and writes the peripheral (`CPAR`, e.g. USART TX into
//! `DR`), and a `from_periph` request does the reverse (`CPAR` to `CMAR`, e.g.
//! USART RX out of `DR`). The requests live in a [`DmaRequests`] mailbox shared
//! with the request source (the USART), keyed by `controller * 8 + channel`.
//!
//! The controller has no view of the memory bus, so each unit is queued into a
//! mailbox shared with [`crate::mem::system::SystemMemory`], which drains it after every device
//! tick. Completion is optimistic for memory-to-memory: the whole transfer
//! lands in the cycle the engine sees the channel enabled. In both modes
//! `CNDTR` counts down and `TCIF` latches at zero; the half-transfer flag
//! `HTIF` latches when `CNDTR` reaches half the programmed count, and a
//! host-injected bus fault (`DmaF1::inject_error`) latches `TEIF` and
//! disables the channel. `CIRC` (`CCR:5`) reloads `CNDTR`/`CPAR`/`CMAR` from
//! the values latched when `EN` was set and keeps `EN`, so `TCIF` fires every
//! period. Enabled
//! channels arbitrate by `CCR.PL` (higher first, then lower channel number,
//! `pl_priority_arbitrates_higher_first`). The controller raises one NVIC line
//! per channel (`DMA1` lines 11..=17, `DMA2` lines 56..=60), so `pending()`
//! reports a per-channel bitmask; a line is asserted when its enable and flag
//! match (`TCIE`&`TCIF`, `HTIE`&`HTIF`, or `TEIE`&`TEIF`).

use crate::device::stm32::fmc::DmamuxRoutes;
use crate::device::svd::stm32f103;
use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// One queued transfer unit: read `len` bytes at `src`, write them at `dst`.
pub type DmaUnit = (u32, u32, u8);

/// The peripheral-request lines feeding the DMA controllers, shared with the
/// request sources (currently the USART). Bit `8 * controller + channel` set
/// means the peripheral wants one transfer on that channel, where `channel` is
/// the hardware channel number (1-based: 1..=7 on `DMA1`, 1..=5 on `DMA2`).
/// `to_periph` requests move memory→peripheral; `from_periph` requests move
/// peripheral→memory. A source asserts while it has data to move and the
/// controller clears the bit when it consumes the request.
#[derive(Debug, Clone)]
pub struct DmaRequests {
    /// Memory→peripheral request lines (e.g. USART TX writing `DR`).
    to_periph: u32,
    /// Peripheral→memory request lines (e.g. USART RX reading `DR`).
    from_periph: u32,
    /// STM32F4 (stream*8 + chsel) memory→peripheral requests per controller.
    f4_to_periph: [u64; 2],
    /// STM32F4 (stream*8 + chsel) peripheral→memory requests per controller.
    f4_from_periph: [u64; 2],
    /// DMAMUX1 128-slot memory→peripheral requests (indexed by DMAREQ_ID 1..=127).
    dmamux_to_periph: u128,
    /// DMAMUX1 128-slot peripheral→memory requests (indexed by DMAREQ_ID 1..=127).
    dmamux_from_periph: u128,
    /// DMAMUX2 64-slot memory→peripheral requests (RM0433 Table 111, IDs 1..=63).
    dmamux2_to_periph: u64,
    /// DMAMUX2 64-slot peripheral→memory requests (RM0433 Table 111, IDs 1..=63).
    dmamux2_from_periph: u64,
}

impl DmaRequests {
    /// Virtual controller ID selecting the 128-slot DMAMUX1 request bus.
    pub const DMAMUX_BUS: u8 = 0xFF;

    /// Encode an STM32L4 `CSELR@0xA8` `(controller, channel 1..=7, sel 0..=7)`
    /// triple into a unique 1..=112 ID on `DMAMUX_BUS` (RM0351 Tables 41–42).
    #[must_use]
    pub const fn l4_cselr_id(controller: u8, channel: u8, sel: u8) -> u8 {
        1 + (controller & 1) * 56 + (channel.saturating_sub(1) & 7) * 8 + (sel & 7)
    }

    /// Encode an STM32L0 `CSELR@0xA8` `(channel 1..=7, sel 0..=15)` pair into
    /// a unique 1..=112 ID on `DMAMUX_BUS` (RM0367 Table 51).
    #[must_use]
    pub const fn l0_cselr_id(channel: u8, sel: u8) -> u8 {
        1 + (channel.saturating_sub(1) & 7) * 16 + (sel & 0xF)
    }
    /// Virtual controller ID selecting the 64-slot DMAMUX2 (BDMA) request bus.
    pub const DMAMUX2_BUS: u8 = 0xFE;

    /// Encode an STM32F4 `(stream, chsel)` pair into the `channel` byte
    /// passed to `with_dma_routed` / `with_dma_update` (bit 7 marks F4 mode).
    #[must_use]
    pub const fn f4_slot(stream: u8, chsel: u8) -> u8 {
        0x80 | ((stream & 7) << 3) | (chsel & 7)
    }

    /// A new mailbox with no requests asserted.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            to_periph: 0,
            from_periph: 0,
            f4_to_periph: [0; 2],
            f4_from_periph: [0; 2],
            dmamux_to_periph: 0,
            dmamux_from_periph: 0,
            dmamux2_to_periph: 0,
            dmamux2_from_periph: 0,
        }
    }

    /// The request bit for `controller`'s hardware `channel` (1-based).
    fn bit(controller: u8, channel: u8) -> u32 {
        let shift = 8 * u32::from(controller) + u32::from(channel);
        if shift < 32 {
            1 << shift
        } else {
            0
        }
    }

    /// Assert the request for hardware `channel` on `controller` (both 1-based
    /// where channels are numbered 1..=7 on `DMA1`, 1..=5 on `DMA2`);
    /// `to_periph` selects the memory→peripheral direction.
    pub fn request(&mut self, controller: u8, channel: u8, to_periph: bool) {
        if controller == Self::DMAMUX_BUS {
            let id = u32::from(channel & 0x7F);
            if id != 0 {
                if to_periph {
                    self.dmamux_to_periph |= 1u128 << id;
                } else {
                    self.dmamux_from_periph |= 1u128 << id;
                }
            }
            return;
        }
        if controller == Self::DMAMUX2_BUS {
            let id = u32::from(channel & 0x3F);
            if id != 0 {
                if to_periph {
                    self.dmamux2_to_periph |= 1u64 << id;
                } else {
                    self.dmamux2_from_periph |= 1u64 << id;
                }
            }
            return;
        }
        if channel & 0x80 != 0 {
            let slot = u32::from(channel & 0x3F);
            let idx = usize::from(controller & 1);
            if to_periph {
                self.f4_to_periph[idx] |= 1u64 << slot;
            } else {
                self.f4_from_periph[idx] |= 1u64 << slot;
            }
            return;
        }
        let bit = Self::bit(controller, channel);
        if to_periph {
            self.to_periph |= bit;
        } else {
            self.from_periph |= bit;
        }
    }

    /// Deassert the request for hardware `channel` on `controller`.
    pub fn release(&mut self, controller: u8, channel: u8, to_periph: bool) {
        if controller == Self::DMAMUX_BUS {
            let id = u32::from(channel & 0x7F);
            if id != 0 {
                if to_periph {
                    self.dmamux_to_periph &= !(1u128 << id);
                } else {
                    self.dmamux_from_periph &= !(1u128 << id);
                }
            }
            return;
        }
        if controller == Self::DMAMUX2_BUS {
            let id = u32::from(channel & 0x3F);
            if id != 0 {
                if to_periph {
                    self.dmamux2_to_periph &= !(1u64 << id);
                } else {
                    self.dmamux2_from_periph &= !(1u64 << id);
                }
            }
            return;
        }
        if channel & 0x80 != 0 {
            let slot = u32::from(channel & 0x3F);
            let idx = usize::from(controller & 1);
            if to_periph {
                self.f4_to_periph[idx] &= !(1u64 << slot);
            } else {
                self.f4_from_periph[idx] &= !(1u64 << slot);
            }
            return;
        }
        let bit = Self::bit(controller, channel);
        if to_periph {
            self.to_periph &= !bit;
        } else {
            self.from_periph &= !bit;
        }
    }

    /// Whether either direction is asserted for an STM32F4 `(controller, stream, chsel)`.
    #[must_use]
    pub fn asserted_f4(&self, controller: u8, stream: u8, chsel: u8) -> bool {
        let idx = usize::from(controller & 1);
        let mask = 1u64 << (u32::from(stream & 7) * 8 + u32::from(chsel & 7));
        (self.f4_to_periph[idx] | self.f4_from_periph[idx]) & mask != 0
    }

    /// Check and consume an STM32F4 `(controller, stream, chsel)` request.
    pub fn take_f4(&mut self, controller: u8, stream: u8, chsel: u8, to_periph: bool) -> bool {
        let idx = usize::from(controller & 1);
        let mask = 1u64 << (u32::from(stream & 7) * 8 + u32::from(chsel & 7));
        let word = if to_periph {
            &mut self.f4_to_periph[idx]
        } else {
            &mut self.f4_from_periph[idx]
        };
        if *word & mask != 0 {
            *word &= !mask;
            true
        } else {
            false
        }
    }

    /// Whether either direction is asserted for (`controller`, `channel`).
    #[must_use]
    pub fn asserted(&self, controller: u8, channel: u8) -> bool {
        if controller == Self::DMAMUX_BUS {
            let id = u32::from(channel & 0x7F);
            return id != 0
                && ((self.dmamux_to_periph | self.dmamux_from_periph) & (1u128 << id)) != 0;
        }
        if controller == Self::DMAMUX2_BUS {
            let id = u32::from(channel & 0x3F);
            return id != 0
                && ((self.dmamux2_to_periph | self.dmamux2_from_periph) & (1u64 << id)) != 0;
        }
        let bit = Self::bit(controller, channel);
        self.to_periph & bit != 0 || self.from_periph & bit != 0
    }
}

impl Default for DmaRequests {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
impl DmaRequests {
    /// The asserted memory→peripheral request mask, for host inspection.
    #[must_use]
    pub(crate) const fn to_periph(&self) -> u32 {
        self.to_periph
    }

    /// The asserted peripheral→memory request mask, for host inspection.
    /// (Named for the field it reads; not a `From` conversion.)
    #[allow(clippy::wrong_self_convention)]
    #[must_use]
    pub(crate) const fn from_periph(&self) -> u32 {
        self.from_periph
    }
}

const ISR: u32 = 0x00;
const IFCR: u32 = 0x04;
const CCR_CH: u32 = 0x08;
const CNDTR_CH: u32 = 0x0C;
const CPAR_CH: u32 = 0x10;
const CMAR_CH: u32 = 0x14;
const CH_STRIDE: u32 = 0x14;

const EN: u32 = 1 << 0;
const TCIE: u32 = 1 << 1;
const HTIE: u32 = 1 << 2;
const TEIE: u32 = 1 << 3;
const DIR: u32 = 1 << 4;
const CIRC: u32 = 1 << 5;
const PINC: u32 = 1 << 6;
const MINC: u32 = 1 << 7;
const PSIZE_SHIFT: u32 = 8;
const MSIZE_SHIFT: u32 = 10;
const MEM2MEM: u32 = 1 << 14;
const NDT_MASK: u32 = 0xFFFF;

/// ISR `GIF` bit for channel `ch` (0-based).
const fn isr_gif(ch: u32) -> u32 {
    1 << (4 * ch)
}

/// ISR `TCIF` bit for channel `ch` (0-based).
const fn isr_tcif(ch: u32) -> u32 {
    1 << (4 * ch + 1)
}

/// ISR `HTIF` bit for channel `ch` (0-based).
const fn isr_htif(ch: u32) -> u32 {
    1 << (4 * ch + 2)
}

/// ISR `TEIF` bit for channel `ch` (0-based).
const fn isr_teif(ch: u32) -> u32 {
    1 << (4 * ch + 3)
}

/// Period state latched when a channel's `EN` is set: the programmed count
/// (for the `HTIF` half-point and `CIRC` reload) and the address pair (for
/// the `CIRC` reload after `PINC`/`MINC` advanced them). Shared with the F4
/// stream engine, which latches the same shape plus `M1AR`.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Period {
    /// Programmed transfer count.
    pub(crate) ndt0: u16,
    /// Programmed peripheral address.
    pub(crate) cpar0: u32,
    /// Programmed memory address.
    pub(crate) cmar0: u32,
}

/// The transfer engine the SVD cannot express.
#[derive(Debug)]
struct DmaBehavior {
    /// The shared queue of pending transfer units, drained by `SystemMemory`.
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    /// The peripheral-request lines, shared with the request sources.
    requests: Arc<Mutex<DmaRequests>>,
    /// The controller index: `DMA1` is 0, `DMA2` is 1 (request-bit prefix).
    controller: u8,
    /// The number of DMA channels in the controller's register file.
    channels: u8,
    /// Period state per channel (≤7), latched on `EN` set.
    period: [Period; 8],
    /// Host-injected bus faults per channel bit (`inject_error`); applied on
    /// the next tick as `TEIF`+`GIF` with the channel disabled. Drain-time
    /// bus errors cannot reach the device (the mailbox is one-way), so this
    /// is the only `TEIF` source, and it is documented as such.
    error: u8,
    /// Optional shared DMAMUX1 routing table (RM0440 §12.3 / RM0444 §11): when
    /// present, channel `ch` consumes `DMAREQ_ID` from `dmamux_offset + ch`.
    dmamux: Option<Arc<Mutex<DmamuxRoutes>>>,
    /// Base index into `DmamuxRoutes::ccr_id` (default `controller * 8`; `7` for G0B1/C1 DMA2).
    dmamux_offset: usize,
    /// STM32L4/L0 `CSELR@0xA8` 4-bit per-channel request selector.
    has_cselr: bool,
    /// When true (STM32L0 RM0367 Table 51), use full 4-bit `0..=15` `CSELR` IDs.
    cselr_4bit: bool,
}

impl DmaBehavior {
    const fn new(
        mailbox: Arc<Mutex<Vec<DmaUnit>>>,
        requests: Arc<Mutex<DmaRequests>>,
        controller: u8,
        channels: u8,
    ) -> Self {
        Self {
            mailbox,
            requests,
            controller,
            channels,
            period: [Period {
                ndt0: 0,
                cpar0: 0,
                cmar0: 0,
            }; 8],
            error: 0,
            dmamux: None,
            dmamux_offset: (controller as usize) * 8,
            has_cselr: false,
            cselr_4bit: false,
        }
    }

    /// Latch a channel's period state from the current registers.
    fn latch_period(&mut self, view: &Registers<&mut [u32]>, ch: u32) {
        let base = CH_STRIDE * ch;
        if let Some(slot) = self.period.get_mut(ch as usize) {
            *slot = Period {
                ndt0: (view.get(CNDTR_CH + base) & NDT_MASK) as u16,
                cpar0: view.get(CPAR_CH + base),
                cmar0: view.get(CMAR_CH + base),
            };
        }
    }
}

impl Behavior for DmaBehavior {
    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        match offset {
            // `IFCR` is a write-1-to-clear into `ISR`: `CGIF{n}` drops all
            // four flags of channel `n`, and `CTCIF{n}`/`CHTIF{n}`/`CTEIF{n}`
            // drop the transfer-complete / half-transfer / error flag.
            IFCR => {
                let word = u32::from(val) << shift;
                let mut isr = view.get(ISR);
                for ch in 0..self.channels {
                    let base = 4 * u32::from(ch);
                    if word & (1u32 << base) != 0 {
                        isr &= !(0xF << base);
                    }
                    if word & (1u32 << (base + 1)) != 0 {
                        isr &= !(1u32 << (base + 1));
                    }
                    if word & (1u32 << (base + 2)) != 0 {
                        isr &= !(1u32 << (base + 2));
                    }
                    if word & (1u32 << (base + 3)) != 0 {
                        isr &= !(1u32 << (base + 3));
                    }
                }
                view.set(ISR, isr);
                0
            }
            // `CNDTR` is writable only while the channel is disabled.
            offset if offset >= CNDTR_CH && (offset - CNDTR_CH) % CH_STRIDE == 0 => {
                let ch = (offset - CNDTR_CH) / CH_STRIDE;
                if view.get(CCR_CH + ch * CH_STRIDE) & EN != 0 {
                    view.get(offset)
                } else {
                    view.merged(offset, val, shift)
                }
            }
            // `CCR` writes latch the period state on an `EN` 0→1 edge, so
            // `HTIF` and `CIRC` measure against the programmed transfer even
            // after `CNDTR`/`CPAR`/`CMAR` advance.
            offset if offset >= CCR_CH && (offset - CCR_CH) % CH_STRIDE == 0 => {
                let ch = (offset - CCR_CH) / CH_STRIDE;
                let old = view.get(CCR_CH + ch * CH_STRIDE);
                let word = view.merged(offset, val, shift);
                if old & EN == 0 && word & EN != 0 {
                    self.latch_period(view, ch);
                }
                word
            }
            _ => view.merged(offset, val, shift),
        }
    }

    // `cpar`/`cmar` mirror the CPAR/CMAR register names.
    #[allow(clippy::similar_names)]
    fn tick(&mut self, view: &mut Registers<&mut [u32]>, _delta: u64) {
        // Host-injected bus faults land first: `TEIF`+`GIF` latch and the
        // channel disables, matching silicon's error response.
        for ch in 0..self.channels {
            if self.error & (1 << ch) != 0 {
                self.error &= !(1 << ch);
                let chn = u32::from(ch);
                let base = CH_STRIDE * chn;
                view.set(ISR, view.get(ISR) | isr_gif(chn) | isr_teif(chn));
                view.set(CCR_CH + base, view.get(CCR_CH + base) & !EN);
            }
        } // Arbitration: higher `PL` first, then lower channel number.
        let mut order: Vec<(u32, u8)> = (0..self.channels)
            .filter_map(|ch| {
                let base = CH_STRIDE * u32::from(ch);
                let ccr = view.get(CCR_CH + base);
                if ccr & EN == 0 {
                    return None;
                }
                if view.get(CNDTR_CH + base) & NDT_MASK == 0 {
                    return None;
                }
                let pl = (ccr >> 12) & 0x3;
                Some((pl, ch))
            })
            .collect();
        order.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
        for (_, ch) in order {
            let base = CH_STRIDE * u32::from(ch);
            let ccr = view.get(CCR_CH + base);
            if ccr & EN == 0 {
                continue;
            }
            let ndt = view.get(CNDTR_CH + base) & NDT_MASK;
            if ndt == 0 {
                continue;
            }
            let unit: u8 = match (ccr >> PSIZE_SHIFT) & 0x3 {
                0 => 1,
                1 => 2,
                _ => 4,
            };
            let step: u8 = match (ccr >> MSIZE_SHIFT) & 0x3 {
                0 => 1,
                1 => 2,
                _ => 4,
            };
            let pinc = ccr & PINC != 0;
            let minc = ccr & MINC != 0;
            let cpar = view.get(CPAR_CH + base);
            let cmar = view.get(CMAR_CH + base);
            let chn = u32::from(ch);
            let xfer_len = unit.min(step);
            if ccr & MEM2MEM != 0 {
                // Memory-to-memory: the whole transfer lands this cycle.
                // RM0008 §13.3.7: circular mode is not allowed with MEM2MEM.
                // RM0008 §13.4.3: DIR=0 reads CPAR->CMAR; DIR=1 reads CMAR->CPAR.
                let from_mem = ccr & DIR != 0;
                let (mut src, mut dst, src_inc, dst_inc, src_step, dst_step) = if from_mem {
                    (cmar, cpar, minc, pinc, step, unit)
                } else {
                    (cpar, cmar, pinc, minc, unit, step)
                };
                let mut units = Vec::with_capacity(ndt as usize);
                for _ in 0..ndt {
                    units.push((src, dst, xfer_len));
                    if src_inc {
                        src = src.wrapping_add(u32::from(src_step));
                    }
                    if dst_inc {
                        dst = dst.wrapping_add(u32::from(dst_step));
                    }
                }
                self.mailbox
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .extend(units);
                let mut flags = isr_gif(chn) | isr_tcif(chn);
                if self.period.get(chn as usize).is_some_and(|p| p.ndt0 >= 2) {
                    flags |= isr_htif(chn);
                }
                view.set(CNDTR_CH + base, 0);
                view.set(CCR_CH + base, ccr & !EN);
                view.set(ISR, view.get(ISR) | flags);
            } else {
                // Peripheral request: one unit per request-line assertion.
                let (src, dst) = if let Some(routes) = self.dmamux.as_ref() {
                    let mux_ch = self.dmamux_offset + usize::from(ch);
                    let req_id = routes
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .ccr_id
                        .get(mux_ch)
                        .copied()
                        .unwrap_or(0)
                        & 0x7F;
                    if req_id == 0 {
                        continue;
                    }
                    let mask = 1u128 << u32::from(req_id);
                    let mut req = self.requests.lock().unwrap_or_else(|e| e.into_inner());
                    if req.dmamux_to_periph & mask != 0 {
                        req.dmamux_to_periph &= !mask;
                        (cmar, cpar)
                    } else if req.dmamux_from_periph & mask != 0 {
                        req.dmamux_from_periph &= !mask;
                        (cpar, cmar)
                    } else {
                        continue;
                    }
                } else if self.has_cselr {
                    // RM0351 §11.3.2: 4-bit CxS[3:0] selector in CSELR@0xA8.
                    let cselr = view.try_get(0xA8).unwrap_or(0);
                    let sel = ((cselr >> (4 * u32::from(ch))) & 0xF) as u8;
                    let req_id = if self.cselr_4bit {
                        DmaRequests::l0_cselr_id(ch + 1, sel)
                    } else {
                        DmaRequests::l4_cselr_id(self.controller, ch + 1, sel)
                    };
                    let mask = 1u128 << u32::from(req_id);
                    let mut req = self.requests.lock().unwrap_or_else(|e| e.into_inner());
                    if req.dmamux_to_periph & mask != 0 {
                        req.dmamux_to_periph &= !mask;
                        (cmar, cpar)
                    } else if req.dmamux_from_periph & mask != 0 {
                        req.dmamux_from_periph &= !mask;
                        (cpar, cmar)
                    } else {
                        continue;
                    }
                } else {
                    // Static F1 request lines keyed by the hardware channel number.
                    let bit = DmaRequests::bit(self.controller, ch + 1);
                    let mut req = self.requests.lock().unwrap_or_else(|e| e.into_inner());
                    if req.to_periph & bit != 0 {
                        // Memory → peripheral (e.g. USART TX into `DR`).
                        req.to_periph &= !bit;
                        (cmar, cpar)
                    } else if req.from_periph & bit != 0 {
                        // Peripheral → memory (e.g. USART RX out of `DR`).
                        req.from_periph &= !bit;
                        (cpar, cmar)
                    } else {
                        continue;
                    }
                };
                self.mailbox
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .push((src, dst, xfer_len));
                // The incrementing side advances; the peripheral side is fixed.
                if pinc {
                    view.set(CPAR_CH + base, cpar.wrapping_add(u32::from(unit)));
                }
                if minc {
                    view.set(CMAR_CH + base, cmar.wrapping_add(u32::from(step)));
                }
                // Half-transfer: `CNDTR` just reached half the programmed
                // count (`ndt0 >= 2` so single-unit transfers only complete).
                if self
                    .period
                    .get(chn as usize)
                    .is_some_and(|p| p.ndt0 >= 2 && ndt - 1 == u32::from(p.ndt0) / 2)
                {
                    view.set(ISR, view.get(ISR) | isr_gif(chn) | isr_htif(chn));
                }
                if ndt <= 1 {
                    // `CIRC` starts the next period instead of stopping.
                    if ccr & CIRC != 0 {
                        if let Some(p) = self.period.get(chn as usize) {
                            view.set(CNDTR_CH + base, u32::from(p.ndt0));
                            view.set(CPAR_CH + base, p.cpar0);
                            view.set(CMAR_CH + base, p.cmar0);
                        }
                        view.set(ISR, view.get(ISR) | isr_gif(chn) | isr_tcif(chn));
                    } else {
                        view.set(CNDTR_CH + base, 0);
                        view.set(CCR_CH + base, ccr & !EN);
                        view.set(ISR, view.get(ISR) | isr_gif(chn) | isr_tcif(chn));
                    }
                } else {
                    view.set(CNDTR_CH + base, ndt - 1);
                }
            }
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let mut lines = 0;
        for ch in 0..self.channels {
            let base = CH_STRIDE * u32::from(ch);
            let ccr = view.get(CCR_CH + base);
            let isr = view.get(ISR);
            let chn = u32::from(ch);
            if ccr & TCIE != 0 && isr & isr_tcif(chn) != 0
                || ccr & HTIE != 0 && isr & isr_htif(chn) != 0
                || ccr & TEIE != 0 && isr & isr_teif(chn) != 0
            {
                lines |= 1 << ch;
            }
        }
        lines
    }

    fn reset(&mut self) {
        self.period = [Period::default(); 8];
        self.error = 0;
    }

    fn lines(&self) -> u32 {
        (1 << self.channels) - 1
    }
}

/// An STM32F1 DMA controller: `DMA1` (7 channels) or `DMA2` (5 channels).
#[derive(Debug)]
pub struct DmaF1 {
    inner: RegisterFile<DmaBehavior>,
    /// STM32F0 shared Cortex-M0 DMA IRQs (`DMA1`: ch1=9, ch2-3=10, ch4-7=11; `DMA2`: ch1-2=10, ch3-5=11).
    f0_shared_irqs: bool,
}

impl DmaF1 {
    /// A new `DMA1` controller sharing `mailbox`, fed by `requests`.
    ///
    /// # Panics
    /// Panics if the generated device tables do not contain the `DMA1`
    /// peripheral (a build-time invariant enforced by conformance tests).
    #[must_use]
    pub fn dma1(mailbox: Arc<Mutex<Vec<DmaUnit>>>, requests: Arc<Mutex<DmaRequests>>) -> Self {
        Self::dma_for::<stm32f103::Stm32f103>("DMA1", mailbox, requests)
    }

    /// A DMA controller from another chip's device tables, found by SVD name
    /// (`"DMA1"` or `"DMA2"`), sharing `requests` with the request sources.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain `name`.
    #[must_use]
    pub fn dma_for<D: Device>(
        name: &str,
        mailbox: Arc<Mutex<Vec<DmaUnit>>>,
        requests: Arc<Mutex<DmaRequests>>,
    ) -> Self {
        let def = D::peripheral(name).expect("generated tables contain the DMA controller");
        let mut channels = u8::try_from(
            def.registers
                .iter()
                .filter(|r| r.name.starts_with("CCR") || r.name.starts_with("DMA_CCR"))
                .count(),
        )
        .expect("channel count fits u8");
        let controller = if name == "DMA2" { 1 } else { 0 };
        // RM0008 Table 61/79: F1 DMA2 has 5 channels with CH4/CH5 sharing IRQ 59 (4 IRQ entries).
        if controller == 1 && def.irqs.len() <= 5 {
            channels = channels.min(5);
        }
        let mut beh = DmaBehavior::new(mailbox, requests, controller, channels);
        beh.has_cselr = def.registers.iter().any(|r| r.name == "CSELR");
        let f0_shared_irqs = def.irqs.len() == 3;
        Self {
            inner: RegisterFile::new(def, beh),
            f0_shared_irqs,
        }
    }

    /// Force STM32F0 shared Cortex-M0 DMA IRQs (`CH1=9`, `CH2_3=10`, `CH4_7=11`)
    /// when the SVD IRQ list is scrambled (e.g. `stm32f030`).
    #[must_use]
    pub fn with_f0_irqs(mut self) -> Self {
        self.f0_shared_irqs = true;
        self
    }

    /// Enable 4-bit STM32L0 `CSELR@0xA8` request selectors (`0..=15`, RM0367 Table 51).
    #[must_use]
    pub fn with_l0_cselr(mut self) -> Self {
        let b = self.inner.behavior_mut();
        b.has_cselr = true;
        b.cselr_4bit = true;
        self
    }

    /// Cap the active channel count (e.g., 5 channels on STM32F030/F031/F042).
    #[must_use]
    pub fn with_channels(mut self, channels: u8) -> Self {
        self.inner.behavior_mut().channels = channels.clamp(1, 8);
        self
    }

    /// Attach a shared `DMAMUX1` routing table so channels consume requests
    /// by their programmed `CxCR.DMAREQ_ID` (RM0440 §12.3).
    #[must_use]
    pub fn with_dmamux(mut self, routes: Arc<Mutex<DmamuxRoutes>>) -> Self {
        self.inner.behavior_mut().dmamux = Some(routes);
        self
    }

    /// Attach a shared `DMAMUX` routing table with an explicit base channel
    /// offset (e.g., `7` for STM32G0B1/G0C1 `DMA2` where `DMA1` has 7 channels).
    #[must_use]
    pub fn with_dmamux_offset(mut self, routes: Arc<Mutex<DmamuxRoutes>>, offset: usize) -> Self {
        let b = self.inner.behavior_mut();
        b.dmamux = Some(routes);
        b.dmamux_offset = offset;
        self
    }

    /// Inject a bus fault on hardware channel `ch` (0-based): the next tick
    /// latches `TEIF`+`GIF` and disables the channel. Drain-time bus errors
    /// cannot reach the device (the mailbox is one-way), so host injection
    /// is the only `TEIF` source.
    pub fn inject_error(&mut self, ch: u8) {
        if ch < 8 {
            self.inner.behavior_mut().error |= 1 << ch;
        }
    }
}

impl Peripheral for DmaF1 {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn tick(&mut self, delta: u64) {
        self.inner.tick(delta);
    }

    fn name(&self) -> &'static str {
        self.inner.name()
    }
}

impl InterruptSource for DmaF1 {
    fn exception_number(&self) -> Option<u8> {
        if self.f0_shared_irqs {
            self.exception_for_line(0)
        } else {
            self.inner.exception_number()
        }
    }

    fn exception_for_line(&self, line: u32) -> Option<u8> {
        let def = self.inner.def();
        if self.f0_shared_irqs {
            // RM0091 Table 32: DMA1 CH1=9, CH2-3=10, CH4-7=11; DMA2 (F091) CH1-2=10, CH3-5=11.
            let ctrl = self.inner.behavior().controller;
            let irq = if ctrl == 1 {
                match line {
                    0 | 1 => 10,
                    2..=4 => 11,
                    _ => return None,
                }
            } else {
                match line {
                    0 => 9,
                    1 | 2 => 10,
                    3..=6 => 11,
                    _ => return None,
                }
            };
            return Some(16 + irq);
        }
        // RM0008 Table 63: DMA2_Channel4_5 shares IRQ 59 (4th IRQ entry, line 4 -> index 3).
        if def.name == "DMA2" && def.irqs.len() == 4 && line == 4 {
            return Some(16 + def.irqs[3].number);
        }
        self.inner.exception_for_line(line)
    }

    fn pending(&self) -> u32 {
        self.inner.pending()
    }

    fn acknowledge(&mut self, lines: u32) {
        self.inner.acknowledge(lines);
    }

    fn lines(&self) -> u32 {
        self.inner.lines()
    }
}

#[cfg(test)]
mod tests {
    use super::{
        DmaF1, DmaRequests, DmaUnit, CCR_CH, CMAR_CH, CNDTR_CH, CPAR_CH, EN, ISR, MEM2MEM, MINC,
        PINC,
    };
    use crate::device::{InterruptSource, Peripheral};
    use crate::error::BusError;
    use std::sync::{Arc, Mutex};

    const BASE: u32 = 0x4002_0000;
    const CCR1: u32 = CCR_CH;
    const CNDTR1: u32 = CNDTR_CH;
    const CPAR1: u32 = CPAR_CH;
    const CMAR1: u32 = CMAR_CH;
    const ISR1: u32 = ISR;

    fn mailbox() -> Arc<Mutex<Vec<DmaUnit>>> {
        Arc::new(Mutex::new(Vec::new()))
    }

    fn requests() -> Arc<Mutex<DmaRequests>> {
        Arc::new(Mutex::new(DmaRequests::new()))
    }

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(d: &mut DmaF1, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            d.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(d: &mut DmaF1, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = d.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    #[test]
    fn memory_to_memory_copies_every_unit() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m.clone(), requests());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 3);
        write_word(&mut d, BASE + CCR1, EN | MEM2MEM | MINC | PINC);
        d.tick(1);
        assert_eq!(
            *m.lock().unwrap_or_else(|e| e.into_inner()),
            vec![
                (0x1000, 0x2000, 1),
                (0x1001, 0x2001, 1),
                (0x1002, 0x2002, 1)
            ]
        );
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 0, "CNDTR exhausted");
        assert_eq!(
            read_word(&mut d, BASE + CCR1) & EN,
            0,
            "EN self-clears on completion"
        );
        assert_eq!(read_word(&mut d, BASE + ISR1) & 0x3, 0x3, "GIF1|TCIF1 set");
    }

    #[test]
    fn word_units_step_by_msize() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m.clone(), requests());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 2);
        write_word(
            &mut d,
            BASE + CCR1,
            EN | MEM2MEM | MINC | PINC | (2 << 8) | (2 << 10),
        );
        d.tick(1);
        assert_eq!(
            *m.lock().unwrap_or_else(|e| e.into_inner()),
            vec![(0x1000, 0x2000, 4), (0x1004, 0x2004, 4)]
        );
    }

    #[test]
    fn pending_requires_tcie() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m, requests());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 1);
        write_word(&mut d, BASE + CCR1, EN | MEM2MEM);
        d.tick(1);
        assert_eq!(d.pending(), 0, "no TCIE, no line");
        write_word(&mut d, BASE + CCR1, 0x2); // TCIE on
        assert_eq!(d.pending(), 1, "TCIE raises line 0");
    }

    #[test]
    fn pending_is_per_channel() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m, requests());
        // Channel 1 (index 0) completes → line 0.
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 1);
        write_word(&mut d, BASE + CCR1, EN | MEM2MEM | 0x2);
        d.tick(1);
        assert_eq!(d.pending(), 0x1);
        // Channel 2 (index 1) completes → line 1.
        write_word(&mut d, BASE + 0x14 + CPAR1, 0x1000);
        write_word(&mut d, BASE + 0x14 + CMAR1, 0x2000);
        write_word(&mut d, BASE + 0x14 + CNDTR1, 1);
        write_word(&mut d, BASE + 0x14 + CCR1, EN | MEM2MEM | 0x2);
        d.tick(1);
        assert_eq!(d.pending(), 0x3, "both channel lines latch");
    }

    #[test]
    fn ifcr_clears_the_transfer_flag() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m, requests());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 1);
        write_word(&mut d, BASE + CCR1, EN | MEM2MEM | 0x2);
        d.tick(1);
        assert_eq!(read_word(&mut d, BASE + ISR1) & 0x3, 0x3);
        write_word(&mut d, BASE + 0x04, 0x2); // IFCR CTCIF1
        assert_eq!(read_word(&mut d, BASE + ISR1) & 0x2, 0x0, "TCIF cleared");
        assert_eq!(
            read_word(&mut d, BASE + ISR1) & 0x1,
            0x1,
            "GIF waits for CGIF"
        );
    }

    #[test]
    fn cgif_clears_all_channel_flags() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m, requests());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 1);
        write_word(&mut d, BASE + CCR1, EN | MEM2MEM);
        d.tick(1);
        assert_eq!(read_word(&mut d, BASE + ISR1) & 0x3, 0x3);
        write_word(&mut d, BASE + 0x04, 0x1); // IFCR CGIF1
        assert_eq!(read_word(&mut d, BASE + ISR1) & 0x3, 0x0);
    }

    #[test]
    fn cndtr_write_is_ignored_while_enabled() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m, requests());
        write_word(&mut d, BASE + CCR1, EN);
        write_word(&mut d, BASE + CNDTR1, 5);
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 0);
        write_word(&mut d, BASE + CCR1, 0);
        write_word(&mut d, BASE + CNDTR1, 5);
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 5);
    }

    #[test]
    fn peripheral_request_channels_transfer_on_request() {
        let m = mailbox();
        let req = requests();
        let mut d = DmaF1::dma1(m.clone(), req.clone());
        write_word(&mut d, BASE + CPAR1, 0x1000); // peripheral side
        write_word(&mut d, BASE + CMAR1, 0x2000); // memory side
        write_word(&mut d, BASE + CNDTR1, 5);
        write_word(&mut d, BASE + CCR1, EN | MINC);
        d.tick(1);
        assert!(
            m.lock().unwrap_or_else(|e| e.into_inner()).is_empty(),
            "no request, no unit"
        );
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 5);
        assert_eq!(read_word(&mut d, BASE + ISR1), 0, "nothing completed");
        // A peripheral→memory request transfers one unit and is consumed.
        req.lock()
            .unwrap_or_else(|e| e.into_inner())
            .request(0, 1, false);
        d.tick(1);
        assert_eq!(
            *m.lock().unwrap_or_else(|e| e.into_inner()),
            vec![(0x1000, 0x2000, 1)]
        );
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 4);
        assert_eq!(read_word(&mut d, BASE + CMAR1), 0x2001, "MINC advanced");
        assert_eq!(read_word(&mut d, BASE + CPAR1), 0x1000, "peripheral fixed");
        // A memory→peripheral request reads memory and writes the peripheral.
        req.lock()
            .unwrap_or_else(|e| e.into_inner())
            .request(0, 1, true);
        d.tick(1);
        assert_eq!(
            *m.lock().unwrap_or_else(|e| e.into_inner()),
            vec![(0x1000, 0x2000, 1), (0x2001, 0x1000, 1)]
        );
    }

    #[test]
    fn peripheral_request_completes_and_latches_tcif() {
        let m = mailbox();
        let req = requests();
        let mut d = DmaF1::dma1(m, req.clone());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 1);
        write_word(&mut d, BASE + CCR1, EN | 0x2); // TCIE on
        req.lock()
            .unwrap_or_else(|e| e.into_inner())
            .request(0, 1, true);
        d.tick(1);
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 0, "CNDTR exhausted");
        assert_eq!(read_word(&mut d, BASE + CCR1) & EN, 0, "EN self-clears");
        assert_eq!(read_word(&mut d, BASE + ISR1) & 0x3, 0x3, "GIF1|TCIF1 set");
        assert_eq!(d.pending(), 0x1, "channel line latched");
    }

    #[test]
    fn disabled_channels_do_not_transfer() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m.clone(), requests());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 5);
        write_word(&mut d, BASE + CCR1, MEM2MEM);
        d.tick(1);
        assert!(m.lock().unwrap_or_else(|e| e.into_inner()).is_empty());
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 5);
    }

    #[test]
    fn dma2_mounts_five_channels_on_f107() {
        use crate::device::svd::stm32f107::Stm32f107;
        const D2: u32 = 0x4002_0400;
        let m = mailbox();
        let mut d = DmaF1::dma_for::<Stm32f107>("DMA2", m.clone(), requests());
        write_word(&mut d, D2 + 0x10 + 4 * 0x14, 0x3000); // CPAR5
        write_word(&mut d, D2 + 0x14 + 4 * 0x14, 0x4000); // CMAR5
        write_word(&mut d, D2 + 0x0C + 4 * 0x14, 1); // CNDTR5
        write_word(&mut d, D2 + 0x08 + 4 * 0x14, EN | MEM2MEM); // CCR5
        d.tick(1);
        assert_eq!(
            *m.lock().unwrap_or_else(|e| e.into_inner()),
            vec![(0x3000, 0x4000, 1)]
        );
    }

    #[test]
    fn dma2_requests_use_its_own_bit_prefix() {
        use crate::device::svd::stm32f107::Stm32f107;
        const D2: u32 = 0x4002_0400;
        let m = mailbox();
        let req = requests();
        let mut d = DmaF1::dma_for::<Stm32f107>("DMA2", m.clone(), req.clone());
        // Channel 5 on DMA2 = request bit 8 * 1 + 5 = 13.
        write_word(&mut d, D2 + 0x10 + 4 * 0x14, 0x3000); // CPAR5
        write_word(&mut d, D2 + 0x14 + 4 * 0x14, 0x4000); // CMAR5
        write_word(&mut d, D2 + 0x0C + 4 * 0x14, 1); // CNDTR5
        write_word(&mut d, D2 + 0x08 + 4 * 0x14, EN); // CCR5, peripheral mode
        req.lock()
            .unwrap_or_else(|e| e.into_inner())
            .request(1, 5, true);
        d.tick(1);
        assert_eq!(
            *m.lock().unwrap_or_else(|e| e.into_inner()),
            vec![(0x4000, 0x3000, 1)]
        );
        assert_eq!(
            read_word(&mut d, D2 + 0x0C + 4 * 0x14),
            0,
            "CNDTR exhausted"
        );
    }

    #[test]
    fn addresses_outside_the_window_are_reserved() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m, requests());
        assert!(matches!(d.read(BASE + 0x90), Err(BusError::Reserved)));
        assert!(matches!(d.write(BASE - 1, 0), Err(BusError::Reserved)));
    }

    #[test]
    fn pl_priority_arbitrates_higher_first() {
        let m = mailbox();
        let mut d = DmaF1::dma1(m.clone(), requests());
        // Channel 1 (PL 0) and channel 2 (PL 3) both M2M, 1 unit each.
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 1);
        write_word(&mut d, BASE + CCR1, EN | MEM2MEM); // PL 0
        let ch2 = 1u32;
        write_word(&mut d, BASE + 0x14 + CPAR1, 0x3000);
        write_word(&mut d, BASE + 0x14 + CMAR1, 0x4000);
        write_word(&mut d, BASE + 0x14 + CNDTR1, 1);
        write_word(&mut d, BASE + 0x14 + CCR1, EN | MEM2MEM | (3 << 12)); // PL 3
        d.tick(1);
        // Higher PL (ch2) queued first.
        assert_eq!(
            *m.lock().unwrap_or_else(|e| e.into_inner()),
            vec![(0x3000, 0x4000, 1), (0x1000, 0x2000, 1)]
        );
        assert_eq!(ch2, 1);
    }

    /// Program channel 1 for `ndt` peripheral-mode units with `ccr` flags and
    /// assert one `from_periph` request per tick until it completes.
    fn run_request_units(d: &mut DmaF1, req: &Arc<Mutex<DmaRequests>>, ndt: u32, ccr: u32) {
        write_word(d, BASE + CPAR1, 0x1000);
        write_word(d, BASE + CMAR1, 0x2000);
        write_word(d, BASE + CNDTR1, ndt);
        write_word(d, BASE + CCR1, ccr);
        for _ in 0..ndt {
            req.lock()
                .unwrap_or_else(|e| e.into_inner())
                .request(0, 1, false);
            d.tick(1);
        }
    }

    #[test]
    fn half_transfer_latches_htif_at_half_count() {
        let m = mailbox();
        let req = requests();
        let mut d = DmaF1::dma1(m, req.clone());
        // 4 units, HTIE on: HTIF must latch when CNDTR reaches 2.
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 4);
        write_word(&mut d, BASE + CCR1, EN | MINC | 0x4); // HTIE on
        for remaining in [3, 2] {
            req.lock()
                .unwrap_or_else(|e| e.into_inner())
                .request(0, 1, false);
            d.tick(1);
            assert_eq!(read_word(&mut d, BASE + CNDTR1), remaining);
        }
        assert_eq!(
            read_word(&mut d, BASE + ISR1) & 0x7,
            0x5,
            "GIF1|HTIF1 set, TCIF1 clear"
        );
        assert_eq!(d.pending(), 0x1, "HTIE raises line 0");
    }

    #[test]
    fn single_unit_transfer_skips_htif() {
        let m = mailbox();
        let req = requests();
        let mut d = DmaF1::dma1(m, req.clone());
        run_request_units(&mut d, &req, 1, EN | 0x4); // HTIE on
        assert_eq!(
            read_word(&mut d, BASE + ISR1) & 0x7,
            0x3,
            "GIF1|TCIF1 set, no HTIF1 for a single unit"
        );
    }

    #[test]
    fn circular_mode_reloads_and_keeps_en() {
        const CIRC_BIT: u32 = 1 << 5;
        let m = mailbox();
        let req = requests();
        let mut d = DmaF1::dma1(m.clone(), req.clone());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 2);
        write_word(&mut d, BASE + CCR1, EN | MINC | CIRC_BIT | 0x2); // TCIE on
                                                                     // First period: two units, then reload instead of stopping.
        for _ in 0..2 {
            req.lock()
                .unwrap_or_else(|e| e.into_inner())
                .request(0, 1, false);
            d.tick(1);
        }
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 2, "CNDTR reloaded");
        assert_ne!(
            read_word(&mut d, BASE + CCR1) & EN,
            0,
            "EN stays set in circular mode"
        );
        assert_eq!(
            read_word(&mut d, BASE + CMAR1),
            0x2000,
            "CMAR rewound to the latched base"
        );
        assert_eq!(read_word(&mut d, BASE + ISR1) & 0x3, 0x3, "GIF1|TCIF1 set");
        assert_eq!(d.pending(), 0x1);
        // Second period runs the same two units again.
        for _ in 0..2 {
            req.lock()
                .unwrap_or_else(|e| e.into_inner())
                .request(0, 1, false);
            d.tick(1);
        }
        assert_eq!(
            m.lock().unwrap_or_else(|e| e.into_inner()).len(),
            4,
            "two periods moved four units"
        );
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 2, "reloaded again");
    }
    #[test]
    fn injected_error_latches_teif_and_disables() {
        let m = mailbox();
        let req = requests();
        let mut d = DmaF1::dma1(m, req.clone());
        write_word(&mut d, BASE + CPAR1, 0x1000);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 4);
        write_word(&mut d, BASE + CCR1, EN | MINC | 0x8); // TEIE on
        d.inject_error(0);
        d.tick(1);
        assert_eq!(read_word(&mut d, BASE + ISR1) & 0xF, 0x9, "GIF1|TEIF1 set");
        assert_eq!(read_word(&mut d, BASE + CCR1) & EN, 0, "EN cleared");
        assert_eq!(d.pending(), 0x1, "TEIE raises line 0");
        assert_eq!(read_word(&mut d, BASE + CNDTR1), 4, "count untouched");
    }

    /// End-to-end ADC sequence into RAM through circular DMA (the
    /// WP-L1 acceptance shape): `ADC1` conversions raise one request each,
    /// `DMA1` channel 1 moves halfwords with `CIRC`, `HTIF` fires at half,
    /// `TCIF` fires at full with the addresses rewound, and the next period
    /// re-fires both — two full periods, eight conversions.
    #[test]
    fn adc_circular_double_buffer_half_and_full() {
        use crate::device::stm32::adc::Adc;
        const ADC_CR2: u32 = 0x08;
        const ADC_DR: u32 = 0x4C;
        const ADON: u32 = 1 << 0;
        const DMA_F1: u32 = 1 << 8; // CR2.DMA
        const SWSTART: u32 = 1 << 22;
        const CIRC_BIT: u32 = 1 << 5;

        #[allow(clippy::cast_possible_truncation)]
        fn awrite(adc: &mut Adc, addr: u32, val: u32) {
            for (i, b) in val.to_le_bytes().iter().enumerate() {
                adc.write(addr.wrapping_add(i as u32), *b).unwrap();
            }
        }
        let m = mailbox();
        let req = requests();
        let mut adc = Adc::adc1().with_dma(req.clone(), 0, 1);
        let abase = adc.ranges()[0].base;
        let mut d = DmaF1::dma1(m.clone(), req.clone());
        adc.drive_inputs(0x0AAA); // DMA1 ch1: ADC DR → RAM, halfwords, MINC, CIRC, TCIE + HTIE.
        write_word(&mut d, BASE + CPAR1, abase + ADC_DR);
        write_word(&mut d, BASE + CMAR1, 0x2000);
        write_word(&mut d, BASE + CNDTR1, 4);
        write_word(
            &mut d,
            BASE + CCR1,
            EN | MINC | CIRC_BIT | 0x2 | 0x4 | (1 << 8) | (1 << 10),
        );
        awrite(&mut adc, abase + ADC_CR2, ADON);
        for i in 0..8u32 {
            awrite(&mut adc, abase + ADC_CR2, ADON | DMA_F1 | SWSTART);
            adc.tick(14); // conversion completes, EOC + DMA request
            let _ = adc.read(abase + ADC_DR); // reading DR clears EOC
            d.tick(1); // one request → one halfword moved
            match i {
                1 => {
                    assert_eq!(read_word(&mut d, BASE + CNDTR1), 2);
                    assert_eq!(
                        read_word(&mut d, BASE + ISR1) & 0xF,
                        0x5,
                        "GIF1|HTIF1 at half"
                    );
                    assert_eq!(d.pending(), 0x1, "HTIE raises line 0");
                }
                3 => {
                    assert_eq!(
                        read_word(&mut d, BASE + CNDTR1),
                        4,
                        "CNDTR reloaded for period 2"
                    );
                    assert_ne!(read_word(&mut d, BASE + CCR1) & EN, 0, "EN kept");
                    assert_eq!(read_word(&mut d, BASE + CMAR1), 0x2000, "CMAR rewound");
                    assert_eq!(
                        read_word(&mut d, BASE + ISR1) & 0xF,
                        0x7,
                        "GIF1|TCIF1|HTIF1 at full"
                    );
                    write_word(&mut d, BASE + 0x04, 0x1); // IFCR CGIF1
                    assert_eq!(read_word(&mut d, BASE + ISR1) & 0xF, 0x0);
                }
                5 => {
                    assert_eq!(
                        read_word(&mut d, BASE + ISR1) & 0xF,
                        0x5,
                        "HTIF1 re-fires in period 2"
                    );
                }
                7 => {
                    assert_eq!(
                        read_word(&mut d, BASE + CNDTR1),
                        4,
                        "CNDTR reloaded for period 3"
                    );
                    assert_eq!(
                        read_word(&mut d, BASE + ISR1) & 0x3,
                        0x3,
                        "GIF1|TCIF1 re-fire in period 2"
                    );
                }
                _ => {}
            }
        }
        let units = m.lock().unwrap_or_else(|e| e.into_inner()).clone();
        assert_eq!(units.len(), 8, "two periods moved eight halfwords");
        assert_eq!(
            units[0],
            (abase + ADC_DR, 0x2000, 2),
            "ADC DR → RAM base, halfword"
        );
        assert_eq!(units[4].1, 0x2000, "period 2 restarts at the buffer base");
    }

    /// RM0008 §13.4.3: `MEM2MEM` honors `DIR=1` (read from `CMAR`, write to `CPAR`).
    #[test]
    fn memory_to_memory_honors_dir_bit() {
        let mailbox = Arc::new(Mutex::new(Vec::new()));
        let requests = Arc::new(Mutex::new(DmaRequests::new()));
        let mut d = DmaF1::dma1(mailbox.clone(), requests);
        const BASE: u32 = 0x4002_0000;
        const CCR1: u32 = CCR_CH;
        write_word(&mut d, BASE + CPAR_CH, 0x2000_1000);
        write_word(&mut d, BASE + CMAR_CH, 0x2000_2000);
        write_word(&mut d, BASE + CNDTR_CH, 2);
        write_word(&mut d, BASE + CCR1, EN | super::DIR | MEM2MEM | MINC | PINC);
        d.tick(1);
        let units: Vec<DmaUnit> = mailbox.lock().unwrap().drain(..).collect();
        assert_eq!(
            units,
            vec![(0x2000_2000, 0x2000_1000, 1), (0x2000_2001, 0x2000_1001, 1)]
        );
    }
}
