//! RP2040 12-channel `DMA` controller (`0x5000_0000`, IRQs 11 & 12).
//!
//! Supports:
//! - All 12 channels (`CH0..CH11`, stride `0x40`) with all four RP2040 register
//!   trigger aliases (`CTRL_TRIG`, `AL1_TRANS_COUNT_TRIG`, `AL2_WRITE_ADDR_TRIG`,
//!   `AL3_READ_ADDR_TRIG`) plus `MULTI_CHAN_TRIGGER` (`0x430`) and `CHAN_ABORT`
//!   (`0x444`).
//! - 8/16/32-bit transfers (`DATA_SIZE`), `INCR_READ` / `INCR_WRITE`, power-of-2
//!   address wrapping (`RING_SIZE`, `RING_SEL`), channel chaining (`CHAIN_TO`),
//!   and `IRQ_QUIET`.
//! - Dual NVIC interrupt lines: `DMA_IRQ_0` (IRQ 11, exception 27 via `INTE0`/
//!   `INTF0`/`INTS0`) and `DMA_IRQ_1` (IRQ 12, exception 28 via `INTE1`/`INTF1`/
//!   `INTS1`), with W1C clear on `INTR`, `INTS0`, and `INTS1`.
//! - Real bus memory/peripheral copies pushed through `SystemMemory`'s shared
//!   [`DmaUnit`] mailbox on every `tick`.

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::stm32::dma::DmaUnit;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const MAX_CHANNELS: usize = 16;
const CH_STRIDE: u32 = 0x40;

const DMA_INTR: u32 = 0x400;
const DMA_INTE0: u32 = 0x404;
const DMA_INTF0: u32 = 0x408;
const DMA_INTS0: u32 = 0x40C;
const DMA_INTR1: u32 = 0x410;
const DMA_INTE1: u32 = 0x414;
const DMA_INTF1: u32 = 0x418;
const DMA_INTS1: u32 = 0x41C;
const DMA_MULTI_CHAN_TRIGGER: u32 = 0x430;
const DMA_CHAN_ABORT: u32 = 0x444;
const DMA_N_CHANNELS: u32 = 0x448;

const CTRL_EN: u32 = 1 << 0;
const CTRL_INCR_READ: u32 = 1 << 4;
const CTRL_INCR_WRITE: u32 = 1 << 5;
const CTRL_RING_SEL: u32 = 1 << 10;
const CTRL_IRQ_QUIET: u32 = 1 << 21;
const CTRL_BUSY: u32 = 1 << 24;

#[derive(Clone, Copy, Debug, Default)]
struct ChannelState {
    read_addr: u32,
    write_addr: u32,
    trans_count: u32,
    reload_count: u32,
    ctrl: u32,
    active: bool,
}

impl ChannelState {
    fn data_width(self) -> u8 {
        match (self.ctrl >> 2) & 3 {
            0 => 1,
            1 => 2,
            _ => 4,
        }
    }

    fn advance_addr(addr: u32, step: u32, ring_size: u32) -> u32 {
        let next = addr.wrapping_add(step);
        if ring_size == 0 || ring_size >= 32 {
            next
        } else {
            let mask = (1u32 << ring_size) - 1;
            (addr & !mask) | (next & mask)
        }
    }
}

/// RP2040 12-channel DMA controller (`0x5000_0000`).
#[derive(Debug)]
pub struct Rp2040Dma {
    inner: AtomicRegisterFile<DmaBehavior>,
}

#[derive(Debug)]
struct DmaBehavior {
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    num_channels: usize,
    multi_trig_off: u32,
    chan_abort_off: u32,
    n_channels_off: u32,
    ch: [ChannelState; MAX_CHANNELS],
    intr: u32,
    inte: [u32; 4],
    intf: [u32; 4],
}

impl DmaBehavior {
    fn new(mailbox: Arc<Mutex<Vec<DmaUnit>>>, num_channels: usize) -> Self {
        let is_rp2350 = num_channels == 16;
        Self {
            mailbox,
            num_channels,
            multi_trig_off: if is_rp2350 {
                0x450
            } else {
                DMA_MULTI_CHAN_TRIGGER
            },
            chan_abort_off: if is_rp2350 { 0x464 } else { DMA_CHAN_ABORT },
            n_channels_off: if is_rp2350 { 0x468 } else { DMA_N_CHANNELS },
            ch: [ChannelState::default(); MAX_CHANNELS],
            intr: 0,
            inte: [0; 4],
            intf: [0; 4],
        }
    }

    #[inline]
    fn num_irqs(&self) -> usize {
        if self.num_channels == 16 {
            4
        } else {
            2
        }
    }

    #[inline]
    fn ch_mask(&self) -> u32 {
        (1u32 << self.num_channels) - 1
    }

    fn trigger_channel(&mut self, idx: usize) {
        if idx >= self.num_channels {
            return;
        }
        let c = &mut self.ch[idx];
        // RP2040 Datasheet §2.5.2.2: re-triggering reloads TRANS_COUNT from DBG_TCR.
        if c.trans_count == 0 && c.reload_count > 0 {
            c.trans_count = c.reload_count;
        }
        if (c.ctrl & CTRL_EN) != 0 && c.trans_count > 0 {
            c.active = true;
        }
    }

    fn ints(&self, irq: usize) -> u32 {
        ((self.intr & self.inte[irq]) | self.intf[irq]) & self.ch_mask()
    }
}

/// Decode a channel-local offset (`0x00..0x3C`) into `(field_kind, is_trigger)`.
/// `field_kind`: 0 = READ_ADDR, 1 = WRITE_ADDR, 2 = TRANS_COUNT, 3 = CTRL.
const fn decode_channel_reg(reg: u32) -> Option<(u8, bool)> {
    match reg {
        // Alias 0
        0x00 => Some((0, false)),
        0x04 => Some((1, false)),
        0x08 => Some((2, false)),
        0x0C => Some((3, true)),
        // Alias 1
        0x10 => Some((3, false)),
        0x14 => Some((0, false)),
        0x18 => Some((1, false)),
        0x1C => Some((2, true)),
        // Alias 2
        0x20 => Some((3, false)),
        0x24 => Some((2, false)),
        0x28 => Some((0, false)),
        0x2C => Some((1, true)),
        // Alias 3
        0x30 => Some((3, false)),
        0x34 => Some((1, false)),
        0x38 => Some((2, false)),
        0x3C => Some((0, true)),
        _ => None,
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
        let lane = u32::from(val) << shift;
        let lane_mask = 0xFFu32 << shift;
        if offset < (self.num_channels as u32) * CH_STRIDE {
            let idx = (offset / CH_STRIDE) as usize;
            let reg = offset % CH_STRIDE;
            if let Some((kind, trig)) = decode_channel_reg(reg) {
                let target = match kind {
                    0 => &mut self.ch[idx].read_addr,
                    1 => &mut self.ch[idx].write_addr,
                    2 => &mut self.ch[idx].trans_count,
                    _ => &mut self.ch[idx].ctrl,
                };
                *target = (*target & !lane_mask) | lane;
                if kind == 2 {
                    self.ch[idx].reload_count = *target;
                } else if kind == 3 {
                    // BUSY (bit 24) is read-only.
                    *target &= !CTRL_BUSY;
                }
                let updated = *target;
                if trig && shift == 24 {
                    self.trigger_channel(idx);
                }
                return updated;
            }
            return view.merged(offset, val, shift);
        }

        let next = view.merged(offset, val, shift);
        let mask = self.ch_mask();
        match offset {
            off if (DMA_INTR..DMA_INTR + (self.num_irqs() as u32) * 0x10).contains(&off) => {
                let bank = ((off - DMA_INTR) / 0x10) as usize;
                match (off - DMA_INTR) % 0x10 {
                    0x00 | 0x0C => {
                        self.intr &= !(lane & mask);
                        self.intr
                    }
                    0x04 => {
                        self.inte[bank] = next & mask;
                        self.inte[bank]
                    }
                    0x08 => {
                        self.intf[bank] = next & mask;
                        self.intf[bank]
                    }
                    _ => next,
                }
            }
            off if off == self.multi_trig_off => {
                for ch in 0..self.num_channels {
                    if (lane & (1u32 << ch)) != 0 {
                        self.trigger_channel(ch);
                    }
                }
                0
            }
            off if off == self.chan_abort_off => {
                for (ch, c) in self.ch[..self.num_channels].iter_mut().enumerate() {
                    if (lane & (1u32 << ch)) != 0 {
                        c.active = false;
                        c.trans_count = 0;
                    }
                }
                0
            }
            _ => next,
        }
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset < (self.num_channels as u32) * CH_STRIDE {
            let idx = (offset / CH_STRIDE) as usize;
            let reg = offset % CH_STRIDE;
            if let Some((kind, _)) = decode_channel_reg(reg) {
                let c = self.ch[idx];
                return match kind {
                    0 => c.read_addr,
                    1 => c.write_addr,
                    2 => c.trans_count,
                    _ => c.ctrl | if c.active { CTRL_BUSY } else { 0 },
                };
            }
            return value;
        }
        if (0x800..0x800 + (self.num_channels as u32) * 0x40).contains(&offset) {
            let idx = ((offset - 0x800) / 0x40) as usize;
            if (offset - 0x800) % 0x40 == 0x04 {
                return self.ch[idx].reload_count; // CH{n}_DBG_TCR
            }
        }
        match offset {
            off if (DMA_INTR..DMA_INTR + (self.num_irqs() as u32) * 0x10).contains(&off) => {
                let bank = ((off - DMA_INTR) / 0x10) as usize;
                match (off - DMA_INTR) % 0x10 {
                    0x00 => self.intr & self.ch_mask(),
                    0x04 => self.inte[bank],
                    0x08 => self.intf[bank],
                    0x0C => self.ints(bank),
                    _ => value,
                }
            }
            off if off == self.chan_abort_off => 0,
            off if off == self.n_channels_off => self.num_channels as u32,
            _ => value,
        }
    }

    fn tick(&mut self, _view: &mut Registers<&mut [u32]>, delta: u64) {
        if delta == 0 {
            return;
        }
        let mut units = Vec::new();
        let mut chain_queue = Vec::new();

        // Allow up to `NUM_CHANNELS` chain hops per tick to avoid infinite loops.
        for _hop in 0..self.num_channels {
            let mut any_ran = false;
            for idx in 0..self.num_channels {
                if !self.ch[idx].active {
                    continue;
                }
                any_ran = true;
                let c = &mut self.ch[idx];
                let width = c.data_width();
                let step = u32::from(width);
                let incr_r = (c.ctrl & CTRL_INCR_READ) != 0;
                let incr_w = (c.ctrl & CTRL_INCR_WRITE) != 0;
                let ring_size = (c.ctrl >> 6) & 0xF;
                let ring_sel = (c.ctrl & CTRL_RING_SEL) != 0;
                let ring_r = if !ring_sel { ring_size } else { 0 };
                let ring_w = if ring_sel { ring_size } else { 0 };

                // Cap transfers per tick so huge transfers still finish smoothly without OOM.
                let budget = (delta.max(1) as u32).min(c.trans_count).min(4096);
                for _ in 0..budget {
                    units.push((c.read_addr, c.write_addr, width));
                    if incr_r {
                        c.read_addr = ChannelState::advance_addr(c.read_addr, step, ring_r);
                    }
                    if incr_w {
                        c.write_addr = ChannelState::advance_addr(c.write_addr, step, ring_w);
                    }
                    c.trans_count -= 1;
                }

                if c.trans_count == 0 {
                    c.active = false;
                    if (c.ctrl & CTRL_IRQ_QUIET) == 0 {
                        self.intr |= 1u32 << idx;
                    }
                    let chain_to = ((c.ctrl >> 11) & 0xF) as usize;
                    if chain_to != idx && chain_to < self.num_channels {
                        chain_queue.push(chain_to);
                    }
                }
            }
            if chain_queue.is_empty() || !any_ran {
                break;
            }
            for next_ch in chain_queue.drain(..) {
                self.trigger_channel(next_ch);
            }
        }

        if !units.is_empty() {
            self.mailbox.lock().unwrap().extend(units);
        }
    }

    fn pending(&self, _view: &Registers<&[u32]>) -> u32 {
        let mut p = 0u32;
        for i in 0..self.num_irqs() {
            if self.ints(i) != 0 {
                p |= 1u32 << i;
            }
        }
        p
    }

    fn lines(&self) -> u32 {
        (1u32 << self.num_irqs()) - 1
    }

    fn reset(&mut self) {
        self.ch = [ChannelState::default(); MAX_CHANNELS];
        self.intr = 0;
        self.inte = [0; 4];
        self.intf = [0; 4];
    }
}

impl Rp2040Dma {
    /// Mount `DMA` from device table `D`, connected to `SystemMemory`'s `mailbox`.
    #[must_use]
    pub fn for_device<D: Device>(mailbox: Arc<Mutex<Vec<DmaUnit>>>) -> Self {
        let def = D::peripheral("DMA").expect("RP2040 DMA missing in SVD");
        let num_channels = if def.registers.iter().any(|r| r.name == "CH12_READ_ADDR") {
            16
        } else {
            12
        };
        let exc = def
            .irqs
            .first()
            .map_or(Some(16 + 11), |irq| Some(16 + irq.number));
        let w1c = if num_channels == 16 {
            &[
                DMA_INTR, DMA_INTR1, DMA_INTS0, DMA_INTS1, 0x420, 0x42C, 0x430, 0x43C,
            ][..]
        } else {
            &[DMA_INTR, DMA_INTR1, DMA_INTS0, DMA_INTS1][..]
        };
        Self {
            inner: AtomicRegisterFile::new(def, DmaBehavior::new(mailbox, num_channels))
                .with_w1c_offsets(w1c)
                .with_exception(exc),
        }
    }
}

impl Peripheral for Rp2040Dma {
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
        "dma"
    }
}

impl InterruptSource for Rp2040Dma {
    fn exception_number(&self) -> Option<u8> {
        self.inner.exception_number()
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
