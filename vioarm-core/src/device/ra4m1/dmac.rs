//! Renesas RA4M1 `DMAC0..3` (`0x4000_5000..0x4000_5100`) and `DMA` (`0x4000_5200`)
//! 4-channel DMA controller model.
//!
//! - `DMAST` (`0x4000_5200`): global DMA enable (bit 0).
//! - Per-channel (`0x4000_5000 + ch * 0x40`): `DMSAR`, `DMDAR`, `DMCRA`
//!   (transfer count), `DMCRB`, `DMTMD` (`SZ[9:8]`: 0=8b, 1=16b, 2=32b),
//!   `DMINT` (`DTIE=bit4`), `DMAMD` (`SM[15:14]`/`DM[7:6]`: 0=fixed, 2=inc,
//!   3=dec), `DMCNT` (`DTE=bit0`), `DMREQ` (`SWREQ=bit0`), `DMSTS` (`DTIF=bit4`).
//! - Executes transfers through `SystemMemory`'s `dma_mailbox` and raises
//!   `ICU` `DMAC0_INT..DMAC3_INT` (`0x18..0x1B`).

use crate::device::ra4m1::icu::Ra4m1IcuState;
use crate::device::ra4m1::merge_byte;
use crate::device::stm32::dma::DmaUnit;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const DMAC_BASE: u32 = 0x4000_5000;
const DMA_BASE: u32 = 0x4000_5200;
const ELC_DMAC0_INT: u8 = 0x18;

#[derive(Debug, Default, Clone)]
struct DmacCh {
    dmsar: u32,
    dmdar: u32,
    dmcra: u32,
    dmcrb: u16,
    dmtmd: u16,
    dmint: u8,
    dmamd: u16,
    dmofr: u32,
    dmcnt: u8,
    dmreq: u8,
    dmsts: u8,
}

/// Renesas RA4M1 `DMAC0..3` + `DMA` master controller.
#[derive(Debug)]
pub struct Ra4m1Dmac {
    ranges: [Region; 2],
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    icu: Arc<Mutex<Ra4m1IcuState>>,
    dmast: u8,
    ch: [DmacCh; 4],
}

impl Ra4m1Dmac {
    /// Mount `DMAC0..3` (`0x4000_5000`) and `DMA` (`0x4000_5200`).
    #[must_use]
    pub fn new(mailbox: Arc<Mutex<Vec<DmaUnit>>>, icu: Arc<Mutex<Ra4m1IcuState>>) -> Self {
        Self {
            ranges: [Region::new(DMAC_BASE, 0x100), Region::new(DMA_BASE, 0x10)],
            mailbox,
            icu,
            dmast: 0,
            ch: core::array::from_fn(|_| DmacCh::default()),
        }
    }

    fn execute_channel(&mut self, idx: usize) {
        if (self.dmast & 1) == 0 || (self.ch[idx].dmcnt & 1) == 0 {
            return;
        }
        let c = &mut self.ch[idx];
        let width: u32 = match (c.dmtmd >> 8) & 3 {
            0 => 1,
            1 => 2,
            _ => 4,
        };
        let md = (c.dmtmd >> 14) & 3; // 0=Normal, 1=Repeat, 2=Block
        let dmcral = c.dmcra & 0xFFFF;
        let dmcrah = (c.dmcra >> 16) & 0x3FF;
        let free_running = md == 0 && dmcral == 0;
        let block_len = if free_running {
            1
        } else if md != 0 && dmcral == 0 {
            if dmcrah > 0 {
                dmcrah
            } else {
                1024
            }
        } else {
            dmcral
        }
        .min(4096);
        let repeats = if md == 0 {
            1u32
        } else {
            u32::from(c.dmcrb).clamp(1, 256)
        };
        let src_mode = (c.dmamd >> 14) & 3;
        let dst_mode = (c.dmamd >> 6) & 3;
        let src_orig = c.dmsar;
        let dst_orig = c.dmdar;
        let dts = (c.dmtmd >> 12) & 3; // 0=dst repeat/block, 1=src repeat/block, 2=no repeat/block area
        let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
        for _ in 0..repeats {
            for _ in 0..block_len {
                mb.push((c.dmsar, c.dmdar, width as u8));
                match src_mode {
                    1 => c.dmsar = c.dmsar.wrapping_add(c.dmofr),
                    2 => c.dmsar = c.dmsar.wrapping_add(width),
                    3 => c.dmsar = c.dmsar.wrapping_sub(width),
                    _ => {}
                }
                match dst_mode {
                    1 => c.dmdar = c.dmdar.wrapping_add(c.dmofr),
                    2 => c.dmdar = c.dmdar.wrapping_add(width),
                    3 => c.dmdar = c.dmdar.wrapping_sub(width),
                    _ => {}
                }
            }
            if md != 0 {
                if dts == 1 {
                    c.dmsar = src_orig;
                } else if dts == 0 {
                    c.dmdar = dst_orig;
                }
            }
        }
        drop(mb);
        if (c.dmreq & (1 << 4)) == 0 {
            c.dmreq &= !1; // CLRS == 0: auto-clear SWREQ
        }
        if !free_running {
            c.dmcra &= !0xFFFF;
            if md != 0 {
                if dmcrah > 0 {
                    c.dmcra |= dmcrah;
                }
                c.dmcrb = c.dmcrb.saturating_sub(repeats as u16);
            }
            c.dmcnt &= !1;
            c.dmsts |= 1 << 4; // DTIF
            if (c.dmint & (1 << 4)) != 0 {
                self.icu
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .raise_event(ELC_DMAC0_INT + idx as u8);
            }
        }
    }
}

impl Peripheral for Ra4m1Dmac {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        if (DMA_BASE..DMA_BASE + 0x10).contains(&addr) {
            return Ok(if addr == DMA_BASE { self.dmast } else { 0 });
        }
        let off = addr.wrapping_sub(DMAC_BASE);
        let idx = (off / 0x40) as usize;
        if idx >= 4 {
            return Ok(0);
        }
        let reg = off % 0x40;
        let c = &self.ch[idx];
        let val = match reg {
            0x00..=0x03 => ((c.dmsar >> (reg * 8)) & 0xFF) as u8,
            0x04..=0x07 => ((c.dmdar >> ((reg - 0x04) * 8)) & 0xFF) as u8,
            0x08..=0x0B => ((c.dmcra >> ((reg - 0x08) * 8)) & 0xFF) as u8,
            0x0C => (c.dmcrb & 0xFF) as u8,
            0x0D => ((c.dmcrb >> 8) & 0xFF) as u8,
            0x10 => (c.dmtmd & 0xFF) as u8,
            0x11 => ((c.dmtmd >> 8) & 0xFF) as u8,
            0x13 => c.dmint,
            0x14 => (c.dmamd & 0xFF) as u8,
            0x15 => ((c.dmamd >> 8) & 0xFF) as u8,
            0x18..=0x1B => ((c.dmofr >> ((reg - 0x18) * 8)) & 0xFF) as u8,
            0x1C => c.dmcnt,
            0x1D => c.dmreq,
            0x1E => c.dmsts,
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        if (DMA_BASE..DMA_BASE + 0x10).contains(&addr) {
            if addr == DMA_BASE {
                self.dmast = val & 1;
            }
            return Ok(());
        }
        let off = addr.wrapping_sub(DMAC_BASE);
        let idx = (off / 0x40) as usize;
        if idx >= 4 {
            return Ok(());
        }
        let reg = off % 0x40;
        let c = &mut self.ch[idx];
        match reg {
            0x00..=0x03 => c.dmsar = merge_byte(c.dmsar, val, reg * 8),
            0x04..=0x07 => c.dmdar = merge_byte(c.dmdar, val, (reg - 0x04) * 8),
            0x08..=0x0B => c.dmcra = merge_byte(c.dmcra, val, (reg - 0x08) * 8),
            0x0C => c.dmcrb = (c.dmcrb & 0xFF00) | u16::from(val),
            0x0D => c.dmcrb = (c.dmcrb & 0x00FF) | (u16::from(val) << 8),
            0x10 => c.dmtmd = (c.dmtmd & 0xFF00) | u16::from(val),
            0x11 => c.dmtmd = (c.dmtmd & 0x00FF) | (u16::from(val) << 8),
            0x13 => c.dmint = val & 0x1F,
            0x14 => c.dmamd = (c.dmamd & 0xFF00) | u16::from(val),
            0x15 => c.dmamd = (c.dmamd & 0x00FF) | (u16::from(val) << 8),
            0x18..=0x1B => c.dmofr = merge_byte(c.dmofr, val, (reg - 0x18) * 8),
            0x1C => c.dmcnt = val & 1,
            0x1D => {
                c.dmreq = val & 0x11;
                if (val & 1) != 0 {
                    self.execute_channel(idx);
                }
            }
            0x1E => c.dmsts &= val | 0x80,
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        let mb = self.mailbox.clone();
        let icu = self.icu.clone();
        *self = Self::new(mb, icu);
    }

    fn name(&self) -> &'static str {
        "dmac"
    }
}

impl InterruptSource for Ra4m1Dmac {}
