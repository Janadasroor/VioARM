//! Nordic nRF52840 `SAADC` peripheral (`0x4000_7000`, IRQ 7 `SAADC`).
//!
//! - 8 channels (`CH[0..7]` at `0x510 + ch * 0x10`, `PSELP = 1..8` selects
//!   `AIN0..AIN7`), configurable `RESOLUTION` (8/10/12/14-bit, default 10-bit).
//! - EasyDMA `RESULT.PTR` (`0x62C`), `RESULT.MAXCNT` (`0x630`), `RESULT.AMOUNT`
//!   (`0x634`): `TASKS_SAMPLE` stages each enabled channel's 16-bit sample at
//!   internal offset `0x638` and pushes a 2-byte [`DmaUnit`] into `SystemMemory`'s
//!   `dma_mailbox` so firmware receives real EasyDMA samples directly in SRAM!
//! - Registered with `name() = "adc"` so [`Machine::adc_inject_mv`] and XSPICE
//!   `vioarm_adc0..7` inject live analog voltages into `AIN0..AIN7`.

use crate::device::nrf52::merge_byte;
use crate::device::stm32::dma::DmaUnit;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const BASE: u32 = 0x4000_7000;
const TASKS_START: u32 = 0x000;
const TASKS_SAMPLE: u32 = 0x004;
const TASKS_STOP: u32 = 0x008;
const TASKS_CALIBRATEOFFSET: u32 = 0x00C;
const EVENTS_STARTED: u32 = 0x100;
const EVENTS_END: u32 = 0x104;
const EVENTS_DONE: u32 = 0x108;
const EVENTS_RESULTDONE: u32 = 0x10C;
const EVENTS_CALIBRATEDONE: u32 = 0x110;
const EVENTS_STOPPED: u32 = 0x114;
const INTEN: u32 = 0x300;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const STATUS: u32 = 0x400;
const ENABLE: u32 = 0x500;
const CH_BASE: u32 = 0x510;
const RESOLUTION: u32 = 0x5F0;
const OVERSAMPLE: u32 = 0x5F4;
const SAMPLERATE: u32 = 0x5F8;
const RESULT_PTR: u32 = 0x62C;
const RESULT_MAXCNT: u32 = 0x630;
const RESULT_AMOUNT: u32 = 0x634;
/// Internal EasyDMA staging slots (8 x 16-bit = 16 bytes at `0x638..0x648`).
const DMA_STAGE_BASE: u32 = 0x638;

/// Nordic nRF52840 `SAADC` (`0x4000_7000`, IRQ 7).
#[derive(Debug)]
pub struct Nrf52Saadc {
    ranges: [Region; 1],
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    /// Shared injected 12-bit codes for `AIN0..AIN7` (synced with `COMP`/`LPCOMP`).
    ain_code12: Arc<Mutex<[u16; 8]>>,
    enable: u32,
    resolution: u32,
    oversample: u32,
    samplerate: u32,
    inten: u32,
    ch_pselp: [u32; 8],
    ch_pseln: [u32; 8],
    ch_config: [u32; 8],
    ch_limit: [u32; 8],
    result_ptr: u32,
    result_maxcnt: u32,
    result_amount: u32,
    dma_stage: [u16; 8],
    ev_started: u32,
    ev_end: u32,
    ev_done: u32,
    ev_resultdone: u32,
    ev_calibratedone: u32,
    ev_stopped: u32,
    ev_ch_limith: [u32; 8],
    ev_ch_limitl: [u32; 8],
    started: bool,
}

impl Nrf52Saadc {
    /// Mount `SAADC` connected to `SystemMemory`'s `mailbox`.
    #[must_use]
    pub fn new(mailbox: Arc<Mutex<Vec<DmaUnit>>>) -> Self {
        Self::with_shared_ain(mailbox, Arc::new(Mutex::new([0; 8])))
    }

    /// Mount `SAADC` sharing `AIN0..AIN7` analog inputs with `COMP`/`LPCOMP`.
    #[must_use]
    pub fn with_shared_ain(
        mailbox: Arc<Mutex<Vec<DmaUnit>>>,
        ain_code12: Arc<Mutex<[u16; 8]>>,
    ) -> Self {
        Self {
            ranges: [Region::new(BASE, 0x1000)],
            mailbox,
            ain_code12,
            enable: 0,
            resolution: 1, // 10-bit reset
            oversample: 0,
            samplerate: 0,
            inten: 0,
            ch_pselp: [0; 8],
            ch_pseln: [0; 8],
            ch_config: [0x0002_0000; 8],
            ch_limit: [0x7FFF_8000; 8],
            result_ptr: 0,
            result_maxcnt: 0,
            result_amount: 0,
            dma_stage: [0; 8],
            ev_started: 0,
            ev_end: 0,
            ev_done: 0,
            ev_resultdone: 0,
            ev_calibratedone: 0,
            ev_stopped: 0,
            ev_ch_limith: [0; 8],
            ev_ch_limitl: [0; 8],
            started: false,
        }
    }

    fn scale_code12(&self, code12: u16) -> u16 {
        match self.resolution & 7 {
            0 => code12 >> 4, // 8-bit
            1 => code12 >> 2, // 10-bit
            2 => code12,      // 12-bit
            _ => code12 << 2, // 14-bit
        }
    }

    fn sample_enabled_channels(&mut self) {
        if (self.enable & 1) == 0 || !self.started {
            return;
        }
        let mut mb = self.mailbox.lock().unwrap();
        let mut slot = 0usize;
        for ch in 0..8 {
            let pselp = self.ch_pselp[ch] & 0x1F;
            if pselp == 0 {
                continue;
            }
            if self.result_amount >= self.result_maxcnt {
                break;
            }
            let ain = self.ain_code12.lock().unwrap_or_else(|e| e.into_inner());
            let code_p = if (1..=8).contains(&pselp) {
                ain[(pselp - 1) as usize]
            } else {
                0
            };
            let diff_mode = ((self.ch_config[ch] >> 20) & 1) != 0;
            let pseln = self.ch_pseln[ch] & 0x1F;
            let code_n = if diff_mode && (1..=8).contains(&pseln) {
                ain[(pseln - 1) as usize]
            } else {
                0
            };
            drop(ain);
            let (sample, s_val) = if diff_mode {
                let diff = i32::from(code_p) - i32::from(code_n);
                let scaled = match self.resolution & 7 {
                    0 => diff >> 5,
                    1 => diff >> 3,
                    2 => diff >> 1,
                    3 => diff << 1,
                    _ => diff >> 1,
                };
                let clamped = scaled.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
                (clamped as u16, clamped)
            } else {
                let u = self.scale_code12(code_p);
                (u, u as i16)
            };
            let lim_l = (self.ch_limit[ch] & 0xFFFF) as i16;
            let lim_h = ((self.ch_limit[ch] >> 16) & 0xFFFF) as i16;
            if s_val >= lim_h {
                self.ev_ch_limith[ch] = 1;
            }
            if s_val <= lim_l {
                self.ev_ch_limitl[ch] = 1;
            }
            self.dma_stage[slot] = sample;
            let dst = self.result_ptr.wrapping_add(self.result_amount * 2);
            let src = BASE + DMA_STAGE_BASE + (slot as u32) * 2;
            mb.push((src, dst, 2));
            self.result_amount += 1;
            slot += 1;
        }
        if slot > 0 {
            self.ev_resultdone = 1;
            self.ev_done = 1;
            if self.result_amount >= self.result_maxcnt {
                self.ev_end = 1;
            }
        }
    }
}

impl Peripheral for Nrf52Saadc {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        if (DMA_STAGE_BASE..DMA_STAGE_BASE + 16).contains(&off) {
            let rel = (off - DMA_STAGE_BASE) as usize;
            let word = self.dma_stage[rel / 2];
            return Ok(if (rel & 1) == 0 {
                (word & 0xFF) as u8
            } else {
                (word >> 8) as u8
            });
        }
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            EVENTS_STARTED => self.ev_started,
            EVENTS_END => self.ev_end,
            EVENTS_DONE => self.ev_done,
            EVENTS_RESULTDONE => self.ev_resultdone,
            EVENTS_CALIBRATEDONE => self.ev_calibratedone,
            EVENTS_STOPPED => self.ev_stopped,
            r if (0x118..0x158).contains(&r) => {
                let ch = ((r - 0x118) / 8) as usize;
                if ((r - 0x118) & 4) == 0 {
                    self.ev_ch_limith[ch]
                } else {
                    self.ev_ch_limitl[ch]
                }
            }
            INTEN | INTENSET | INTENCLR => self.inten,
            STATUS => 0,
            ENABLE => self.enable,
            r if (CH_BASE..CH_BASE + 8 * 0x10).contains(&r) => {
                let ch = ((r - CH_BASE) / 0x10) as usize;
                match (r - CH_BASE) % 0x10 {
                    0x00 => self.ch_pselp[ch],
                    0x04 => self.ch_pseln[ch],
                    0x08 => self.ch_config[ch],
                    0x0C => self.ch_limit[ch],
                    _ => 0,
                }
            }
            RESOLUTION => self.resolution,
            OVERSAMPLE => self.oversample,
            SAMPLERATE => self.samplerate,
            RESULT_PTR => self.result_ptr,
            RESULT_MAXCNT => self.result_maxcnt,
            RESULT_AMOUNT => self.result_amount,
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            TASKS_START if shift == 0 && (val & 1) != 0 && (self.enable & 1) != 0 => {
                self.started = true;
                self.result_amount = 0;
                self.ev_started = 1;
            }
            TASKS_SAMPLE if shift == 0 && (val & 1) != 0 => {
                self.sample_enabled_channels();
            }
            TASKS_STOP if shift == 0 && (val & 1) != 0 && (self.enable & 1) != 0 => {
                self.started = false;
                self.ev_stopped = 1;
            }
            TASKS_CALIBRATEOFFSET if shift == 0 && (val & 1) != 0 && (self.enable & 1) != 0 => {
                self.ev_calibratedone = 1;
            }
            EVENTS_STARTED => self.ev_started = merge_byte(self.ev_started, val, shift) & 1,
            EVENTS_END => self.ev_end = merge_byte(self.ev_end, val, shift) & 1,
            EVENTS_DONE => self.ev_done = merge_byte(self.ev_done, val, shift) & 1,
            EVENTS_RESULTDONE => {
                self.ev_resultdone = merge_byte(self.ev_resultdone, val, shift) & 1
            }
            EVENTS_CALIBRATEDONE => {
                self.ev_calibratedone = merge_byte(self.ev_calibratedone, val, shift) & 1
            }
            EVENTS_STOPPED => self.ev_stopped = merge_byte(self.ev_stopped, val, shift) & 1,
            r if (0x118..0x158).contains(&r) => {
                let ch = ((r - 0x118) / 8) as usize;
                if ((r - 0x118) & 4) == 0 {
                    self.ev_ch_limith[ch] = merge_byte(self.ev_ch_limith[ch], val, shift) & 1;
                } else {
                    self.ev_ch_limitl[ch] = merge_byte(self.ev_ch_limitl[ch], val, shift) & 1;
                }
            }
            INTEN => self.inten = merge_byte(self.inten, val, shift),
            INTENSET => self.inten |= lane,
            INTENCLR => self.inten &= !lane,
            ENABLE => self.enable = merge_byte(self.enable, val, shift) & 1,
            r if (CH_BASE..CH_BASE + 8 * 0x10).contains(&r) => {
                let ch = ((r - CH_BASE) / 0x10) as usize;
                match (r - CH_BASE) % 0x10 {
                    0x00 => self.ch_pselp[ch] = merge_byte(self.ch_pselp[ch], val, shift),
                    0x04 => self.ch_pseln[ch] = merge_byte(self.ch_pseln[ch], val, shift),
                    0x08 => self.ch_config[ch] = merge_byte(self.ch_config[ch], val, shift),
                    0x0C => self.ch_limit[ch] = merge_byte(self.ch_limit[ch], val, shift),
                    _ => {}
                }
            }
            RESOLUTION => self.resolution = merge_byte(self.resolution, val, shift) & 7,
            OVERSAMPLE => self.oversample = merge_byte(self.oversample, val, shift) & 0xF,
            SAMPLERATE => self.samplerate = merge_byte(self.samplerate, val, shift),
            RESULT_PTR => self.result_ptr = merge_byte(self.result_ptr, val, shift),
            RESULT_MAXCNT => {
                self.result_maxcnt = merge_byte(self.result_maxcnt, val, shift) & 0x7FFF
            }
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.enable = 0;
        self.resolution = 1;
        self.oversample = 0;
        self.samplerate = 0;
        self.inten = 0;
        self.ch_pselp = [0; 8];
        self.ch_pseln = [0; 8];
        self.ch_config = [0x0002_0000; 8];
        self.ch_limit = [0x7FFF_8000; 8];
        self.result_ptr = 0;
        self.result_maxcnt = 0;
        self.result_amount = 0;
        self.dma_stage = [0; 8];
        self.ev_started = 0;
        self.ev_end = 0;
        self.ev_done = 0;
        self.ev_resultdone = 0;
        self.ev_calibratedone = 0;
        self.ev_stopped = 0;
        self.ev_ch_limith = [0; 8];
        self.ev_ch_limitl = [0; 8];
        self.started = false;
    }

    fn name(&self) -> &'static str {
        "adc"
    }

    fn drive_inputs(&mut self, value: u32) {
        // Matches Machine::adc_inject_mv encoding: bits 20:16 = ch+1, bits 11:0 = 12-bit code.
        let ch_enc = (value >> 16) & 0x1F;
        let code = (value & 0x0FFF) as u16;
        let mut ain = self.ain_code12.lock().unwrap_or_else(|e| e.into_inner());
        if ch_enc == 0 {
            *ain = [code; 8];
        } else {
            let ch = (ch_enc - 1) as usize;
            if ch < 8 {
                ain[ch] = code;
            }
        }
    }

    fn adc_resolution_bits(&self) -> u8 {
        12
    }
}

impl InterruptSource for Nrf52Saadc {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + 7) // IRQ 7 SAADC
    }

    fn pending(&self) -> u32 {
        let mut raw = 0u32;
        if self.ev_started != 0 {
            raw |= 1 << 0;
        }
        if self.ev_end != 0 {
            raw |= 1 << 1;
        }
        if self.ev_done != 0 {
            raw |= 1 << 2;
        }
        if self.ev_resultdone != 0 {
            raw |= 1 << 3;
        }
        if self.ev_calibratedone != 0 {
            raw |= 1 << 4;
        }
        if self.ev_stopped != 0 {
            raw |= 1 << 5;
        }
        for ch in 0..8 {
            if self.ev_ch_limith[ch] != 0 {
                raw |= 1 << (6 + ch * 2);
            }
            if self.ev_ch_limitl[ch] != 0 {
                raw |= 1 << (7 + ch * 2);
            }
        }
        u32::from((raw & self.inten) != 0)
    }
}
