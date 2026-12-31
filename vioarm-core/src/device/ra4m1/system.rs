//! Renesas RA4M1 `SYSTEM` (`0x4001_E000`) clock/reset/protection controller
//! and `MSTP` (`0x4004_7000`) module stop controller.
//!
//! - Supports `PRCR` (`0x3FE`, key `0xA5`), `SCKDIVCR` (`0x020`), `SCKSCR`
//!   (`0x026`, `CKSEL`: `0=HOCO 48 MHz`, `1=MOCO 8 MHz`, `2=LOCO 32.768 kHz`,
//!   `3=MOSC 12 MHz`, `4=SOSC 32.768 kHz`, `5=PLL 48 MHz`), `PLLCR`/`PLLCCR2`,
//!   `MOSCCR`, `HOCOCR`, `MOCOCR`, `SOSCCR`, `LOCOCR`, and instant `OSCSF`
//!   stabilization flags (`HOCOSF`, `MOSCSF`, `PLLSF`).
//! - Updates `SystemMemory`'s shared [`ClockState`] when system clock changes.

use crate::device::ra4m1::merge_byte;
use crate::device::stm32::rcc::ClockState;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::atomic::{AtomicU16, Ordering};
use std::sync::{Arc, Mutex};

const SYS_BASE: u32 = 0x4001_E000;
const SYS_SIZE: u32 = 0x0500;
const MSTP_BASE: u32 = 0x4004_7000;
const MSTP_SIZE: u32 = 0x0010;

/// Renesas RA4M1 `SYSTEM` controller (`0x4001_E000`).
#[derive(Debug)]
pub struct Ra4m1System {
    ranges: [Region; 1],
    clock: Arc<Mutex<ClockState>>,
    mstpcra: u32,
    sckdivcr: u32,
    sckscr: u8,
    pllcr: u8,
    pllccr2: u8,
    mosccr: u8,
    hococr: u8,
    mococr: u8,
    sosccr: u8,
    lococr: u8,
    opccr: u8,
    sopccr: u8,
    moscwtcr: u8,
    hocowtcr: u8,
    prcr: Arc<AtomicU16>,
    prcr_pending_lo: u8,
    rstsr0: u8,
    rstsr1: u16,
    rstsr2: u8,
}

impl Ra4m1System {
    /// Mount `SYSTEM` at `0x4001_E000` with HOCO 48 MHz active.
    #[must_use]
    pub fn new(clock: Arc<Mutex<ClockState>>) -> Self {
        let s = Self {
            ranges: [Region::new(SYS_BASE, SYS_SIZE)],
            clock,
            mstpcra: 0xFFBF_FFBE,
            sckdivcr: 0x0000_0000,
            sckscr: 0x00, // HOCO 48 MHz (Arduino UNO R4 default)
            pllcr: 0x01,  // PLL stopped
            pllccr2: 0x07,
            mosccr: 0x01, // MOSC stopped
            hococr: 0x00, // HOCO running
            mococr: 0x00, // MOCO running
            sosccr: 0x01,
            lococr: 0x00,
            opccr: 0x00,
            sopccr: 0x00,
            moscwtcr: 0x05,
            hocowtcr: 0x05,
            prcr: Arc::new(AtomicU16::new(0x0000)),
            prcr_pending_lo: 0x00,
            rstsr0: 0x01, // PORF
            rstsr1: 0x0000,
            rstsr2: 0x00,
        };
        s.sync_clock();
        s
    }

    /// Share `PRCR` register protection state with `Ra4m1Mstp`.
    #[must_use]
    pub fn prcr_handle(&self) -> Arc<AtomicU16> {
        self.prcr.clone()
    }

    fn oscsf(&self) -> u8 {
        let mut f = 0u8;
        if (self.hococr & 1) == 0 {
            f |= 1 << 0; // HOCOSF
        }
        if (self.mosccr & 1) == 0 {
            f |= 1 << 3; // MOSCSF
        }
        if (self.pllcr & 1) == 0 {
            f |= 1 << 5; // PLLSF
        }
        f
    }

    fn sync_clock(&self) {
        let base_hz: u32 = match self.sckscr & 7 {
            0 => 48_000_000, // HOCO
            1 => 8_000_000,  // MOCO
            2 => 32_768,     // LOCO
            3 => 12_000_000, // MOSC (UNO R4 Minima has 12 MHz crystal)
            4 => 32_768,     // SOSC
            5 => 48_000_000, // PLL
            _ => 48_000_000,
        };
        let ick_div = 1u32 << ((self.sckdivcr >> 24) & 7).min(6);
        let sys_hz = (base_hz / ick_div).max(32_768);
        if let Ok(mut clk) = self.clock.lock() {
            clk.sysclk_hz = sys_hz;
            clk.hse_hz = sys_hz;
            clk.hsi_hz = sys_hz;
        }
    }
}

impl Peripheral for Ra4m1System {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(SYS_BASE);
        let val = match off {
            0x01C..=0x01F => ((self.mstpcra >> ((off - 0x01C) * 8)) & 0xFF) as u8,
            0x020..=0x023 => ((self.sckdivcr >> ((off - 0x020) * 8)) & 0xFF) as u8,
            0x026 => self.sckscr,
            0x02A => self.pllcr,
            0x02B => self.pllccr2,
            0x032 => self.mosccr,
            0x036 => self.hococr,
            0x038 => self.mococr,
            0x03C => self.oscsf(),
            0x0A0 => self.opccr,
            0x0A2 => self.moscwtcr,
            0x0A5 => self.hocowtcr,
            0x0AA => self.sopccr,
            0x0C0 => (self.rstsr1 & 0xFF) as u8,
            0x0C1 => ((self.rstsr1 >> 8) & 0xFF) as u8,
            0x3FE => (self.prcr.load(Ordering::Relaxed) & 0xFF) as u8,
            0x3FF => 0x00, // PRKEY always reads 0
            0x410 => self.rstsr0,
            0x411 => self.rstsr2,
            0x480 => self.sosccr,
            0x490 => self.lococr,
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(SYS_BASE);
        match off {
            0x01C..=0x01F => {
                if (self.prcr.load(Ordering::Relaxed) & 0x02) != 0 {
                    self.mstpcra = merge_byte(self.mstpcra, val, (off - 0x01C) * 8);
                }
            }
            0x020..=0x023 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.sckdivcr = merge_byte(self.sckdivcr, val, (off - 0x020) * 8);
                    self.sync_clock();
                }
            }
            0x026 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.sckscr = val & 7;
                    self.sync_clock();
                }
            }
            0x02A => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.pllcr = val & 1;
                }
            }
            0x02B => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.pllccr2 = val;
                }
            }
            0x032 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.mosccr = val & 1;
                }
            }
            0x036 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.hococr = val & 1;
                }
            }
            0x038 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.mococr = val & 1;
                }
            }
            0x0A0 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x02) != 0 {
                    self.opccr = val & 0x03;
                }
            }
            0x0A2 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.moscwtcr = val & 0x0F;
                }
            }
            0x0A5 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.hocowtcr = val & 0x07;
                }
            }
            0x0AA => {
                if (self.prcr.load(Ordering::Relaxed) & 0x02) != 0 {
                    self.sopccr = val & 0x01;
                }
            }
            0x0C0 => self.rstsr1 &= u16::from(val) | 0xFF00, // W0C
            0x0C1 => self.rstsr1 &= (u16::from(val) << 8) | 0x00FF, // W0C
            0x3FE => {
                self.prcr_pending_lo = val & 0x0B;
            }
            0x3FF => {
                if val == 0xA5 {
                    self.prcr
                        .store(u16::from(self.prcr_pending_lo), Ordering::Relaxed);
                }
            }
            0x410 => self.rstsr0 &= val,        // W0C
            0x411 => self.rstsr2 |= val & 0x01, // W1S (CWSF)
            0x480 => {
                if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 {
                    self.sosccr = val & 1;
                }
            }
            0x490 if (self.prcr.load(Ordering::Relaxed) & 0x01) != 0 => {
                self.lococr = val & 1;
            }
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        let prcr = self.prcr.clone();
        prcr.store(0x0000, Ordering::Relaxed);
        let clk = self.clock.clone();
        *self = Self::new(clk);
        self.prcr = prcr;
    }

    fn name(&self) -> &'static str {
        "system"
    }
}

/// Renesas RA4M1 `MSTP` module stop registers (`0x4004_7000`).
#[derive(Debug)]
pub struct Ra4m1Mstp {
    ranges: [Region; 1],
    prcr: Option<Arc<AtomicU16>>,
    mstpcrb: u32,
    mstpcrc: u32,
    mstpcrd: u32,
}

impl Default for Ra4m1Mstp {
    fn default() -> Self {
        Self::new()
    }
}

impl Ra4m1Mstp {
    /// Mount `MSTP` at `0x4004_7000`.
    #[must_use]
    pub fn new() -> Self {
        Self {
            ranges: [Region::new(MSTP_BASE, MSTP_SIZE)],
            prcr: None,
            mstpcrb: 0xFFFF_FFFF,
            mstpcrc: 0xFFFF_FFFF,
            mstpcrd: 0xFFFF_FFFF,
        }
    }

    /// Share `SYSTEM.PRCR` protection handle (`PRC1` gates `MSTPCRB/C/D`).
    #[must_use]
    pub fn with_prcr(mut self, prcr: Arc<AtomicU16>) -> Self {
        self.prcr = Some(prcr);
        self
    }
}

impl Peripheral for Ra4m1Mstp {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(MSTP_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            0x00 => self.mstpcrb,
            0x04 => self.mstpcrc,
            0x08 => self.mstpcrd,
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        if let Some(ref prcr) = self.prcr {
            if (prcr.load(Ordering::Relaxed) & 0x02) == 0 {
                return Ok(());
            }
        }
        let off = addr.wrapping_sub(MSTP_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        match reg {
            0x00 => self.mstpcrb = merge_byte(self.mstpcrb, val, shift),
            0x04 => self.mstpcrc = merge_byte(self.mstpcrc, val, shift),
            0x08 => self.mstpcrd = merge_byte(self.mstpcrd, val, shift),
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        let prcr = self.prcr.take();
        *self = Self::new();
        self.prcr = prcr;
    }

    fn name(&self) -> &'static str {
        "mstp"
    }
}

impl InterruptSource for Ra4m1System {}
impl InterruptSource for Ra4m1Mstp {}
