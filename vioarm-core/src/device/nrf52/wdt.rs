//! Nordic nRF52840 `WDT` Watchdog Timer (`0x4001_0000`, IRQ 16 `WDT`).
//!
//! 32.768 kHz countdown timer with 8 reload request registers (`RR[0..7]`,
//! magic `0x6E52_4635`), `CRV` reload value, `RREN` / `REQSTATUS`, `RUNSTATUS`,
//! `EVENTS_TIMEOUT`, and `SystemMemory` watchdog reset signaling.

use crate::device::nrf52::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const BASE: u32 = 0x4001_0000;
const TASKS_START: u32 = 0x000;
const EVENTS_TIMEOUT: u32 = 0x100;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const RUNSTATUS: u32 = 0x400;
const REQSTATUS: u32 = 0x404;
const CRV: u32 = 0x504;
const RREN: u32 = 0x508;
const CONFIG: u32 = 0x50C;
const RR_BASE: u32 = 0x600;
const RR_RELOAD_MAGIC: u32 = 0x6E52_4635;
const CYCLES_PER_LFCLK: u64 = 1953;

/// Nordic nRF52840 `WDT` (`0x4001_0000`, IRQ 16).
#[derive(Debug)]
pub struct Nrf52Wdt {
    ranges: [Region; 1],
    reset_flag: Arc<Mutex<bool>>,
    running: bool,
    crv: u32,
    counter: u64,
    frac_cycles: u64,
    rren: u32,
    reqstatus: u32,
    config: u32,
    inten: u32,
    ev_timeout: u32,
    rr_staging: [u32; 8],
}

impl Nrf52Wdt {
    /// Mount `WDT` wired to `SystemMemory`'s `reset_flag`.
    #[must_use]
    pub fn new(reset_flag: Arc<Mutex<bool>>) -> Self {
        Self {
            ranges: [Region::new(BASE, 0x1000)],
            reset_flag,
            running: false,
            crv: 0xFFFF_FFFF,
            counter: 0x1_0000_0000,
            frac_cycles: 0,
            rren: 1,
            reqstatus: 1,
            config: 1,
            inten: 0,
            ev_timeout: 0,
            rr_staging: [0; 8],
        }
    }
}

impl Peripheral for Nrf52Wdt {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            EVENTS_TIMEOUT => self.ev_timeout,
            INTENSET | INTENCLR => self.inten,
            RUNSTATUS => u32::from(self.running),
            REQSTATUS => self.reqstatus & 0xFF,
            CRV => self.crv,
            RREN => self.rren & 0xFF,
            CONFIG => self.config,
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
            TASKS_START if shift == 0 && (val & 1) != 0 && !self.running => {
                self.running = true;
                self.counter = u64::from(self.crv) + 1;
                self.reqstatus = self.rren & 0xFF;
            }
            EVENTS_TIMEOUT => self.ev_timeout = merge_byte(self.ev_timeout, val, shift) & 1,
            INTENSET => self.inten |= lane & 1,
            INTENCLR => self.inten &= !(lane & 1),
            CRV if !self.running => self.crv = merge_byte(self.crv, val, shift),
            RREN if !self.running => {
                self.rren = merge_byte(self.rren, val, shift) & 0xFF;
                self.reqstatus = self.rren;
            }
            CONFIG if !self.running => self.config = merge_byte(self.config, val, shift),
            r if (RR_BASE..RR_BASE + 8 * 4).contains(&r) => {
                let idx = ((r - RR_BASE) / 4) as usize;
                self.rr_staging[idx] = merge_byte(self.rr_staging[idx], val, shift);
                if shift == 24 && self.rr_staging[idx] == RR_RELOAD_MAGIC && self.running {
                    self.reqstatus &= !(1u32 << idx);
                    if (self.reqstatus & self.rren) == 0 {
                        self.counter = u64::from(self.crv) + 1;
                        self.reqstatus = self.rren & 0xFF;
                    }
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, delta: u64) {
        if !self.running || delta == 0 {
            return;
        }
        let total = self.frac_cycles.saturating_add(delta);
        let ticks = total / CYCLES_PER_LFCLK;
        self.frac_cycles = total % CYCLES_PER_LFCLK;
        if ticks == 0 {
            return;
        }
        if ticks >= self.counter {
            self.counter = 0;
            self.ev_timeout = 1;
            *self.reset_flag.lock().unwrap() = true;
        } else {
            self.counter -= ticks;
        }
    }

    fn reset(&mut self) {
        self.running = false;
        self.crv = 0xFFFF_FFFF;
        self.counter = 0x1_0000_0000;
        self.frac_cycles = 0;
        self.rren = 1;
        self.reqstatus = 1;
        self.config = 1;
        self.inten = 0;
        self.ev_timeout = 0;
        self.rr_staging = [0; 8];
    }

    fn name(&self) -> &'static str {
        "wdt"
    }
}

impl InterruptSource for Nrf52Wdt {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + 16) // IRQ 16 WDT
    }

    fn pending(&self) -> u32 {
        u32::from((self.ev_timeout & self.inten) != 0)
    }
}
