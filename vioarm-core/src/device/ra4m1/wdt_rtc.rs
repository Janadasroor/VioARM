//! Renesas RA4M1 `WDT` (`0x4004_4200`) watchdog timer and `RTC` (`0x4004_4000`)
//! real-time clock.

use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const WDT_BASE: u32 = 0x4004_4200;
const RTC_BASE: u32 = 0x4004_4000;

/// Renesas RA4M1 `WDT` (`0x4004_4200`) with two-step `0x00 -> 0xFF` refresh.
#[derive(Debug)]
pub struct Ra4m1Wdt {
    ranges: [Region; 1],
    reset_latch: Arc<Mutex<bool>>,
    started: bool,
    refresh_armed: bool,
    cfg_locked: bool,
    wdtcr: u16,
    wdtsr: u16,
    wdtrcr: u8,
    wdtcstpr: u8,
    counter: u16,
    cycle_acc: u64,
}

impl Ra4m1Wdt {
    /// Mount `WDT` at `0x4004_4200` wired to `SystemMemory`'s watchdog reset latch.
    #[must_use]
    pub fn new(reset_latch: Arc<Mutex<bool>>) -> Self {
        Self {
            ranges: [Region::new(WDT_BASE, 0x10)],
            reset_latch,
            started: false,
            refresh_armed: false,
            cfg_locked: false,
            wdtcr: 0x33F3,
            wdtsr: 0x0000,
            wdtrcr: 0x80,
            wdtcstpr: 0x80,
            counter: 16384,
            cycle_acc: 0,
        }
    }

    fn reload_value(&self) -> u16 {
        match self.wdtcr & 3 {
            0 => 1024,
            1 => 4096,
            2 => 8192,
            _ => 16384,
        }
    }

    fn divider(&self) -> u64 {
        match (self.wdtcr >> 4) & 0xF {
            0x1 => 4,
            0x4 => 64,
            0xF => 128,
            0x6 => 512,
            0x7 => 2048,
            0x8 => 8192,
            _ => 64,
        }
    }
}

impl Peripheral for Ra4m1Wdt {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(WDT_BASE);
        let sr = (self.wdtsr & 0xC000) | (self.counter & 0x3FFF);
        let val = match off {
            0x00 => 0xFF,
            0x02 => (self.wdtcr & 0xFF) as u8,
            0x03 => ((self.wdtcr >> 8) & 0xFF) as u8,
            0x04 => (sr & 0xFF) as u8,
            0x05 => ((sr >> 8) & 0xFF) as u8,
            0x06 => self.wdtrcr,
            0x08 => self.wdtcstpr,
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(WDT_BASE);
        match off {
            0x00 => {
                // Two-step refresh: 0x00 then 0xFF starts & reloads WDT
                if val == 0x00 {
                    self.refresh_armed = true;
                } else if val == 0xFF && self.refresh_armed {
                    self.refresh_armed = false;
                    let reload = self.reload_value();
                    if self.started {
                        // Check RPSS[13:12] (start) and RPES[9:8] (end) refresh window
                        let rpss = (self.wdtcr >> 12) & 3;
                        let rpes = (self.wdtcr >> 8) & 3;
                        let win_hi = match rpss {
                            0 => reload / 4,
                            1 => reload / 2,
                            2 => (reload * 3) / 4,
                            _ => reload,
                        };
                        let win_lo = match rpes {
                            0 => (reload * 3) / 4,
                            1 => reload / 2,
                            2 => reload / 4,
                            _ => 0,
                        };
                        if self.counter > win_hi || self.counter < win_lo {
                            self.wdtsr |= 1 << 15; // REFEF
                            if (self.wdtrcr & 0x80) != 0 {
                                if let Ok(mut flag) = self.reset_latch.lock() {
                                    *flag = true;
                                }
                            }
                        }
                    }
                    self.started = true;
                    self.cfg_locked = true;
                    self.counter = reload;
                    self.cycle_acc = 0;
                } else {
                    self.refresh_armed = false;
                }
            }
            0x02 => {
                if !self.cfg_locked {
                    self.wdtcr = (self.wdtcr & 0xFF00) | u16::from(val);
                }
            }
            0x03 => {
                if !self.cfg_locked {
                    self.wdtcr = (self.wdtcr & 0x00FF) | (u16::from(val) << 8);
                }
            }
            0x05 => {
                // Writing 0 clears UNDFF (bit 14) / REFEF (bit 15)
                self.wdtsr &= (u16::from(val) << 8) | 0x3FFF;
            }
            0x06 => {
                if !self.cfg_locked {
                    self.wdtrcr = val & 0x80;
                }
            }
            0x08 if !self.cfg_locked => {
                self.wdtcstpr = val & 0x80;
            }
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, cycles: u64) {
        if !self.started {
            return;
        }
        self.cycle_acc += cycles;
        let div = self.divider();
        let ticks = self.cycle_acc / div;
        if ticks == 0 {
            return;
        }
        self.cycle_acc %= div;
        if ticks >= u64::from(self.counter) {
            self.counter = 0;
            self.wdtsr |= 1 << 14; // UNDFF
            if (self.wdtrcr & 0x80) != 0 {
                if let Ok(mut flag) = self.reset_latch.lock() {
                    *flag = true;
                }
            }
            self.started = false;
        } else {
            self.counter -= ticks as u16;
        }
    }

    fn reset(&mut self) {
        let latch = self.reset_latch.clone();
        *self = Self::new(latch);
    }

    fn name(&self) -> &'static str {
        "wdt"
    }
}

/// Renesas RA4M1 `RTC` (`0x4004_4000`) BCD calendar real-time clock.
#[derive(Debug)]
pub struct Ra4m1Rtc {
    ranges: [Region; 1],
    r64cnt: u8,
    rseccnt: u8,
    rmincnt: u8,
    rhrcnt: u8,
    rwkcnt: u8,
    rdaycnt: u8,
    rmoncnt: u8,
    ryrcnt: u16,
    rcr1: u8,
    rcr2: u8,
    rcr4: u8,
    cycle_acc: u64,
}

impl Default for Ra4m1Rtc {
    fn default() -> Self {
        Self::new()
    }
}

fn bcd_inc(bcd: u8, max: u8, start: u8) -> (u8, bool) {
    let val = (bcd >> 4) * 10 + (bcd & 0xF);
    if val >= max {
        (((start / 10) << 4) | (start % 10), true)
    } else {
        let n = val + 1;
        (((n / 10) << 4) | (n % 10), false)
    }
}

impl Ra4m1Rtc {
    /// Mount `RTC` at `0x4004_4000`.
    #[must_use]
    pub fn new() -> Self {
        Self {
            ranges: [Region::new(RTC_BASE, 0x40)],
            r64cnt: 0,
            rseccnt: 0,
            rmincnt: 0,
            rhrcnt: 0,
            rwkcnt: 0,
            rdaycnt: 1,
            rmoncnt: 1,
            ryrcnt: 0x0026,
            rcr1: 0,
            rcr2: 0,
            rcr4: 0,
            cycle_acc: 0,
        }
    }
}

impl Peripheral for Ra4m1Rtc {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(RTC_BASE);
        let val = match off {
            0x00 => self.r64cnt,
            0x02 => self.rseccnt,
            0x04 => self.rmincnt,
            0x06 => self.rhrcnt,
            0x08 => self.rwkcnt,
            0x0A => self.rdaycnt,
            0x0C => self.rmoncnt,
            0x0E => (self.ryrcnt & 0xFF) as u8,
            0x0F => ((self.ryrcnt >> 8) & 0xFF) as u8,
            0x22 => self.rcr1,
            0x24 => self.rcr2,
            0x28 => self.rcr4,
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(RTC_BASE);
        match off {
            0x02 => self.rseccnt = val & 0x7F,
            0x04 => self.rmincnt = val & 0x7F,
            0x06 => self.rhrcnt = val & 0x7F,
            0x08 => self.rwkcnt = val & 0x07,
            0x0A => self.rdaycnt = val & 0x3F,
            0x0C => self.rmoncnt = val & 0x1F,
            0x0E => self.ryrcnt = (self.ryrcnt & 0xFF00) | u16::from(val),
            0x0F => self.ryrcnt = (self.ryrcnt & 0x00FF) | (u16::from(val) << 8),
            0x22 => self.rcr1 = val,
            0x24 => {
                // RCR2.RESET (bit 1) auto-clears
                if (val & 2) != 0 {
                    self.r64cnt = 0;
                    self.cycle_acc = 0;
                }
                self.rcr2 = val & !2;
            }
            0x28 => self.rcr4 = val & 1,
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, cycles: u64) {
        if (self.rcr2 & 1) == 0 {
            return;
        }
        // 128 Hz sub-second tick at 48 MHz = 375_000 cycles
        const SUB_CYCLES: u64 = 375_000;
        self.cycle_acc += cycles;
        while self.cycle_acc >= SUB_CYCLES {
            self.cycle_acc -= SUB_CYCLES;
            self.r64cnt = self.r64cnt.wrapping_add(1) & 0x7F;
            if self.r64cnt == 0 {
                let (s, c) = bcd_inc(self.rseccnt, 59, 0);
                self.rseccnt = s;
                if c {
                    let (m, c) = bcd_inc(self.rmincnt, 59, 0);
                    self.rmincnt = m;
                    if c {
                        let (h, c) = if (self.rcr2 & (1 << 6)) != 0 {
                            bcd_inc(self.rhrcnt & 0x3F, 23, 0)
                        } else {
                            // 12-hour mode: bit 6 = PM; 11->12 toggles PM and fires day carry on PM->AM
                            let pm = (self.rhrcnt & 0x40) != 0;
                            let hr = self.rhrcnt & 0x1F;
                            if hr == 0x11 {
                                let new_pm = !pm;
                                (if new_pm { 0x52 } else { 0x12 }, pm)
                            } else {
                                let (nh, _) = bcd_inc(hr, 12, 1);
                                (if pm { nh | 0x40 } else { nh }, false)
                            }
                        };
                        self.rhrcnt = h;
                        if c {
                            self.rwkcnt = (self.rwkcnt + 1) % 7;
                            let mon =
                                ((self.rmoncnt >> 4) * 10 + (self.rmoncnt & 0xF)).clamp(1, 12);
                            let yr_lo = (self.ryrcnt & 0xFF) as u8;
                            let yr = 2000u32 + u32::from((yr_lo >> 4) * 10 + (yr_lo & 0xF));
                            let leap = (yr % 4 == 0 && yr % 100 != 0) || (yr % 400 == 0);
                            let max_d = match mon {
                                2 => {
                                    if leap {
                                        29
                                    } else {
                                        28
                                    }
                                }
                                4 | 6 | 9 | 11 => 30,
                                _ => 31,
                            };
                            let (d, mc) = bcd_inc(self.rdaycnt, max_d, 1);
                            self.rdaycnt = d;
                            if mc {
                                let (mo, yc) = bcd_inc(self.rmoncnt, 12, 1);
                                self.rmoncnt = mo;
                                if yc {
                                    let (ny, _) = bcd_inc(yr_lo, 99, 0);
                                    self.ryrcnt = (self.ryrcnt & 0xFF00) | u16::from(ny);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    fn reset(&mut self) {
        *self = Self::new();
    }

    fn name(&self) -> &'static str {
        "rtc"
    }
}

impl InterruptSource for Ra4m1Wdt {}
impl InterruptSource for Ra4m1Rtc {}
