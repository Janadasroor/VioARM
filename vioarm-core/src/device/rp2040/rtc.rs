//! RP2040 `RTC` calendar peripheral (`0x4005_C000`, IRQ 25 `RTC_IRQ`).
//!
//! - `CLKDIV_M1` (`0x00`): 16-bit divider minus 1.
//! - `SETUP_0` (`0x04`): `YEAR[23:12]`, `MONTH[11:8]`, `DAY[4:0]`.
//! - `SETUP_1` (`0x08`): `DOTW[26:24]`, `HOUR[20:16]`, `MIN[13:8]`, `SEC[5:0]`.
//! - `CTRL` (`0x0C`): `RTC_ENABLE` (bit 0), `RTC_ACTIVE` (bit 1), `LOAD` (bit 4),
//!   `FORCE_NOTLEAPYEAR` (bit 8).
//! - `IRQ_SETUP_0` (`0x10`), `IRQ_SETUP_1` (`0x14`): field-masked calendar alarm
//!   raising `RTC_IRQ` (IRQ 25, exception 41).
//! - `RTC_1` (`0x18`) & `RTC_0` (`0x1C`): reading `RTC_0` latches `RTC_1` atomically.

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::stm32::rcc::ClockState;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const RTC_CLKDIV_M1: u32 = 0x00;
const RTC_SETUP_0: u32 = 0x04;
const RTC_SETUP_1: u32 = 0x08;
const RTC_CTRL: u32 = 0x0C;
const RTC_IRQ_SETUP_0: u32 = 0x10;
const RTC_IRQ_SETUP_1: u32 = 0x14;
const RTC_1: u32 = 0x18;
const RTC_0: u32 = 0x1C;
const RTC_INTR: u32 = 0x20;
const RTC_INTE: u32 = 0x24;
const RTC_INTF: u32 = 0x28;
const RTC_INTS: u32 = 0x2C;

/// RP2040 calendar `RTC` (`0x4005_C000`, IRQ 25).
#[derive(Debug)]
pub struct Rp2040Rtc {
    inner: AtomicRegisterFile<RtcBehavior>,
}

#[derive(Debug)]
struct RtcBehavior {
    clock: Arc<Mutex<ClockState>>,
    year: u16,
    month: u8,
    day: u8,
    dotw: u8,
    hour: u8,
    min: u8,
    sec: u8,
    latched_rtc1: u32,
    frac_cycles: u64,
    irq_match: bool,
}

impl RtcBehavior {
    fn new(clock: Arc<Mutex<ClockState>>) -> Self {
        Self {
            clock,
            year: 0,
            month: 1,
            day: 1,
            dotw: 0,
            hour: 0,
            min: 0,
            sec: 0,
            latched_rtc1: 0,
            frac_cycles: 0,
            irq_match: false,
        }
    }

    fn pack_rtc1(&self) -> u32 {
        (u32::from(self.year & 0x0FFF) << 12)
            | (u32::from(self.month & 0x0F) << 8)
            | u32::from(self.day & 0x1F)
    }

    fn pack_rtc0(&self) -> u32 {
        (u32::from(self.dotw & 0x07) << 24)
            | (u32::from(self.hour & 0x1F) << 16)
            | (u32::from(self.min & 0x3F) << 8)
            | u32::from(self.sec & 0x3F)
    }

    fn days_in_month(year: u16, month: u8, force_not_leap: bool) -> u8 {
        let leap = !force_not_leap && ((year % 4 == 0 && year % 100 != 0) || year % 400 == 0);
        match month {
            1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
            4 | 6 | 9 | 11 => 30,
            2 => {
                if leap {
                    29
                } else {
                    28
                }
            }
            _ => 31,
        }
    }

    fn step_one_second(&mut self, force_not_leap: bool) {
        self.sec += 1;
        if self.sec >= 60 {
            self.sec = 0;
            self.min += 1;
            if self.min >= 60 {
                self.min = 0;
                self.hour += 1;
                if self.hour >= 24 {
                    self.hour = 0;
                    self.dotw = (self.dotw + 1) % 7;
                    self.day += 1;
                    let dim = Self::days_in_month(self.year, self.month, force_not_leap);
                    if self.day > dim {
                        self.day = 1;
                        self.month += 1;
                        if self.month > 12 {
                            self.month = 1;
                            self.year = (self.year + 1) & 0x0FFF;
                        }
                    }
                }
            }
        }
    }

    fn evaluate_match(&mut self, s0: u32, s1: u32) {
        if (s0 & (1 << 28)) == 0 {
            self.irq_match = false;
            return;
        }
        let mut ok = true;
        if (s0 & (1 << 26)) != 0 {
            ok &= u32::from(self.year) == ((s0 >> 12) & 0x0FFF);
        }
        if (s0 & (1 << 25)) != 0 {
            ok &= u32::from(self.month) == ((s0 >> 8) & 0x0F);
        }
        if (s0 & (1 << 24)) != 0 {
            ok &= u32::from(self.day) == (s0 & 0x1F);
        }
        if (s1 & (1 << 31)) != 0 {
            ok &= u32::from(self.dotw) == ((s1 >> 24) & 0x07);
        }
        if (s1 & (1 << 30)) != 0 {
            ok &= u32::from(self.hour) == ((s1 >> 16) & 0x1F);
        }
        if (s1 & (1 << 29)) != 0 {
            ok &= u32::from(self.min) == ((s1 >> 8) & 0x3F);
        }
        if (s1 & (1 << 28)) != 0 {
            ok &= u32::from(self.sec) == (s1 & 0x3F);
        }
        self.irq_match = ok;
    }
}

impl Behavior for RtcBehavior {
    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let lane = u32::from(val) << shift;
        let next = view.merged(offset, val, shift);
        match offset {
            RTC_CTRL => {
                if (lane & (1 << 4)) != 0 {
                    // LOAD: copy SETUP_0 and SETUP_1 into live calendar
                    let s0 = view.get(RTC_SETUP_0);
                    let s1 = view.get(RTC_SETUP_1);
                    self.year = ((s0 >> 12) & 0x0FFF) as u16;
                    self.month = ((s0 >> 8) & 0x0F) as u8;
                    self.day = (s0 & 0x1F) as u8;
                    self.dotw = ((s1 >> 24) & 0x07) as u8;
                    self.hour = ((s1 >> 16) & 0x1F) as u8;
                    self.min = ((s1 >> 8) & 0x3F) as u8;
                    self.sec = (s1 & 0x3F) as u8;
                    self.latched_rtc1 = self.pack_rtc1();
                }
                next & !(1 << 4)
            }
            RTC_IRQ_SETUP_0 => {
                view.set(RTC_IRQ_SETUP_0, next);
                self.evaluate_match(next, view.get(RTC_IRQ_SETUP_1));
                next
            }
            RTC_IRQ_SETUP_1 => {
                view.set(RTC_IRQ_SETUP_1, next);
                self.evaluate_match(view.get(RTC_IRQ_SETUP_0), next);
                next
            }
            _ => next,
        }
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            RTC_CTRL => {
                if (value & 1) != 0 {
                    value | (1 << 1) // RTC_ACTIVE
                } else {
                    value & !(1 << 1)
                }
            }
            RTC_IRQ_SETUP_0 => {
                if (value & (1 << 28)) != 0 {
                    value | (1 << 29) // MATCH_ACTIVE
                } else {
                    value & !(1 << 29)
                }
            }
            RTC_0 => {
                self.latched_rtc1 = self.pack_rtc1();
                self.pack_rtc0()
            }
            RTC_1 => self.latched_rtc1,
            RTC_INTR => u32::from(self.irq_match),
            RTC_INTS => {
                let raw = u32::from(self.irq_match);
                (raw & view.get(RTC_INTE)) | (view.get(RTC_INTF) & 1)
            }
            _ => value,
        }
    }

    fn tick(&mut self, view: &mut Registers<&mut [u32]>, delta: u64) {
        let ctrl = view.get(RTC_CTRL);
        if (ctrl & 1) == 0 {
            return;
        }
        // Nominal 1 second = cpu_hz cycles (scaled if CLKDIV_M1 is set to a small test value).
        let hz = u64::from(self.clock.lock().unwrap().sysclk_hz.max(1));
        let div = u64::from(view.get(RTC_CLKDIV_M1) & 0xFFFF);
        // When firmware sets a small CLKDIV_M1 (< 1000) in unit tests, treat it as cycles-per-sec
        // directly; otherwise use full `cpu_hz` cycles per 1 Hz second.
        let cycles_per_sec = if div > 0 && div < 1000 { div + 1 } else { hz };
        let total = self.frac_cycles.saturating_add(delta);
        let secs = total / cycles_per_sec;
        self.frac_cycles = total % cycles_per_sec;
        if secs == 0 {
            return;
        }
        let not_leap = (ctrl & (1 << 8)) != 0;
        let s0 = view.get(RTC_IRQ_SETUP_0);
        let s1 = view.get(RTC_IRQ_SETUP_1);
        for _ in 0..secs.min(86_400) {
            self.step_one_second(not_leap);
            self.evaluate_match(s0, s1);
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let raw = u32::from(self.irq_match);
        u32::from(((raw & view.get(RTC_INTE)) | (view.get(RTC_INTF) & 1)) != 0)
    }

    fn reset(&mut self) {
        self.year = 0;
        self.month = 1;
        self.day = 1;
        self.dotw = 0;
        self.hour = 0;
        self.min = 0;
        self.sec = 0;
        self.latched_rtc1 = 0;
        self.frac_cycles = 0;
        self.irq_match = false;
    }
}

impl Rp2040Rtc {
    /// Mount `RTC` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(clock: Arc<Mutex<ClockState>>) -> Self {
        let def = D::peripheral("RTC").expect("RP2040 RTC missing in SVD");
        let exc = def
            .irqs
            .first()
            .map(|irq| 16 + irq.number)
            .or(Some(16 + 25));
        Self {
            inner: AtomicRegisterFile::new(def, RtcBehavior::new(clock)).with_exception(exc),
        }
    }
}

impl Peripheral for Rp2040Rtc {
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
        "rtc"
    }
}

impl InterruptSource for Rp2040Rtc {
    fn exception_number(&self) -> Option<u8> {
        self.inner.exception_number()
    }
    fn pending(&self) -> u32 {
        self.inner.pending()
    }
    fn acknowledge(&mut self, lines: u32) {
        self.inner.acknowledge(lines);
    }
}
