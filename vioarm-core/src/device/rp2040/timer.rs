//! RP2040 64-bit 1 µs `TIMER` peripheral (`0x4005_4000`, IRQs 0..3).
//!
//! Advances at 1 MHz (1 tick per microsecond) derived from the live CPU clock
//! [`ClockState`]. Supports atomic `TIMELR`/`TIMEHR` latched reads, unlatched
//! `TIMERAWL`/`TIMERAWH`, `TIMEHW`/`TIMELW` writes, 4 compare alarms
//! (`ALARM0..3` -> `TIMER_IRQ_0..3`, ARMv6-M exceptions 16..19), `ARMED`,
//! `PAUSE`, and `INTR`/`INTE`/`INTF`/`INTS`.

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::stm32::rcc::ClockState;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const TIMEHW: u32 = 0x00;
const TIMELW: u32 = 0x04;
const TIMEHR: u32 = 0x08;
const TIMELR: u32 = 0x0C;
const ALARM0: u32 = 0x10;
const ALARM3: u32 = 0x1C;
const ARMED: u32 = 0x20;
const TIMERAWH: u32 = 0x24;
const TIMERAWL: u32 = 0x28;
const PAUSE: u32 = 0x30;
const INTR: u32 = 0x34;
const INTE: u32 = 0x38;
const INTF: u32 = 0x3C;
const INTS: u32 = 0x40;

/// RP2040 64-bit microsecond timer (`0x4005_4000`).
#[derive(Debug)]
pub struct Rp2040Timer {
    inner: AtomicRegisterFile<TimerBehavior>,
}

#[derive(Debug)]
struct TimerBehavior {
    clock: Arc<Mutex<ClockState>>,
    intr_off: u32,
    inte_off: u32,
    intf_off: u32,
    ints_off: u32,
    time_us: u64,
    frac_cycles: u64,
    latched_high: u32,
    pending_low: u32,
    alarms: [u32; 4],
    armed: u32,
    intr: u32,
}

impl TimerBehavior {
    fn new(clock: Arc<Mutex<ClockState>>, intr_off: u32) -> Self {
        Self {
            clock,
            intr_off,
            inte_off: intr_off + 4,
            intf_off: intr_off + 8,
            ints_off: intr_off + 12,
            time_us: 0,
            frac_cycles: 0,
            latched_high: 0,
            pending_low: 0,
            alarms: [0; 4],
            armed: 0,
            intr: 0,
        }
    }
}

impl Behavior for TimerBehavior {
    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let next = view.merged(offset, val, shift);
        match offset {
            TIMELW => {
                self.pending_low = next;
                next
            }
            TIMEHW => {
                if shift == 24 {
                    self.time_us = (u64::from(next) << 32) | u64::from(self.pending_low);
                }
                next
            }
            off if (ALARM0..=ALARM3).contains(&off) && (off & 3) == 0 => {
                let idx = ((off - ALARM0) / 4) as usize;
                self.alarms[idx] = next;
                if shift == 24 {
                    self.armed |= 1u32 << idx;
                }
                next
            }
            ARMED => {
                let clear = u32::from(val) << shift;
                self.armed &= !clear;
                self.armed
            }
            off if off == self.intr_off => {
                let clear = u32::from(val) << shift;
                self.intr &= !clear;
                self.intr
            }
            _ => next,
        }
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            TIMELR => {
                self.latched_high = (self.time_us >> 32) as u32;
                self.time_us as u32
            }
            TIMEHR => self.latched_high,
            TIMERAWL => self.time_us as u32,
            TIMERAWH => (self.time_us >> 32) as u32,
            ARMED => self.armed & 0x0F,
            off if off == self.intr_off => self.intr & 0x0F,
            off if off == self.ints_off => {
                ((self.intr & view.get(self.inte_off)) | view.get(self.intf_off)) & 0x0F
            }
            _ => value,
        }
    }

    fn tick(&mut self, view: &mut Registers<&mut [u32]>, delta: u64) {
        if (view.get(PAUSE) & 1) != 0 {
            return;
        }
        let hz = u64::from(self.clock.lock().unwrap().sysclk_hz.max(1_000_000));
        let cycles_per_us = (hz / 1_000_000).max(1);
        let total = self.frac_cycles.saturating_add(delta);
        let us_inc = total / cycles_per_us;
        self.frac_cycles = total % cycles_per_us;
        if us_inc == 0 {
            return;
        }
        let prev_lo = self.time_us as u32;
        self.time_us = self.time_us.wrapping_add(us_inc);
        let new_lo = self.time_us as u32;

        if self.armed != 0 {
            for idx in 0..4 {
                let bit = 1u32 << idx;
                if (self.armed & bit) == 0 {
                    continue;
                }
                let target = self.alarms[idx];
                // Check if counter crossed `target` in `(prev_lo, new_lo]` (handling 32-bit wrap).
                let dist = target.wrapping_sub(prev_lo);
                if (dist > 0 && u64::from(dist) <= us_inc) || target == new_lo {
                    self.armed &= !bit;
                    self.intr |= bit;
                }
            }
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        ((self.intr & view.get(self.inte_off)) | view.get(self.intf_off)) & 0x0F
    }

    fn lines(&self) -> u32 {
        0b1111
    }

    fn reset(&mut self) {
        self.time_us = 0;
        self.frac_cycles = 0;
        self.latched_high = 0;
        self.pending_low = 0;
        self.alarms = [0; 4];
        self.armed = 0;
        self.intr = 0;
    }
}

impl Rp2040Timer {
    /// Mount `TIMER` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(clock: Arc<Mutex<ClockState>>) -> Self {
        Self::for_device_named::<D>("TIMER", clock)
    }

    /// Mount a named RP2040/RP2350 timer (`"TIMER"`, `"TIMER0"`, `"TIMER1"`) from `D`.
    #[must_use]
    pub fn for_device_named<D: Device>(name: &str, clock: Arc<Mutex<ClockState>>) -> Self {
        let def = D::peripheral(name).unwrap_or_else(|| panic!("{name} missing in SVD"));
        let intr_off = def
            .registers
            .iter()
            .find(|r| r.name == "INTR")
            .map_or(INTR, |r| r.offset);
        let w1c = if intr_off == 0x3C {
            &[0x20u32, 0x3C][..]
        } else {
            &[0x20u32, 0x34][..]
        };
        let exc = def
            .irqs
            .first()
            .map_or(Some(16), |irq| Some(16 + irq.number));
        Self {
            inner: AtomicRegisterFile::new(def, TimerBehavior::new(clock, intr_off))
                .with_w1c_offsets(w1c)
                .with_exception(exc),
        }
    }
}

impl Peripheral for Rp2040Timer {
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
        "timer"
    }
}

impl InterruptSource for Rp2040Timer {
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
