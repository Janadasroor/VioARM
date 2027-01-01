//! RP2040 `WATCHDOG` peripheral (`0x4005_8000`).
//!
//! - `CTRL` (`0x00`): `TRIGGER` (bit 31, force reset), `ENABLE` (bit 30),
//!   `TIME[23:0]` (read-only countdown, decrements by 2 per µs per RP2040-E1).
//! - `LOAD` (`0x04`): reloads `TIME[23:0]`.
//! - `REASON` (`0x08`): `TIMER` (bit 0) on timeout, `FORCE` (bit 1) on trigger.
//! - `SCRATCH0..7` (`0x0C..0x28`): preserved across watchdog resets.
//! - `TICK` (`0x2C`): `RUNNING` (bit 10) mirrors `ENABLE` (bit 9).

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::stm32::rcc::ClockState;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const WDT_CTRL: u32 = 0x00;
const WDT_LOAD: u32 = 0x04;
const WDT_REASON: u32 = 0x08;
const WDT_SCRATCH0: u32 = 0x0C;
const WDT_SCRATCH7: u32 = 0x28;
const WDT_TICK: u32 = 0x2C;

const CTRL_TRIGGER: u32 = 1 << 31;
const CTRL_ENABLE: u32 = 1 << 30;
const TIME_MASK: u32 = 0x00FF_FFFF;

/// RP2040 `WATCHDOG` peripheral (`0x4005_8000`).
#[derive(Debug)]
pub struct Rp2040Watchdog {
    inner: AtomicRegisterFile<WatchdogBehavior>,
}

#[derive(Debug)]
struct WatchdogBehavior {
    clock: Arc<Mutex<ClockState>>,
    reset_flag: Arc<Mutex<bool>>,
    time: u32,
    reason: u32,
    scratch: [u32; 8],
    frac_cycles: u64,
    is_rp2350: bool,
}

impl WatchdogBehavior {
    fn new(clock: Arc<Mutex<ClockState>>, reset_flag: Arc<Mutex<bool>>, is_rp2350: bool) -> Self {
        Self {
            clock,
            reset_flag,
            time: 0,
            reason: 0,
            scratch: [0; 8],
            frac_cycles: 0,
            is_rp2350,
        }
    }
}

impl Behavior for WatchdogBehavior {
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
            WDT_CTRL => {
                if (lane & CTRL_TRIGGER) != 0 {
                    self.reason = 1 << 1; // FORCE
                    *self.reset_flag.lock().unwrap() = true;
                }
                // TRIGGER is self-clearing; TIME[23:0] is read-only.
                next & !(CTRL_TRIGGER | TIME_MASK)
            }
            WDT_LOAD => {
                self.time = next & TIME_MASK;
                self.time
            }
            off if (WDT_SCRATCH0..=WDT_SCRATCH7).contains(&off) && (off & 3) == 0 => {
                let idx = ((off - WDT_SCRATCH0) / 4) as usize;
                self.scratch[idx] = next;
                next
            }
            _ => next,
        }
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            WDT_CTRL => (value & !TIME_MASK) | (self.time & TIME_MASK),
            WDT_REASON => self.reason & 3,
            WDT_TICK => {
                let enabled = (value & (1 << 9)) != 0;
                if enabled {
                    value | (1 << 10) // RUNNING
                } else {
                    value & !(1 << 10)
                }
            }
            off if (WDT_SCRATCH0..=WDT_SCRATCH7).contains(&off) && (off & 3) == 0 => {
                let idx = ((off - WDT_SCRATCH0) / 4) as usize;
                self.scratch[idx]
            }
            _ => value,
        }
    }

    fn tick(&mut self, view: &mut Registers<&mut [u32]>, delta: u64) {
        let ctrl = view.get(WDT_CTRL);
        if (ctrl & CTRL_ENABLE) == 0 {
            return;
        }
        let hz = u64::from(self.clock.lock().unwrap().sysclk_hz.max(1_000_000));
        let cycles_per_us = (hz / 1_000_000).max(1);
        let total = self.frac_cycles.saturating_add(delta);
        let us = total / cycles_per_us;
        self.frac_cycles = total % cycles_per_us;
        if us == 0 {
            return;
        }
        // RP2040-E1: RP2040 decrements by 2 per 1 us tick; RP2350 fixed this
        // erratum and decrements by 1 per 1 us tick.
        let dec = if self.is_rp2350 {
            us
        } else {
            us.saturating_mul(2)
        };
        if dec >= u64::from(self.time) {
            self.time = 0;
            self.reason = 1 << 0; // TIMER
            *self.reset_flag.lock().unwrap() = true;
        } else {
            self.time -= dec as u32;
        }
    }

    fn reset(&mut self) {
        // SCRATCH0..7 and REASON survive watchdog reset per RP2040 Datasheet §4.7.6.
        self.time = 0;
        self.frac_cycles = 0;
    }
}

impl Rp2040Watchdog {
    /// Mount `WATCHDOG` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(
        clock: Arc<Mutex<ClockState>>,
        reset_flag: Arc<Mutex<bool>>,
    ) -> Self {
        let def = D::peripheral("WATCHDOG").expect("RP2040 WATCHDOG missing in SVD");
        let is_rp2350 = D::peripheral("PIO2").is_some();
        Self {
            inner: AtomicRegisterFile::new(
                def,
                WatchdogBehavior::new(clock, reset_flag, is_rp2350),
            ),
        }
    }
}

impl Peripheral for Rp2040Watchdog {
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
        // Sync surviving SCRATCH0..7 and REASON back into RegisterFile storage
        // so subsequent atomic alias RMW writes read the retained values.
        self.inner.inner_mut().with_view(|view, beh| {
            view.set(0x08, beh.reason);
            for (i, &word) in beh.scratch.iter().enumerate() {
                view.set(0x0C + (i as u32) * 4, word);
            }
        });
    }
    fn tick(&mut self, delta: u64) {
        self.inner.tick(delta);
    }
    fn name(&self) -> &'static str {
        "watchdog"
    }
}

impl InterruptSource for Rp2040Watchdog {}
