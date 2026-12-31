//! Nordic nRF52840 `TIMER0..TIMER4` peripherals (IRQs 8, 9, 10, 26, 27).
//!
//! Driven by the 16 MHz peripheral timer clock (`64 MHz / 4`) divided by
//! `2^PRESCALER` (default `PRESCALER = 4` -> `1 MHz` = 1 µs/tick). Supports
//! `TASKS_START`/`STOP`/`COUNT`/`CLEAR`/`CAPTURE[0..5]`, `EVENTS_COMPARE[0..5]`,
//! `SHORTS` (`COMPARE[i]_CLEAR` and `COMPARE[i]_STOP`), `BITMODE` (8/16/24/32-bit),
//! `CC[0..5]`, and `INTENSET`/`INTENCLR` (bits 16..21).

use crate::device::nrf52::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const TASKS_START: u32 = 0x000;
const TASKS_STOP: u32 = 0x004;
const TASKS_COUNT: u32 = 0x008;
const TASKS_CLEAR: u32 = 0x00C;
const TASKS_SHUTDOWN: u32 = 0x010;
const TASKS_CAPTURE_BASE: u32 = 0x040;
const EVENTS_COMPARE_BASE: u32 = 0x140;
const SHORTS: u32 = 0x200;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const MODE: u32 = 0x504;
const BITMODE: u32 = 0x508;
const PRESCALER: u32 = 0x510;
const CC_BASE: u32 = 0x540;

/// Nordic nRF52840 `TIMER0..TIMER4`.
#[derive(Debug)]
pub struct Nrf52Timer {
    ranges: [Region; 1],
    base: u32,
    irq: u8,
    name: &'static str,
    running: bool,
    counter: u32,
    frac_cycles: u64,
    mode: u32,
    bitmode: u32,
    prescaler: u32,
    shorts: u32,
    inten: u32,
    cc: [u32; 6],
    ev_compare: [u32; 6],
}

impl Nrf52Timer {
    /// Mount `TIMER{idx}` at `base` with NVIC `irq`.
    #[must_use]
    pub fn new(base: u32, irq: u8, name: &'static str) -> Self {
        Self {
            ranges: [Region::new(base, 0x1000)],
            base,
            irq,
            name,
            running: false,
            counter: 0,
            frac_cycles: 0,
            mode: 0,
            bitmode: 0,
            prescaler: 4,
            shorts: 0,
            inten: 0,
            cc: [0; 6],
            ev_compare: [0; 6],
        }
    }

    fn width_mask(&self) -> u32 {
        match self.bitmode & 3 {
            0 => 0x0000_FFFF, // 16-bit
            1 => 0x0000_00FF, // 8-bit
            2 => 0x00FF_FFFF, // 24-bit
            _ => 0xFFFF_FFFF, // 32-bit
        }
    }

    fn advance_ticks(&mut self, steps: u64) {
        if steps == 0 {
            return;
        }
        let mask = self.width_mask();
        let period = u64::from(mask) + 1;
        let prev = self.counter & mask;
        let next = ((u64::from(prev).wrapping_add(steps)) % period) as u32;
        self.counter = next;

        let mut order: [(u64, usize); 6] = core::array::from_fn(|i| {
            let target = self.cc[i] & mask;
            let raw = u64::from(target.wrapping_sub(prev) & mask);
            let dist = if raw == 0 { period } else { raw };
            (dist, i)
        });
        order.sort_by_key(|&(d, i)| (d, i));
        let mut effective_steps = steps;
        for (dist, i) in order {
            if dist <= effective_steps {
                self.ev_compare[i] = 1;
                let clears = (self.shorts & (1u32 << i)) != 0;
                let stops = (self.shorts & (1u32 << (i + 8))) != 0;
                if stops {
                    self.running = false;
                    self.counter = if clears { 0 } else { self.cc[i] & mask };
                    effective_steps = dist;
                } else if clears {
                    let rem = steps.saturating_sub(dist);
                    self.counter = (rem % period) as u32;
                    effective_steps = dist;
                }
            }
        }
    }
}

impl Peripheral for Nrf52Timer {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            r if (EVENTS_COMPARE_BASE..EVENTS_COMPARE_BASE + 24).contains(&r) => {
                self.ev_compare[((r - EVENTS_COMPARE_BASE) / 4) as usize]
            }
            SHORTS => self.shorts,
            INTENSET | INTENCLR => self.inten,
            MODE => self.mode,
            BITMODE => self.bitmode,
            PRESCALER => self.prescaler,
            r if (CC_BASE..CC_BASE + 24).contains(&r) => self.cc[((r - CC_BASE) / 4) as usize],
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            TASKS_START if shift == 0 && (val & 1) != 0 => self.running = true,
            TASKS_STOP | TASKS_SHUTDOWN if shift == 0 && (val & 1) != 0 => self.running = false,
            TASKS_CLEAR if shift == 0 && (val & 1) != 0 => {
                self.counter = 0;
                self.frac_cycles = 0;
            }
            TASKS_COUNT
                if shift == 0
                    && (val & 1) != 0
                    && self.running
                    && matches!(self.mode & 3, 1 | 2) =>
            {
                self.advance_ticks(1);
            }
            r if (TASKS_CAPTURE_BASE..TASKS_CAPTURE_BASE + 24).contains(&r)
                && shift == 0
                && (val & 1) != 0 =>
            {
                let idx = ((r - TASKS_CAPTURE_BASE) / 4) as usize;
                self.cc[idx] = self.counter & self.width_mask();
            }
            r if (EVENTS_COMPARE_BASE..EVENTS_COMPARE_BASE + 24).contains(&r) => {
                let idx = ((r - EVENTS_COMPARE_BASE) / 4) as usize;
                self.ev_compare[idx] = merge_byte(self.ev_compare[idx], val, shift) & 1;
            }
            SHORTS => self.shorts = merge_byte(self.shorts, val, shift),
            INTENSET => self.inten |= lane,
            INTENCLR => self.inten &= !lane,
            MODE => self.mode = merge_byte(self.mode, val, shift) & 3,
            BITMODE => self.bitmode = merge_byte(self.bitmode, val, shift) & 3,
            PRESCALER if !self.running => {
                self.prescaler = merge_byte(self.prescaler, val, shift) & 0xF
            }
            r if (CC_BASE..CC_BASE + 24).contains(&r) => {
                let idx = ((r - CC_BASE) / 4) as usize;
                self.cc[idx] = merge_byte(self.cc[idx], val, shift);
            }
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, delta: u64) {
        if !self.running || (self.mode & 3) != 0 {
            return;
        }
        // CPU runs at 64 MHz; TIMER base clock is 16 MHz -> 4 CPU cycles per base tick.
        let cycles_per_tick = 4u64 << (self.prescaler.min(9));
        let total = self.frac_cycles.saturating_add(delta);
        let steps = total / cycles_per_tick;
        self.frac_cycles = total % cycles_per_tick;
        self.advance_ticks(steps);
    }

    fn reset(&mut self) {
        self.running = false;
        self.counter = 0;
        self.frac_cycles = 0;
        self.mode = 0;
        self.bitmode = 0;
        self.prescaler = 4;
        self.shorts = 0;
        self.inten = 0;
        self.cc = [0; 6];
        self.ev_compare = [0; 6];
    }

    fn name(&self) -> &'static str {
        self.name
    }
}

impl InterruptSource for Nrf52Timer {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + self.irq)
    }

    fn pending(&self) -> u32 {
        let mut raw = 0u32;
        for (i, &ev) in self.ev_compare.iter().enumerate() {
            if ev != 0 {
                raw |= 1u32 << (16 + i);
            }
        }
        u32::from((raw & self.inten) != 0)
    }
}
