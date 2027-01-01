//! Nordic nRF52840 `RTC0..RTC2` 24-bit 32.768 kHz counters (IRQs 11, 17, 36).

use crate::device::nrf52::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const TASKS_START: u32 = 0x000;
const TASKS_STOP: u32 = 0x004;
const TASKS_CLEAR: u32 = 0x008;
const TASKS_TRIGOVRFLW: u32 = 0x00C;
const EVENTS_TICK: u32 = 0x100;
const EVENTS_OVRFLW: u32 = 0x104;
const EVENTS_COMPARE_BASE: u32 = 0x140;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const EVTEN: u32 = 0x340;
const EVTENSET: u32 = 0x344;
const EVTENCLR: u32 = 0x348;
const COUNTER: u32 = 0x504;
const PRESCALER: u32 = 0x508;
const CC_BASE: u32 = 0x540;

const COUNTER_MASK: u32 = 0x00FF_FFFF;
/// 64 MHz / 32768 Hz ≈ 1953 CPU cycles per 32.768 kHz LFCLK tick.
const CYCLES_PER_LFCLK: u64 = 1953;

/// Nordic nRF52840 `RTC0..RTC2`.
#[derive(Debug)]
pub struct Nrf52Rtc {
    ranges: [Region; 1],
    base: u32,
    irq: u8,
    name: &'static str,
    running: bool,
    counter: u32,
    prescaler: u32,
    frac_cycles: u64,
    inten: u32,
    evten: u32,
    cc: [u32; 4],
    ev_tick: u32,
    ev_ovrflw: u32,
    ev_compare: [u32; 4],
}

impl Nrf52Rtc {
    /// Mount `RTC{idx}` at `base` with NVIC `irq`.
    #[must_use]
    pub fn new(base: u32, irq: u8, name: &'static str) -> Self {
        Self {
            ranges: [Region::new(base, 0x1000)],
            base,
            irq,
            name,
            running: false,
            counter: 0,
            prescaler: 0,
            frac_cycles: 0,
            inten: 0,
            evten: 0,
            cc: [0; 4],
            ev_tick: 0,
            ev_ovrflw: 0,
            ev_compare: [0; 4],
        }
    }
}

impl Peripheral for Nrf52Rtc {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            EVENTS_TICK => self.ev_tick,
            EVENTS_OVRFLW => self.ev_ovrflw,
            r if (EVENTS_COMPARE_BASE..EVENTS_COMPARE_BASE + 16).contains(&r) => {
                self.ev_compare[((r - EVENTS_COMPARE_BASE) / 4) as usize]
            }
            INTENSET | INTENCLR => self.inten,
            EVTEN | EVTENSET | EVTENCLR => self.evten,
            COUNTER => self.counter & COUNTER_MASK,
            PRESCALER => self.prescaler & 0x0FFF,
            r if (CC_BASE..CC_BASE + 16).contains(&r) => self.cc[((r - CC_BASE) / 4) as usize],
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
            TASKS_STOP if shift == 0 && (val & 1) != 0 => self.running = false,
            TASKS_CLEAR if shift == 0 && (val & 1) != 0 => {
                self.counter = 0;
                self.frac_cycles = 0;
            }
            TASKS_TRIGOVRFLW if shift == 0 && (val & 1) != 0 => {
                self.counter = 0x00FF_FFF0;
            }
            EVENTS_TICK => self.ev_tick = merge_byte(self.ev_tick, val, shift) & 1,
            EVENTS_OVRFLW => self.ev_ovrflw = merge_byte(self.ev_ovrflw, val, shift) & 1,
            r if (EVENTS_COMPARE_BASE..EVENTS_COMPARE_BASE + 16).contains(&r) => {
                let idx = ((r - EVENTS_COMPARE_BASE) / 4) as usize;
                self.ev_compare[idx] = merge_byte(self.ev_compare[idx], val, shift) & 1;
            }
            INTENSET => self.inten |= lane,
            INTENCLR => self.inten &= !lane,
            EVTEN => self.evten = merge_byte(self.evten, val, shift),
            EVTENSET => self.evten |= lane,
            EVTENCLR => self.evten &= !lane,
            PRESCALER if !self.running => {
                self.prescaler = merge_byte(self.prescaler, val, shift) & 0x0FFF
            }
            r if (CC_BASE..CC_BASE + 16).contains(&r) => {
                let idx = ((r - CC_BASE) / 4) as usize;
                self.cc[idx] = merge_byte(self.cc[idx], val, shift) & COUNTER_MASK;
            }
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, delta: u64) {
        if !self.running {
            return;
        }
        let step_cycles = CYCLES_PER_LFCLK.saturating_mul(u64::from(self.prescaler & 0x0FFF) + 1);
        let total = self.frac_cycles.saturating_add(delta);
        let steps = total / step_cycles;
        self.frac_cycles = total % step_cycles;
        if steps == 0 {
            return;
        }
        // nRF52840 PS §6.20.4: RTC events are only generated when enabled via EVTEN or INTEN.
        let mask = self.evten | self.inten;
        if (mask & (1 << 0)) != 0 {
            self.ev_tick = 1;
        }
        let prev = self.counter;
        let sum = u64::from(prev).saturating_add(steps);
        if sum > u64::from(COUNTER_MASK) && (mask & (1 << 1)) != 0 {
            self.ev_ovrflw = 1;
        }
        self.counter = (sum as u32) & COUNTER_MASK;
        for i in 0..4 {
            let target = self.cc[i] & COUNTER_MASK;
            let dist = target.wrapping_sub(prev) & COUNTER_MASK;
            if ((dist > 0 && u64::from(dist) <= steps) || steps > u64::from(COUNTER_MASK))
                && (mask & (1 << (16 + i))) != 0
            {
                self.ev_compare[i] = 1;
            }
        }
    }

    fn reset(&mut self) {
        self.running = false;
        self.counter = 0;
        self.prescaler = 0;
        self.frac_cycles = 0;
        self.inten = 0;
        self.evten = 0;
        self.cc = [0; 4];
        self.ev_tick = 0;
        self.ev_ovrflw = 0;
        self.ev_compare = [0; 4];
    }

    fn name(&self) -> &'static str {
        self.name
    }
}

impl InterruptSource for Nrf52Rtc {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + self.irq)
    }

    fn pending(&self) -> u32 {
        let mut raw = (self.ev_tick & 1) | ((self.ev_ovrflw & 1) << 1);
        for (i, &ev) in self.ev_compare.iter().enumerate() {
            if ev != 0 {
                raw |= 1u32 << (16 + i);
            }
        }
        u32::from((raw & self.inten) != 0)
    }
}
