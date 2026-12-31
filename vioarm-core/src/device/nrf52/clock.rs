//! Nordic nRF52840 `CLOCK` + `POWER` peripheral (`0x4000_0000`, IRQ 0 `CLOCK_POWER`).
//!
//! Models `TASKS_HFCLKSTART`/`STOP`, `TASKS_LFCLKSTART`/`STOP`,
//! `EVENTS_HFCLKSTARTED`/`LFCLKSTARTED`, `HFCLKRUN`/`HFCLKSTAT`,
//! `LFCLKRUN`/`LFCLKSTAT`/`LFCLKSRC`, `INTENSET`/`INTENCLR`, plus `POWER`
//! status/config latches (`RESETREAS`, `RAMSTATUS`, `DCDCEN`) sharing the
//! `0x4000_0000` 4 KiB page. Drives VioARM's shared [`ClockState`] at 64 MHz.

use crate::device::nrf52::merge_byte;
use crate::device::stm32::rcc::ClockState;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// nRF52840 CPU / HFCLK nominal frequency (64 MHz).
pub const NRF52840_HFCLK_HZ: u32 = 64_000_000;

const BASE: u32 = 0x4000_0000;
const TASKS_HFCLKSTART: u32 = 0x000;
const TASKS_HFCLKSTOP: u32 = 0x004;
const TASKS_LFCLKSTART: u32 = 0x008;
const TASKS_LFCLKSTOP: u32 = 0x00C;
const TASKS_CAL: u32 = 0x010;
const EVENTS_HFCLKSTARTED: u32 = 0x100;
const EVENTS_LFCLKSTARTED: u32 = 0x104;
const EVENTS_DONE: u32 = 0x10C;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const RESETREAS: u32 = 0x400;
const HFCLKRUN: u32 = 0x408;
const HFCLKSTAT: u32 = 0x40C;
const LFCLKRUN: u32 = 0x414;
const LFCLKSTAT: u32 = 0x418;
const LFCLKSRCCOPY: u32 = 0x41C;
const RAMSTATUS: u32 = 0x428;
const LFCLKSRC: u32 = 0x518;
const DCDCEN: u32 = 0x578;

/// Nordic nRF52840 `CLOCK` / `POWER` block (`0x4000_0000`, IRQ 0).
#[derive(Debug)]
pub struct Nrf52ClockPower {
    ranges: [Region; 1],
    clock: Arc<Mutex<ClockState>>,
    hfclk_running: bool,
    hfclk_xtal: bool,
    lfclk_running: bool,
    lfclk_src: u32,
    lfclk_src_copy: u32,
    ev_hfclk_started: u32,
    ev_lfclk_started: u32,
    ev_done: u32,
    inten: u32,
    resetreas: u32,
    dcdcen: u32,
}

impl Nrf52ClockPower {
    /// Construct `CLOCK` + `POWER` linked to `clock` (initialized to 64 MHz).
    #[must_use]
    pub fn new(clock: Arc<Mutex<ClockState>>) -> Self {
        {
            let mut c = clock.lock().unwrap();
            c.sysclk_hz = NRF52840_HFCLK_HZ;
            c.hse_hz = NRF52840_HFCLK_HZ;
            c.hsi_hz = NRF52840_HFCLK_HZ;
        }
        Self {
            ranges: [Region::new(BASE, 0x1000)],
            clock,
            hfclk_running: true,
            hfclk_xtal: false,
            lfclk_running: false,
            lfclk_src: 0,
            lfclk_src_copy: 0,
            ev_hfclk_started: 0,
            ev_lfclk_started: 0,
            ev_done: 0,
            inten: 0,
            resetreas: 0,
            dcdcen: 0,
        }
    }

    fn read_word(&self, reg: u32) -> u32 {
        match reg {
            EVENTS_HFCLKSTARTED => self.ev_hfclk_started,
            EVENTS_LFCLKSTARTED => self.ev_lfclk_started,
            EVENTS_DONE => self.ev_done,
            INTENSET | INTENCLR => self.inten,
            RESETREAS => self.resetreas,
            HFCLKRUN => u32::from(self.hfclk_xtal),
            HFCLKSTAT => (u32::from(self.hfclk_running) << 16) | u32::from(self.hfclk_xtal),
            LFCLKRUN => u32::from(self.lfclk_running),
            LFCLKSTAT => (u32::from(self.lfclk_running) << 16) | (self.lfclk_src_copy & 3),
            LFCLKSRCCOPY => self.lfclk_src_copy & 3,
            RAMSTATUS => 0x0000_000F,
            LFCLKSRC => self.lfclk_src,
            DCDCEN => self.dcdcen,
            _ => 0,
        }
    }
}

impl Peripheral for Nrf52ClockPower {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        let word = self.read_word(off & !3);
        Ok(((word >> ((off & 3) * 8)) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            TASKS_HFCLKSTART => {
                if shift == 0 && (val & 1) != 0 {
                    self.hfclk_running = true;
                    self.hfclk_xtal = true;
                    self.ev_hfclk_started = 1;
                    self.clock.lock().unwrap().sysclk_hz = NRF52840_HFCLK_HZ;
                }
            }
            TASKS_HFCLKSTOP => {
                if shift == 0 && (val & 1) != 0 {
                    self.hfclk_xtal = false;
                }
            }
            TASKS_LFCLKSTART => {
                if shift == 0 && (val & 1) != 0 {
                    self.lfclk_running = true;
                    self.lfclk_src_copy = self.lfclk_src & 3;
                    self.ev_lfclk_started = 1;
                }
            }
            TASKS_LFCLKSTOP => {
                if shift == 0 && (val & 1) != 0 {
                    self.lfclk_running = false;
                }
            }
            TASKS_CAL => {
                if shift == 0 && (val & 1) != 0 {
                    self.ev_done = 1;
                }
            }
            EVENTS_DONE => {
                self.ev_done = merge_byte(self.ev_done, val, shift) & 1;
            }
            EVENTS_HFCLKSTARTED => {
                self.ev_hfclk_started = merge_byte(self.ev_hfclk_started, val, shift) & 1;
            }
            EVENTS_LFCLKSTARTED => {
                self.ev_lfclk_started = merge_byte(self.ev_lfclk_started, val, shift) & 1;
            }
            INTENSET => self.inten |= lane,
            INTENCLR => self.inten &= !lane,
            RESETREAS => self.resetreas &= !lane,
            LFCLKSRC => self.lfclk_src = merge_byte(self.lfclk_src, val, shift),
            DCDCEN => self.dcdcen = merge_byte(self.dcdcen, val, shift) & 1,
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.hfclk_running = true;
        self.hfclk_xtal = false;
        self.lfclk_running = false;
        self.lfclk_src = 0;
        self.lfclk_src_copy = 0;
        self.ev_hfclk_started = 0;
        self.ev_lfclk_started = 0;
        self.ev_done = 0;
        self.inten = 0;
        self.dcdcen = 0;
        self.clock.lock().unwrap().sysclk_hz = NRF52840_HFCLK_HZ;
    }

    fn name(&self) -> &'static str {
        "clock"
    }
}

impl InterruptSource for Nrf52ClockPower {
    fn exception_number(&self) -> Option<u8> {
        Some(16) // IRQ 0 CLOCK_POWER
    }

    fn pending(&self) -> u32 {
        let raw = (self.ev_hfclk_started & 1)
            | ((self.ev_lfclk_started & 1) << 1)
            | ((self.ev_done & 1) << 3);
        u32::from((raw & self.inten) != 0)
    }
}
