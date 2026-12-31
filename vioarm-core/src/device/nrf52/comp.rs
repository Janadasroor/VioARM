//! Nordic nRF52840 unified `COMP` / `LPCOMP` analog comparator (`0x4001_3000`,
//! IRQ 19 `COMP_LPCOMP`).
//!
//! Shares peripheral ID 19 and base address `0x4001_3000`:
//! - `ENABLE = 0`: Disabled
//! - `ENABLE = 1`: **LPCOMP** mode (reference `1/8..7/8 VDD`, odd 16ths `8..15`,
//!   or external `ARef` (`7`); optional 50 mV hysteresis via `HYST` bit 0;
//!   `ANADETECT` at `0x520`).
//! - `ENABLE = 2`: **COMP** mode:
//!   - Single-ended (`MODE.MAIN = 0`): `REFSEL` (`0 = 1.2 V`, `1 = 1.8 V`,
//!     `2 = 2.4 V`, `4 = VDD`, `5 = ARef`), dual thresholds
//!     `V_UP = (THUP + 1) / 64 * V_REF` and `V_DOWN = (THDOWN + 1) / 64 * V_REF`.
//!   - Differential (`MODE.MAIN = 1`): compares `AIN[PSEL]` against
//!     `AIN[EXTREFSEL]` with optional ±25 mV (50 mV band) hysteresis (`HYST` bit 0).
//! - Shares the 8 physical `AIN0..AIN7` analog inputs with [`Nrf52Saadc`], so
//!   `Machine::adc_inject_mv(ch, mv)` and XSPICE `vioarm_adc0..7` drive both
//!   `SAADC` and `COMP`/`LPCOMP` simultaneously.

use crate::device::nrf52::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const BASE: u32 = 0x4001_3000;
const VDD_MV: u32 = 3300;

const TASKS_START: u32 = 0x000;
const TASKS_STOP: u32 = 0x004;
const TASKS_SAMPLE: u32 = 0x008;
const EVENTS_READY: u32 = 0x100;
const EVENTS_DOWN: u32 = 0x104;
const EVENTS_UP: u32 = 0x108;
const EVENTS_CROSS: u32 = 0x10C;
const SHORTS: u32 = 0x200;
const INTEN: u32 = 0x300;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const RESULT: u32 = 0x400;
const ENABLE: u32 = 0x500;
const PSEL: u32 = 0x504;
const REFSEL: u32 = 0x508;
const EXTREFSEL: u32 = 0x50C;
const ANADETECT: u32 = 0x520;
const TH: u32 = 0x530;
const MODE: u32 = 0x534;
const HYST: u32 = 0x538;

/// Nordic nRF52840 unified `COMP` / `LPCOMP` (`0x4001_3000`, IRQ 19).
#[derive(Debug)]
pub struct Nrf52Comp {
    ranges: [Region; 1],
    /// Shared 12-bit analog input codes (`AIN0..AIN7`), synced with `SAADC`.
    ain_code12: Arc<Mutex<[u16; 8]>>,
    enable: u32,
    started: bool,
    psel: u32,
    refsel: u32,
    extrefsel: u32,
    anadetect: u32,
    th: u32,
    mode: u32,
    hyst: u32,
    shorts: u32,
    inten: u32,
    result: u32,
    /// Current live comparator output (`true` = Above, `false` = Below).
    above: bool,
    ev_ready: u32,
    ev_down: u32,
    ev_up: u32,
    ev_cross: u32,
}

impl Nrf52Comp {
    /// Mount `COMP`/`LPCOMP` at `0x4001_3000` sharing `AIN0..AIN7` with `SAADC`.
    #[must_use]
    pub fn new(ain_code12: Arc<Mutex<[u16; 8]>>) -> Self {
        Self {
            ranges: [Region::new(BASE, 0x1000)],
            ain_code12,
            enable: 0,
            started: false,
            psel: 0,
            refsel: 4, // SVD reset = 4 (VDD in COMP, 5/8 VDD in LPCOMP)
            extrefsel: 0,
            anadetect: 0,
            th: 0,
            mode: 0,
            hyst: 0,
            shorts: 0,
            inten: 0,
            result: 0,
            above: false,
            ev_ready: 0,
            ev_down: 0,
            ev_up: 0,
            ev_cross: 0,
        }
    }

    fn ain_mv(&self, ch: u32) -> u32 {
        let codes = self.ain_code12.lock().unwrap_or_else(|e| e.into_inner());
        let code = u32::from(codes[(ch & 7) as usize]);
        (code * VDD_MV + 2047) / 4095
    }

    /// Compute `(v_down_mv, v_up_mv)` thresholds for the active mode.
    fn thresholds_mv(&self) -> (u32, u32) {
        if (self.enable & 3) == 1 {
            // LPCOMP mode
            let vref = match self.refsel & 0xF {
                r @ 0..=6 => (r + 1) * VDD_MV / 8,
                7 => self.ain_mv(self.extrefsel & 1),
                r => (2 * (r - 8) + 1) * VDD_MV / 16,
            };
            if (self.hyst & 1) != 0 {
                (vref.saturating_sub(25), vref.saturating_add(25))
            } else {
                (vref, vref)
            }
        } else {
            // COMP mode (ENABLE == 2)
            let is_diff = ((self.mode >> 8) & 1) != 0;
            if is_diff {
                let vref = self.ain_mv(self.extrefsel);
                if (self.hyst & 1) != 0 {
                    (vref.saturating_sub(25), vref.saturating_add(25))
                } else {
                    (vref, vref)
                }
            } else {
                let vref = match self.refsel & 7 {
                    0 => 1200,
                    1 => 1800,
                    2 => 2400,
                    4 => VDD_MV,
                    5 => self.ain_mv(self.extrefsel),
                    _ => VDD_MV,
                };
                let th_down = (self.th & 0x3F) + 1;
                let th_up = ((self.th >> 8) & 0x3F) + 1;
                (th_down * vref / 64, th_up * vref / 64)
            }
        }
    }

    fn evaluate(&mut self, emit_edges: bool) {
        if (self.enable & 3) == 0 || !self.started {
            return;
        }
        let vin = self.ain_mv(self.psel);
        let (v_down, v_up) = self.thresholds_mv();
        let next_above = if self.above {
            vin >= v_down
        } else {
            vin > v_up
        };
        if emit_edges && next_above != self.above {
            if next_above {
                self.ev_up = 1;
                self.ev_cross = 1;
                if (self.shorts & ((1 << 3) | (1 << 4))) != 0 {
                    self.started = false;
                }
            } else {
                self.ev_down = 1;
                self.ev_cross = 1;
                if (self.shorts & ((1 << 2) | (1 << 4))) != 0 {
                    self.started = false;
                }
            }
        }
        self.above = next_above;
    }
}

impl Peripheral for Nrf52Comp {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            EVENTS_READY => self.ev_ready,
            EVENTS_DOWN => self.ev_down,
            EVENTS_UP => self.ev_up,
            EVENTS_CROSS => self.ev_cross,
            SHORTS => self.shorts,
            INTEN | INTENSET | INTENCLR => self.inten,
            RESULT => self.result,
            ENABLE => self.enable,
            PSEL => self.psel,
            REFSEL => self.refsel,
            EXTREFSEL => self.extrefsel,
            ANADETECT => self.anadetect,
            TH => self.th,
            MODE => self.mode,
            HYST => self.hyst,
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
            TASKS_START if shift == 0 && (val & 1) != 0 => {
                if (self.enable & 3) != 0 {
                    self.started = true;
                    // Establish initial comparator state without spurious edge.
                    let vin = self.ain_mv(self.psel);
                    let (v_down, v_up) = self.thresholds_mv();
                    let mid = (v_down + v_up) / 2;
                    self.above = vin > mid;
                    self.ev_ready = 1;
                    if (self.shorts & (1 << 0)) != 0 {
                        // READY_SAMPLE
                        self.result = u32::from(self.above);
                    }
                    if (self.shorts & (1 << 1)) != 0 {
                        // READY_STOP
                        self.started = false;
                    }
                }
            }
            TASKS_STOP if shift == 0 && (val & 1) != 0 => {
                self.started = false;
            }
            TASKS_SAMPLE if shift == 0 && (val & 1) != 0 => {
                if (self.enable & 3) != 0 && self.started {
                    self.evaluate(true);
                    self.result = u32::from(self.above);
                }
            }
            EVENTS_READY => self.ev_ready = merge_byte(self.ev_ready, val, shift) & 1,
            EVENTS_DOWN => self.ev_down = merge_byte(self.ev_down, val, shift) & 1,
            EVENTS_UP => self.ev_up = merge_byte(self.ev_up, val, shift) & 1,
            EVENTS_CROSS => self.ev_cross = merge_byte(self.ev_cross, val, shift) & 1,
            SHORTS => self.shorts = merge_byte(self.shorts, val, shift) & 0x1F,
            INTEN => self.inten = merge_byte(self.inten, val, shift) & 0xF,
            INTENSET => self.inten |= lane & 0xF,
            INTENCLR => self.inten &= !(lane & 0xF),
            ENABLE => {
                self.enable = merge_byte(self.enable, val, shift) & 3;
                if self.enable == 0 {
                    self.started = false;
                }
            }
            PSEL => self.psel = merge_byte(self.psel, val, shift) & 7,
            REFSEL => self.refsel = merge_byte(self.refsel, val, shift) & 0xF,
            EXTREFSEL => {
                self.extrefsel =
                    merge_byte(self.extrefsel, val, shift) & if self.enable == 1 { 1 } else { 7 }
            }
            ANADETECT => self.anadetect = merge_byte(self.anadetect, val, shift) & 3,
            TH => self.th = merge_byte(self.th, val, shift) & 0x3F3F,
            MODE => self.mode = merge_byte(self.mode, val, shift) & 0x0103,
            HYST => self.hyst = merge_byte(self.hyst, val, shift) & 1,
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, _cycles: u64) {
        self.evaluate(true);
    }

    fn reset(&mut self) {
        let ain = self.ain_code12.clone();
        *self = Self::new(ain);
    }

    fn name(&self) -> &'static str {
        "comp"
    }
}

impl InterruptSource for Nrf52Comp {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + 19) // IRQ 19 COMP_LPCOMP
    }

    fn pending(&self) -> u32 {
        let raw = (self.ev_ready & 1)
            | ((self.ev_down & 1) << 1)
            | ((self.ev_up & 1) << 2)
            | ((self.ev_cross & 1) << 3);
        u32::from((raw & self.inten) != 0)
    }
}
