//! Nordic nRF52840 `TEMP` die-temperature sensor (`0x4000_C000`, IRQ 12 `TEMP`).
//!
//! - `TASKS_START` (`0x000`) triggers a temperature measurement and raises
//!   `EVENTS_DATARDY` (`0x100`, IRQ 12 when `INTENSET.DATARDY` bit 0 is set).
//! - `TEMP` (`0x508`) returns signed 32-bit temperature in 0.25 °C steps
//!   (two's complement; default `100` = `25.00 °C`).
//! - Piecewise-linear calibration registers `A0..A5` (`0x520..0x534`),
//!   `B0..B5` (`0x540..0x554`), and `T0..T4` (`0x560..0x570`) carry exact
//!   nRF52840 Product Specification / SVD reset values.

use crate::device::nrf52::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const BASE: u32 = 0x4000_C000;
const TASKS_START: u32 = 0x000;
const TASKS_STOP: u32 = 0x004;
const EVENTS_DATARDY: u32 = 0x100;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const TEMP_REG: u32 = 0x508;
const A_BASE: u32 = 0x520;
const B_BASE: u32 = 0x540;
const T_BASE: u32 = 0x560;

const DEFAULT_A: [u32; 6] = [0x0326, 0x0348, 0x03AA, 0x040E, 0x04BD, 0x05A3];
const DEFAULT_B: [u32; 6] = [0x3FEF, 0x3FBE, 0x3FBE, 0x0012, 0x0124, 0x027C];
const DEFAULT_T: [u32; 5] = [0x00E2, 0x0000, 0x0019, 0x003C, 0x0050];

/// Default die temperature: 25.00 °C (`100` in 0.25 °C steps).
const DEFAULT_TEMP_QUARTER_C: i32 = 100;

/// Nordic nRF52840 `TEMP` peripheral (`0x4000_C000`, IRQ 12).
#[derive(Debug)]
pub struct Nrf52Temp {
    ranges: [Region; 1],
    ev_datardy: u32,
    inten: u32,
    temp_quarter_c: i32,
    latched_temp: i32,
    a: [u32; 6],
    b: [u32; 6],
    t: [u32; 5],
}

impl Default for Nrf52Temp {
    fn default() -> Self {
        Self::new()
    }
}

impl Nrf52Temp {
    /// Mount `TEMP` at `0x4000_C000` (IRQ 12) initialized to 25.00 °C.
    #[must_use]
    pub fn new() -> Self {
        Self {
            ranges: [Region::new(BASE, 0x1000)],
            ev_datardy: 0,
            inten: 0,
            temp_quarter_c: DEFAULT_TEMP_QUARTER_C,
            latched_temp: 0,
            a: DEFAULT_A,
            b: DEFAULT_B,
            t: DEFAULT_T,
        }
    }

    /// Override the simulated die temperature in 0.25 °C steps (e.g. `-40` = `-10.0 °C`).
    pub fn set_temp_quarter_c(&mut self, quarter_c: i32) {
        self.temp_quarter_c = quarter_c;
    }
}

impl Peripheral for Nrf52Temp {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            EVENTS_DATARDY => self.ev_datardy,
            INTENSET | INTENCLR => self.inten,
            TEMP_REG => self.latched_temp as u32,
            r if (A_BASE..A_BASE + 24).contains(&r) => self.a[((r - A_BASE) / 4) as usize],
            r if (B_BASE..B_BASE + 24).contains(&r) => self.b[((r - B_BASE) / 4) as usize],
            r if (T_BASE..T_BASE + 20).contains(&r) => self.t[((r - T_BASE) / 4) as usize],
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
                self.latched_temp = self.temp_quarter_c;
                self.ev_datardy = 1;
            }
            TASKS_STOP if shift == 0 && (val & 1) != 0 => {
                // Measurement stopped; no new event generated.
            }
            EVENTS_DATARDY => self.ev_datardy = merge_byte(self.ev_datardy, val, shift) & 1,
            INTENSET => self.inten |= lane & 1,
            INTENCLR => self.inten &= !(lane & 1),
            r if (A_BASE..A_BASE + 24).contains(&r) => {
                let idx = ((r - A_BASE) / 4) as usize;
                self.a[idx] = merge_byte(self.a[idx], val, shift) & 0xFFF;
            }
            r if (B_BASE..B_BASE + 24).contains(&r) => {
                let idx = ((r - B_BASE) / 4) as usize;
                self.b[idx] = merge_byte(self.b[idx], val, shift) & 0x3FFF;
            }
            r if (T_BASE..T_BASE + 20).contains(&r) => {
                let idx = ((r - T_BASE) / 4) as usize;
                self.t[idx] = merge_byte(self.t[idx], val, shift) & 0xFF;
            }
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        let temp_q = self.temp_quarter_c;
        *self = Self::new();
        self.temp_quarter_c = temp_q;
    }

    fn name(&self) -> &'static str {
        "temp"
    }
}

impl InterruptSource for Nrf52Temp {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + 12) // IRQ 12 TEMP
    }

    fn pending(&self) -> u32 {
        u32::from(((self.ev_datardy & 1) & self.inten) != 0)
    }
}
