//! Nordic nRF52840 `RNG` (`0x4000_D000`, IRQ 13) and `NVMC` (`0x4001_E000`).

use crate::device::nrf52::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const RNG_BASE: u32 = 0x4000_D000;
const NVMC_BASE: u32 = 0x4001_E000;

/// Nordic nRF52840 `RNG` (`0x4000_D000`, IRQ 13) with deterministic xorshift32 PRNG.
#[derive(Debug)]
pub struct Nrf52Rng {
    ranges: [Region; 1],
    running: bool,
    seed: u32,
    value: u8,
    ev_valrdy: u32,
    shorts: u32,
    inten: u32,
    config: u32,
}

impl Default for Nrf52Rng {
    fn default() -> Self {
        Self::new()
    }
}

impl Nrf52Rng {
    /// Mount `RNG` (`0x4000_D000`, IRQ 13).
    #[must_use]
    pub fn new() -> Self {
        Self {
            ranges: [Region::new(RNG_BASE, 0x1000)],
            running: false,
            seed: 0x524E_4752,
            value: 0,
            ev_valrdy: 0,
            shorts: 0,
            inten: 0,
            config: 0,
        }
    }

    fn next_byte(&mut self) -> u8 {
        let mut x = self.seed;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.seed = x;
        (x & 0xFF) as u8
    }
}

impl Peripheral for Nrf52Rng {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(RNG_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            0x100 => self.ev_valrdy,
            0x200 => self.shorts,
            0x304 | 0x308 => self.inten,
            0x504 => self.config,
            0x508 => u32::from(self.value),
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(RNG_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            0x000 if shift == 0 && (val & 1) != 0 => {
                self.running = true;
                self.value = self.next_byte();
                self.ev_valrdy = 1;
                if (self.shorts & 1) != 0 {
                    self.running = false; // VALRDY_STOP
                }
            }
            0x004 if shift == 0 && (val & 1) != 0 => self.running = false,
            0x100 => {
                self.ev_valrdy = merge_byte(self.ev_valrdy, val, shift) & 1;
                if self.ev_valrdy == 0 && self.running {
                    self.value = self.next_byte();
                    self.ev_valrdy = 1;
                    if (self.shorts & 1) != 0 {
                        self.running = false; // VALRDY_STOP
                    }
                }
            }
            0x200 => self.shorts = merge_byte(self.shorts, val, shift) & 1,
            0x304 => self.inten |= lane,
            0x308 => self.inten &= !lane,
            0x504 => self.config = merge_byte(self.config, val, shift) & 1,
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        *self = Self::new();
    }

    fn name(&self) -> &'static str {
        "rng"
    }
}

impl InterruptSource for Nrf52Rng {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + 13) // IRQ 13 RNG
    }

    fn pending(&self) -> u32 {
        u32::from(((self.ev_valrdy & 1) & self.inten) != 0)
    }
}

/// Nordic nRF52840 `NVMC` Flash controller (`0x4001_E000`).
#[derive(Debug)]
pub struct Nrf52Nvmc {
    ranges: [Region; 1],
    config: u32,
    icachecnf: u32,
}

impl Default for Nrf52Nvmc {
    fn default() -> Self {
        Self::new()
    }
}

impl Nrf52Nvmc {
    /// Mount `NVMC` (`0x4001_E000`).
    #[must_use]
    pub fn new() -> Self {
        Self {
            ranges: [Region::new(NVMC_BASE, 0x1000)],
            config: 0,
            icachecnf: 0,
        }
    }
}

impl Peripheral for Nrf52Nvmc {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(NVMC_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            0x400 | 0x408 => 1, // READY = 1, READYNEXT = 1
            0x504 => self.config,
            0x540 => self.icachecnf,
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(NVMC_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        match reg {
            0x504 => self.config = merge_byte(self.config, val, shift) & 3,
            0x540 => self.icachecnf = merge_byte(self.icachecnf, val, shift),
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.config = 0;
        self.icachecnf = 0;
    }

    fn name(&self) -> &'static str {
        "nvmc"
    }
}

impl InterruptSource for Nrf52Nvmc {}
