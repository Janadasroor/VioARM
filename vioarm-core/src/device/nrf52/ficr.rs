//! Nordic nRF52840 `FICR` Factory Information Configuration Registers (`0x1000_0000`).
//!
//! Exposes read-only chip identity and memory geometry (`INFO.PART = 0x52840`,
//! `INFO.RAM = 256`, `INFO.FLASH = 1024`, `CODEPAGESIZE = 4096`, `CODESIZE = 256`,
//! `DEVICEID[0..1]`, `DEVICEADDR[0..1]`, `NFC.TAGHEADER0`).

use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const BASE: u32 = 0x1000_0000;

/// Nordic nRF52840 `FICR` (`0x1000_0000`, read-only factory info).
#[derive(Debug)]
pub struct Nrf52Ficr {
    ranges: [Region; 1],
}

impl Default for Nrf52Ficr {
    fn default() -> Self {
        Self::new()
    }
}

impl Nrf52Ficr {
    /// Mount `FICR` (`0x1000_0000`).
    #[must_use]
    pub fn new() -> Self {
        Self {
            ranges: [Region::new(BASE, 0x1000)],
        }
    }

    fn read_word(reg: u32) -> u32 {
        match reg {
            0x010 => 4096,        // CODEPAGESIZE (4 KiB)
            0x014 => 256,         // CODESIZE (256 * 4 KiB = 1 MiB)
            0x060 => 0x5284_0001, // DEVICEID[0]
            0x064 => 0xA55A_1234, // DEVICEID[1]
            0x0A0 => 1,           // DEVICEADDRTYPE (random)
            0x0A4 => 0xC0DE_5284, // DEVICEADDR[0]
            0x0A8 => 0x0000_F1C2, // DEVICEADDR[1]
            0x100 => 0x0005_2840, // INFO.PART (nRF52840)
            0x104 => 0x4141_4430, // INFO.VARIANT ("AAD0")
            0x108 => 0x0000_2004, // INFO.PACKAGE (QIAA)
            0x10C => 256,         // INFO.RAM (256 KiB)
            0x110 => 1024,        // INFO.FLASH (1024 KiB)
            0x450 => 0xFFFF_FF5F, // NFC.TAGHEADER0
            _ => 0xFFFF_FFFF,
        }
    }
}

impl Peripheral for Nrf52Ficr {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        let word = Self::read_word(off & !3);
        Ok(((word >> ((off & 3) * 8)) & 0xFF) as u8)
    }

    fn write(&mut self, _addr: u32, _val: u8) -> Result<(), BusError> {
        // FICR is read-only factory ROM.
        Ok(())
    }

    fn name(&self) -> &'static str {
        "ficr"
    }
}

impl InterruptSource for Nrf52Ficr {}
