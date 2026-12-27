//! STM32 Public Key Accelerator (`PKA`, RM0493 §28 / `stm32wba55xx.h`).
//!
//! Exposes `CR@0x00`, `SR@0x04`, `CLRFR@0x08`, and the 5,336-byte PKA operand
//! RAM (`RAM[1334]` at `+0x400..+0x18D8`) so STM32CubeHAL PKA initialization
//! (`EN -> INITOK`) and operand staging/execution (`START -> PROCENDF`,
//! `CLRFR` W1C) work without hitting `BusError::Reserved`.

use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const CR_OFF: u32 = 0x00;
const SR_OFF: u32 = 0x04;
const CLRFR_OFF: u32 = 0x08;
const RAM_START: u32 = 0x0400;
const WBA_RAM_WORDS: usize = 1334;
const WL_RAM_WORDS: usize = 894;

const CR_EN: u32 = 1 << 0;
const CR_START: u32 = 1 << 1;
const CR_PROCENDIE: u32 = 1 << 17;

const SR_INITOK: u32 = 1 << 0;
const SR_PROCENDF: u32 = 1 << 17;
const SR_RAMERRF: u32 = 1 << 19;
const SR_ADDRERRF: u32 = 1 << 20;

/// Public Key Accelerator peripheral with backed operand RAM.
#[derive(Debug)]
pub struct Pka {
    range: [Region; 1],
    irq: u8,
    cr: u32,
    procendf: bool,
    ramerrf: bool,
    addrerrf: bool,
    ram: Vec<u8>,
}

impl Pka {
    /// Construct a `PKA` at `base` (window `0x2000`) with `irq` and `ram_words` 32-bit operand RAM words.
    #[must_use]
    pub fn new_at(base: u32, irq: u8, ram_words: usize) -> Self {
        Self {
            range: [Region::new(base, 0x2000)],
            irq,
            cr: 0,
            procendf: false,
            ramerrf: false,
            addrerrf: false,
            ram: vec![0u8; ram_words * 4],
        }
    }

    /// STM32WBA5xxx `PKA` at `0x420C_2000` (window `0x2000`, `PKA_IRQn = 62`, 1,334 words).
    #[must_use]
    pub fn new_wba() -> Self {
        Self::new_at(0x420C_2000, 62, WBA_RAM_WORDS)
    }

    /// STM32WL `PKA` at `0x5800_2000` (window `0x2000`, `PKA_IRQn = 53`, 894 words = 3,576 B).
    #[must_use]
    pub fn new_wl() -> Self {
        Self::new_at(0x5800_2000, 53, WL_RAM_WORDS)
    }

    /// STM32WB55 `PKA` at `0x5800_2000` (window `0x2000`, `PKA_IRQn = 29`, 894 words = 3,576 B).
    #[must_use]
    pub fn new_wb() -> Self {
        Self::new_at(0x5800_2000, 29, WL_RAM_WORDS)
    }

    fn ram_end(&self) -> u32 {
        RAM_START + self.ram.len() as u32
    }

    fn sr_word(&self) -> u32 {
        let mut sr = 0u32;
        if self.cr & CR_EN != 0 {
            sr |= SR_INITOK;
        }
        if self.procendf {
            sr |= SR_PROCENDF;
        }
        if self.ramerrf {
            sr |= SR_RAMERRF;
        }
        if self.addrerrf {
            sr |= SR_ADDRERRF;
        }
        sr
    }
}

impl Peripheral for Pka {
    fn ranges(&self) -> &[Region] {
        &self.range
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.range[0].base);
        if (RAM_START..self.ram_end()).contains(&off) {
            return Ok(self.ram[(off - RAM_START) as usize]);
        }
        let aligned = off & !3;
        let shift = (off & 3) * 8;
        let word = match aligned {
            CR_OFF => self.cr,
            SR_OFF => self.sr_word(),
            CLRFR_OFF => 0,
            _ => return Err(BusError::Reserved),
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.range[0].base);
        if (RAM_START..self.ram_end()).contains(&off) {
            self.ram[(off - RAM_START) as usize] = val;
            return Ok(());
        }
        let aligned = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match aligned {
            CR_OFF => {
                let next = (self.cr & !(0xFF << shift)) | lane;
                let started = (lane & CR_START) != 0 && (next & CR_EN) != 0;
                // START self-clears once processing completes.
                self.cr = next & !CR_START;
                if self.cr & CR_EN == 0 {
                    self.procendf = false;
                    self.ramerrf = false;
                    self.addrerrf = false;
                } else if started {
                    self.procendf = true;
                }
                Ok(())
            }
            SR_OFF => Ok(()), // read-only status register
            CLRFR_OFF => {
                if lane & SR_PROCENDF != 0 {
                    self.procendf = false;
                }
                if lane & SR_RAMERRF != 0 {
                    self.ramerrf = false;
                }
                if lane & SR_ADDRERRF != 0 {
                    self.addrerrf = false;
                }
                Ok(())
            }
            _ => Err(BusError::Reserved),
        }
    }

    fn reset(&mut self) {
        self.cr = 0;
        self.procendf = false;
        self.ramerrf = false;
        self.addrerrf = false;
        self.ram.fill(0);
    }

    fn name(&self) -> &'static str {
        "pka"
    }
}

impl InterruptSource for Pka {
    fn exception_number(&self) -> Option<u8> {
        Some(self.irq + 16)
    }

    fn pending(&self) -> u32 {
        u32::from(self.procendf && (self.cr & CR_PROCENDIE != 0))
    }

    fn acknowledge(&mut self, _lines: u32) {}
}
