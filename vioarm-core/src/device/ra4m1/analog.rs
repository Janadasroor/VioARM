//! Renesas RA4M1 `ADC140` (`0x4005_C000`, 14-bit SAR ADC) and `DAC12`
//! (`0x4005_E000`, 12-bit DAC on Arduino UNO R4 `A0` / `P014`).
//!
//! - `ADC140` is registered with `name() = "adc"` so [`Machine::adc_inject_mv`]
//!   and XSPICE `vioarm_adc0..7` inject live voltages into `AN000..AN007`
//!   (and `AN000..AN025` via `ADDR0..ADDR14` at `0x020..0x03E` and
//!   `ADDR16..ADDR25` at `0x040..0x054`). Supports both 12-bit (`ADPRC = 0`)
//!   and 14-bit (`ADPRC = 3`) resolution and right/left alignment (`ADRFMT`).
//! - `DAC12` is registered with `name() = "dac12"` and exposes `DADR0` (`0x00`),
//!   `DACR` (`0x04`, `DAOE0 = bit 6`), `DADPR` (`0x05`, `DPSEL = bit 7`),
//!   `DAADSCR` (`0x06`), and `DAVREFCR` (`0x07`).

use crate::device::ra4m1::icu::{elc, Ra4m1IcuState};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const ADC_BASE: u32 = 0x4005_C000;
const ADC_SIZE: u32 = 0x0100;
const DAC_BASE: u32 = 0x4005_E000;
const DAC_SIZE: u32 = 0x0010;

/// Renesas RA4M1 `ADC140` 14-bit SAR ADC (`0x4005_C000`).
#[derive(Debug)]
pub struct Ra4m1Adc14 {
    ranges: [Region; 1],
    icu: Option<Arc<Mutex<Ra4m1IcuState>>>,
    /// Raw injected 12-bit codes for channels `0..28`.
    ain_code14: [u16; 28],
    adcsr: u16,
    adansa0: u16,
    adansa1: u16,
    adads0: u16,
    adads1: u16,
    adadc: u8,
    adcer: u16,
    adstrgr: u16,
    adexicr: u16,
    adansb0: u16,
    adansb1: u16,
    adhvrefcnt: u8,
    addr: [u16; 28],
}

impl Default for Ra4m1Adc14 {
    fn default() -> Self {
        Self::new()
    }
}

impl Ra4m1Adc14 {
    /// Mount `ADC140` at `0x4005_C000`.
    #[must_use]
    pub fn new() -> Self {
        Self {
            ranges: [Region::new(ADC_BASE, ADC_SIZE)],
            icu: None,
            ain_code14: [0; 28],
            adcsr: 0,
            adansa0: 0,
            adansa1: 0,
            adads0: 0,
            adads1: 0,
            adadc: 0,
            adcer: 0,
            adstrgr: 0,
            adexicr: 0,
            adansb0: 0,
            adansb1: 0,
            adhvrefcnt: 0,
            addr: [0; 28],
        }
    }

    /// Attach shared `ICU` for `ADC0_SCAN_END` (`0x29`) interrupt routing.
    #[must_use]
    pub fn with_icu(mut self, icu: Arc<Mutex<Ra4m1IcuState>>) -> Self {
        self.icu = Some(icu);
        self
    }

    fn format_sample(&self, code14: u16) -> u16 {
        let is_14bit = ((self.adcer >> 1) & 3) == 3;
        let left_align = ((self.adcer >> 15) & 1) != 0;
        if is_14bit {
            if left_align {
                code14 << 2
            } else {
                code14
            }
        } else {
            let code12 = code14 >> 2;
            if left_align {
                code12 << 4
            } else {
                code12
            }
        }
    }

    fn run_scan(&mut self) {
        for ch in 0..15usize {
            if (self.adansa0 & (1 << ch)) != 0 {
                self.addr[ch] = self.format_sample(self.ain_code14[ch]);
            }
        }
        for bit in 0..10usize {
            if (self.adansa1 & (1 << bit)) != 0 {
                let ch = 16 + bit;
                self.addr[ch] = self.format_sample(self.ain_code14[ch]);
            }
        }
        // Single-scan mode (ADCS == 0): ADST auto-clears upon completion
        if ((self.adcsr >> 13) & 3) == 0 {
            self.adcsr &= !(1 << 15);
        }
        if let Some(ref icu) = self.icu {
            icu.lock()
                .unwrap_or_else(|e| e.into_inner())
                .raise_event(elc::ADC0_SCAN_END);
        }
    }
}

impl Peripheral for Ra4m1Adc14 {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(ADC_BASE);
        let reg16 = off & !1;
        let hi = (off & 1) != 0;
        let word16 = match reg16 {
            0x000 => self.adcsr,
            0x004 => self.adansa0,
            0x006 => self.adansa1,
            0x008 => self.adads0,
            0x00A => self.adads1,
            0x00C => u16::from(self.adadc),
            0x00E => self.adcer,
            0x010 => self.adstrgr,
            0x012 => self.adexicr,
            0x014 => self.adansb0,
            0x016 => self.adansb1,
            0x01A => 0x0620, // ADTSDR (~25 C typical)
            0x01E => 0x0000, // ADRD
            0x020..=0x03D => {
                let ch = ((reg16 - 0x020) / 2) as usize;
                self.addr[ch]
            }
            0x040..=0x053 => {
                let ch = 16 + ((reg16 - 0x040) / 2) as usize;
                self.addr[ch]
            }
            0x08A => u16::from(self.adhvrefcnt),
            _ => 0,
        };
        Ok(if hi {
            ((word16 >> 8) & 0xFF) as u8
        } else {
            (word16 & 0xFF) as u8
        })
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(ADC_BASE);
        let reg16 = off & !1;
        let hi = (off & 1) != 0;
        let merge16 = |cur: u16| -> u16 {
            if hi {
                (cur & 0x00FF) | (u16::from(val) << 8)
            } else {
                (cur & 0xFF00) | u16::from(val)
            }
        };
        match reg16 {
            0x000 => {
                self.adcsr = merge16(self.adcsr);
                if hi && (self.adcsr & (1 << 15)) != 0 {
                    self.run_scan();
                }
            }
            0x004 => self.adansa0 = merge16(self.adansa0),
            0x006 => self.adansa1 = merge16(self.adansa1),
            0x008 => self.adads0 = merge16(self.adads0),
            0x00A => self.adads1 = merge16(self.adads1),
            0x00C if !hi => self.adadc = val,
            0x00E => self.adcer = merge16(self.adcer),
            0x010 => self.adstrgr = merge16(self.adstrgr),
            0x012 => self.adexicr = merge16(self.adexicr),
            0x014 => self.adansb0 = merge16(self.adansb0),
            0x016 => self.adansb1 = merge16(self.adansb1),
            0x08A if !hi => self.adhvrefcnt = val,
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, _cycles: u64) {
        // Continuous scan mode (ADCS == 2): refresh ADDR while ADST == 1
        if (self.adcsr & (1 << 15)) != 0 && ((self.adcsr >> 13) & 3) == 2 {
            self.run_scan();
        }
    }

    fn reset(&mut self) {
        let icu = self.icu.clone();
        let ain = self.ain_code14;
        *self = Self::new();
        self.icu = icu;
        self.ain_code14 = ain;
    }

    fn name(&self) -> &'static str {
        "adc"
    }

    fn drive_inputs(&mut self, value: u32) {
        let ch_enc = (value >> 16) & 0x1F;
        let code = (value & 0x3FFF) as u16;
        if ch_enc == 0 {
            self.ain_code14 = [code; 28];
        } else {
            let ch = (ch_enc - 1) as usize;
            if ch < 28 {
                self.ain_code14[ch] = code;
            }
        }
    }

    fn adc_resolution_bits(&self) -> u8 {
        14
    }
}

/// Renesas RA4M1 `DAC12` 12-bit digital-to-analog converter (`0x4005_E000`).
#[derive(Debug)]
pub struct Ra4m1Dac12 {
    ranges: [Region; 1],
    dadr0: u16,
    dacr: u8,
    dadpr: u8,
    daadscr: u8,
    davrefcr: u8,
}

impl Default for Ra4m1Dac12 {
    fn default() -> Self {
        Self::new()
    }
}

impl Ra4m1Dac12 {
    /// Mount `DAC12` at `0x4005_E000`.
    #[must_use]
    pub fn new() -> Self {
        Self {
            ranges: [Region::new(DAC_BASE, DAC_SIZE)],
            dadr0: 0,
            dacr: 0x1F,
            dadpr: 0,
            daadscr: 0,
            davrefcr: 0,
        }
    }
}

impl Peripheral for Ra4m1Dac12 {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(DAC_BASE);
        let val = match off {
            0x00 => (self.dadr0 & 0xFF) as u8,
            0x01 => ((self.dadr0 >> 8) & 0xFF) as u8,
            0x04 => self.dacr,
            0x05 => self.dadpr,
            0x06 => self.daadscr,
            0x07 => self.davrefcr,
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(DAC_BASE);
        match off {
            0x00 => self.dadr0 = (self.dadr0 & 0xFF00) | u16::from(val),
            0x01 => self.dadr0 = (self.dadr0 & 0x00FF) | (u16::from(val) << 8),
            0x04 => self.dacr = (val & 0x40) | 0x1F,
            0x05 => self.dadpr = val & 0x80,
            0x06 => self.daadscr = val & 0x80,
            0x07 => self.davrefcr = val & 0x07,
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        *self = Self::new();
    }

    fn name(&self) -> &'static str {
        "dac12"
    }
}

impl InterruptSource for Ra4m1Adc14 {}
impl InterruptSource for Ra4m1Dac12 {}
