//! Renesas RA4M1 `AGT0..1` (`0x4008_4000`, `0x4008_4100`) and `GPT320..321` /
//! `GPT162..167` (`0x4007_8000..0x4007_8800`) timer & PWM models.
//!
//! - `AGT`: 16-bit down-counter with reload buffer, `AGTCR` (`TSTART`/`TCSTF`/
//!   `TSTOP`/`TUNDF`/`TCMAF`/`TCMBF`), `AGTMR1`/`AGTMR2` prescaler (`1 << CKS`).
//! - `GPT`: 32-bit (`GPT320..321`) and 16-bit (`GPT162..167`) PWM timers with
//!   `GTCR` (`CST`, `TPCS` prescaler `1 << (2*TPCS)`), `GTSTR`/`GTSTP`/`GTCLR`,
//!   `GTCNT`, `GTPR`, `GTCCRA`/`GTCCRB`, `GTIOR` (`OAE`/`OBE`), and `GTST`
//!   flags (`TCFA`, `TCFB`, `TCFPO`). Drives live PWM levels onto `PORT1`
//!   Arduino UNO R4 pins (`P107`/`P106`, `P105`/`P104`, `P103`/`P102`,
//!   `P111`/`P112`) when `OAE`/`OBE` is enabled.

use crate::device::ra4m1::gpio::Ra4m1GpioState;
use crate::device::ra4m1::icu::{elc, Ra4m1IcuState};
use crate::device::ra4m1::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// Renesas RA4M1 `AGT` 16-bit low-power asynchronous timer.
#[derive(Debug)]
pub struct Ra4m1Agt {
    ranges: [Region; 1],
    base: u32,
    name: &'static str,
    icu: Option<Arc<Mutex<Ra4m1IcuState>>>,
    reload: u16,
    counter: u16,
    agtcma: u16,
    agtcmb: u16,
    agtcr: u8,
    agtmr1: u8,
    agtmr2: u8,
    agtioc: u8,
    agtisr: u8,
    agtcmsr: u8,
    agtiosel: u8,
    cycle_acc: u64,
}

impl Ra4m1Agt {
    /// Mount `AGT0` (`0x4008_4000`) or `AGT1` (`0x4008_4100`).
    #[must_use]
    pub fn new(base: u32, name: &'static str) -> Self {
        Self {
            ranges: [Region::new(base, 0x100)],
            base,
            name,
            icu: None,
            reload: 0xFFFF,
            counter: 0xFFFF,
            agtcma: 0xFFFF,
            agtcmb: 0xFFFF,
            agtcr: 0x00,
            agtmr1: 0x00,
            agtmr2: 0x00,
            agtioc: 0x00,
            agtisr: 0x00,
            agtcmsr: 0x00,
            agtiosel: 0x00,
            cycle_acc: 0,
        }
    }

    /// Attach shared `ICU` for underflow and compare-match events.
    #[must_use]
    pub fn with_icu(mut self, icu: Arc<Mutex<Ra4m1IcuState>>) -> Self {
        self.icu = Some(icu);
        self
    }

    fn raise_agt(&self, offset: u8) {
        if let Some(ref icu) = self.icu {
            let base_ev = if self.base == 0x4008_4000 {
                elc::AGT0_INT
            } else {
                elc::AGT1_INT
            };
            icu.lock()
                .unwrap_or_else(|e| e.into_inner())
                .raise_event(base_ev + offset);
        }
    }

    fn divider(&self) -> u64 {
        let tck = (self.agtmr1 >> 4) & 7;
        let base_div = match tck {
            0 => 1u64, // PCLKB
            1 => 8u64, // PCLKB / 8
            3 => 2u64, // PCLKB / 2
            _ => 1465, // ~32.768 kHz AGTLCLK / AGTSCLK from 48 MHz
        };
        // Per R7FA4M1AB.svd, AGTMR2.CKS only divides AGTLCLK (TCK=4) and AGTSCLK (TCK=6).
        let cks = if matches!(tck, 4 | 6) {
            1u64 << (self.agtmr2 & 7)
        } else {
            1u64
        };
        base_div * cks
    }
}

impl Peripheral for Ra4m1Agt {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let val = match off {
            0x00 => (self.counter & 0xFF) as u8,
            0x01 => ((self.counter >> 8) & 0xFF) as u8,
            0x02 => (self.agtcma & 0xFF) as u8,
            0x03 => ((self.agtcma >> 8) & 0xFF) as u8,
            0x04 => (self.agtcmb & 0xFF) as u8,
            0x05 => ((self.agtcmb >> 8) & 0xFF) as u8,
            0x08 => self.agtcr,
            0x09 => self.agtmr1,
            0x0A => self.agtmr2,
            0x0C => self.agtioc,
            0x0D => self.agtisr,
            0x0E => self.agtcmsr,
            0x0F => self.agtiosel,
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        match off {
            0x00 => {
                self.reload = (self.reload & 0xFF00) | u16::from(val);
                if (self.agtcr & 2) == 0 {
                    self.counter = self.reload;
                }
            }
            0x01 => {
                self.reload = (self.reload & 0x00FF) | (u16::from(val) << 8);
                if (self.agtcr & 2) == 0 {
                    self.counter = self.reload;
                }
            }
            0x02 => self.agtcma = (self.agtcma & 0xFF00) | u16::from(val),
            0x03 => self.agtcma = (self.agtcma & 0x00FF) | (u16::from(val) << 8),
            0x04 => self.agtcmb = (self.agtcmb & 0xFF00) | u16::from(val),
            0x05 => self.agtcmb = (self.agtcmb & 0x00FF) | (u16::from(val) << 8),
            0x08 => {
                // TSTOP (bit 2) forces immediate stop; TSTART (bit 0) starts/stops
                let flags_clear = val & 0xF0;
                self.agtcr &= flags_clear | 0x0F;
                if (val & (1 << 2)) != 0 {
                    self.agtcr &= !0x03;
                    self.counter = self.reload;
                } else if (val & 1) != 0 {
                    self.agtcr |= 0x03; // TSTART + TCSTF
                } else {
                    self.agtcr &= !0x03;
                }
            }
            0x09 => self.agtmr1 = val,
            0x0A => self.agtmr2 = val,
            0x0C => self.agtioc = val,
            0x0D => self.agtisr = val,
            0x0E => self.agtcmsr = val,
            0x0F => self.agtiosel = val,
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, cycles: u64) {
        if (self.agtcr & 2) == 0 {
            return;
        }
        self.cycle_acc += cycles;
        let div = self.divider();
        let ticks = self.cycle_acc / div;
        if ticks == 0 {
            return;
        }
        self.cycle_acc %= div;
        let period = u64::from(self.reload) + 1;
        let rem = u64::from(self.counter);
        let tcmea = (self.agtcmsr & 0x01) != 0;
        let tcmeb = (self.agtcmsr & 0x10) != 0;
        if ticks > rem {
            let after = (ticks - rem - 1) % period;
            let next = self.reload.saturating_sub(after as u16);
            let full_wrap = ticks - rem > period;
            if tcmea
                && (full_wrap
                    || self.counter > self.agtcma
                    || (self.reload >= self.agtcma && next <= self.agtcma))
            {
                self.agtcr |= 1 << 6; // TCMAF
                self.raise_agt(1);
            }
            if tcmeb
                && (full_wrap
                    || self.counter > self.agtcmb
                    || (self.reload >= self.agtcmb && next <= self.agtcmb))
            {
                self.agtcr |= 1 << 7; // TCMBF
                self.raise_agt(2);
            }
            self.agtcr |= 1 << 5; // TUNDF
            self.raise_agt(0);
            self.counter = next;
        } else {
            let next = (rem - ticks) as u16;
            if tcmea && next <= self.agtcma && self.counter > self.agtcma {
                self.agtcr |= 1 << 6; // TCMAF
                self.raise_agt(1);
            }
            if tcmeb && next <= self.agtcmb && self.counter > self.agtcmb {
                self.agtcr |= 1 << 7; // TCMBF
                self.raise_agt(2);
            }
            self.counter = next;
        }
    }

    fn reset(&mut self) {
        let icu = self.icu.clone();
        *self = Self::new(self.base, self.name);
        self.icu = icu;
    }

    fn name(&self) -> &'static str {
        self.name
    }
}

/// Renesas RA4M1 `GPT320..321` / `GPT162..167` general PWM timer.
#[derive(Debug)]
pub struct Ra4m1Gpt {
    ranges: [Region; 1],
    base: u32,
    channel: u8,
    is_32bit: bool,
    name: &'static str,
    gpio: Arc<Mutex<Ra4m1GpioState>>,
    icu: Option<Arc<Mutex<Ra4m1IcuState>>>,
    gtwp_pending_lo: u8,
    /// Optional `(port, pin)` for GTIOCA and GTIOCB PWM outputs.
    pin_a: Option<(usize, u8)>,
    pin_b: Option<(usize, u8)>,
    gtwp: u32,
    gtcr: u32,
    gtuddtyc: u32,
    gtior: u32,
    gtintad: u32,
    gtst: u32,
    gtber: u32,
    gtcnt: u32,
    gtccr: [u32; 6], // A, B, C, E, D, F
    gtpr: u32,
    gtpbr: u32,
    cycle_acc: u64,
}

impl Ra4m1Gpt {
    /// Mount a `GPT` channel (`0..=7`).
    #[must_use]
    pub fn new(
        base: u32,
        channel: u8,
        is_32bit: bool,
        name: &'static str,
        gpio: Arc<Mutex<Ra4m1GpioState>>,
    ) -> Self {
        // Default UNO R4 PORT1 PWM pin mappings (P107/P106, P105/P104, P103/P102, P111/P112)
        let (pin_a, pin_b) = match channel {
            0 => (Some((1, 7)), Some((1, 6))),
            1 => (Some((1, 5)), Some((1, 4))),
            2 => (Some((1, 3)), Some((1, 2))),
            3 => (Some((1, 11)), Some((1, 12))),
            _ => (None, None),
        };
        let mask = if is_32bit { 0xFFFF_FFFF } else { 0xFFFF };
        Self {
            ranges: [Region::new(base, 0x100)],
            base,
            channel,
            is_32bit,
            name,
            gpio,
            icu: None,
            gtwp_pending_lo: 0,
            pin_a,
            pin_b,
            gtwp: 0,
            gtcr: 0,
            gtuddtyc: 1,
            gtior: 0,
            gtintad: 0,
            gtst: 0x0000_8000, // TUCF=1 (up-counting)
            gtber: 0,
            gtcnt: 0,
            gtccr: [mask; 6],
            gtpr: mask,
            gtpbr: mask,
            cycle_acc: 0,
        }
    }

    /// Attach shared `ICU` for GPT overflow and compare-A events.
    #[must_use]
    pub fn with_icu(mut self, icu: Arc<Mutex<Ra4m1IcuState>>) -> Self {
        self.icu = Some(icu);
        self
    }

    fn mask(&self) -> u32 {
        if self.is_32bit {
            0xFFFF_FFFF
        } else {
            0xFFFF
        }
    }

    fn prescaler(&self) -> u64 {
        let tpcs = (self.gtcr >> 24) & 7;
        match tpcs {
            0 => 1,
            1 => 4,
            2 => 16,
            3 => 64,
            4 => 256,
            5 => 1024,
            _ => 1,
        }
    }

    fn update_pwm_pins(&self) {
        let oae = ((self.gtior >> 8) & 1) != 0;
        let obe = ((self.gtior >> 24) & 1) != 0;
        let running = (self.gtcr & 1) != 0;
        let mut st = self.gpio.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((port, pin)) = self.pin_a {
            let pfs = st.pfs[port][pin as usize];
            let pmr = ((pfs >> 16) & 1) != 0;
            if oae && running && pmr {
                let gtioa = self.gtior & 0x1F;
                let high = if (gtioa & 0x3) == 2 {
                    self.gtcnt >= self.gtccr[0]
                } else {
                    self.gtcnt < self.gtccr[0]
                };
                st.set_periph_pin(port, pin, true, high);
            } else {
                st.set_periph_pin(port, pin, false, false);
            }
        }
        if let Some((port, pin)) = self.pin_b {
            let pfs = st.pfs[port][pin as usize];
            let pmr = ((pfs >> 16) & 1) != 0;
            if obe && running && pmr {
                let gtiob = (self.gtior >> 16) & 0x1F;
                let high = if (gtiob & 0x3) == 2 {
                    self.gtcnt >= self.gtccr[1]
                } else {
                    self.gtcnt < self.gtccr[1]
                };
                st.set_periph_pin(port, pin, true, high);
            } else {
                st.set_periph_pin(port, pin, false, false);
            }
        }
    }
}

impl Peripheral for Ra4m1Gpt {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            0x00 => self.gtwp,
            0x04 => (self.gtcr & 1) << self.channel,
            0x08 => u32::from((self.gtcr & 1) == 0) << self.channel,
            0x2C => self.gtcr,
            0x30 => self.gtuddtyc,
            0x34 => self.gtior,
            0x38 => self.gtintad,
            0x3C => self.gtst,
            0x40 => self.gtber,
            0x48 => self.gtcnt,
            0x4C => self.gtccr[0],
            0x50 => self.gtccr[1],
            0x54 => self.gtccr[2],
            0x58 => self.gtccr[3],
            0x5C => self.gtccr[4],
            0x60 => self.gtccr[5],
            0x64 => self.gtpr,
            0x68 => self.gtpbr,
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let mask = self.mask();
        match reg {
            0x00 => {
                if shift == 0 {
                    self.gtwp_pending_lo = val & 1;
                } else if shift == 8 && val == 0xA5 {
                    self.gtwp = u32::from(self.gtwp_pending_lo);
                }
            }
            0x04 => {
                let lane = u32::from(val) << shift;
                if (lane & (1 << self.channel)) != 0 {
                    self.gtcr |= 1;
                    self.update_pwm_pins();
                }
            }
            0x08 => {
                let lane = u32::from(val) << shift;
                if (lane & (1 << self.channel)) != 0 {
                    self.gtcr &= !1;
                    self.update_pwm_pins();
                }
            }
            0x0C => {
                let lane = u32::from(val) << shift;
                if (lane & (1 << self.channel)) != 0 {
                    self.gtcnt = 0;
                }
            }
            0x2C..=0x68 if (self.gtwp & 1) != 0 => {
                // GTWP.WP == 1 protects GPT control/compare/period/status registers.
            }
            0x2C => {
                self.gtcr = merge_byte(self.gtcr, val, shift);
                self.update_pwm_pins();
            }
            0x30 => self.gtuddtyc = merge_byte(self.gtuddtyc, val, shift),
            0x34 => {
                self.gtior = merge_byte(self.gtior, val, shift);
                self.update_pwm_pins();
            }
            0x38 => self.gtintad = merge_byte(self.gtintad, val, shift),
            0x3C => {
                // GTST[7:0] are W0C (only writing 0 clears flags); RO bits [30,29,24,15] preserved.
                if shift == 0 {
                    self.gtst &= u32::from(val) | !0x00FF;
                }
            }
            0x40 => {
                self.gtber = merge_byte(self.gtber, val, shift);
                if (self.gtber & (1 << 22)) != 0 {
                    // CCRSWT (WO): force buffer transfer immediately
                    self.gtber &= !(1 << 22);
                    if (self.gtber & 1) == 0 {
                        let ccra = (self.gtber >> 16) & 3;
                        if ccra != 0 {
                            self.gtccr[0] = self.gtccr[2];
                            if ccra >= 2 {
                                self.gtccr[2] = self.gtccr[4];
                            }
                        }
                        let ccrb = (self.gtber >> 18) & 3;
                        if ccrb != 0 {
                            self.gtccr[1] = self.gtccr[3];
                            if ccrb >= 2 {
                                self.gtccr[3] = self.gtccr[5];
                            }
                        }
                    }
                }
            }
            0x48 => self.gtcnt = merge_byte(self.gtcnt, val, shift) & mask,
            0x4C => self.gtccr[0] = merge_byte(self.gtccr[0], val, shift) & mask,
            0x50 => self.gtccr[1] = merge_byte(self.gtccr[1], val, shift) & mask,
            0x54 => self.gtccr[2] = merge_byte(self.gtccr[2], val, shift) & mask,
            0x58 => self.gtccr[3] = merge_byte(self.gtccr[3], val, shift) & mask,
            0x5C => self.gtccr[4] = merge_byte(self.gtccr[4], val, shift) & mask,
            0x60 => self.gtccr[5] = merge_byte(self.gtccr[5], val, shift) & mask,
            0x64 => self.gtpr = merge_byte(self.gtpr, val, shift) & mask,
            0x68 => self.gtpbr = merge_byte(self.gtpbr, val, shift) & mask,
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, cycles: u64) {
        if (self.gtcr & 1) == 0 {
            return;
        }
        self.cycle_acc += cycles;
        let div = self.prescaler();
        let ticks = self.cycle_acc / div;
        if ticks == 0 {
            return;
        }
        self.cycle_acc %= div;
        let top = u64::from(self.gtpr).max(1);
        let period = top + 1;
        let prev = u64::from(self.gtcnt);
        let sum = prev + ticks;
        let next = (sum % period) as u32;
        // Evaluate compare matches against the active cycle's GTCCRA/B before committing buffer reloads.
        let ccra_cmp = u64::from(self.gtccr[0]);
        let ccrb_cmp = u64::from(self.gtccr[1]);
        if (prev < ccra_cmp && u64::from(next) >= ccra_cmp) || (sum >= period && ccra_cmp <= top) {
            self.gtst |= 1 << 0; // TCFA
            if let Some(ref icu) = self.icu {
                icu.lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .raise_event(elc::GPT0_CCMPA + 8 * self.channel);
            }
        }
        if (prev < ccrb_cmp && u64::from(next) >= ccrb_cmp) || (sum >= period && ccrb_cmp <= top) {
            self.gtst |= 1 << 1; // TCFB
            if let Some(ref icu) = self.icu {
                icu.lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .raise_event(elc::GPT0_CCMPB + 8 * self.channel);
            }
        }
        if sum >= period {
            self.gtst |= 1 << 6; // TCFPO (overflow)
            if (self.gtber & 2) == 0 && ((self.gtber >> 20) & 3) != 0 {
                self.gtpr = self.gtpbr;
            }
            if (self.gtber & 1) == 0 {
                let ccra = (self.gtber >> 16) & 3;
                if ccra != 0 {
                    self.gtccr[0] = self.gtccr[2];
                    if ccra >= 2 {
                        self.gtccr[2] = self.gtccr[4];
                    }
                }
                let ccrb = (self.gtber >> 18) & 3;
                if ccrb != 0 {
                    self.gtccr[1] = self.gtccr[3];
                    if ccrb >= 2 {
                        self.gtccr[3] = self.gtccr[5];
                    }
                }
            }
            if let Some(ref icu) = self.icu {
                icu.lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .raise_event(elc::GPT0_OVF + 8 * self.channel);
            }
        }
        self.gtcnt = next;
        self.update_pwm_pins();
    }

    fn reset(&mut self) {
        let g = self.gpio.clone();
        let icu = self.icu.clone();
        *self = Self::new(self.base, self.channel, self.is_32bit, self.name, g);
        self.icu = icu;
    }

    fn name(&self) -> &'static str {
        self.name
    }
}

impl InterruptSource for Ra4m1Agt {}
impl InterruptSource for Ra4m1Gpt {}
