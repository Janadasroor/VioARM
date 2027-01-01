//! Renesas RA4M1 `ICU` Interrupt Controller Unit (`0x4000_6000`, NVIC IRQ 0..31).
//!
//! In RA4M1, peripheral interrupts are routed dynamically through 32 Event Link
//! Setting Registers (`IELSR0..31` at `0x4000_6300 + 4 * n`). Each `IELSR[n]`
//! selects an 8-bit ELC event number (`IELS[7:0]`); when any peripheral raises
//! that event via [`Ra4m1IcuState::raise_event`], `IELSR[n].IR` (bit 16) latches
//! and asserts NVIC IRQ `n` (exception `16 + n`). Writing `0` to `IR` clears the
//! pending flag.

use crate::device::ra4m1::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const BASE: u32 = 0x4000_6000;
const SIZE: u32 = 0x0400;

/// Selected Renesas RA4M1 Hardware User's Manual Table 13.4 ELC event numbers.
pub mod elc {
    /// `AGT0` underflow interrupt.
    pub const AGT0_INT: u8 = 0x1E;
    /// `AGT0` compare match A.
    pub const AGT0_COMPARE_A: u8 = 0x1F;
    /// `AGT0` compare match B.
    pub const AGT0_COMPARE_B: u8 = 0x20;
    /// `AGT1` underflow interrupt.
    pub const AGT1_INT: u8 = 0x21;
    /// `AGT1` compare match A.
    pub const AGT1_COMPARE_A: u8 = 0x22;
    /// `AGT1` compare match B.
    pub const AGT1_COMPARE_B: u8 = 0x23;
    /// `ADC140` scan end.
    pub const ADC0_SCAN_END: u8 = 0x29;
    /// `IIC0` receive data full.
    pub const IIC0_RXI: u8 = 0x35;
    /// `IIC0` transmit data empty.
    pub const IIC0_TXI: u8 = 0x36;
    /// `IIC0` transmit end.
    pub const IIC0_TEI: u8 = 0x37;
    /// `IIC0` transfer error / event (START/STOP/NACK).
    pub const IIC0_ERI: u8 = 0x38;
    /// `IIC1` receive data full.
    pub const IIC1_RXI: u8 = 0x3A;
    /// `IIC1` transmit data empty.
    pub const IIC1_TXI: u8 = 0x3B;
    /// `IIC1` transmit end.
    pub const IIC1_TEI: u8 = 0x3C;
    /// `IIC1` transfer error / event.
    pub const IIC1_ERI: u8 = 0x3D;
    /// `GPT0` capture/compare A (`GPTn` = `0x57 + 8*n`).
    pub const GPT0_CCMPA: u8 = 0x57;
    /// `GPT0` capture/compare B (`GPTn` = `0x58 + 8*n`).
    pub const GPT0_CCMPB: u8 = 0x58;
    /// `GPT0` counter overflow (`GPTn` = `0x5D + 8*n`).
    pub const GPT0_OVF: u8 = 0x5D;
    /// `SCI0` RXI / TXI / TEI.
    pub const SCI0_RXI: u8 = 0x98;
    /// `SCI0` TXI.
    pub const SCI0_TXI: u8 = 0x99;
    /// `SCI1` RXI.
    pub const SCI1_RXI: u8 = 0x9E;
    /// `SCI1` TXI.
    pub const SCI1_TXI: u8 = 0x9F;
    /// `SCI2` RXI.
    pub const SCI2_RXI: u8 = 0xA3;
    /// `SCI2` TXI.
    pub const SCI2_TXI: u8 = 0xA4;
    /// `SCI9` RXI.
    pub const SCI9_RXI: u8 = 0xA8;
    /// `SCI9` TXI.
    pub const SCI9_TXI: u8 = 0xA9;
    /// `SPI0` receive buffer full.
    pub const SPI0_RXI: u8 = 0xAD;
    /// `SPI0` transmit buffer empty.
    pub const SPI0_TXI: u8 = 0xAE;
    /// `SPI0` idle.
    pub const SPI0_IDLE: u8 = 0xAF;
    /// `SPI1` receive buffer full.
    pub const SPI1_RXI: u8 = 0xB2;
    /// `SPI1` transmit buffer empty.
    pub const SPI1_TXI: u8 = 0xB3;
    /// `SPI1` idle.
    pub const SPI1_IDLE: u8 = 0xB4;
}

/// Shared `ICU` state allowing RA4M1 peripherals to fire ELC events.
#[derive(Debug)]
pub struct Ra4m1IcuState {
    /// `IELSR0..31` registers (`IELS[7:0]`, `IR[16]`, `DTCE[24]`).
    pub ielsr: [u32; 32],
    /// `IRQCR0..15` external pin interrupt control registers.
    pub irqcr: [u8; 16],
    /// `DELSR0..3` DMA event link setting registers.
    pub delsr: [u16; 4],
    /// `SELSR0` SYS event link setting register.
    pub selsr0: u16,
    /// `NMIER` non-maskable interrupt enable register.
    pub nmier: u16,
    /// `NMISR` non-maskable interrupt status register.
    pub nmisr: u16,
    /// `NMICR` NMI pin interrupt control register.
    pub nmicr: u8,
    /// `WUPEN` wake-up interrupt enable register.
    pub wupen: u32,
}

impl Default for Ra4m1IcuState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ra4m1IcuState {
    /// Allocate reset `ICU` state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            ielsr: [0; 32],
            irqcr: [0; 16],
            delsr: [0; 4],
            selsr0: 0,
            nmier: 0,
            nmisr: 0,
            nmicr: 0,
            wupen: 0,
        }
    }

    /// Wrap in `Arc<Mutex<...>>` for sharing across all RA4M1 peripherals.
    #[must_use]
    pub fn shared() -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self::new()))
    }

    /// Raise ELC event `event_id` (`1..=255`), latching `IELSR[n].IR` on every
    /// NVIC slot configured with `IELS == event_id`.
    pub fn raise_event(&mut self, event_id: u8) {
        if event_id == 0 {
            return;
        }
        for reg in &mut self.ielsr {
            if (*reg & 0xFF) as u8 == event_id {
                *reg |= 1 << 16; // IR
            }
        }
    }

    /// Bitmask of NVIC lines `0..31` currently pending (`IELSR[n].IR == 1`).
    #[must_use]
    pub fn pending_mask(&self) -> u32 {
        let mut mask = 0u32;
        for (i, &reg) in self.ielsr.iter().enumerate() {
            if (reg & (1 << 16)) != 0 {
                mask |= 1u32 << i;
            }
        }
        mask
    }
}

/// Renesas RA4M1 `ICU` peripheral (`0x4000_6000`, NVIC IRQ 0..31).
#[derive(Debug)]
pub struct Ra4m1Icu {
    ranges: [Region; 1],
    state: Arc<Mutex<Ra4m1IcuState>>,
}

impl Ra4m1Icu {
    /// Mount `ICU` at `0x4000_6000`.
    #[must_use]
    pub fn new(state: Arc<Mutex<Ra4m1IcuState>>) -> Self {
        Self {
            ranges: [Region::new(BASE, SIZE)],
            state,
        }
    }
}

impl Peripheral for Ra4m1Icu {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let val = match off {
            0x000..=0x00F => st.irqcr[off as usize],
            0x100 => st.nmicr,
            0x120 => (st.nmier & 0xFF) as u8,
            0x121 => ((st.nmier >> 8) & 0xFF) as u8,
            0x140 => (st.nmisr & 0xFF) as u8,
            0x141 => ((st.nmisr >> 8) & 0xFF) as u8,
            0x1A0..=0x1A3 => ((st.wupen >> ((off - 0x1A0) * 8)) & 0xFF) as u8,
            0x200 => (st.selsr0 & 0xFF) as u8,
            0x201 => ((st.selsr0 >> 8) & 0xFF) as u8,
            0x280..=0x28F => {
                let idx = ((off - 0x280) / 4) as usize;
                let lane = (off - 0x280) & 3;
                if lane == 0 {
                    (st.delsr[idx] & 0xFF) as u8
                } else if lane == 1 {
                    ((st.delsr[idx] >> 8) & 0xFF) as u8
                } else {
                    0
                }
            }
            0x300..=0x37F => {
                let idx = ((off - 0x300) / 4) as usize;
                let shift = (off & 3) * 8;
                ((st.ielsr[idx] >> shift) & 0xFF) as u8
            }
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(BASE);
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        match off {
            0x000..=0x00F => st.irqcr[off as usize] = val,
            0x100 => st.nmicr = val,
            0x120 => st.nmier |= u16::from(val),
            0x121 => st.nmier |= u16::from(val) << 8,
            0x130 => st.nmisr &= !u16::from(val),
            0x131 => st.nmisr &= !(u16::from(val) << 8),
            0x1A0..=0x1A3 => {
                st.wupen = merge_byte(st.wupen, val, (off - 0x1A0) * 8);
            }
            0x200 => st.selsr0 = (st.selsr0 & 0xFF00) | u16::from(val),
            0x201 => st.selsr0 = (st.selsr0 & 0x00FF) | (u16::from(val) << 8),
            0x280..=0x28F => {
                let idx = ((off - 0x280) / 4) as usize;
                let lane = (off - 0x280) & 3;
                if lane == 0 {
                    st.delsr[idx] = (st.delsr[idx] & 0xFF00) | u16::from(val);
                } else if lane == 1 {
                    st.delsr[idx] = (st.delsr[idx] & 0x00FF) | (u16::from(val) << 8);
                }
            }
            0x300..=0x37F => {
                let idx = ((off - 0x300) / 4) as usize;
                let shift = (off & 3) * 8;
                let cur = st.ielsr[idx];
                let mut next = merge_byte(cur, val, shift) & 0x0101_00FF;
                // IR (bit 16) can only be cleared by writing 0 (cannot be set by SW)
                if shift == 16 && (val & 1) != 0 && (cur & (1 << 16)) == 0 {
                    next &= !(1 << 16);
                }
                st.ielsr[idx] = next;
            }
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        *st = Ra4m1IcuState::new();
    }

    fn name(&self) -> &'static str {
        "icu"
    }
}

impl InterruptSource for Ra4m1Icu {
    fn exception_number(&self) -> Option<u8> {
        Some(16) // IRQ 0..31 -> exceptions 16..47
    }

    fn lines(&self) -> u32 {
        0xFFFF_FFFF
    }

    fn pending(&self) -> u32 {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .pending_mask()
    }
}
