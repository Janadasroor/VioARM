//! Renesas RA4M1 `SCI0`, `SCI1`, `SCI2`, `SCI9` Serial Communications Interface
//! (UART mode, `0x4007_0000`, `0x4007_0020`, `0x4007_0040`, `0x4007_0120`).
//!
//! - Supports `SMR` (`0x00`), `BRR` (`0x01`), `SCR` (`0x02`: `TE=bit5`,
//!   `RE=bit4`), `TDR` (`0x03`), `SSR` (`0x04`: `TDRE=bit7`, `RDRF=bit6`,
//!   `TEND=bit2`), `RDR` (`0x05`), `SCMR` (`0x06`), `SEMR` (`0x07`),
//!   and FIFO `FCR` (`0x14`) / `FTDRL` (`0x0F`) / `FRDRL` (`0x11`).
//! - Implements `uart_tx_drain` / `uart_rx_push` for host & co-sim UART I/O.

use crate::device::ra4m1::icu::{elc, Ra4m1IcuState};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const SCI_SIZE: u32 = 0x20;

/// Renesas RA4M1 `SCI` UART peripheral.
#[derive(Debug)]
pub struct Ra4m1Sci {
    ranges: [Region; 1],
    base: u32,
    name: &'static str,
    icu: Option<Arc<Mutex<Ra4m1IcuState>>>,
    smr: u8,
    brr: u8,
    scr: u8,
    tdr: u8,
    ssr: u8,
    rdr: u8,
    scmr: u8,
    semr: u8,
    fcr: u16,
    tx_buf: VecDeque<u8>,
    rx_buf: VecDeque<u8>,
}

impl Ra4m1Sci {
    /// Mount an `SCI` channel at `base` with host channel `name`.
    #[must_use]
    pub fn new(base: u32, name: &'static str) -> Self {
        Self {
            ranges: [Region::new(base, SCI_SIZE)],
            base,
            name,
            icu: None,
            smr: 0x00,
            brr: 0xFF,
            scr: 0x00,
            tdr: 0xFF,
            ssr: 0x84, // TDRE=1, TEND=1
            rdr: 0x00,
            scmr: 0xF2,
            semr: 0x00,
            fcr: 0xF800,
            tx_buf: VecDeque::new(),
            rx_buf: VecDeque::new(),
        }
    }

    /// Attach shared `ICU` for `RXI`/`TXI` event routing.
    #[must_use]
    pub fn with_icu(mut self, icu: Arc<Mutex<Ra4m1IcuState>>) -> Self {
        self.icu = Some(icu);
        self
    }

    fn raise_icu(&self, rxi: bool, txi: bool) {
        let Some(ref icu) = self.icu else { return };
        let (ev_rxi, ev_txi) = match self.base {
            0x4007_0000 => (elc::SCI0_RXI, elc::SCI0_TXI),
            0x4007_0020 => (elc::SCI1_RXI, elc::SCI1_TXI),
            0x4007_0040 => (elc::SCI2_RXI, elc::SCI2_TXI),
            _ => (elc::SCI9_RXI, elc::SCI9_TXI),
        };
        let mut st = icu.lock().unwrap_or_else(|e| e.into_inner());
        if rxi && (self.scr & (1 << 6)) != 0 {
            st.raise_event(ev_rxi);
        }
        if txi && (self.scr & (1 << 7)) != 0 {
            st.raise_event(ev_txi);
        }
    }

    fn ssr_live(&self) -> u8 {
        let mut s = self.ssr | 0x84; // TDRE=1, TEND=1 (instant TX)
        if !self.rx_buf.is_empty() {
            s |= 1 << 6; // RDRF
        } else {
            s &= !(1 << 6);
        }
        s
    }

    fn pop_rx(&mut self) -> u8 {
        if let Some(b) = self.rx_buf.pop_front() {
            self.rdr = b;
            b
        } else {
            self.rdr
        }
    }
}

impl Peripheral for Ra4m1Sci {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let val = match off {
            0x00 => self.smr,
            0x01 => self.brr,
            0x02 => self.scr,
            0x03 => self.tdr,
            0x04 => self.ssr_live(),
            0x05 | 0x11 => self.pop_rx(),
            0x06 => self.scmr,
            0x07 => self.semr,
            0x14 => (self.fcr & 0xFF) as u8,
            0x15 => ((self.fcr >> 8) & 0xFF) as u8,
            0x16 => (self.rx_buf.len().min(16) as u8) & 0x1F, // FDR low
            0x17 => 0,                                        // FDR high (TX count=0)
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        match off {
            0x00 => self.smr = val,
            0x01 => self.brr = val,
            0x02 => self.scr = val,
            0x03 | 0x0F => {
                self.tdr = val;
                if (self.scr & (1 << 5)) != 0 {
                    // TE enabled
                    self.tx_buf.push_back(val);
                    self.raise_icu(false, true);
                }
            }
            0x04 => {
                // Writing 0 clears error flags ORER/FER/PER
                self.ssr &= val | 0xC7;
            }
            0x06 => self.scmr = val,
            0x07 => self.semr = val,
            0x14 => {
                self.fcr = (self.fcr & 0xFF00) | u16::from(val);
                if (self.fcr & 1) != 0 {
                    if (val & (1 << 1)) != 0 {
                        self.rx_buf.clear();
                    }
                    if (val & (1 << 2)) != 0 {
                        self.tx_buf.clear();
                    }
                }
            }
            0x15 => self.fcr = (self.fcr & 0x00FF) | (u16::from(val) << 8),
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        let icu = self.icu.clone();
        *self = Self::new(self.base, self.name);
        self.icu = icu;
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn drain_output(&mut self) -> Vec<u8> {
        self.tx_buf.drain(..).collect()
    }

    fn drive_inputs(&mut self, value: u32) {
        self.rx_buf.push_back((value & 0xFF) as u8);
        self.raise_icu(true, false);
    }
}

impl InterruptSource for Ra4m1Sci {}
