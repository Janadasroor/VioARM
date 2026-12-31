//! Renesas RA4M1 `SPI0` (`0x4007_2000`) and `SPI1` (`0x4007_2100`) serial
//! peripheral interface models.
//!
//! - Supports `SPCR` (`0x00`: `SPE`, `MSTR`, `SPRIE`, `SPTIE`), `SSLP`, `SPPCR`
//!   (`SPLP` inverted loopback, `SPLP2` normal loopback), `SPSR` (`SPRF`,
//!   `SPTEF`, reset `0x20`), `SPDR` (`0x04`, 32-bit/16-bit/8-bit), `SPBR`,
//!   `SPDCR`, `SPCKD`, `SSLND`, `SPND`, `SPCR2`, and `SPCMD0` (`0x10`, reset
//!   `0x070D`).
//! - Fires `ICU` ELC events (`SPI0_RXI`/`TXI`/`IDLE`, `SPI1_RXI`/`TXI`/`IDLE`)
//!   on completed transfers and supports host TX drain / RX injection.

use crate::device::ra4m1::icu::{elc, Ra4m1IcuState};
use crate::device::ra4m1::merge_byte;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const SPI_SIZE: u32 = 0x100;

/// Renesas RA4M1 `SPI0` / `SPI1` controller.
#[derive(Debug)]
pub struct Ra4m1Spi {
    ranges: [Region; 1],
    base: u32,
    idx: u8,
    name: &'static str,
    icu: Arc<Mutex<Ra4m1IcuState>>,
    spcr: u8,
    sslp: u8,
    sppcr: u8,
    spsr: u8,
    spdr_tx: u32,
    spdr_rx: u32,
    spbr: u8,
    spdcr: u8,
    spckd: u8,
    sslnd: u8,
    spnd: u8,
    spcr2: u8,
    spcmd0: u16,
    tx_log: VecDeque<u8>,
    rx_queue: VecDeque<u32>,
}

impl Ra4m1Spi {
    /// Mount `SPI0` (`idx=0`, `0x4007_2000`) or `SPI1` (`idx=1`, `0x4007_2100`).
    #[must_use]
    pub fn new(idx: u8, icu: Arc<Mutex<Ra4m1IcuState>>) -> Self {
        let (base, name) = if idx == 0 {
            (0x4007_2000u32, "spi0")
        } else {
            (0x4007_2100u32, "spi1")
        };
        Self {
            ranges: [Region::new(base, SPI_SIZE)],
            base,
            idx,
            name,
            icu,
            spcr: 0x00,
            sslp: 0x00,
            sppcr: 0x00,
            spsr: 0x20, // SPTEF=1
            spdr_tx: 0,
            spdr_rx: 0,
            spbr: 0xFF,
            spdcr: 0x00,
            spckd: 0x00,
            sslnd: 0x00,
            spnd: 0x00,
            spcr2: 0x00,
            spcmd0: 0x070D,
            tx_log: VecDeque::new(),
            rx_queue: VecDeque::new(),
        }
    }

    fn raise_icu(&self, rxi: bool, txi: bool, idle: bool) {
        let mut icu = self.icu.lock().unwrap_or_else(|e| e.into_inner());
        let (ev_rxi, ev_txi, ev_idle) = if self.idx == 0 {
            (elc::SPI0_RXI, elc::SPI0_TXI, elc::SPI0_IDLE)
        } else {
            (elc::SPI1_RXI, elc::SPI1_TXI, elc::SPI1_IDLE)
        };
        if rxi {
            icu.raise_event(ev_rxi);
        }
        if txi {
            icu.raise_event(ev_txi);
        }
        if idle {
            icu.raise_event(ev_idle);
        }
    }

    fn complete_transfer(&mut self) {
        if (self.spcr & (1 << 6)) == 0 {
            return; // SPE disabled
        }
        self.tx_log.push_back((self.spdr_tx & 0xFF) as u8);
        let rx_val = if (self.sppcr & (1 << 0)) != 0 {
            // SPLP: inverted loopback
            !self.spdr_tx
        } else if (self.sppcr & (1 << 1)) != 0 {
            // SPLP2: normal loopback
            self.spdr_tx
        } else {
            self.rx_queue.pop_front().unwrap_or(0xFF)
        };
        self.spdr_rx = rx_val;
        self.spsr |= (1 << 7) | (1 << 5); // SPRF=1, SPTEF=1
        self.raise_icu(
            (self.spcr & (1 << 7)) != 0,
            (self.spcr & (1 << 5)) != 0,
            (self.spcr2 & (1 << 2)) != 0,
        );
    }
}

impl Peripheral for Ra4m1Spi {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let val = match off {
            0x00 => self.spcr,
            0x01 => self.sslp,
            0x02 => self.sppcr,
            0x03 => self.spsr,
            0x04..=0x07 => {
                let shift = (off - 0x04) * 8;
                let src = if (self.spdcr & (1 << 4)) != 0 {
                    self.spdr_tx
                } else {
                    self.spdr_rx
                };
                let b = ((src >> shift) & 0xFF) as u8;
                if off == 0x04 {
                    self.spsr &= !(1 << 7); // reading SPDR clears SPRF
                }
                b
            }
            0x0A => self.spbr,
            0x0B => self.spdcr,
            0x0C => self.spckd,
            0x0D => self.sslnd,
            0x0E => self.spnd,
            0x0F => self.spcr2,
            0x10 => (self.spcmd0 & 0xFF) as u8,
            0x11 => ((self.spcmd0 >> 8) & 0xFF) as u8,
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        match off {
            0x00 => {
                let was_en = (self.spcr & (1 << 6)) != 0;
                self.spcr = val;
                if !was_en && (val & (1 << 6)) != 0 {
                    self.spsr |= 1 << 5; // SPTEF=1 on enable
                    if (val & (1 << 5)) != 0 {
                        self.raise_icu(false, true, false);
                    }
                }
            }
            0x01 => self.sslp = val & 0x0F,
            0x02 => self.sppcr = val & 0x33,
            0x03 => {
                // Writing 0 clears error flags (OVRF, MODF, PERF, UDRF)
                self.spsr &= val | 0xA2;
            }
            0x04..=0x07 => {
                let shift = (off - 0x04) * 8;
                self.spdr_tx = merge_byte(self.spdr_tx, val, shift);
                let is_long = (self.spdcr & (1 << 5)) != 0;
                let trigger_off = if is_long { 0x07 } else { 0x04 };
                if off == trigger_off {
                    self.complete_transfer();
                }
            }
            0x0A => self.spbr = val,
            0x0B => self.spdcr = val,
            0x0C => self.spckd = val & 7,
            0x0D => self.sslnd = val & 7,
            0x0E => self.spnd = val & 7,
            0x0F => self.spcr2 = val & 0x1F,
            0x10 => self.spcmd0 = (self.spcmd0 & 0xFF00) | u16::from(val),
            0x11 => self.spcmd0 = (self.spcmd0 & 0x00FF) | (u16::from(val) << 8),
            _ => {}
        }
        Ok(())
    }

    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        if off == 0x04 && (self.spdcr & (1 << 5)) == 0 {
            self.spdr_tx = u32::from(val);
            self.complete_transfer();
            return Ok(());
        }
        let [lo, hi] = val.to_le_bytes();
        self.write(addr, lo)?;
        self.write(addr.wrapping_add(1), hi)
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        if off == 0x04 {
            self.spdr_tx = val;
            self.complete_transfer();
            return Ok(());
        }
        let [b0, b1, b2, b3] = val.to_le_bytes();
        self.write(addr, b0)?;
        self.write(addr.wrapping_add(1), b1)?;
        self.write(addr.wrapping_add(2), b2)?;
        self.write(addr.wrapping_add(3), b3)
    }

    fn reset(&mut self) {
        let icu = self.icu.clone();
        *self = Self::new(self.idx, icu);
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn drain_output(&mut self) -> Vec<u8> {
        self.tx_log.drain(..).collect()
    }

    fn drive_inputs(&mut self, value: u32) {
        self.rx_queue.push_back(value);
    }
}

impl InterruptSource for Ra4m1Spi {}
