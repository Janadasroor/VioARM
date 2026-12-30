//! Renesas RA4M1 `IIC0` (`0x4005_3000`) and `IIC1` (`0x4005_3100`) I2C bus
//! interface models.
//!
//! - Supports `ICCR1` (`ICE`, `IICRST`), `ICCR2` (`BBSY`, `MST`, `TRS`, `SP`,
//!   `RS`, `ST`), `ICMR1..3`, `ICFER`, `ICSER`, `ICIER`, `ICSR1`, `ICSR2`
//!   (`TDRE`, `TEND`, `RDRF`, `NACKF`, `STOP`, `START`), `SARL0..2`/`SARU0..2`,
//!   `ICBRL`/`ICBRH`, `ICDRT`, and `ICDRR`.
//! - Models full master START -> address -> TX/RX -> STOP transactions and
//!   routes `RXI`/`TXI`/`TEI`/`ERI` events through `ICU` (`IELSR0..31`).

use crate::device::ra4m1::icu::{elc, Ra4m1IcuState};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const IIC_SIZE: u32 = 0x100;

/// Renesas RA4M1 `IIC0` / `IIC1` I2C controller.
#[derive(Debug)]
pub struct Ra4m1Iic {
    ranges: [Region; 1],
    base: u32,
    idx: u8,
    name: &'static str,
    icu: Arc<Mutex<Ra4m1IcuState>>,
    iccr1: u8,
    iccr2: u8,
    icmr1: u8,
    icmr2: u8,
    icmr3: u8,
    icfer: u8,
    icser: u8,
    icier: u8,
    icsr1: u8,
    icsr2: u8,
    sarl: [u8; 3],
    saru: [u8; 3],
    icbrl: u8,
    icbrh: u8,
    icdrt: u8,
    icdrr: u8,
    awaiting_addr: bool,
    tx_log: VecDeque<u8>,
    rx_queue: VecDeque<u8>,
}

impl Ra4m1Iic {
    /// Mount `IIC0` (`idx=0`, `0x4005_3000`) or `IIC1` (`idx=1`, `0x4005_3100`).
    #[must_use]
    pub fn new(idx: u8, icu: Arc<Mutex<Ra4m1IcuState>>) -> Self {
        let (base, name) = if idx == 0 {
            (0x4005_3000u32, "iic0")
        } else {
            (0x4005_3100u32, "iic1")
        };
        Self {
            ranges: [Region::new(base, IIC_SIZE)],
            base,
            idx,
            name,
            icu,
            iccr1: 0x1F,
            iccr2: 0x00,
            icmr1: 0x08,
            icmr2: 0x06,
            icmr3: 0x00,
            icfer: 0x72,
            icser: 0x09,
            icier: 0x00,
            icsr1: 0x00,
            icsr2: 0x00,
            sarl: [0; 3],
            saru: [0; 3],
            icbrl: 0xFF,
            icbrh: 0xFF,
            icdrt: 0xFF,
            icdrr: 0x00,
            awaiting_addr: false,
            tx_log: VecDeque::new(),
            rx_queue: VecDeque::new(),
        }
    }

    fn raise_ev(&self, ev_rxi: bool, ev_txi: bool, ev_tei: bool, ev_eri: bool) {
        let mut icu = self.icu.lock().unwrap_or_else(|e| e.into_inner());
        let (rxi, txi, tei, eri) = if self.idx == 0 {
            (elc::IIC0_RXI, elc::IIC0_TXI, elc::IIC0_TEI, elc::IIC0_ERI)
        } else {
            (elc::IIC1_RXI, elc::IIC1_TXI, elc::IIC1_TEI, elc::IIC1_ERI)
        };
        if ev_rxi && (self.icier & (1 << 5)) != 0 {
            icu.raise_event(rxi);
        }
        if ev_txi && (self.icier & (1 << 7)) != 0 {
            icu.raise_event(txi);
        }
        if ev_tei && (self.icier & (1 << 6)) != 0 {
            icu.raise_event(tei);
        }
        if ev_eri && (self.icier & 0x1F) != 0 {
            icu.raise_event(eri);
        }
    }
}

impl Peripheral for Ra4m1Iic {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let val = match off {
            0x00 => self.iccr1,
            0x01 => self.iccr2,
            0x02 => self.icmr1,
            0x03 => self.icmr2,
            0x04 => self.icmr3,
            0x05 => self.icfer,
            0x06 => self.icser,
            0x07 => self.icier,
            0x08 => self.icsr1,
            0x09 => self.icsr2,
            0x0A | 0x0C | 0x0E => self.sarl[((off - 0x0A) / 2) as usize],
            0x0B | 0x0D | 0x0F => self.saru[((off - 0x0B) / 2) as usize],
            0x10 => self.icbrl,
            0x11 => self.icbrh,
            0x12 => self.icdrt,
            0x13 => {
                // Reading ICDRR pops next queued RX byte (if any) and clears/updates RDRF
                let out = self.icdrr;
                if let Some(next) = self.rx_queue.pop_front() {
                    self.icdrr = next;
                    self.icsr2 |= 1 << 5; // RDRF
                    self.raise_ev(true, false, false, false);
                } else {
                    self.icsr2 &= !(1 << 5);
                }
                out
            }
            _ => 0,
        };
        Ok(val)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        match off {
            0x00 => {
                self.iccr1 = (val & 0xC0) | 0x1F;
                if (val & (1 << 6)) != 0 {
                    // IICRST resets internal state
                    self.iccr2 = 0;
                    self.icsr1 = 0;
                    self.icsr2 = 0;
                    self.awaiting_addr = false;
                }
            }
            0x01 => {
                if (self.iccr1 & (1 << 7)) == 0 {
                    return Ok(());
                }
                if (val & (1 << 1)) != 0 || (val & (1 << 2)) != 0 {
                    // ST (START) or RS (RESTART)
                    self.iccr2 = (1 << 7) | (1 << 6) | (1 << 5); // BBSY | MST | TRS
                    self.icsr2 |= (1 << 7) | (1 << 2); // TDRE | START
                    self.awaiting_addr = true;
                    self.raise_ev(false, true, false, true);
                } else if (val & (1 << 3)) != 0 {
                    // SP (STOP)
                    self.iccr2 &= !((1 << 7) | (1 << 6) | (1 << 5));
                    self.icsr2 &= !((1 << 7) | (1 << 6));
                    self.icsr2 |= 1 << 3; // STOP
                    self.awaiting_addr = false;
                    self.raise_ev(false, false, false, true);
                }
            }
            0x02 => self.icmr1 = val,
            0x03 => self.icmr2 = val,
            0x04 => self.icmr3 = val,
            0x05 => self.icfer = val,
            0x06 => self.icser = val,
            0x07 => self.icier = val,
            0x08 => self.icsr1 &= val,
            0x09 => {
                // Writing 0 clears status flags (START, STOP, NACKF, AL, TMO)
                self.icsr2 &= val | 0xE0;
            }
            0x0A | 0x0C | 0x0E => self.sarl[((off - 0x0A) / 2) as usize] = val,
            0x0B | 0x0D | 0x0F => self.saru[((off - 0x0B) / 2) as usize] = val & 7,
            0x10 => self.icbrl = val | 0xE0,
            0x11 => self.icbrh = val | 0xE0,
            0x12 => {
                self.icdrt = val;
                self.tx_log.push_back(val);
                if self.awaiting_addr {
                    self.awaiting_addr = false;
                    if (val & 1) != 0 {
                        // Master Receive mode: clear TRS, stage first RX byte
                        self.iccr2 &= !(1 << 5);
                        self.icsr2 &= !((1 << 7) | (1 << 6));
                        self.icdrr = self.rx_queue.pop_front().unwrap_or(0xFF);
                        self.icsr2 |= 1 << 5; // RDRF
                        self.raise_ev(true, false, false, false);
                    } else {
                        // Master Transmit mode: ACK received, TDRE + TEND set
                        self.icsr2 |= (1 << 7) | (1 << 6);
                        self.raise_ev(false, true, true, false);
                    }
                } else {
                    // Data byte transmitted
                    self.icsr2 |= (1 << 7) | (1 << 6); // TDRE | TEND
                    self.raise_ev(false, true, true, false);
                }
            }
            _ => {}
        }
        Ok(())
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
        self.rx_queue.push_back((value & 0xFF) as u8);
    }
}

impl InterruptSource for Ra4m1Iic {}
