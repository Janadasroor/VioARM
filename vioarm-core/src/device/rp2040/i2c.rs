//! RP2040 `I2C0` and `I2C1` (Synopsys DesignWare `DW_apb_i2c`).
//!
//! - `I2C0` (`0x4004_4000`, IRQ 23 `I2C0_IRQ`)
//! - `I2C1` (`0x4004_8000`, IRQ 24 `I2C1_IRQ`)
//!
//! Supports master TX/RX via `IC_DATA_CMD` (`CMD` bit 8, `STOP` bit 9,
//! `RESTART` bit 10), 16-entry RX FIFO, host TX capture (`drain_output()`)
//! and RX byte injection (`drive_inputs()`), `IC_STATUS` (`TFNF`/`TFE`/
//! `RFNE`/`RFF`), `IC_RXFLR`/`IC_TXFLR`, `IC_ENABLE_STATUS`, and read-to-clear
//! interrupt registers (`IC_CLR_INTR`, `IC_CLR_STOP_DET`, `IC_CLR_START_DET`,
//! `IC_CLR_ACTIVITY`, etc.).

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;

const IC_DATA_CMD: u32 = 0x10;
const IC_INTR_STAT: u32 = 0x2C;
const IC_INTR_MASK: u32 = 0x30;
const IC_RAW_INTR_STAT: u32 = 0x34;
const IC_RX_TL: u32 = 0x38;
const IC_CLR_INTR: u32 = 0x40;
const IC_CLR_RX_UNDER: u32 = 0x44;
const IC_CLR_RX_OVER: u32 = 0x48;
const IC_CLR_TX_OVER: u32 = 0x4C;
const IC_CLR_RD_REQ: u32 = 0x50;
const IC_CLR_TX_ABRT: u32 = 0x54;
const IC_CLR_RX_DONE: u32 = 0x58;
const IC_CLR_ACTIVITY: u32 = 0x5C;
const IC_CLR_STOP_DET: u32 = 0x60;
const IC_CLR_START_DET: u32 = 0x64;
const IC_CLR_GEN_CALL: u32 = 0x68;
const IC_ENABLE: u32 = 0x6C;
const IC_STATUS: u32 = 0x70;
const IC_TXFLR: u32 = 0x74;
const IC_RXFLR: u32 = 0x78;
const IC_ENABLE_STATUS: u32 = 0x9C;
const IC_CLR_RESTART_DET: u32 = 0xA8;

const CMD_READ: u32 = 1 << 8;
const CMD_STOP: u32 = 1 << 9;
const CMD_RESTART: u32 = 1 << 10;

const ST_TFNF: u32 = 1 << 1;
const ST_TFE: u32 = 1 << 2;
const ST_RFNE: u32 = 1 << 3;
const ST_RFF: u32 = 1 << 4;

const INT_RX_UNDER: u32 = 1 << 0;
const INT_RX_OVER: u32 = 1 << 1;
const INT_RX_FULL: u32 = 1 << 2;
const INT_TX_OVER: u32 = 1 << 3;
const INT_TX_EMPTY: u32 = 1 << 4;
const INT_RD_REQ: u32 = 1 << 5;
const INT_TX_ABRT: u32 = 1 << 6;
const INT_RX_DONE: u32 = 1 << 7;
const INT_ACTIVITY: u32 = 1 << 8;
const INT_STOP_DET: u32 = 1 << 9;
const INT_START_DET: u32 = 1 << 10;
const INT_GEN_CALL: u32 = 1 << 11;
const INT_RESTART_DET: u32 = 1 << 12;

const FIFO_CAP: usize = 16;

/// RP2040 DesignWare I2C controller (`I2C0` or `I2C1`).
#[derive(Debug)]
pub struct DwI2c {
    inner: AtomicRegisterFile<DwI2cBehavior>,
    name: &'static str,
    latched_rx: u8,
}

#[derive(Debug, Default)]
struct DwI2cBehavior {
    tx_buf: Vec<u8>,
    rx_fifo: VecDeque<u8>,
    host_rx: VecDeque<u8>,
    latched_ris: u32,
    pending_cmd_lo: u8,
    last_popped: u8,
}

impl DwI2cBehavior {
    fn raw_intr(&self, enable: u32, rx_tl: u32) -> u32 {
        let mut raw = self.latched_ris;
        if (enable & 1) != 0 {
            raw |= INT_TX_EMPTY;
        }
        if self.rx_fifo.len() > (rx_tl as usize) {
            raw |= INT_RX_FULL;
        }
        raw
    }
}

impl Behavior for DwI2cBehavior {
    fn needs_tick() -> bool {
        false
    }

    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        if offset == IC_DATA_CMD {
            if shift == 0 {
                self.pending_cmd_lo = val;
            } else if shift == 8 && (view.get(IC_ENABLE) & 1) != 0 {
                let cmd = u32::from(self.pending_cmd_lo) | (u32::from(val) << 8);
                self.latched_ris |= INT_ACTIVITY | INT_START_DET;
                if (cmd & CMD_READ) != 0 {
                    let byte = self.host_rx.pop_front().unwrap_or(0);
                    if self.rx_fifo.len() < FIFO_CAP {
                        self.rx_fifo.push_back(byte);
                    } else {
                        self.latched_ris |= INT_RX_OVER;
                    }
                } else {
                    self.tx_buf.push(self.pending_cmd_lo);
                }
                if (cmd & CMD_RESTART) != 0 {
                    self.latched_ris |= INT_RESTART_DET;
                }
                if (cmd & CMD_STOP) != 0 {
                    self.latched_ris |= INT_STOP_DET;
                }
            }
            return view.merged(offset, val, shift);
        }
        view.merged(offset, val, shift)
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            IC_DATA_CMD => {
                if let Some(byte) = self.rx_fifo.pop_front() {
                    self.last_popped = byte;
                    u32::from(byte)
                } else {
                    self.last_popped = 0;
                    self.latched_ris |= INT_RX_UNDER;
                    0
                }
            }
            IC_RAW_INTR_STAT => self.raw_intr(view.get(IC_ENABLE), view.get(IC_RX_TL)),
            IC_INTR_STAT => {
                self.raw_intr(view.get(IC_ENABLE), view.get(IC_RX_TL)) & view.get(IC_INTR_MASK)
            }
            IC_CLR_INTR => {
                self.latched_ris = 0;
                0
            }
            IC_CLR_RX_UNDER => {
                self.latched_ris &= !INT_RX_UNDER;
                0
            }
            IC_CLR_RX_OVER => {
                self.latched_ris &= !INT_RX_OVER;
                0
            }
            IC_CLR_TX_OVER => {
                self.latched_ris &= !INT_TX_OVER;
                0
            }
            IC_CLR_RD_REQ => {
                self.latched_ris &= !INT_RD_REQ;
                0
            }
            IC_CLR_TX_ABRT => {
                self.latched_ris &= !INT_TX_ABRT;
                0
            }
            IC_CLR_RX_DONE => {
                self.latched_ris &= !INT_RX_DONE;
                0
            }
            IC_CLR_ACTIVITY => {
                self.latched_ris &= !INT_ACTIVITY;
                0
            }
            IC_CLR_STOP_DET => {
                self.latched_ris &= !INT_STOP_DET;
                0
            }
            IC_CLR_START_DET => {
                self.latched_ris &= !INT_START_DET;
                0
            }
            IC_CLR_GEN_CALL => {
                self.latched_ris &= !INT_GEN_CALL;
                0
            }
            IC_CLR_RESTART_DET => {
                self.latched_ris &= !INT_RESTART_DET;
                0
            }
            IC_STATUS => {
                let mut st = ST_TFNF | ST_TFE;
                if !self.rx_fifo.is_empty() {
                    st |= ST_RFNE;
                }
                if self.rx_fifo.len() >= FIFO_CAP {
                    st |= ST_RFF;
                }
                st
            }
            IC_TXFLR => 0,
            IC_RXFLR => self.rx_fifo.len() as u32,
            IC_ENABLE_STATUS => view.get(IC_ENABLE) & 1,
            _ => value,
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let stat = self.raw_intr(view.get(IC_ENABLE), view.get(IC_RX_TL)) & view.get(IC_INTR_MASK);
        u32::from(stat != 0)
    }

    fn reset(&mut self) {
        self.tx_buf.clear();
        self.rx_fifo.clear();
        self.host_rx.clear();
        self.latched_ris = 0;
        self.pending_cmd_lo = 0;
        self.last_popped = 0;
    }

    fn drive_inputs(&mut self, _view: &mut Registers<&mut [u32]>, value: u32) {
        self.host_rx.push_back((value & 0xFF) as u8);
    }

    fn drain_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.tx_buf)
    }
}

impl DwI2c {
    /// Mount `I2C0` or `I2C1` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(svd_name: &'static str) -> Self {
        let def = D::peripheral(svd_name).expect("RP2040 I2C missing in SVD");
        let name = if svd_name == "I2C0" { "i2c0" } else { "i2c1" };
        let is_rp2350 = D::peripheral("PIO2").is_some();
        let fallback_irq = match (is_rp2350, svd_name) {
            (false, "I2C0") => Some(16 + 23),
            (false, "I2C1") => Some(16 + 24),
            (true, "I2C0") => Some(16 + 36),
            (true, "I2C1") => Some(16 + 37),
            _ => None,
        };
        let exc = def.irqs.first().map(|irq| 16 + irq.number).or(fallback_irq);
        Self {
            inner: AtomicRegisterFile::new(def, DwI2cBehavior::default()).with_exception(exc),
            name,
            latched_rx: 0,
        }
    }
}

impl Peripheral for DwI2c {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = (addr.wrapping_sub(self.inner.inner().def().base)) & 0x0FFF;
        if (IC_DATA_CMD..IC_DATA_CMD + 4).contains(&off) {
            let lane = off - IC_DATA_CMD;
            if lane == 0 {
                let lo = self.inner.read(addr)?;
                self.latched_rx = self.inner.inner().behavior().last_popped;
                return Ok(lo);
            }
            return Ok(0);
        }
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
        self.latched_rx = 0;
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn drain_output(&mut self) -> Vec<u8> {
        self.inner.drain_output()
    }

    fn drive_inputs(&mut self, value: u32) {
        self.inner.drive_inputs(value);
    }
}

impl InterruptSource for DwI2c {
    fn exception_number(&self) -> Option<u8> {
        self.inner.exception_number()
    }
    fn pending(&self) -> u32 {
        self.inner.pending()
    }
    fn acknowledge(&mut self, lines: u32) {
        self.inner.acknowledge(lines);
    }
}
