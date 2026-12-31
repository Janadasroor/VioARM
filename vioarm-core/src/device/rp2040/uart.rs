//! RP2040 `UART0` and `UART1` (ARM PrimeCell PL011).
//!
//! - `UART0` (`0x4003_4000`, IRQ 20 `UART0_IRQ`)
//! - `UART1` (`0x4003_8000`, IRQ 21 `UART1_IRQ`)
//!
//! Supports TX byte capture (`drain_output()`), RX FIFO injection
//! (`drive_inputs()`), `UARTFR` flags (`TXFE`/`RXFE`/`RXFF`/`BUSY`),
//! `UARTIMSC`/`UARTRIS`/`UARTMIS`/`UARTICR` W1C interrupts, and PL011 ID
//! registers.

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;

const UARTDR: u32 = 0x00;
const UARTRSR: u32 = 0x04;
const UARTFR: u32 = 0x18;
const UARTCR: u32 = 0x30;
const UARTIMSC: u32 = 0x38;
const UARTRIS: u32 = 0x3C;
const UARTMIS: u32 = 0x40;
const UARTICR: u32 = 0x44;

const FR_RXFE: u32 = 1 << 4;
const FR_RXFF: u32 = 1 << 6;
const FR_TXFE: u32 = 1 << 7;

const INT_RX: u32 = 1 << 4;
const INT_TX: u32 = 1 << 5;
const RX_FIFO_CAP: usize = 32;

/// RP2040 PL011 UART (`UART0` or `UART1`).
#[derive(Debug)]
pub struct Pl011Uart {
    inner: AtomicRegisterFile<Pl011Behavior>,
    name: &'static str,
}

#[derive(Debug, Default)]
struct Pl011Behavior {
    tx_buf: Vec<u8>,
    rx_fifo: VecDeque<u8>,
    ris: u32,
}

impl Pl011Behavior {
    fn update_rx_ris(&mut self) {
        if !self.rx_fifo.is_empty() {
            self.ris |= INT_RX;
        } else {
            self.ris &= !INT_RX;
        }
    }
}

impl Behavior for Pl011Behavior {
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
        match offset {
            UARTDR => {
                if shift == 0 {
                    self.tx_buf.push(val);
                    self.ris |= INT_TX;
                    // PL011 UARTCR.LBE (bit 7): internal loopback into RX FIFO.
                    if (view.get(UARTCR) & (1 << 7)) != 0 && self.rx_fifo.len() < RX_FIFO_CAP {
                        self.rx_fifo.push_back(val);
                        self.update_rx_ris();
                    }
                }
                u32::from(val)
            }
            UARTRSR => 0, // Writing any value clears receive error flags
            UARTICR => {
                let clear = u32::from(val) << shift;
                self.ris &= !clear;
                0
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            UARTDR => {
                let byte = self.rx_fifo.pop_front().unwrap_or(0);
                self.update_rx_ris();
                u32::from(byte)
            }
            UARTFR => {
                let mut fr = FR_TXFE;
                if self.rx_fifo.is_empty() {
                    fr |= FR_RXFE;
                }
                if self.rx_fifo.len() >= RX_FIFO_CAP {
                    fr |= FR_RXFF;
                }
                fr
            }
            UARTRIS => self.ris,
            UARTMIS => self.ris & view.get(UARTIMSC),
            _ => value,
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        u32::from((self.ris & view.get(UARTIMSC)) != 0)
    }

    fn reset(&mut self) {
        self.tx_buf.clear();
        self.rx_fifo.clear();
        self.ris = 0;
    }

    fn drive_inputs(&mut self, _view: &mut Registers<&mut [u32]>, value: u32) {
        if self.rx_fifo.len() < RX_FIFO_CAP {
            self.rx_fifo.push_back((value & 0xFF) as u8);
            self.update_rx_ris();
        }
    }

    fn drain_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.tx_buf)
    }
}

impl Pl011Uart {
    /// Mount `UART0` or `UART1` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(svd_name: &'static str) -> Self {
        let def = D::peripheral(svd_name).expect("RP2040 UART missing in SVD");
        let name = if svd_name == "UART0" {
            "uart0"
        } else {
            "uart1"
        };
        let is_rp2350 = D::peripheral("PIO2").is_some();
        let fallback_irq = match (is_rp2350, svd_name) {
            (false, "UART0") => Some(16 + 20),
            (false, "UART1") => Some(16 + 21),
            (true, "UART0") => Some(16 + 33),
            (true, "UART1") => Some(16 + 34),
            _ => None,
        };
        let exc = def.irqs.first().map(|irq| 16 + irq.number).or(fallback_irq);
        Self {
            inner: AtomicRegisterFile::new(def, Pl011Behavior::default())
                .with_w1c_offsets(&[UARTICR])
                .with_exception(exc),
            name,
        }
    }
}

impl Peripheral for Pl011Uart {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }
    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = (addr.wrapping_sub(self.inner.inner().def().base)) & 0x0FFF;
        if (UARTDR + 1..UARTDR + 4).contains(&off) {
            // Upper bytes of UARTDR are 0 (no error flags); avoid popping RX FIFO again on LDR.
            return Ok(0);
        }
        self.inner.read(addr)
    }
    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }
    fn reset(&mut self) {
        self.inner.reset();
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

impl InterruptSource for Pl011Uart {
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
