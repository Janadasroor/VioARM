//! RP2040 `SPI0` and `SPI1` (ARM PrimeCell PL022 SSP).
//!
//! - `SPI0` (`0x4003_C000`, IRQ 18 `SPI0_IRQ`)
//! - `SPI1` (`0x4004_0000`, IRQ 19 `SPI1_IRQ`)
//!
//! Supports 8-entry 16-bit RX FIFO, `SSPCR1.LBM` internal loopback, host RX
//! stimulus (`drive_inputs()`) and TX capture (`drain_output()`), `SSPSR`
//! (`TFE`/`TNF`/`RNE`/`RFF`/`BSY`), and `SSPIMSC`/`SSPRIS`/`SSPMIS`/`SSPICR`
//! interrupt generation.

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;

const SSPCR1: u32 = 0x04;
const SSPDR: u32 = 0x08;
const SSPSR: u32 = 0x0C;
const SSPIMSC: u32 = 0x14;
const SSPRIS: u32 = 0x18;
const SSPMIS: u32 = 0x1C;
const SSPICR: u32 = 0x20;

const CR1_LBM: u32 = 1 << 0;
const CR1_SSE: u32 = 1 << 1;

const SR_TFE: u32 = 1 << 0;
const SR_TNF: u32 = 1 << 1;
const SR_RNE: u32 = 1 << 2;
const SR_RFF: u32 = 1 << 3;

const INT_ROR: u32 = 1 << 0;
const INT_RT: u32 = 1 << 1;
const INT_RX: u32 = 1 << 2;
const INT_TX: u32 = 1 << 3;

const FIFO_CAP: usize = 8;

/// RP2040 PL022 SPI controller (`SPI0` or `SPI1`).
#[derive(Debug)]
pub struct Pl022Spi {
    inner: AtomicRegisterFile<Pl022Behavior>,
    name: &'static str,
    latched_dr: u16,
}

#[derive(Debug, Default)]
struct Pl022Behavior {
    tx_buf: Vec<u8>,
    rx_fifo: VecDeque<u16>,
    host_rx: VecDeque<u16>,
    latched_ris: u32,
    pending_tx_lo: u8,
    last_popped: u16,
}

impl Pl022Behavior {
    fn effective_ris(&self) -> u32 {
        let mut ris = (self.latched_ris & (INT_ROR | INT_RT)) | INT_TX;
        if !self.rx_fifo.is_empty() {
            ris |= INT_RX;
        }
        ris
    }

    fn push_rx(&mut self, word: u16) {
        if self.rx_fifo.len() < FIFO_CAP {
            self.rx_fifo.push_back(word);
        } else {
            self.latched_ris |= INT_ROR;
        }
    }
}

impl Behavior for Pl022Behavior {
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
            SSPDR => {
                if shift == 0 {
                    self.pending_tx_lo = val;
                    let cr1 = view.get(SSPCR1);
                    if (cr1 & CR1_SSE) != 0 {
                        // In 8-bit mode (or byte write), transmit immediately on lane 0.
                        let dss = view.get(0x00) & 0x0F;
                        if dss <= 7 {
                            self.tx_buf.push(val);
                            let rx = if (cr1 & CR1_LBM) != 0 {
                                u16::from(val)
                            } else {
                                self.host_rx.pop_front().unwrap_or(0xFF)
                            };
                            self.push_rx(rx);
                        }
                    }
                } else if shift == 8 {
                    let cr1 = view.get(SSPCR1);
                    let dss = view.get(0x00) & 0x0F;
                    if (cr1 & CR1_SSE) != 0 && dss > 7 {
                        let word = u16::from(self.pending_tx_lo) | (u16::from(val) << 8);
                        self.tx_buf.push(self.pending_tx_lo);
                        self.tx_buf.push(val);
                        let rx = if (cr1 & CR1_LBM) != 0 {
                            word
                        } else {
                            self.host_rx.pop_front().unwrap_or(0xFFFF)
                        };
                        self.push_rx(rx);
                    }
                }
                view.merged(offset, val, shift)
            }
            SSPICR => {
                let clear = u32::from(val) << shift;
                self.latched_ris &= !(clear & (INT_ROR | INT_RT));
                0
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            SSPDR => {
                let word = self.rx_fifo.pop_front().unwrap_or(0);
                self.last_popped = word;
                u32::from(word)
            }
            SSPSR => {
                let mut sr = SR_TFE | SR_TNF;
                if !self.rx_fifo.is_empty() {
                    sr |= SR_RNE;
                }
                if self.rx_fifo.len() >= FIFO_CAP {
                    sr |= SR_RFF;
                }
                sr
            }
            SSPRIS => self.effective_ris(),
            SSPMIS => self.effective_ris() & view.get(SSPIMSC),
            _ => value,
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        u32::from((self.effective_ris() & view.get(SSPIMSC)) != 0)
    }

    fn reset(&mut self) {
        self.tx_buf.clear();
        self.rx_fifo.clear();
        self.host_rx.clear();
        self.latched_ris = 0;
        self.pending_tx_lo = 0;
        self.last_popped = 0;
    }

    fn drive_inputs(&mut self, _view: &mut Registers<&mut [u32]>, value: u32) {
        self.host_rx.push_back((value & 0xFFFF) as u16);
    }

    fn drain_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.tx_buf)
    }
}

impl Pl022Spi {
    /// Mount `SPI0` or `SPI1` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(svd_name: &'static str) -> Self {
        let def = D::peripheral(svd_name).expect("RP2040 SPI missing in SVD");
        let name = if svd_name == "SPI0" { "spi0" } else { "spi1" };
        let is_rp2350 = D::peripheral("PIO2").is_some();
        let fallback_irq = match (is_rp2350, svd_name) {
            (false, "SPI0") => Some(16 + 18),
            (false, "SPI1") => Some(16 + 19),
            (true, "SPI0") => Some(16 + 31),
            (true, "SPI1") => Some(16 + 32),
            _ => None,
        };
        let exc = def.irqs.first().map(|irq| 16 + irq.number).or(fallback_irq);
        Self {
            inner: AtomicRegisterFile::new(def, Pl022Behavior::default())
                .with_w1c_offsets(&[SSPICR])
                .with_exception(exc),
            name,
            latched_dr: 0,
        }
    }
}

impl Peripheral for Pl022Spi {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = (addr.wrapping_sub(self.inner.inner().def().base)) & 0x0FFF;
        if (SSPDR..SSPDR + 4).contains(&off) {
            let lane = off - SSPDR;
            if lane == 0 {
                let lo = self.inner.read(addr)?;
                self.latched_dr = self.inner.inner().behavior().last_popped;
                return Ok(lo);
            }
            return Ok(((u32::from(self.latched_dr) >> (lane * 8)) & 0xFF) as u8);
        }
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
        self.latched_dr = 0;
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

impl InterruptSource for Pl022Spi {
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
