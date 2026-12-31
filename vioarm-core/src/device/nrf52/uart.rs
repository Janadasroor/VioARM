//! Nordic nRF52840 `UART0`/`UARTE0` (`0x4000_2000`, IRQ 2) and `UARTE1`
//! (`0x4002_8000`, IRQ 40).
//!
//! Supports both legacy `UART0` byte TX/RX (`TXD` `0x51C`, `RXD` `0x518`,
//! `EVENTS_TXDRDY` `0x11C`, `EVENTS_RXDRDY` `0x108`) and EasyDMA `UARTE`
//! (`TXD.PTR`/`MAXCNT`/`AMOUNT`, `RXD.PTR`/`MAXCNT`/`AMOUNT`, `EVENTS_ENDTX`,
//! `EVENTS_ENDRX`) via `SystemMemory`'s `dma_mailbox`.

use crate::device::nrf52::merge_byte;
use crate::device::stm32::dma::DmaUnit;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const TASKS_STARTRX: u32 = 0x000;
const TASKS_STOPRX: u32 = 0x004;
const TASKS_STARTTX: u32 = 0x008;
const TASKS_STOPTX: u32 = 0x00C;
const EVENTS_RXDRDY: u32 = 0x108;
const EVENTS_ENDRX: u32 = 0x110;
const EVENTS_TXDRDY: u32 = 0x11C;
const EVENTS_ENDTX: u32 = 0x120;
const EVENTS_RXSTARTED: u32 = 0x14C;
const EVENTS_TXSTARTED: u32 = 0x150;
const EVENTS_TXSTOPPED: u32 = 0x158;
const SHORTS: u32 = 0x200;
const INTEN: u32 = 0x300;
const ERRORSRC: u32 = 0x480;
const PSEL_RTS: u32 = 0x508;
const PSEL_TXD: u32 = 0x50C;
const PSEL_CTS: u32 = 0x510;
const PSEL_RXD: u32 = 0x514;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const ENABLE: u32 = 0x500;
const RXD: u32 = 0x518;
const TXD: u32 = 0x51C;
const BAUDRATE: u32 = 0x524;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53C;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54C;
const CONFIG: u32 = 0x56C;

/// Nordic nRF52840 `UART0`/`UARTE0` or `UARTE1`.
#[derive(Debug)]
pub struct Nrf52Uart {
    ranges: [Region; 1],
    base: u32,
    irq: u8,
    name: &'static str,
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    enable: u32,
    baudrate: u32,
    config: u32,
    inten: u32,
    ev_rxdrdy: u32,
    ev_endrx: u32,
    ev_txdrdy: u32,
    ev_endtx: u32,
    ev_rxstarted: u32,
    ev_txstarted: u32,
    ev_txstopped: u32,
    shorts: u32,
    errorsrc: u32,
    psel: [u32; 4],
    rxd_ptr: u32,
    rxd_maxcnt: u32,
    rxd_amount: u32,
    txd_ptr: u32,
    txd_maxcnt: u32,
    txd_amount: u32,
    tx_buf: Vec<u8>,
    rx_fifo: VecDeque<u8>,
    rx_armed: bool,
}

impl Nrf52Uart {
    /// Mount `UART0`/`UARTE0` (`0x4000_2000`, IRQ 2).
    #[must_use]
    pub fn uart0(mailbox: Arc<Mutex<Vec<DmaUnit>>>) -> Self {
        Self::new(0x4000_2000, 2, "uart0", mailbox)
    }

    /// Mount `UARTE1` (`0x4002_8000`, IRQ 40).
    #[must_use]
    pub fn uarte1(mailbox: Arc<Mutex<Vec<DmaUnit>>>) -> Self {
        Self::new(0x4002_8000, 40, "uart1", mailbox)
    }

    fn new(base: u32, irq: u8, name: &'static str, mailbox: Arc<Mutex<Vec<DmaUnit>>>) -> Self {
        Self {
            ranges: [Region::new(base, 0x1000)],
            base,
            irq,
            name,
            mailbox,
            enable: 0,
            baudrate: 0x0400_0000,
            config: 0,
            inten: 0,
            ev_rxdrdy: 0,
            ev_endrx: 0,
            ev_txdrdy: 0,
            ev_endtx: 0,
            ev_rxstarted: 0,
            ev_txstarted: 0,
            ev_txstopped: 0,
            shorts: 0,
            errorsrc: 0,
            psel: [0xFFFF_FFFF; 4],
            rxd_ptr: 0,
            rxd_maxcnt: 0,
            rxd_amount: 0,
            txd_ptr: 0,
            txd_maxcnt: 0,
            txd_amount: 0,
            tx_buf: Vec::new(),
            rx_fifo: VecDeque::new(),
            rx_armed: false,
        }
    }
}

impl Peripheral for Nrf52Uart {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        if reg == RXD {
            if shift == 0 {
                let b = self.rx_fifo.pop_front().unwrap_or(0);
                if self.rx_fifo.is_empty() {
                    self.ev_rxdrdy = 0;
                }
                return Ok(b);
            }
            return Ok(0);
        }
        let word = match reg {
            EVENTS_RXDRDY => self.ev_rxdrdy,
            EVENTS_ENDRX => self.ev_endrx,
            EVENTS_TXDRDY => self.ev_txdrdy,
            EVENTS_ENDTX => self.ev_endtx,
            EVENTS_RXSTARTED => self.ev_rxstarted,
            EVENTS_TXSTARTED => self.ev_txstarted,
            EVENTS_TXSTOPPED => self.ev_txstopped,
            SHORTS => self.shorts,
            INTEN | INTENSET | INTENCLR => self.inten,
            ERRORSRC => self.errorsrc,
            ENABLE => self.enable,
            PSEL_RTS => self.psel[0],
            PSEL_TXD => self.psel[1],
            PSEL_CTS => self.psel[2],
            PSEL_RXD => self.psel[3],
            BAUDRATE => self.baudrate,
            RXD_PTR => self.rxd_ptr,
            RXD_MAXCNT => self.rxd_maxcnt,
            RXD_AMOUNT => self.rxd_amount,
            TXD_PTR => self.txd_ptr,
            TXD_MAXCNT => self.txd_maxcnt,
            TXD_AMOUNT => self.txd_amount,
            CONFIG => self.config,
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            TASKS_STARTTX if shift == 0 && (val & 1) != 0 => {
                // EasyDMA UARTE mode (ENABLE == 8): copy TXD.MAXCNT bytes from SRAM to TXD!
                if self.enable == 8 && self.txd_maxcnt > 0 {
                    let count = self.txd_maxcnt.min(4096);
                    let mut mb = self.mailbox.lock().unwrap();
                    for i in 0..count {
                        mb.push((self.txd_ptr.wrapping_add(i), self.base + TXD, 1));
                    }
                    self.txd_amount = count;
                    self.ev_txstarted = 1;
                    self.ev_endtx = 1;
                }
            }
            TASKS_STOPTX if shift == 0 && (val & 1) != 0 && self.enable != 0 => {
                self.ev_txstopped = 1;
            }
            TASKS_STARTRX if shift == 0 && (val & 1) != 0 => {
                if self.enable == 8 && self.rxd_maxcnt > 0 {
                    self.rxd_amount = 0;
                    self.ev_rxstarted = 1;
                    if !self.rx_fifo.is_empty() {
                        let count = self.rxd_maxcnt.min(self.rx_fifo.len() as u32);
                        let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
                        for i in 0..count {
                            mb.push((self.base + RXD, self.rxd_ptr.wrapping_add(i), 1));
                        }
                        self.rxd_amount = count;
                        self.rx_armed = count < self.rxd_maxcnt;
                        if !self.rx_armed {
                            self.ev_endrx = 1;
                            if (self.shorts & (1 << 5)) != 0 {
                                // ENDRX_STARTRX
                                self.rxd_amount = 0;
                                self.rx_armed = true;
                                self.ev_rxstarted = 1;
                            } else if (self.shorts & (1 << 6)) != 0 {
                                // ENDRX_STOPRX
                                self.rx_armed = false;
                            }
                        }
                    } else {
                        self.rx_armed = true;
                    }
                }
            }
            TASKS_STOPRX if shift == 0 && (val & 1) != 0 => {
                self.rx_armed = false;
            }
            TXD if shift == 0 => {
                self.tx_buf.push(val);
                self.ev_txdrdy = 1;
            }
            EVENTS_RXDRDY => self.ev_rxdrdy = merge_byte(self.ev_rxdrdy, val, shift) & 1,
            EVENTS_ENDRX => self.ev_endrx = merge_byte(self.ev_endrx, val, shift) & 1,
            EVENTS_TXDRDY => self.ev_txdrdy = merge_byte(self.ev_txdrdy, val, shift) & 1,
            EVENTS_ENDTX => self.ev_endtx = merge_byte(self.ev_endtx, val, shift) & 1,
            EVENTS_RXSTARTED => self.ev_rxstarted = merge_byte(self.ev_rxstarted, val, shift) & 1,
            EVENTS_TXSTARTED => self.ev_txstarted = merge_byte(self.ev_txstarted, val, shift) & 1,
            EVENTS_TXSTOPPED => self.ev_txstopped = merge_byte(self.ev_txstopped, val, shift) & 1,
            SHORTS => self.shorts = merge_byte(self.shorts, val, shift) & 0x60,
            INTEN => self.inten = merge_byte(self.inten, val, shift),
            ERRORSRC => self.errorsrc &= !lane,
            PSEL_RTS => self.psel[0] = merge_byte(self.psel[0], val, shift),
            PSEL_TXD => self.psel[1] = merge_byte(self.psel[1], val, shift),
            PSEL_CTS => self.psel[2] = merge_byte(self.psel[2], val, shift),
            PSEL_RXD => self.psel[3] = merge_byte(self.psel[3], val, shift),
            INTENSET => self.inten |= lane,
            INTENCLR => self.inten &= !lane,
            ENABLE => self.enable = merge_byte(self.enable, val, shift),
            BAUDRATE => self.baudrate = merge_byte(self.baudrate, val, shift),
            RXD_PTR => self.rxd_ptr = merge_byte(self.rxd_ptr, val, shift),
            RXD_MAXCNT => self.rxd_maxcnt = merge_byte(self.rxd_maxcnt, val, shift) & 0xFFFF,
            TXD_PTR => self.txd_ptr = merge_byte(self.txd_ptr, val, shift),
            TXD_MAXCNT => self.txd_maxcnt = merge_byte(self.txd_maxcnt, val, shift) & 0xFFFF,
            CONFIG => self.config = merge_byte(self.config, val, shift),
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.enable = 0;
        self.baudrate = 0x0400_0000;
        self.config = 0;
        self.inten = 0;
        self.ev_rxdrdy = 0;
        self.ev_endrx = 0;
        self.ev_txdrdy = 0;
        self.ev_endtx = 0;
        self.ev_rxstarted = 0;
        self.ev_txstarted = 0;
        self.ev_txstopped = 0;
        self.shorts = 0;
        self.errorsrc = 0;
        self.psel = [0xFFFF_FFFF; 4];
        self.rxd_ptr = 0;
        self.rxd_maxcnt = 0;
        self.rxd_amount = 0;
        self.txd_ptr = 0;
        self.txd_maxcnt = 0;
        self.txd_amount = 0;
        self.tx_buf.clear();
        self.rx_fifo.clear();
        self.rx_armed = false;
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn drain_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.tx_buf)
    }

    fn drive_inputs(&mut self, value: u32) {
        self.rx_fifo.push_back((value & 0xFF) as u8);
        self.ev_rxdrdy = 1;
        if self.rx_armed && self.enable == 8 && self.rxd_amount < self.rxd_maxcnt {
            let dst = self.rxd_ptr.wrapping_add(self.rxd_amount);
            let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
            mb.push((self.base + RXD, dst, 1));
            self.rxd_amount += 1;
            if self.rxd_amount >= self.rxd_maxcnt {
                self.rx_armed = false;
                self.ev_endrx = 1;
                if (self.shorts & (1 << 5)) != 0 {
                    // ENDRX_STARTRX
                    self.rxd_amount = 0;
                    self.rx_armed = true;
                    self.ev_rxstarted = 1;
                }
            }
        }
    }
}

impl InterruptSource for Nrf52Uart {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + self.irq)
    }

    fn pending(&self) -> u32 {
        let mut raw = 0u32;
        if self.ev_rxdrdy != 0 {
            raw |= 1 << 2;
        }
        if self.ev_endrx != 0 {
            raw |= 1 << 4;
        }
        if self.ev_txdrdy != 0 {
            raw |= 1 << 7;
        }
        if self.ev_endtx != 0 {
            raw |= 1 << 8;
        }
        if self.ev_rxstarted != 0 {
            raw |= 1 << 19;
        }
        if self.ev_txstarted != 0 {
            raw |= 1 << 20;
        }
        if self.ev_txstopped != 0 {
            raw |= 1 << 22;
        }
        u32::from((raw & self.inten) != 0)
    }
}
