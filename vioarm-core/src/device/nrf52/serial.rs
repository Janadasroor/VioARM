//! Nordic nRF52840 `SPIM0..SPIM3` and `TWIM0..TWIM1` EasyDMA serial controllers.
//!
//! - `0x4000_3000` (IRQ 3): shared `SPIM0` (`ENABLE = 7`) / `TWIM0` (`ENABLE = 6`)
//! - `0x4000_4000` (IRQ 4): shared `SPIM1` (`ENABLE = 7`) / `TWIM1` (`ENABLE = 6`)
//! - `0x4002_3000` (IRQ 35): `SPIM2` (`ENABLE = 7`)
//! - `0x4002_F000` (IRQ 47): `SPIM3` (`ENABLE = 7`)
//!
//! Uses `SystemMemory`'s shared [`DmaUnit`] mailbox for genuine EasyDMA SRAM
//! reads (`TXD.PTR`) and writes (`RXD.PTR`). Host tests can observe TX bytes
//! via `drain_output()` and inject MISO / I2C-slave RX bytes via `drive_inputs()`.

use crate::device::nrf52::merge_byte;
use crate::device::stm32::dma::DmaUnit;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const TASKS_STARTRX: u32 = 0x000;
const TASKS_STARTTX: u32 = 0x008;
const TASKS_START: u32 = 0x010;
const TASKS_STOP: u32 = 0x014;
const EVENTS_STOPPED: u32 = 0x104;
const EVENTS_ENDRX: u32 = 0x110;
const EVENTS_END: u32 = 0x118;
const EVENTS_ENDTX: u32 = 0x120;
const EVENTS_ERROR: u32 = 0x124;
const EVENTS_STARTED_OR_RXSTARTED: u32 = 0x14C;
const EVENTS_TXSTARTED: u32 = 0x150;
const EVENTS_LASTRX: u32 = 0x15C;
const EVENTS_LASTTX: u32 = 0x160;
const SHORTS: u32 = 0x200;
const INTEN: u32 = 0x300;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const ERRORSRC: u32 = 0x4C4;
const ENABLE: u32 = 0x500;
const FREQUENCY: u32 = 0x524;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53C;
const RXD_LIST: u32 = 0x540;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54C;
const TXD_LIST: u32 = 0x550;
const CONFIG: u32 = 0x554;
const ADDRESS: u32 = 0x588;
const ORC: u32 = 0x5C0;

/// Internal EasyDMA sink/source ports (TX capture at `0x700`, RX supply at `0x704`).
const DMA_TX_SINK: u32 = 0x700;
const DMA_RX_SRC: u32 = 0x704;

/// Unified Nordic nRF52840 `SPIM`/`TWIM` EasyDMA peripheral.
#[derive(Debug)]
pub struct Nrf52Serial {
    ranges: [Region; 1],
    base: u32,
    irq: u8,
    name: &'static str,
    allow_twim: bool,
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    enable: u32,
    frequency: u32,
    config: u32,
    address: u32,
    orc: u32,
    shorts: u32,
    inten: u32,
    errorsrc: u32,
    rxd_ptr: u32,
    rxd_maxcnt: u32,
    rxd_amount: u32,
    rxd_list: u32,
    txd_ptr: u32,
    txd_maxcnt: u32,
    txd_amount: u32,
    txd_list: u32,
    psel: [u32; 4],
    iftiming_rxdelay: u32,
    iftiming_csndur: u32,
    csnpol: u32,
    pseldcx: u32,
    dcxcnt: u32,
    ev_stopped: u32,
    ev_endrx: u32,
    ev_end: u32,
    ev_endtx: u32,
    ev_error: u32,
    ev_started_rx: u32,
    ev_txstarted: u32,
    ev_lastrx: u32,
    ev_lasttx: u32,
    tx_buf: Vec<u8>,
    host_rx: VecDeque<u8>,
}

impl Nrf52Serial {
    /// Mount a shared `SPIM`/`TWIM` or standalone `SPIM` instance.
    #[must_use]
    pub fn new(
        base: u32,
        irq: u8,
        name: &'static str,
        allow_twim: bool,
        mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    ) -> Self {
        Self {
            ranges: [Region::new(base, 0x1000)],
            base,
            irq,
            name,
            allow_twim,
            mailbox,
            enable: 0,
            frequency: 0x0400_0000,
            config: 0,
            address: 0,
            orc: 0,
            shorts: 0,
            inten: 0,
            errorsrc: 0,
            rxd_ptr: 0,
            rxd_maxcnt: 0,
            rxd_amount: 0,
            rxd_list: 0,
            txd_ptr: 0,
            txd_maxcnt: 0,
            txd_amount: 0,
            txd_list: 0,
            psel: [0xFFFF_FFFF; 4],
            iftiming_rxdelay: 2,
            iftiming_csndur: 2,
            csnpol: 0,
            pseldcx: 0xFFFF_FFFF,
            dcxcnt: 0,
            ev_stopped: 0,
            ev_endrx: 0,
            ev_end: 0,
            ev_endtx: 0,
            ev_error: 0,
            ev_started_rx: 0,
            ev_txstarted: 0,
            ev_lastrx: 0,
            ev_lasttx: 0,
            tx_buf: Vec::new(),
            host_rx: VecDeque::new(),
        }
    }

    fn run_spim_start(&mut self) {
        if (self.enable & 0xF) != 7 {
            return;
        }
        let tx_n = (self.txd_maxcnt & 0xFFFF).min(4096);
        let rx_n = (self.rxd_maxcnt & 0xFFFF).min(4096);
        let mut mb = self.mailbox.lock().unwrap();
        for i in 0..tx_n {
            mb.push((self.txd_ptr.wrapping_add(i), self.base + DMA_TX_SINK, 1));
        }
        for i in 0..rx_n {
            mb.push((self.base + DMA_RX_SRC, self.rxd_ptr.wrapping_add(i), 1));
        }
        self.txd_amount = tx_n;
        self.rxd_amount = rx_n;
        if (self.txd_list & 3) == 1 {
            self.txd_ptr = self.txd_ptr.wrapping_add(tx_n);
        }
        if (self.rxd_list & 3) == 1 {
            self.rxd_ptr = self.rxd_ptr.wrapping_add(rx_n);
        }
        self.ev_started_rx = 1;
        self.ev_endtx = 1;
        self.ev_endrx = 1;
        self.ev_end = 1;
    }

    fn run_twim_tx(&mut self) {
        if !self.allow_twim || (self.enable & 0xF) != 6 {
            return;
        }
        let tx_n = (self.txd_maxcnt & 0xFFFF).min(4096);
        {
            let mut mb = self.mailbox.lock().unwrap();
            for i in 0..tx_n {
                mb.push((self.txd_ptr.wrapping_add(i), self.base + DMA_TX_SINK, 1));
            }
        }
        self.txd_amount = tx_n;
        if (self.txd_list & 3) == 1 {
            self.txd_ptr = self.txd_ptr.wrapping_add(tx_n);
        }
        self.ev_txstarted = 1;
        self.ev_lasttx = 1;
        if (self.shorts & (1 << 9)) != 0 {
            // LASTTX_STOP
            self.ev_stopped = 1;
        } else if (self.shorts & (1 << 7)) != 0 {
            // LASTTX_STARTRX
            self.run_twim_rx();
        }
    }

    fn run_twim_rx(&mut self) {
        if !self.allow_twim || (self.enable & 0xF) != 6 {
            return;
        }
        let rx_n = (self.rxd_maxcnt & 0xFFFF).min(4096);
        {
            let mut mb = self.mailbox.lock().unwrap();
            for i in 0..rx_n {
                mb.push((self.base + DMA_RX_SRC, self.rxd_ptr.wrapping_add(i), 1));
            }
        }
        self.rxd_amount = rx_n;
        if (self.rxd_list & 3) == 1 {
            self.rxd_ptr = self.rxd_ptr.wrapping_add(rx_n);
        }
        self.ev_started_rx = 1;
        self.ev_lastrx = 1;
        if (self.shorts & (1 << 12)) != 0 {
            // LASTRX_STOP
            self.ev_stopped = 1;
        }
    }
}

impl Peripheral for Nrf52Serial {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        if off == DMA_RX_SRC {
            let fallback = if (self.enable & 0xF) == 7 {
                (self.orc & 0xFF) as u8
            } else {
                0
            };
            return Ok(self.host_rx.pop_front().unwrap_or(fallback));
        }
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            EVENTS_STOPPED => self.ev_stopped,
            EVENTS_ENDRX => self.ev_endrx,
            EVENTS_END => self.ev_end,
            EVENTS_ENDTX => self.ev_endtx,
            EVENTS_ERROR => self.ev_error,
            EVENTS_STARTED_OR_RXSTARTED => self.ev_started_rx,
            EVENTS_TXSTARTED => self.ev_txstarted,
            EVENTS_LASTRX => self.ev_lastrx,
            EVENTS_LASTTX => self.ev_lasttx,
            SHORTS => self.shorts,
            INTEN | INTENSET | INTENCLR => self.inten,
            ERRORSRC => self.errorsrc,
            ENABLE => self.enable,
            0x508 => self.psel[0],
            0x50C => self.psel[1],
            0x510 => self.psel[2],
            0x514 => self.psel[3],
            FREQUENCY => self.frequency,
            RXD_PTR => self.rxd_ptr,
            RXD_MAXCNT => self.rxd_maxcnt,
            RXD_AMOUNT => self.rxd_amount,
            RXD_LIST => self.rxd_list,
            TXD_PTR => self.txd_ptr,
            TXD_MAXCNT => self.txd_maxcnt,
            TXD_AMOUNT => self.txd_amount,
            TXD_LIST => self.txd_list,
            CONFIG => self.config,
            0x560 => self.iftiming_rxdelay,
            0x564 => self.iftiming_csndur,
            0x568 => self.csnpol,
            0x56C => self.pseldcx,
            0x570 => self.dcxcnt,
            ADDRESS => self.address,
            ORC => self.orc,
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        if off == DMA_TX_SINK {
            self.tx_buf.push(val);
            return Ok(());
        }
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            TASKS_STARTRX if shift == 0 && (val & 1) != 0 => self.run_twim_rx(),
            TASKS_STARTTX if shift == 0 && (val & 1) != 0 => self.run_twim_tx(),
            TASKS_START if shift == 0 && (val & 1) != 0 => self.run_spim_start(),
            TASKS_STOP if shift == 0 && (val & 1) != 0 && matches!(self.enable & 0xF, 6 | 7) => {
                self.ev_stopped = 1
            }
            EVENTS_STOPPED => self.ev_stopped = merge_byte(self.ev_stopped, val, shift) & 1,
            EVENTS_ENDRX => self.ev_endrx = merge_byte(self.ev_endrx, val, shift) & 1,
            EVENTS_END => self.ev_end = merge_byte(self.ev_end, val, shift) & 1,
            EVENTS_ENDTX => self.ev_endtx = merge_byte(self.ev_endtx, val, shift) & 1,
            EVENTS_ERROR => self.ev_error = merge_byte(self.ev_error, val, shift) & 1,
            EVENTS_STARTED_OR_RXSTARTED => {
                self.ev_started_rx = merge_byte(self.ev_started_rx, val, shift) & 1
            }
            EVENTS_TXSTARTED => self.ev_txstarted = merge_byte(self.ev_txstarted, val, shift) & 1,
            EVENTS_LASTRX => self.ev_lastrx = merge_byte(self.ev_lastrx, val, shift) & 1,
            EVENTS_LASTTX => self.ev_lasttx = merge_byte(self.ev_lasttx, val, shift) & 1,
            SHORTS => self.shorts = merge_byte(self.shorts, val, shift),
            INTEN => self.inten = merge_byte(self.inten, val, shift),
            INTENSET => self.inten |= lane,
            INTENCLR => self.inten &= !lane,
            ERRORSRC => self.errorsrc &= !lane,
            ENABLE => self.enable = merge_byte(self.enable, val, shift) & 0xF,
            0x508 => self.psel[0] = merge_byte(self.psel[0], val, shift),
            0x50C => self.psel[1] = merge_byte(self.psel[1], val, shift),
            0x510 => self.psel[2] = merge_byte(self.psel[2], val, shift),
            0x514 => self.psel[3] = merge_byte(self.psel[3], val, shift),
            FREQUENCY => self.frequency = merge_byte(self.frequency, val, shift),
            RXD_PTR => self.rxd_ptr = merge_byte(self.rxd_ptr, val, shift),
            RXD_MAXCNT => self.rxd_maxcnt = merge_byte(self.rxd_maxcnt, val, shift) & 0xFFFF,
            RXD_LIST => self.rxd_list = merge_byte(self.rxd_list, val, shift),
            TXD_PTR => self.txd_ptr = merge_byte(self.txd_ptr, val, shift),
            TXD_MAXCNT => self.txd_maxcnt = merge_byte(self.txd_maxcnt, val, shift) & 0xFFFF,
            TXD_LIST => self.txd_list = merge_byte(self.txd_list, val, shift),
            CONFIG => self.config = merge_byte(self.config, val, shift),
            0x560 => self.iftiming_rxdelay = merge_byte(self.iftiming_rxdelay, val, shift) & 7,
            0x564 => self.iftiming_csndur = merge_byte(self.iftiming_csndur, val, shift) & 0xFF,
            0x568 => self.csnpol = merge_byte(self.csnpol, val, shift) & 1,
            0x56C => self.pseldcx = merge_byte(self.pseldcx, val, shift),
            0x570 => self.dcxcnt = merge_byte(self.dcxcnt, val, shift) & 0xF,
            ADDRESS => self.address = merge_byte(self.address, val, shift) & 0x7F,
            ORC => self.orc = merge_byte(self.orc, val, shift) & 0xFF,
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.enable = 0;
        self.frequency = 0x0400_0000;
        self.config = 0;
        self.address = 0;
        self.orc = 0;
        self.shorts = 0;
        self.inten = 0;
        self.errorsrc = 0;
        self.rxd_ptr = 0;
        self.rxd_maxcnt = 0;
        self.rxd_amount = 0;
        self.rxd_list = 0;
        self.txd_ptr = 0;
        self.txd_maxcnt = 0;
        self.txd_amount = 0;
        self.txd_list = 0;
        self.psel = [0xFFFF_FFFF; 4];
        self.iftiming_rxdelay = 2;
        self.iftiming_csndur = 2;
        self.csnpol = 0;
        self.pseldcx = 0xFFFF_FFFF;
        self.dcxcnt = 0;
        self.ev_stopped = 0;
        self.ev_endrx = 0;
        self.ev_end = 0;
        self.ev_endtx = 0;
        self.ev_error = 0;
        self.ev_started_rx = 0;
        self.ev_txstarted = 0;
        self.ev_lastrx = 0;
        self.ev_lasttx = 0;
        self.tx_buf.clear();
        self.host_rx.clear();
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn drain_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.tx_buf)
    }

    fn drive_inputs(&mut self, value: u32) {
        self.host_rx.push_back((value & 0xFF) as u8);
    }
}

impl InterruptSource for Nrf52Serial {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + self.irq)
    }

    fn pending(&self) -> u32 {
        let mut raw = 0u32;
        if self.ev_stopped != 0 {
            raw |= 1 << 1;
        }
        if self.ev_endrx != 0 {
            raw |= 1 << 4;
        }
        if self.ev_end != 0 {
            raw |= 1 << 6;
        }
        if self.ev_endtx != 0 {
            raw |= 1 << 8;
        }
        if self.ev_error != 0 {
            raw |= 1 << 9;
        }
        if self.ev_started_rx != 0 {
            raw |= 1 << 19;
        }
        if self.ev_txstarted != 0 {
            raw |= 1 << 20;
        }
        if self.ev_lastrx != 0 {
            raw |= 1 << 23;
        }
        if self.ev_lasttx != 0 {
            raw |= 1 << 24;
        }
        u32::from((raw & self.inten) != 0)
    }
}
