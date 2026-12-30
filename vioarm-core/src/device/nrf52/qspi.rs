//! Nordic nRF52840 `QSPI` controller (`0x4002_9000`, IRQ 41 `QSPI`) and
//! 2 MiB external NOR flash XIP window (`0x1200_0000..0x1220_0000`).
//!
//! - Supports `TASKS_ACTIVATE` / `TASKS_DEACTIVATE`, EasyDMA `TASKS_READSTART`
//!   (`READ.SRC` -> `READ.DST`, `READ.CNT`) and `TASKS_WRITESTART`
//!   (`WRITE.SRC` -> `WRITE.DST`, `WRITE.CNT` with NOR AND-programming),
//!   and `TASKS_ERASESTART` (`ERASE.LEN`: `0` = 4 KiB sector, `1` = 64 KiB
//!   block, `2` = chip erase).
//! - Maps a 2 MiB external NOR flash buffer (erased to `0xFF`) at XIP base
//!   `0x1200_0000` honoring `XIPOFFSET` (`0x540`).
//! - Implements `CINSTRCONF` (`0x634`) custom flash instructions including
//!   `0x9F` (JEDEC RDID -> `0x0015_40C8`, 2 MiB GigaDevice GD25Q16C),
//!   `0x05` (RDSR), `0x06` (WREN), `0x04` (WRDI), and `0x01` (WRSR).

use crate::device::nrf52::merge_byte;
use crate::device::stm32::dma::DmaUnit;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const REG_BASE: u32 = 0x4002_9000;
const REG_SIZE: u32 = 0x1000;
/// nRF52840 QSPI XIP aperture base (`0x1200_0000`).
pub const QSPI_XIP_BASE: u32 = 0x1200_0000;
/// Simulated external QSPI NOR flash size (2 MiB, matching Feather nRF52840 GD25Q16C).
pub const QSPI_FLASH_LEN: u32 = 0x0020_0000;
/// Internal EasyDMA flash aperture (keeps CPU XIP reads/writes isolated from DMA state).
const QSPI_DMA_BASE: u32 = 0x1900_0000;

const TASKS_ACTIVATE: u32 = 0x000;
const TASKS_READSTART: u32 = 0x004;
const TASKS_WRITESTART: u32 = 0x008;
const TASKS_ERASESTART: u32 = 0x00C;
const TASKS_DEACTIVATE: u32 = 0x010;
const EVENTS_READY: u32 = 0x100;
const INTEN: u32 = 0x300;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const ENABLE: u32 = 0x500;
const READ_SRC: u32 = 0x504;
const READ_DST: u32 = 0x508;
const READ_CNT: u32 = 0x50C;
const WRITE_DST: u32 = 0x510;
const WRITE_SRC: u32 = 0x514;
const WRITE_CNT: u32 = 0x518;
const ERASE_PTR: u32 = 0x51C;
const ERASE_LEN: u32 = 0x520;
const PSEL_SCK: u32 = 0x524;
const PSEL_CSN: u32 = 0x528;
const PSEL_IO0: u32 = 0x530;
const PSEL_IO1: u32 = 0x534;
const PSEL_IO2: u32 = 0x538;
const PSEL_IO3: u32 = 0x53C;
const XIPOFFSET: u32 = 0x540;
const IFCONFIG0: u32 = 0x544;
const IFCONFIG1: u32 = 0x600;
const STATUS: u32 = 0x604;
const DPMDUR: u32 = 0x614;
const ADDRCONF: u32 = 0x624;
const CINSTRCONF: u32 = 0x634;
const CINSTRDAT0: u32 = 0x638;
const CINSTRDAT1: u32 = 0x63C;
const IFTIMING: u32 = 0x640;

/// GD25Q16C 2 MiB JEDEC ID bytes (manufacturer 0xC8, type 0x40, capacity 0x15).
const JEDEC_ID_GD25Q16C: u32 = 0x0015_40C8;

/// Nordic nRF52840 `QSPI` controller + 2 MiB external NOR flash (`0x1200_0000`).
#[derive(Debug)]
pub struct Nrf52Qspi {
    ranges: [Region; 3],
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    flash: Vec<u8>,
    enable: u32,
    activated: bool,
    ev_ready: u32,
    inten: u32,
    read_src: u32,
    read_dst: u32,
    read_cnt: u32,
    write_dst: u32,
    write_src: u32,
    write_cnt: u32,
    erase_ptr: u32,
    erase_len: u32,
    psel: [u32; 6],
    xipoffset: u32,
    ifconfig0: u32,
    ifconfig1: u32,
    dpmdur: u32,
    addrconf: u32,
    cinstrconf: u32,
    cinstrdat0: u32,
    cinstrdat1: u32,
    iftiming: u32,
    /// Simulated external NOR flash status register (SREG).
    flash_sreg: u8,
    /// Remaining bytes for an in-flight EasyDMA flash read (bypasses XIPOFFSET).
    dma_read_rem: u32,
    /// Remaining bytes for an in-flight EasyDMA flash write (enables NOR AND-program).
    dma_write_rem: u32,
}

impl Nrf52Qspi {
    /// Mount `QSPI` (`0x4002_9000`, IRQ 41) with 2 MiB erased NOR flash at `0x1200_0000`.
    #[must_use]
    pub fn new(mailbox: Arc<Mutex<Vec<DmaUnit>>>) -> Self {
        Self {
            ranges: [
                Region::new(REG_BASE, REG_SIZE),
                Region::new(QSPI_XIP_BASE, QSPI_FLASH_LEN),
                Region::new(QSPI_DMA_BASE, QSPI_FLASH_LEN),
            ],
            mailbox,
            flash: vec![0xFFu8; QSPI_FLASH_LEN as usize],
            enable: 0,
            activated: false,
            ev_ready: 0,
            inten: 0,
            read_src: 0,
            read_dst: 0,
            read_cnt: 0,
            write_dst: 0,
            write_src: 0,
            write_cnt: 0,
            erase_ptr: 0,
            erase_len: 0,
            psel: [0xFFFF_FFFF; 6],
            xipoffset: 0,
            ifconfig0: 0,
            ifconfig1: 0x0004_0480,
            dpmdur: 0xFFFF_FFFF,
            addrconf: 0x0000_00B7,
            cinstrconf: 0x0000_2000,
            cinstrdat0: 0,
            cinstrdat1: 0,
            iftiming: 0x0000_0200,
            flash_sreg: 0x00,
            dma_read_rem: 0,
            dma_write_rem: 0,
        }
    }

    fn status_word(&self) -> u32 {
        let dpm_en = ((self.ifconfig0 >> 7) & 1) != 0 && ((self.ifconfig1 >> 24) & 1) != 0;
        let ready = (self.enable & 1) != 0 && self.activated;
        (u32::from(dpm_en) << 2) | (u32::from(ready) << 3) | (u32::from(self.flash_sreg) << 24)
    }

    fn queue_dma(&self, src: u32, dst: u32, total: u32) {
        let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
        let mut off = 0u32;
        while off < total {
            let chunk = (total - off).min(u32::from(u8::MAX)) as u8;
            mb.push((src.wrapping_add(off), dst.wrapping_add(off), chunk));
            off += u32::from(chunk);
        }
    }

    fn trigger_read(&mut self) {
        if (self.enable & 1) == 0 || !self.activated {
            return;
        }
        let cnt = self.read_cnt.min(QSPI_FLASH_LEN);
        if cnt > 0 {
            let flash_off = self.read_src & (QSPI_FLASH_LEN - 1);
            let avail = (QSPI_FLASH_LEN - flash_off).min(cnt);
            self.queue_dma(QSPI_DMA_BASE + flash_off, self.read_dst, avail);
        }
        self.ev_ready = 1;
    }

    fn trigger_write(&mut self) {
        if (self.enable & 1) == 0 || !self.activated {
            return;
        }
        let cnt = self.write_cnt.min(QSPI_FLASH_LEN);
        if cnt > 0 {
            let flash_off = self.write_dst & (QSPI_FLASH_LEN - 1);
            let avail = (QSPI_FLASH_LEN - flash_off).min(cnt);
            self.queue_dma(self.write_src, QSPI_DMA_BASE + flash_off, avail);
        }
        self.ev_ready = 1;
    }

    fn trigger_erase(&mut self) {
        if (self.enable & 1) == 0 || !self.activated {
            return;
        }
        match self.erase_len & 3 {
            0 => {
                // 4 KiB sector erase
                let start = (self.erase_ptr & !0xFFF) as usize;
                let end = (start + 4096).min(self.flash.len());
                if start < self.flash.len() {
                    self.flash[start..end].fill(0xFF);
                }
            }
            1 => {
                // 64 KiB block erase
                let start = (self.erase_ptr & !0xFFFF) as usize;
                let end = (start + 65536).min(self.flash.len());
                if start < self.flash.len() {
                    self.flash[start..end].fill(0xFF);
                }
            }
            2 => {
                // Chip erase
                self.flash.fill(0xFF);
            }
            _ => {}
        }
        self.ev_ready = 1;
    }

    fn execute_cinstr(&mut self) {
        if (self.enable & 1) == 0 || !self.activated {
            return;
        }
        let opcode = (self.cinstrconf & 0xFF) as u8;
        let wren = ((self.cinstrconf >> 15) & 1) != 0;
        if wren {
            self.flash_sreg |= 0x02;
        }
        match opcode {
            0x9F => {
                // JEDEC RDID
                self.cinstrdat0 = JEDEC_ID_GD25Q16C;
                self.cinstrdat1 = 0;
            }
            0x05 => {
                // RDSR (Read Status Register 1)
                self.cinstrdat0 = u32::from(self.flash_sreg);
            }
            0x06 => {
                // WREN
                self.flash_sreg |= 0x02;
            }
            0x04 => {
                // WRDI
                self.flash_sreg &= !0x02;
            }
            0x01 => {
                // WRSR
                self.flash_sreg = (self.cinstrdat0 & 0xFF) as u8;
            }
            _ => {}
        }
        self.ev_ready = 1;
    }
}

impl Peripheral for Nrf52Qspi {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        if (QSPI_DMA_BASE..QSPI_DMA_BASE + QSPI_FLASH_LEN).contains(&addr) {
            return Ok(self.flash[(addr - QSPI_DMA_BASE) as usize]);
        }
        if (QSPI_XIP_BASE..QSPI_XIP_BASE + QSPI_FLASH_LEN).contains(&addr) {
            let off = addr - QSPI_XIP_BASE;
            let idx = off.wrapping_add(self.xipoffset) & (QSPI_FLASH_LEN - 1);
            return Ok(self.flash[idx as usize]);
        }

        let off = addr.wrapping_sub(REG_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            EVENTS_READY => self.ev_ready,
            INTEN | INTENSET | INTENCLR => self.inten,
            ENABLE => self.enable,
            READ_SRC => self.read_src,
            READ_DST => self.read_dst,
            READ_CNT => self.read_cnt,
            WRITE_DST => self.write_dst,
            WRITE_SRC => self.write_src,
            WRITE_CNT => self.write_cnt,
            ERASE_PTR => self.erase_ptr,
            ERASE_LEN => self.erase_len,
            PSEL_SCK => self.psel[0],
            PSEL_CSN => self.psel[1],
            PSEL_IO0 => self.psel[2],
            PSEL_IO1 => self.psel[3],
            PSEL_IO2 => self.psel[4],
            PSEL_IO3 => self.psel[5],
            XIPOFFSET => self.xipoffset,
            IFCONFIG0 => self.ifconfig0,
            IFCONFIG1 => self.ifconfig1,
            STATUS => self.status_word(),
            DPMDUR => self.dpmdur,
            ADDRCONF => self.addrconf,
            CINSTRCONF => self.cinstrconf,
            CINSTRDAT0 => self.cinstrdat0,
            CINSTRDAT1 => self.cinstrdat1,
            IFTIMING => self.iftiming,
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        if (QSPI_DMA_BASE..QSPI_DMA_BASE + QSPI_FLASH_LEN).contains(&addr) {
            let idx = (addr - QSPI_DMA_BASE) as usize;
            // NOR flash programming can only clear 1-bits to 0.
            self.flash[idx] &= val;
            return Ok(());
        }
        if (QSPI_XIP_BASE..QSPI_XIP_BASE + QSPI_FLASH_LEN).contains(&addr) {
            return Ok(()); // CPU XIP writes are read-only
        }

        let off = addr.wrapping_sub(REG_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            TASKS_ACTIVATE if shift == 0 && (val & 1) != 0 => {
                if (self.enable & 1) != 0 {
                    self.activated = true;
                    self.ev_ready = 1;
                }
            }
            TASKS_READSTART if shift == 0 && (val & 1) != 0 => self.trigger_read(),
            TASKS_WRITESTART if shift == 0 && (val & 1) != 0 => self.trigger_write(),
            TASKS_ERASESTART if shift == 0 && (val & 1) != 0 => self.trigger_erase(),
            TASKS_DEACTIVATE if shift == 0 && (val & 1) != 0 => {
                self.activated = false;
            }
            EVENTS_READY => self.ev_ready = merge_byte(self.ev_ready, val, shift) & 1,
            INTEN => self.inten = merge_byte(self.inten, val, shift) & 1,
            INTENSET => self.inten |= lane & 1,
            INTENCLR => self.inten &= !(lane & 1),
            ENABLE => {
                self.enable = merge_byte(self.enable, val, shift) & 1;
                if self.enable == 0 {
                    self.activated = false;
                }
            }
            READ_SRC => self.read_src = merge_byte(self.read_src, val, shift),
            READ_DST => self.read_dst = merge_byte(self.read_dst, val, shift),
            READ_CNT => self.read_cnt = merge_byte(self.read_cnt, val, shift) & 0x0003_FFFF,
            WRITE_DST => self.write_dst = merge_byte(self.write_dst, val, shift),
            WRITE_SRC => self.write_src = merge_byte(self.write_src, val, shift),
            WRITE_CNT => self.write_cnt = merge_byte(self.write_cnt, val, shift) & 0x0003_FFFF,
            ERASE_PTR => self.erase_ptr = merge_byte(self.erase_ptr, val, shift),
            ERASE_LEN => self.erase_len = merge_byte(self.erase_len, val, shift) & 3,
            PSEL_SCK => self.psel[0] = merge_byte(self.psel[0], val, shift),
            PSEL_CSN => self.psel[1] = merge_byte(self.psel[1], val, shift),
            PSEL_IO0 => self.psel[2] = merge_byte(self.psel[2], val, shift),
            PSEL_IO1 => self.psel[3] = merge_byte(self.psel[3], val, shift),
            PSEL_IO2 => self.psel[4] = merge_byte(self.psel[4], val, shift),
            PSEL_IO3 => self.psel[5] = merge_byte(self.psel[5], val, shift),
            XIPOFFSET => self.xipoffset = merge_byte(self.xipoffset, val, shift),
            IFCONFIG0 => self.ifconfig0 = merge_byte(self.ifconfig0, val, shift),
            IFCONFIG1 => self.ifconfig1 = merge_byte(self.ifconfig1, val, shift),
            DPMDUR => self.dpmdur = merge_byte(self.dpmdur, val, shift),
            ADDRCONF => self.addrconf = merge_byte(self.addrconf, val, shift),
            CINSTRCONF => {
                self.cinstrconf = merge_byte(self.cinstrconf, val, shift) & 0x0003_FFFF;
                if shift == 24 {
                    self.execute_cinstr();
                }
            }
            CINSTRDAT0 => self.cinstrdat0 = merge_byte(self.cinstrdat0, val, shift),
            CINSTRDAT1 => self.cinstrdat1 = merge_byte(self.cinstrdat1, val, shift),
            IFTIMING => self.iftiming = merge_byte(self.iftiming, val, shift),
            _ => {}
        }
        Ok(())
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusError> {
        if addr == REG_BASE + CINSTRCONF {
            self.cinstrconf = val & 0x0003_FFFF;
            self.execute_cinstr();
            return Ok(());
        }
        let [b0, b1, b2, b3] = val.to_le_bytes();
        self.write(addr, b0)?;
        self.write(addr.wrapping_add(1), b1)?;
        self.write(addr.wrapping_add(2), b2)?;
        self.write(addr.wrapping_add(3), b3)
    }

    fn reset(&mut self) {
        let mb = self.mailbox.clone();
        let flash = std::mem::take(&mut self.flash);
        *self = Self::new(mb);
        self.flash = flash;
    }

    fn name(&self) -> &'static str {
        "qspi"
    }
}

impl InterruptSource for Nrf52Qspi {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + 41) // IRQ 41 QSPI
    }

    fn pending(&self) -> u32 {
        u32::from(((self.ev_ready & 1) & self.inten) != 0)
    }
}
