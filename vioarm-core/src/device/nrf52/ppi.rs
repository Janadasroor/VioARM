//! Nordic nRF52840 `PPI` Programmable Peripheral Interconnect (`0x4001_F000`).
//!
//! 20 programmable channels (`CH[0..19].EEP` -> `CH[0..19].TEP`), 6 channel
//! groups (`CHG[0..5]` with `TASKS_CHG[g].EN/DIS`), `CHEN`/`CHENSET`/`CHENCLR`,
//! and 32 `FORK[0..31].TEP` secondary task endpoints.
//!
//! Uses `SystemMemory`'s `dma_mailbox` to sample each enabled channel's `EEP`
//! event register into an internal shadow slot and trigger `TEP` (and `FORK`)
//! on a `0 -> 1` rising edge of the event!

use crate::device::nrf52::merge_byte;
use crate::device::stm32::dma::DmaUnit;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const BASE: u32 = 0x4001_F000;
const CHEN: u32 = 0x500;
const CHENSET: u32 = 0x504;
const CHENCLR: u32 = 0x508;
const CH_BASE: u32 = 0x510;
const CHG_BASE: u32 = 0x800;
const FORK_BASE: u32 = 0x910;
/// Internal shadow slots (`20 * 4` bytes) where `dma_mailbox` deposits sampled `EEP` values.
const SHADOW_BASE: u32 = 0xA00;
/// Internal constant `1u32` word read by `dma_mailbox` when triggering `TEP` / `FORK`.
const CONST_ONE_OFF: u32 = 0xFFC;

/// Nordic nRF52840 `PPI` (`0x4001_F000`).
#[derive(Debug)]
pub struct Nrf52Ppi {
    ranges: [Region; 1],
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    chen: u32,
    eep: [u32; 20],
    tep: [u32; 20],
    chg: [u32; 6],
    fork: [u32; 32],
    prev_ev: [bool; 20],
    shadow_armed: [bool; 20],
    const_one_armed: u32,
}

impl Nrf52Ppi {
    /// Mount `PPI` connected to `SystemMemory`'s `mailbox`.
    #[must_use]
    pub fn new(mailbox: Arc<Mutex<Vec<DmaUnit>>>) -> Self {
        Self {
            ranges: [Region::new(BASE, 0x1000)],
            mailbox,
            chen: 0,
            eep: [0; 20],
            tep: [0; 20],
            chg: [0; 6],
            fork: [0; 32],
            prev_ev: [false; 20],
            shadow_armed: [false; 20],
            const_one_armed: 0,
        }
    }
}

impl Peripheral for Nrf52Ppi {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        if (CONST_ONE_OFF..CONST_ONE_OFF + 4).contains(&off) {
            if self.const_one_armed > 0 {
                if off == CONST_ONE_OFF + 3 {
                    self.const_one_armed -= 1;
                }
                return Ok(if off == CONST_ONE_OFF { 1 } else { 0 });
            }
            return Ok(0);
        }
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            CHEN | CHENSET | CHENCLR => self.chen,
            r if (CH_BASE..CH_BASE + 20 * 8).contains(&r) => {
                let idx = ((r - CH_BASE) / 8) as usize;
                if ((r - CH_BASE) & 4) == 0 {
                    self.eep[idx]
                } else {
                    self.tep[idx]
                }
            }
            r if (CHG_BASE..CHG_BASE + 6 * 4).contains(&r) => {
                self.chg[((r - CHG_BASE) / 4) as usize]
            }
            r if (FORK_BASE..FORK_BASE + 32 * 4).contains(&r) => {
                self.fork[((r - FORK_BASE) / 4) as usize]
            }
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(BASE);
        // Shadow EEP sample written back by SystemMemory dma_mailbox: fire TEP on 0->1 edge!
        if (SHADOW_BASE..SHADOW_BASE + 20 * 4).contains(&off) {
            let ch = ((off - SHADOW_BASE) / 4) as usize;
            if (off & 3) == 0 && self.shadow_armed[ch] {
                self.shadow_armed[ch] = false;
                let cur = (val & 1) != 0;
                let rising = cur && !self.prev_ev[ch];
                self.prev_ev[ch] = cur;
                if rising && (self.chen & (1u32 << ch)) != 0 {
                    let mut mb = self.mailbox.lock().unwrap();
                    if self.tep[ch] != 0 {
                        self.const_one_armed += 1;
                        mb.push((BASE + CONST_ONE_OFF, self.tep[ch], 4));
                    }
                    if self.fork[ch] != 0 {
                        self.const_one_armed += 1;
                        mb.push((BASE + CONST_ONE_OFF, self.fork[ch], 4));
                    }
                }
            }
            return Ok(());
        }

        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            r if r < 6 * 8 && shift == 0 && (val & 1) != 0 => {
                let g = (r / 8) as usize;
                if (r & 4) == 0 {
                    self.chen |= self.chg[g]; // TASKS_CHG[g].EN
                } else {
                    self.chen &= !self.chg[g]; // TASKS_CHG[g].DIS
                }
            }
            CHEN => self.chen = merge_byte(self.chen, val, shift),
            CHENSET => self.chen |= lane,
            CHENCLR => self.chen &= !lane,
            r if (CH_BASE..CH_BASE + 20 * 8).contains(&r) => {
                let idx = ((r - CH_BASE) / 8) as usize;
                if ((r - CH_BASE) & 4) == 0 {
                    self.eep[idx] = merge_byte(self.eep[idx], val, shift);
                    self.prev_ev[idx] = false;
                } else {
                    self.tep[idx] = merge_byte(self.tep[idx], val, shift);
                }
            }
            r if (CHG_BASE..CHG_BASE + 6 * 4).contains(&r) => {
                let g = ((r - CHG_BASE) / 4) as usize;
                self.chg[g] = merge_byte(self.chg[g], val, shift);
            }
            r if (FORK_BASE..FORK_BASE + 32 * 4).contains(&r) => {
                let idx = ((r - FORK_BASE) / 4) as usize;
                self.fork[idx] = merge_byte(self.fork[idx], val, shift);
            }
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, delta: u64) {
        if delta == 0 || (self.chen & 0x000F_FFFF) == 0 {
            return;
        }
        let mut mb = self.mailbox.lock().unwrap();
        for ch in 0..20 {
            if (self.chen & (1u32 << ch)) != 0
                && self.eep[ch] != 0
                && (self.tep[ch] != 0 || self.fork[ch] != 0)
            {
                self.shadow_armed[ch] = true;
                mb.push((self.eep[ch], BASE + SHADOW_BASE + (ch as u32) * 4, 4));
            }
        }
    }

    fn reset(&mut self) {
        self.chen = 0;
        self.eep = [0; 20];
        self.tep = [0; 20];
        self.chg = [0; 6];
        self.fork = [0; 32];
        self.prev_ev = [false; 20];
        self.shadow_armed = [false; 20];
        self.const_one_armed = 0;
    }

    fn name(&self) -> &'static str {
        "ppi"
    }
}

impl InterruptSource for Nrf52Ppi {}
