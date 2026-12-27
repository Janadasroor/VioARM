//! TI Tiva C EEPROM (`EEPROM`, 2 KiB, 32 blocks × 16 words).
//!
//! Random/sequential access follows the TM4C123GH6PM datasheet (SPMS376E
//! §8.2.4): `EEBLOCK`/`EEOFFSET` select (offset auto-increments and wraps
//! within the block on `EERDWRINC`), `EERDWR` reads instantly and programs
//! words, completion is synchronous (`WORKING` reads 0 after the write
//! lands — no timing modeled; documented) with `EEDONE` error bits
//! (`WRBUSY` on access-during-write, `NOPERM` on protected/hidden writes),
//! `EESUPP.START` erases the selected block, `EEHIDE` blocks read as
//! erased and reject writes, `EESIZE`/`EEPROMPP` constants. Protection
//! passwords (`EEPROT`/`EEPASSn`/`EEUNLOCK`) latch open (unmodeled;
//! documented): the default no-password state is readable+writable.
//!
//! Completion interrupts travel the Flash vector (`FCRIS.ERIS`, datasheet
//! §8.2.4): with `EEINT` set, a completed program/erase raises the shared
//! link the `FLASH_CTRL` behavior folds into `ERIS`. The EEPROM raises no
//! NVIC line of its own (the SVD carries no IRQ).

use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const EESIZE_OFF: u32 = 0x000;
const EEBLOCK_OFF: u32 = 0x004;
const EEOFFSET_OFF: u32 = 0x008;
const EERDWR_OFF: u32 = 0x010;
const EERDWRINC_OFF: u32 = 0x014;
const EEDONE_OFF: u32 = 0x018;
const EESUPP_OFF: u32 = 0x01C;
const EEINT_OFF: u32 = 0x040;
const EEHIDE_OFF: u32 = 0x050;
const PP_OFF: u32 = 0xFC0;
/// `EEDONE` bits: `WRBUSY` 5, `NOPERM` 4, `WORKING` 0.
const DONE_WRBUSY: u32 = 1 << 5;
const DONE_NOPERM: u32 = 1 << 4;
const DONE_WORKING: u32 = 1 << 0;
/// `EESUPP.START` bit 0.
const SUPP_START: u32 = 1 << 0;
/// Geometry: 32 blocks × 16 words (2 KB, TM4C123) or 96 blocks × 16 words (6 KB, TM4C129).
const N_BLOCKS_123: usize = 32;
const N_BLOCKS_129: usize = 96;
const WORDS_PER_BLOCK: usize = 16;
const ERASED: u32 = 0xFFFF_FFFF;
const EEHIDE1_OFF: u32 = 0x054;
const EEHIDE2_OFF: u32 = 0x058;

/// Nonzero datasheet resets stamped over the SVD zeros.
const RESETS_123: &[(u32, u32)] = &[(EESIZE_OFF, 0x0020_0200), (PP_OFF, 0x0000_001F)];
const RESETS_129: &[(u32, u32)] = &[(EESIZE_OFF, 0x0060_0600), (PP_OFF, 0x0000_005F)];

/// Behavior behind the EEPROM window (instant completion).
#[derive(Debug)]
pub struct EepromBehavior {
    blocks: Vec<[u32; WORDS_PER_BLOCK]>,
    n_blocks: usize,
    /// Sticky `EEDONE` error bits (reads 0 = success).
    done: u32,
    /// Hidden-block masks (`EEHIDE0..2` state; 32 blocks per word).
    hidden: [u32; 3],
    /// Last `EERDWRINC` lane-0 word (upper lanes serve the latch; `OFFSET`
    /// already advanced — firmware word-reads ascending, like the ADC FIFO).
    inc_latch: u32,
    /// Shared Flash-vector completion link (set when `EEINT` enables it).
    flash_link: Arc<Mutex<bool>>,
}

impl EepromBehavior {
    fn block(&self, view: &Registers<&mut [u32]>) -> usize {
        (view.get(EEBLOCK_OFF) & 0xFFFF) as usize
    }

    fn offset(&self, view: &Registers<&mut [u32]>) -> usize {
        (view.get(EEOFFSET_OFF) & 0x0F) as usize
    }

    fn accessible(&self, block: usize) -> bool {
        block < self.n_blocks && (self.hidden[block / 32] & (1 << (block % 32))) == 0
    }

    /// Program the selected word (instant completion, like silicon after
    /// its timing elapses — firmware only observes the poll loop).
    /// `EERDWRINC` reads-or-writes then increments `OFFSET` regardless of
    /// error: protection failures still advance it (EERDWRINC p564).
    fn program(&mut self, view: &mut Registers<&mut [u32]>, value: u32, inc: bool) {
        let (block, mut offset) = (self.block(view), self.offset(view));
        if !self.accessible(block) {
            self.done |= DONE_NOPERM;
        } else {
            self.blocks[block][offset] = value;
            self.done = 0;
            if view.get(EEINT_OFF) & 0x01 != 0 {
                if let Ok(mut link) = self.flash_link.lock() {
                    *link = true;
                }
            }
        }
        if inc {
            offset = (offset + 1) % WORDS_PER_BLOCK;
            view.set(EEOFFSET_OFF, offset as u32);
        }
    }

    fn read_word(&self, view: &Registers<&mut [u32]>) -> u32 {
        let (block, offset) = (self.block(view), self.offset(view));
        if !self.accessible(block) {
            return ERASED;
        }
        self.blocks[block][offset]
    }
}

impl Behavior for EepromBehavior {
    fn needs_tick() -> bool {
        false
    }

    fn reset(&mut self) {
        self.done = 0;
        self.hidden = [0; 3];
        self.inc_latch = ERASED;
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            EERDWR_OFF | EERDWRINC_OFF => self.read_word(view),
            EEDONE_OFF => self.done,
            _ => value,
        }
    }

    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        match offset {
            EERDWR_OFF | EERDWRINC_OFF => {
                let word = view.merged(offset, val, shift);
                view.set(offset, word);
                // Full-word stores program (firmware word-stores `EERDWR`,
                // like TivaWare); partial lanes stage without firing until
                // the word is whole — approximated by firing on lane 3.
                if shift == 24 {
                    self.program(view, word, offset == EERDWRINC_OFF);
                }
                word
            }
            EEDONE_OFF => view.get(offset),
            EESUPP_OFF => {
                let word = view.merged(offset, val, shift);
                if word & SUPP_START != 0 {
                    // Erase the selected block to the erased state.
                    let block = self.block(view);
                    if self.accessible(block) {
                        self.blocks[block] = [ERASED; WORDS_PER_BLOCK];
                        self.done = 0;
                    } else {
                        self.done |= DONE_NOPERM;
                    }
                    if view.get(EEINT_OFF) & 0x01 != 0 {
                        if let Ok(mut link) = self.flash_link.lock() {
                            *link = true;
                        }
                    }
                    view.set(offset, word & !SUPP_START);
                    return word & !SUPP_START;
                }
                view.set(offset, word);
                word
            }
            EEHIDE_OFF => {
                let word = view.merged(offset, val, shift);
                view.set(offset, word);
                self.hidden[0] |= word & 0xFFFF_FFFE;
                word
            }
            EEHIDE1_OFF => {
                let word = view.merged(offset, val, shift);
                view.set(offset, word);
                self.hidden[1] |= word;
                word
            }
            EEHIDE2_OFF => {
                let word = view.merged(offset, val, shift);
                view.set(offset, word);
                self.hidden[2] |= word;
                word
            }
            _ => {
                let word = view.merged(offset, val, shift);
                view.set(offset, word);
                word
            }
        }
    }
}

/// A Tiva C EEPROM.
pub struct Eeprom {
    inner: RegisterFile<EepromBehavior>,
    is_129: bool,
}

impl Eeprom {
    /// A new EEPROM on `D`'s tables, sharing the Flash-vector completion
    /// link with the `FLASH_CTRL` behavior.
    ///
    /// # Panics
    /// Panics if `D`'s tables lack `"EEPROM"`.
    #[must_use]
    pub fn for_device<D: Device>(name: &str, flash_link: Arc<Mutex<bool>>) -> Self {
        let def = D::peripheral(name).expect("generated tables contain EEPROM");
        let is_129 = def.registers.iter().any(|r| r.offset == EEHIDE1_OFF);
        let n_blocks = if is_129 { N_BLOCKS_129 } else { N_BLOCKS_123 };
        let mut eeprom = Self {
            inner: RegisterFile::new(
                def,
                EepromBehavior {
                    blocks: vec![[ERASED; WORDS_PER_BLOCK]; n_blocks],
                    n_blocks,
                    done: 0,
                    hidden: [0; 3],
                    inc_latch: ERASED,
                    flash_link,
                },
            ),
            is_129,
        };
        eeprom.stamp_resets();
        eeprom
    }

    /// Stamp the nonzero datasheet resets over the SVD zeros.
    fn stamp_resets(&mut self) {
        let def = self.inner.def();
        let resets = if self.is_129 { RESETS_129 } else { RESETS_123 };
        let stamped: Vec<(usize, u32)> = resets
            .iter()
            .filter_map(|&(offset, value)| {
                def.registers
                    .iter()
                    .position(|r| r.offset == offset)
                    .map(|idx| (idx, value))
            })
            .collect();
        let words = self.inner.regs_mut();
        for (idx, value) in stamped {
            words[idx] = value;
        }
    }

    /// Read a raw word (test/host introspection).
    #[must_use]
    pub fn raw_word(&mut self, block: usize, offset: usize) -> u32 {
        self.inner.with_view(|_, b| {
            if block < b.n_blocks && offset < WORDS_PER_BLOCK {
                b.blocks[block][offset]
            } else {
                ERASED
            }
        })
    }
}

impl Peripheral for Eeprom {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        // `EERDWRINC` reads the selected word then increments `OFFSET`
        // (EERDWRINC p564): the lane-0 read latches the word and advances,
        // upper lanes serve the latch (firmware word-reads ascending).
        let (base, len) = {
            let r = self.inner.ranges()[0];
            (r.base, r.len)
        };
        let off = addr
            .checked_sub(base)
            .filter(|o| *o < len)
            .ok_or(BusError::Reserved)?;
        if (EERDWRINC_OFF..EERDWRINC_OFF + 4).contains(&off) {
            let lane = off - EERDWRINC_OFF;
            if lane == 0 {
                self.inner.with_view(|view, b| {
                    let (block, offset) = (b.block(view), b.offset(view));
                    b.inc_latch = if b.accessible(block) {
                        b.blocks[block][offset]
                    } else {
                        ERASED
                    };
                    view.set(EEOFFSET_OFF, ((offset + 1) % WORDS_PER_BLOCK) as u32);
                });
            }
            let word = self.inner.behavior().inc_latch;
            return Ok(((word >> (8 * lane)) & 0xFF) as u8);
        }
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        // Contents survive reset (nonvolatile); error state clears.
        self.inner.reset();
        self.stamp_resets();
    }

    fn tick(&mut self, _delta: u64) {}
}

impl InterruptSource for Eeprom {
    // No SVD IRQ: completion travels the Flash vector (`FCRIS.ERIS`).
    fn exception_number(&self) -> Option<u8> {
        self.inner.exception_number()
    }

    fn pending(&self) -> u32 {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::svd::tm4c123gh6pm::Tm4c123gh6pm;

    const EEPROM_BASE: u32 = 0x400A_F000;

    fn eeprom() -> (Eeprom, Arc<Mutex<bool>>) {
        let link = Arc::new(Mutex::new(false));
        (
            Eeprom::for_device::<Tm4c123gh6pm>("EEPROM", link.clone()),
            link,
        )
    }

    fn read_word(eeprom: &mut Eeprom, offset: u32) -> u32 {
        let mut v = 0u32;
        for lane in 0..4 {
            v |= u32::from(eeprom.read(EEPROM_BASE + offset + lane).unwrap()) << (8 * lane);
        }
        v
    }

    fn write_word(eeprom: &mut Eeprom, offset: u32, value: u32) {
        for lane in 0..4 {
            eeprom
                .write(
                    EEPROM_BASE + offset + lane,
                    ((value >> (8 * lane)) & 0xFF) as u8,
                )
                .unwrap();
        }
    }

    /// Program/read round-trip with instant `WORKING`-clear and success.
    #[test]
    fn program_read_round_trip() {
        let (mut eeprom, _) = eeprom();
        write_word(&mut eeprom, EEBLOCK_OFF, 3);
        write_word(&mut eeprom, EEOFFSET_OFF, 5);
        write_word(&mut eeprom, EERDWR_OFF, 0xDEAD_BEEF);
        assert_eq!(read_word(&mut eeprom, EEDONE_OFF) & DONE_WORKING, 0);
        assert_eq!(read_word(&mut eeprom, EEDONE_OFF), 0);
        assert_eq!(read_word(&mut eeprom, EERDWR_OFF), 0xDEAD_BEEF);
        assert_eq!(eeprom.raw_word(3, 5), 0xDEAD_BEEF);
    }

    /// `EERDWRINC` advances and wraps the offset within the block.
    #[test]
    fn increment_wraps_in_block() {
        let (mut eeprom, _) = eeprom();
        write_word(&mut eeprom, EEBLOCK_OFF, 0);
        write_word(&mut eeprom, EEOFFSET_OFF, 15);
        write_word(&mut eeprom, EERDWRINC_OFF, 0x1111_1111);
        assert_eq!(read_word(&mut eeprom, EEOFFSET_OFF), 0);
        write_word(&mut eeprom, EERDWRINC_OFF, 0x2222_2222);
        assert_eq!(eeprom.raw_word(0, 15), 0x1111_1111);
        assert_eq!(eeprom.raw_word(0, 0), 0x2222_2222);
    }

    /// `START` erases the selected block; completion raises the Flash link
    /// when `EEINT` enables it.
    #[test]
    fn start_erases_and_links() {
        let (mut eeprom, link) = eeprom();
        write_word(&mut eeprom, EEBLOCK_OFF, 1);
        write_word(&mut eeprom, EEOFFSET_OFF, 0);
        write_word(&mut eeprom, EERDWR_OFF, 0x1234_5678);
        assert!(!*link.lock().unwrap()); // `EEINT` clear: no link.
        write_word(&mut eeprom, EEINT_OFF, 0x01);
        write_word(&mut eeprom, EESUPP_OFF, SUPP_START);
        assert_eq!(eeprom.raw_word(1, 0), ERASED);
        assert!(*link.lock().unwrap());
    }

    /// `EERDWRINC` reads return the selected word then increment `OFFSET`.
    #[test]
    fn eerdwrinc_read_increments() {
        let (mut eeprom, _) = eeprom();
        write_word(&mut eeprom, EEBLOCK_OFF, 0);
        write_word(&mut eeprom, EEOFFSET_OFF, 0);
        write_word(&mut eeprom, EERDWR_OFF, 0xAAAA_AAAA);
        write_word(&mut eeprom, EEOFFSET_OFF, 1);
        write_word(&mut eeprom, EERDWR_OFF, 0xBBBB_BBBB);
        write_word(&mut eeprom, EEOFFSET_OFF, 0);
        assert_eq!(read_word(&mut eeprom, EERDWRINC_OFF), 0xAAAA_AAAA);
        assert_eq!(read_word(&mut eeprom, EEOFFSET_OFF), 1);
        assert_eq!(read_word(&mut eeprom, EERDWRINC_OFF), 0xBBBB_BBBB);
        assert_eq!(read_word(&mut eeprom, EEOFFSET_OFF), 2);
        // Wraps within the block.
        write_word(&mut eeprom, EEOFFSET_OFF, 15);
        read_word(&mut eeprom, EERDWRINC_OFF);
        assert_eq!(read_word(&mut eeprom, EEOFFSET_OFF), 0);
    }

    /// Denied `EERDWRINC` accesses still increment `OFFSET` (p564): reads
    /// return all-ones, writes report `NOPERM`.
    #[test]
    fn eerdwrinc_noperm_still_increments() {
        let (mut eeprom, _) = eeprom();
        write_word(&mut eeprom, EEHIDE_OFF, 0x02); // hide block 1
        write_word(&mut eeprom, EEBLOCK_OFF, 1);
        write_word(&mut eeprom, EEOFFSET_OFF, 7);
        assert_eq!(read_word(&mut eeprom, EERDWRINC_OFF), ERASED);
        assert_eq!(read_word(&mut eeprom, EEOFFSET_OFF), 8);
        write_word(&mut eeprom, EERDWRINC_OFF, 0x1234_5678);
        assert_eq!(
            read_word(&mut eeprom, EEDONE_OFF) & DONE_NOPERM,
            DONE_NOPERM
        );
        assert_eq!(read_word(&mut eeprom, EEOFFSET_OFF), 9);
    }

    /// Hidden blocks read erased and reject writes with `NOPERM`.
    #[test]
    fn hidden_blocks_reject() {
        let (mut eeprom, _) = eeprom();
        write_word(&mut eeprom, EEHIDE_OFF, 0x02); // hide block 1
        write_word(&mut eeprom, EEBLOCK_OFF, 1);
        write_word(&mut eeprom, EEOFFSET_OFF, 0);
        assert_eq!(read_word(&mut eeprom, EERDWR_OFF), ERASED);
        write_word(&mut eeprom, EERDWR_OFF, 0x1234_5678);
        assert_eq!(
            read_word(&mut eeprom, EEDONE_OFF) & DONE_NOPERM,
            DONE_NOPERM
        );
    }

    /// Datasheet constants land on the bus.
    #[test]
    fn constants() {
        let (mut eeprom, _) = eeprom();
        assert_eq!(read_word(&mut eeprom, EESIZE_OFF), 0x0020_0200);
    }
}
