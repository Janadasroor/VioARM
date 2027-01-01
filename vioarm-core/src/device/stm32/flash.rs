//! The STM32 flash controllers (`FLASH`), driven by the SVD-generated register
//! tables: the F1 at `0x4002_2000` and the F4 at `0x4002_3C00`.
//!
//! The controller enforces the silicon write protocol on the main flash
//! region at `0x0800_0000`: the CPU can only program flash after unlocking the
//! controller with the KEYR key sequence and setting `CR.PG`, and page/mass
//! (F1) or sector/mass (F4) erases only run once `CR.STRT` is set. The actual
//! write gate lives on the memory side — a `SystemMemory` holds the shared
//! [`FlashGate`] and routes main-flash writes through it, while this device
//! owns the register window. Both halves see the same state through an
//! `Arc<Mutex<FlashGate>>`, the same sharing pattern the SCB and the core use
//! for the FP context.
//!
//! Status flags (`EOP`, `WRPRTERR`) are synthesized into `SR` from the gate on
//! read and cleared by the one-shot write-1-to-clear convention, so firmware
//! polling `SR` observes a program or erase that the memory gate completed.

use crate::device::svd::stm32f103;
use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// The first key of the KEYR unlock sequence.
pub const KEY1: u32 = 0x4567_0123;
/// The second key of the KEYR unlock sequence.
pub const KEY2: u32 = 0xCDEF_89AB;

/// `SR.EOP`: an operation (program or erase) finished.
const SR_EOP: u32 = 1 << 5;
/// `SR.WRPRTERR`: a write to a write-protected flash word was rejected.
const SR_PGERR: u32 = 1 << 2;
const SR_WRPRTERR: u32 = 1 << 4;

/// `CR.PG`: programming mode is enabled (flash words accept program writes).
const CR_PG: u32 = 1 << 0;
/// `CR.PER`: page-erase mode.
const CR_PER: u32 = 1 << 1;
/// `CR.MER`: mass-erase mode.
const CR_MER: u32 = 1 << 2;
/// `CR.STRT`: start the selected erase.
const CR_STRT: u32 = 1 << 6;
/// `CR.LOCK`: the controller is locked against writes.
const CR_LOCK: u32 = 1 << 7;
const CR_OPTWRE: u32 = 1 << 9;
/// `CR.ERRIE`: interrupt enable for error flags.
const CR_ERRIE: u32 = 1 << 10;
/// `CR.EOPIE`: interrupt enable for `EOP`.
const CR_EOPIE: u32 = 1 << 12;

/// `KEYR` lives at register offset `0x04`.
const KEYR: u32 = 0x04;
/// `OPTKEYR` lives at register offset `0x08`.
const OPTKEYR: u32 = 0x08;
/// `SR` lives at register offset `0x0c`.
const SR: u32 = 0x0c;
/// `CR` lives at register offset `0x10`.
const CR: u32 = 0x10;
/// `AR` lives at register offset `0x14`.
const AR: u32 = 0x14;
/// `WRPR` (F1): the write-protection register.
const WRPR: u32 = 0x20;

/// A pending erase, executed by the memory gate on the next access to the
/// flash region so the controller's instant-completion model stays visible to
/// firmware polling `SR.EOP`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlashErase {
    /// Erase the `page_size`-byte page containing `addr`.
    Page(u32),
    /// Erase the whole main-flash region.
    Mass,
    /// Erase the `len`-byte range starting at `addr` (the F4 sector erase).
    Range(u32, u32),
}

/// Shared flash-controller state: the program/erase gate and the status bits
/// synthesized into `SR`.
///
/// The `FLASH` device sets it; the `SystemMemory` write gate reads it to
/// decide whether a main-flash write lands; and `SR` reads reflect it.
#[derive(Debug)]
#[allow(clippy::struct_excessive_bools)]
pub struct FlashGate {
    /// The programmable main-flash region (writes here are gated).
    pub region: Region,
    /// The page size in bytes for page erases.
    pub page_size: u32,
    /// Whether the KEYR unlock sequence has been completed.
    pub unlocked: bool,
    /// Whether `CR.PG` is set (programming mode enabled).
    pub program: bool,
    /// A pending erase not yet executed by the memory gate.
    pub erase: Option<FlashErase>,
    /// Latched `EOP`: a program or erase completed.
    pub eop: bool,
    /// Bank that latched `eop` (`0`/`1`; single-bank parts always `0`).
    pub eop_bank: u8,
    /// Latched `WRPRTERR`: a gated write was rejected.
    pub wrprterr: bool,
    /// Bank that latched `wrprterr` (`0`/`1`; single-bank parts always `0`).
    pub err_bank: u8,
    /// Dual-bank controller (H7): the upper half of `region` answers to
    /// `unlocked2`/`program2` instead of `unlocked`/`program`.
    pub dual_bank: bool,
    /// Bank-2 unlock / program enables (dual-bank only).
    pub unlocked2: bool,
    /// Bank-2 program enable (dual-bank only).
    pub program2: bool,
    /// The write-protection register (`WRPR`, F1): one bit per page, a
    /// cleared bit protects its page. All-ones (unprotected) at reset,
    /// matching default option bytes.
    pub wrpr: u32,
}

impl FlashGate {
    /// A locked gate guarding `region`, erasing `page_size`-byte pages.
    #[must_use]
    pub const fn new(region: Region, page_size: u32) -> Self {
        Self {
            region,
            page_size,
            unlocked: false,
            program: false,
            erase: None,
            eop: false,
            eop_bank: 0,
            wrprterr: false,
            err_bank: 0,
            dual_bank: false,
            unlocked2: false,
            program2: false,
            wrpr: u32::MAX,
        }
    }

    /// Dual-bank mode (H7): upper-half writes answer to bank-2 enables.
    #[must_use]
    pub const fn dual_bank(mut self) -> Self {
        self.dual_bank = true;
        self
    }

    /// Restore the post-reset state: locked, no mode bits, no latched status.
    pub fn reset(&mut self) {
        let dual = self.dual_bank;
        *self = Self::new(self.region, self.page_size);
        self.dual_bank = dual;
    }

    /// Which bank owns `addr` (`1` = upper half in dual-bank mode).
    #[must_use]
    pub fn bank_of(&self, addr: u32) -> u8 {
        u8::from(self.dual_bank && addr.wrapping_sub(self.region.base) >= self.region.len / 2)
    }
}

/// The flash controller's register side effects.
#[derive(Debug)]
struct FlashBehavior {
    gate: Arc<Mutex<FlashGate>>,
    /// The KEYR word being assembled from byte-lane writes.
    key_word: u32,
    /// Which key of the unlock sequence has been seen (`0`, `1`, or `2`).
    key_step: u8,
    /// The OPTKEYR word being assembled from byte-lane writes.
    opt_key_word: u32,
    opt_key_step: u8,
    /// Option-byte programming enabled (`CR.OPTWRE@9`), unlocked via `OPTKEYR`.
    opt_unlocked: bool,
    /// Latched programming error flag (`SR.PGERR@2`, W1C).
    pgerr: bool,
}

impl FlashBehavior {
    const fn new(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            opt_key_word: 0,
            opt_key_step: 0,
            opt_unlocked: false,
            pgerr: false,
        }
    }

    fn opt_unlock_write(&mut self, word: u32) {
        match (self.opt_key_step, word) {
            (0, KEY1) => self.opt_key_step = 1,
            (1, KEY2) => {
                self.opt_unlocked = true;
                self.opt_key_step = 0;
            }
            _ => self.opt_key_step = 0,
        }
    }

    fn unlock_write(&mut self, word: u32) {
        match (self.key_step, word) {
            (0, KEY1) => self.key_step = 1,
            (1, KEY2) => {
                self.gate.lock().unwrap_or_else(|e| e.into_inner()).unlocked = true;
                self.key_step = 0;
            }
            _ => self.key_step = 0,
        }
    }
}

impl Behavior for FlashBehavior {
    // Unlock/program/erase complete synchronously; timing is latency math.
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
            KEYR => {
                // Reassemble the full 32-bit key word from the byte lanes; a
                // standard word store arrives as four lanes (0, 8, 16, 24).
                self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    let word = self.key_word;
                    self.unlock_write(word);
                }
                view.merged(KEYR, val, shift)
            }
            OPTKEYR => {
                self.opt_key_word =
                    (self.opt_key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    let word = self.opt_key_word;
                    self.opt_unlock_write(word);
                }
                0
            }
            SR => {
                // Write-1-to-clear on the synthesized status flags: the stored
                // word is the read value, and the one-shot bits drop from the
                // gate (a plain byte-lane merge would re-arm stale bits).
                let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                let mask = u32::from(val) << shift;
                if mask & SR_EOP != 0 {
                    gate.eop = false;
                }
                if mask & SR_PGERR != 0 {
                    self.pgerr = false;
                }
                if mask & SR_WRPRTERR != 0 {
                    gate.wrprterr = false;
                }
                let stored = view.get(SR) & !mask;
                drop(gate);
                stored
            }
            CR => {
                let word = view.merged(CR, val, shift);
                let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                if !gate.unlocked {
                    // Locked controllers ignore `CR` writes entirely.
                    let stored = view.get(CR);
                    drop(gate);
                    return stored;
                }
                if word & CR_LOCK != 0 {
                    gate.unlocked = false;
                }
                if shift == 8 && (word & CR_OPTWRE == 0) {
                    self.opt_unlocked = false;
                }
                gate.program = word & CR_PG != 0;
                if word & CR_STRT != 0 {
                    if word & CR_MER != 0 {
                        gate.eop = true;
                        gate.erase = Some(FlashErase::Mass);
                    } else if word & CR_PER != 0 {
                        gate.eop = true;
                        gate.erase = Some(FlashErase::Page(view.get(AR)));
                    }
                    // `STRT` self-clears on silicon.
                    let stored = word & !CR_STRT;
                    drop(gate);
                    stored
                } else {
                    drop(gate);
                    word
                }
            }
            WRPR => {
                // The option-loader model: WRPR is writable while the
                // controller is unlocked, ignored locked. A cleared bit
                // protects its page (enforced by the bus write gate).
                if self.gate.lock().unwrap_or_else(|e| e.into_inner()).unlocked {
                    view.merged(WRPR, val, shift)
                } else {
                    view.get(WRPR)
                }
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        let gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        let synth = match offset {
            0x00 => {
                // ACR.PRFTBS@5 mirrors ACR.PRFTBE@4 (RM0008 §3.5.1).
                (value & !(1 << 5)) | ((value & (1 << 4)) << 1)
            }
            SR => {
                value
                    | if gate.eop { SR_EOP } else { 0 }
                    | if self.pgerr { SR_PGERR } else { 0 }
                    | if gate.wrprterr { SR_WRPRTERR } else { 0 }
            }
            CR => {
                // `LOCK` reflects the gate, `OPTWRE` reflects `OPTKEYR` unlock,
                // and the self-clearing `STRT` never reads back set.
                (value & !(CR_STRT | CR_LOCK | CR_OPTWRE))
                    | if gate.unlocked { 0 } else { CR_LOCK }
                    | if self.opt_unlocked { CR_OPTWRE } else { 0 }
            }
            _ => value,
        };
        drop(gate);
        synth
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let cr = view.get(CR);
        let gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        let error = gate.wrprterr && cr & CR_ERRIE != 0;
        let done = gate.eop && cr & CR_EOPIE != 0;
        drop(gate);
        u32::from(error || done)
    }

    fn reset(&mut self) {
        self.gate.lock().unwrap_or_else(|e| e.into_inner()).reset();
        self.key_word = 0;
        self.key_step = 0;
        self.opt_key_word = 0;
        self.opt_key_step = 0;
        self.opt_unlocked = false;
        self.pgerr = false;
    }
}

/// The `FLASH` register file, table-driven from the SVD.
#[derive(Debug)]
pub struct FlashF1 {
    inner: RegisterFile<FlashBehavior>,
    irq_override: Option<u8>,
}

impl FlashF1 {
    /// A new `FLASH` controller at the STM32F1 base address sharing `gate`.
    ///
    /// # Panics
    /// Panics if the generated device tables do not contain the `FLASH`
    /// peripheral (a build-time invariant enforced by conformance tests).
    #[must_use]
    pub fn new(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self::for_device::<stm32f103::Stm32f103>(gate)
    }

    /// A new `FLASH` controller on another chip's device tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain the `FLASH` peripheral.
    #[must_use]
    pub fn for_device<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        // F0 tables name it `Flash` (F1/F4 use `FLASH`); same controller.
        let def = D::peripheral("FLASH")
            .or_else(|| D::peripheral("Flash"))
            .expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashBehavior::new(gate)),
            irq_override: None,
        }
    }

    /// Override the NVIC IRQ number when the SVD IRQ is scrambled (e.g. STM32F030 `FLASH` = IRQ 3).
    #[must_use]
    pub fn with_irq(mut self, irq: u8) -> Self {
        self.irq_override = Some(irq);
        self
    }
}

impl Peripheral for FlashF1 {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        // WRPR@0x20 is marked Access::ReadOnly in stm32f103 SVD, so bypass the
        // RegisterFile RO short-circuit to run FlashBehavior's unlock-gated write.
        let base = self.inner.ranges()[0].base;
        if addr >= base + WRPR && addr < base + WRPR + 4 {
            let shift = (addr - (base + WRPR)) * 8;
            self.inner.with_view(|view, beh| {
                let w = beh.on_write(view, WRPR, val, shift);
                view.set(WRPR, w);
            });
            return Ok(());
        }
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn name(&self) -> &'static str {
        "flash"
    }
}

impl InterruptSource for FlashF1 {
    fn exception_number(&self) -> Option<u8> {
        self.irq_override
            .map(|n| 16 + n)
            .or_else(|| self.inner.exception_number())
    }

    fn pending(&self) -> u32 {
        self.inner.pending()
    }

    fn acknowledge(&mut self, lines: u32) {
        self.inner.acknowledge(lines);
    }
}

/// `SR.EOP` on the F4 controller (bit 0, not bit 5 as on the F1).
const SR4_EOP: u32 = 1 << 0;
/// `SR.WRPERR` on the F4 controller.
const SR4_WRPERR: u32 = 1 << 4;

/// `CR.PG`: programming mode enabled.
const CR4_PG: u32 = 1 << 0;
/// `CR.SER`: sector-erase mode.
const CR4_SER: u32 = 1 << 1;
/// `CR.MER`: mass-erase mode.
const CR4_MER: u32 = 1 << 2;
/// `CR.SNB`: the selected sector, bits 3..=7 (5 bits on dual-bank 2 MiB F42x/F43x).
const CR4_SNB_SHIFT: u32 = 3;
const CR4_SNB_MASK: u32 = 0x1F;
/// `CR.STRT`: start the selected erase.
const CR4_STRT: u32 = 1 << 16;
/// `CR.EOPIE`: interrupt enable for `EOP`.
const CR4_EOPIE: u32 = 1 << 24;
/// `CR.ERRIE`: interrupt enable for error flags.
const CR4_ERRIE: u32 = 1 << 25;
/// `CR.LOCK`: the controller is locked against writes.
const CR4_LOCK: u32 = 1 << 31;

/// `KEYR` lives at register offset `0x04`.
const KEYR4: u32 = 0x04;
/// `SR` lives at register offset `0x0c`.
const SR4: u32 = 0x0c;
/// `CR` lives at register offset `0x10`.
const CR4: u32 = 0x10;

/// STM32F407 1 MiB sector boundaries (RM0090 Table 5): 4×16 KiB, 1×64 KiB, 7×128 KiB (12 sectors).
const F407_SECTORS: [u32; 13] = [
    0x00000, 0x04000, 0x08000, 0x0C000, 0x10000, 0x20000, 0x40000, 0x60000, 0x80000, 0xA0000,
    0xC0000, 0xE0000, 0x100000,
];

/// STM32F42x/43x 2 MiB dual-bank sector boundaries (RM0090 Table 6): two 1 MiB banks (24 sectors).
/// On silicon SNB 0..=11 select Bank 1 (0x00000..0x100000) and SNB 16..=27 select Bank 2
/// (0x100000..0x200000); we map SNB 16..=27 onto indices 12..=23 (and also accept 12..=23).
const F429_BANK2_OFFSET: u32 = 0x10_0000;

/// STM32F74x/F75x (1 MiB) and STM32F76x/F77x single-bank (2 MiB) sector boundaries
/// (RM0385 Table 3 / RM0410 Table 4): 4×32 KiB, 1×128 KiB, 7×256 KiB (12 sectors).
const F7_SINGLE_BANK_SECTORS: [u32; 13] = [
    0x00000, 0x08000, 0x10000, 0x18000, 0x20000, 0x40000, 0x80000, 0xC0000, 0x100000, 0x140000,
    0x180000, 0x1C0000, 0x200000,
];

/// The F4 flash controller's register side effects: `KEYR` unlock, the
/// `CR`-driven program/sector/mass-erase protocol against the shared gate, and
/// `SR` synthesis. The register layout differs from the F1 controller — `ACR`
/// replaces the alias window, `SER`+`SNB` select a sector for erase, and `EOP`
/// lives at `SR` bit 0 — but the memory gate is the same [`FlashGate`].
#[derive(Debug)]
struct FlashF4Behavior {
    gate: Arc<Mutex<FlashGate>>,
    /// The KEYR word being assembled from byte-lane writes.
    key_word: u32,
    /// Which key of the unlock sequence has been seen (`0`, `1`, or `2`).
    key_step: u8,
    /// H7 `OPTSR_PRG` latched value and `SWAP_BANK` state.
    optsr_prg: u32,
    optsr_cur_swap: bool,
    opt_change_err: bool,
    /// STM32F74x/F75x/F76x/F77x 256-bit bus single-bank 32/128/256 KiB sector geometry.
    f7_wide_sectors: bool,
    /// True once software explicitly wrote `OPTCR@0x14` (tracks F76x/F77x `nDBANK@29` changes).
    optcr_written: bool,
}

impl FlashF4Behavior {
    fn new(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            optsr_prg: 0,
            optsr_cur_swap: false,
            opt_change_err: false,
            f7_wide_sectors: false,
            optcr_written: false,
        }
    }

    fn unlock_write(&mut self, word: u32) -> bool {
        match (self.key_step, word) {
            (0, KEY1) => {
                self.key_step = 1;
                false
            }
            (1, KEY2) => {
                self.gate.lock().unwrap_or_else(|e| e.into_inner()).unlocked = true;
                self.key_step = 0;
                true
            }
            _ => {
                self.key_step = 0;
                false
            }
        }
    }
}

impl Behavior for FlashF4Behavior {
    // Unlock/program/erase complete synchronously; timing is latency math.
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
            KEYR4 => {
                // Reassemble the full 32-bit key word from the byte lanes.
                self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    let word = self.key_word;
                    if self.unlock_write(word) {
                        // `CR.LOCK` is bit 31, a different byte lane from the
                        // mode bits, so a later byte write would merge the stale
                        // stored bit back and re-lock the gate; drop it now.
                        view.set(CR4, view.get(CR4) & !CR4_LOCK);
                    }
                }
                view.merged(KEYR4, val, shift)
            }
            SR4 => {
                // Write-1-to-clear on the synthesized status flags.
                let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                let mask = u32::from(val) << shift;
                if mask & SR4_EOP != 0 {
                    gate.eop = false;
                }
                if mask & SR4_WRPERR != 0 {
                    gate.wrprterr = false;
                }
                let stored = view.get(SR4) & !mask;
                drop(gate);
                stored
            }
            CR4 => {
                let word = view.merged(CR4, val, shift);
                let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                if !gate.unlocked {
                    // Locked controllers ignore `CR` writes entirely.
                    let stored = view.get(CR4);
                    drop(gate);
                    return stored;
                }
                if word & CR4_LOCK != 0 {
                    gate.unlocked = false;
                }
                gate.program = word & CR4_PG != 0;
                if word & CR4_STRT != 0 {
                    if word & CR4_MER != 0 {
                        gate.eop = true;
                        gate.erase = Some(FlashErase::Mass);
                    } else if word & CR4_SER != 0 {
                        let region = gate.region;
                        let raw_snb = usize::from(((word >> CR4_SNB_SHIFT) & CR4_SNB_MASK) as u8);
                        let f7_dual_bank = self.f7_wide_sectors
                            && region.len > F429_BANK2_OFFSET
                            && self.optcr_written
                            && view
                                .try_get(0x14)
                                .is_some_and(|optcr| optcr & (1 << 29) == 0);
                        let (base, len) = if self.f7_wide_sectors && !f7_dual_bank {
                            let idx = raw_snb.min(F7_SINGLE_BANK_SECTORS.len() - 2);
                            let off = F7_SINGLE_BANK_SECTORS[idx];
                            let size = F7_SINGLE_BANK_SECTORS[idx + 1] - off;
                            (region.base + off, size)
                        } else {
                            let dual_bank = region.len > F429_BANK2_OFFSET;
                            let (bank_off, local_snb) = if dual_bank && raw_snb >= 16 {
                                (
                                    F429_BANK2_OFFSET,
                                    (raw_snb - 16).min(F407_SECTORS.len() - 2),
                                )
                            } else if dual_bank && raw_snb >= 12 {
                                (
                                    F429_BANK2_OFFSET,
                                    (raw_snb - 12).min(F407_SECTORS.len() - 2),
                                )
                            } else {
                                (0, raw_snb.min(F407_SECTORS.len() - 2))
                            };
                            let off = F407_SECTORS[local_snb];
                            let size = F407_SECTORS[local_snb + 1] - off;
                            (region.base + bank_off + off, size)
                        };
                        gate.eop = true;
                        gate.erase = Some(FlashErase::Range(base, len));
                    }
                    // `STRT` self-clears on silicon.
                    let stored = word & !CR4_STRT;
                    drop(gate);
                    stored
                } else {
                    drop(gate);
                    word
                }
            }
            0x14 => {
                // `OPTCR@0x14`: track explicit writes so F76x/F77x `nDBANK@29` can select dual-bank.
                self.optcr_written = true;
                view.merged(offset, val, shift)
            }
            WRPR => {
                // H7 `OPTSR_PRG@0x20` shares offset with F4 `WRPR`; detect H7 by
                // presence of `OPTSR_CUR@0x1C`.
                if view.try_get(0x1C).is_some() {
                    let word = view.merged(offset, val, shift);
                    self.optsr_prg = word;
                    self.optsr_cur_swap = word & (1 << 31) != 0;
                    self.opt_change_err = true;
                    word
                } else if self.gate.lock().unwrap_or_else(|e| e.into_inner()).unlocked {
                    view.merged(WRPR, val, shift)
                } else {
                    view.get(WRPR)
                }
            }
            0x24 => {
                // H7 `OPTCCR@0x24` — W1C `CLR_OPTCHANGEERR@30`
                if view.try_get(0x1C).is_some() {
                    let word = view.merged(offset, val, shift);
                    if word & (1 << 30) != 0 {
                        self.opt_change_err = false;
                    }
                    view.get(offset)
                } else {
                    view.merged(offset, val, shift)
                }
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        let gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        let mut synth = match offset {
            SR4 => {
                value
                    | if gate.eop { SR4_EOP } else { 0 }
                    | if gate.wrprterr { SR4_WRPERR } else { 0 }
            }
            CR4 => {
                // `LOCK` reflects the gate and `STRT` never reads back set.
                (value & !(CR4_STRT | CR4_LOCK)) | if gate.unlocked { 0 } else { CR4_LOCK }
            }
            _ => value,
        };
        drop(gate);
        // H7 `OPTSR_CUR@0x1C` — SWAP_BANK@31 + OPTCHANGEERR@30
        if offset == 0x1C && view.try_get(0x1C).is_some() {
            if self.optsr_cur_swap {
                synth |= 1 << 31;
            }
            if self.opt_change_err {
                synth |= 1 << 30;
            }
        }
        if offset == 0x20 && view.try_get(0x1C).is_some() {
            synth = self.optsr_prg;
        }
        synth
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let cr = view.get(CR4);
        let gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        let error = gate.wrprterr && cr & CR4_ERRIE != 0;
        let done = gate.eop && cr & CR4_EOPIE != 0;
        drop(gate);
        u32::from(error || done)
    }

    fn reset(&mut self) {
        self.gate.lock().unwrap_or_else(|e| e.into_inner()).reset();
        self.key_word = 0;
        self.key_step = 0;
        self.optsr_prg = 0;
        self.optsr_cur_swap = false;
        self.opt_change_err = false;
        self.optcr_written = false;
    }
}

/// The F4 `FLASH` register file, table-driven from the SVD.
#[derive(Debug)]
pub struct FlashF4 {
    inner: RegisterFile<FlashF4Behavior>,
}

impl FlashF4 {
    /// A new `FLASH` controller on another chip's device tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain the `FLASH` peripheral.
    #[must_use]
    pub fn for_device<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("FLASH")
            .or_else(|| D::peripheral("Flash"))
            .expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashF4Behavior::new(gate)),
        }
    }

    /// Select STM32F74x/F75x/F76x/F77x 32/128/256 KiB single-bank sector geometry
    /// (RM0385 Table 3 / RM0410 Table 4), honoring `OPTCR.nDBANK@29` on 2 MiB parts.
    #[must_use]
    pub fn with_f7_wide_sectors(mut self) -> Self {
        self.inner.behavior_mut().f7_wide_sectors = true;
        self
    }
}

impl Peripheral for FlashF4 {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn name(&self) -> &'static str {
        "flash"
    }
}

impl InterruptSource for FlashF4 {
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

/// H7 `KEYR1` lives at register offset `0x04` (`KEYR2` at `0x104`).
const H7_KEYR1: u32 = 0x04;
/// H7 bank-1 control/status/clear at `0x0C`/`0x10`/`0x14` (bank 2 +`0x100`).
const H7_CR1: u32 = 0x0C;
const H7_SR1: u32 = 0x10;
const H7_CCR1: u32 = 0x14;
const H7_CR2: u32 = 0x10C;
const H7_OPTKEYR: u32 = 0x08;
const H7_OPTCR: u32 = 0x18;
const H7_OPTSR_CUR: u32 = 0x1C;
const H7_OPTSR_PRG: u32 = 0x20;
const H7_KEYR2: u32 = 0x104;
const H7_SR2: u32 = 0x110;
const H7_CCR2: u32 = 0x114;
const H7_OPTKEY1: u32 = 0x0819_2A3B;
const H7_OPTKEY2: u32 = 0x4C5D_6E7F;
/// H7 `CR` bits: `LOCK` 0, `PG` 1, `SER` 2, `BER` 3, `START` 7, `SNB` 8:3,
/// `EOPIE` 16, `WRPERRIE` 17.
const H7_LOCK: u32 = 1 << 0;
const H7_PG: u32 = 1 << 1;
const H7_SER: u32 = 1 << 2;
const H7_BER: u32 = 1 << 3;
const H7_START: u32 = 1 << 7;
const H7_EOPIE: u32 = 1 << 16;
const H7_WRPERRIE: u32 = 1 << 17;
/// H7 `SR` bits: `EOP` 16, `WRPERR` 17 (`BSY` reads 0: instant completion).
const H7_EOP: u32 = 1 << 16;
const H7_WRPERR: u32 = 1 << 17;

/// The H7 flash controller's register side effects (dual bank).
#[derive(Debug)]
struct FlashH7Behavior {
    gate: Arc<Mutex<FlashGate>>,
    /// The `KEYR1` word being assembled from byte-lane writes.
    key_word: u32,
    /// Which key of the bank 1 unlock sequence has been seen.
    key_step: u8,
    /// The `KEYR2` word being assembled from byte-lane writes.
    key_word2: u32,
    /// Which key of the bank 2 unlock sequence has been seen.
    key_step2: u8,
    /// Option-byte unlock word/step and unlock state.
    opt_word: u32,
    opt_step: u8,
    opt_unlocked: bool,
}

impl FlashH7Behavior {
    const fn new(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            key_word2: 0,
            key_step2: 0,
            opt_word: 0,
            opt_step: 0,
            opt_unlocked: false,
        }
    }

    fn unlock_write(&mut self, bank: u8, word: u32) {
        let step = if bank == 0 {
            &mut self.key_step
        } else {
            &mut self.key_step2
        };
        match (*step, word) {
            (0, KEY1) => *step = 1,
            (1, KEY2) => {
                let mut g = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                if bank == 0 {
                    g.unlocked = true;
                } else {
                    g.unlocked2 = true;
                }
                *step = 0;
            }
            _ => *step = 0,
        }
    }

    /// Program/erase control for bank `bank` (`0`/`1`): returns the word to
    /// store. Locked banks ignore `CR` writes entirely (bank 2 is always
    /// locked: the table marks `KEYR2` read-only so its unlock sequence
    /// never reaches the model — documented).
    fn cr_write(&mut self, view: &mut Registers<&mut [u32]>, bank: u8, word: u32) -> u32 {
        let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        let unlocked = if bank == 0 {
            gate.unlocked
        } else {
            gate.unlocked2
        };
        if !unlocked {
            drop(gate);
            return if bank == 0 {
                view.get(H7_CR1)
            } else {
                view.get(H7_CR2)
            };
        }
        if word & H7_LOCK != 0 {
            if bank == 0 {
                gate.unlocked = false;
            } else {
                gate.unlocked2 = false;
            }
        }
        if bank == 0 {
            gate.program = word & H7_PG != 0;
        } else {
            gate.program2 = word & H7_PG != 0;
        }
        if word & H7_START != 0 {
            // Sectors are `region/16` (`H743` 2 MiB: 8×128 KiB per bank).
            let sector = gate.region.len / 16;
            let bank_base = gate.region.base + u32::from(bank) * gate.region.len / 2;
            if word & H7_BER != 0 {
                gate.eop = true;
                gate.eop_bank = bank;
                gate.erase = Some(FlashErase::Range(bank_base, gate.region.len / 2));
            } else if word & H7_SER != 0 {
                let snb = (word >> 8) & 0x7;
                gate.eop = true;
                gate.eop_bank = bank;
                gate.erase = Some(FlashErase::Range(bank_base + snb * sector, sector));
            }
            // `START` self-clears on silicon.
            let stored = word & !H7_START;
            drop(gate);
            stored
        } else {
            drop(gate);
            word
        }
    }

    /// Clear-on-write status for bank `bank`: `CCR` clears the gate's
    /// latched flags when they belong to this bank; the register reads 0.
    fn ccr_write(&mut self, bank: u8, mask: u32) {
        let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        if mask & H7_EOP != 0 && gate.eop_bank == bank {
            gate.eop = false;
        }
        if mask & H7_WRPERR != 0 && gate.err_bank == bank {
            gate.wrprterr = false;
        }
    }
}

impl Behavior for FlashH7Behavior {
    // Unlock/program/erase complete synchronously; timing is latency math.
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
            H7_KEYR1 => {
                // Reassemble the full 32-bit key word from the byte lanes.
                self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    let word = self.key_word;
                    self.unlock_write(0, word);
                }
                view.merged(H7_KEYR1, val, shift)
            }
            H7_KEYR2 => {
                self.key_word2 = (self.key_word2 & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    let word = self.key_word2;
                    self.unlock_write(1, word);
                }
                view.merged(H7_KEYR2, val, shift)
            }
            H7_OPTKEYR => {
                self.opt_word = (self.opt_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    match (self.opt_step, self.opt_word) {
                        (0, H7_OPTKEY1) => self.opt_step = 1,
                        (1, H7_OPTKEY2) => {
                            self.opt_unlocked = true;
                            self.opt_step = 0;
                            view.set(H7_OPTCR, view.get(H7_OPTCR) & !1);
                        }
                        _ => self.opt_step = 0,
                    }
                }
                view.merged(H7_OPTKEYR, val, shift)
            }
            H7_OPTCR => {
                if !self.opt_unlocked {
                    return view.get(H7_OPTCR);
                }
                let word = view.merged(H7_OPTCR, val, shift);
                if shift == 24 {
                    if word & 1 != 0 {
                        self.opt_unlocked = false;
                    }
                    if word & (1 << 1) != 0 {
                        let prg = view.get(H7_OPTSR_PRG);
                        view.set(H7_OPTSR_CUR, prg);
                        return word & !(1 << 1);
                    }
                }
                word
            }
            H7_CR1 => {
                // `SNB` (byte 1) arrives after `START` (byte 0) in a word
                // store, so side effects apply on word completion (lane 3)
                // when the full control word is assembled; HAL control
                // writes are word-wide.
                let word = view.merged(H7_CR1, val, shift);
                if shift == 24 {
                    self.cr_write(view, 0, word)
                } else {
                    word
                }
            }
            H7_CR2 => {
                let word = view.merged(H7_CR2, val, shift);
                if shift == 24 {
                    self.cr_write(view, 1, word)
                } else {
                    word
                }
            }
            H7_SR1 | H7_SR2 => {
                // Status clears through `CCR`; `SR` writes are swallowed.
                view.get(offset)
            }
            H7_CCR1 => {
                let mask = u32::from(val) << shift;
                self.ccr_write(0, mask);
                0
            }
            H7_CCR2 => {
                let mask = u32::from(val) << shift;
                self.ccr_write(1, mask);
                0
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        let gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        let synth = match offset {
            H7_SR1 | H7_SR2 => {
                let bank = u8::from(offset != H7_SR1);
                value
                    | if gate.eop && gate.eop_bank == bank {
                        H7_EOP
                    } else {
                        0
                    }
                    | if gate.wrprterr && gate.err_bank == bank {
                        H7_WRPERR
                    } else {
                        0
                    }
            }
            H7_CR1 | H7_CR2 => {
                // `LOCK` reflects the gate and `START` never reads back set.
                let bank = u8::from(offset != H7_CR1);
                let unlocked = if bank == 0 {
                    gate.unlocked
                } else {
                    gate.unlocked2
                };
                (value & !(H7_START | H7_LOCK)) | if unlocked { 0 } else { H7_LOCK }
            }
            _ => value,
        };
        drop(gate);
        synth
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        let bank_pending = |cr: u32, bank: u8| {
            let error = gate.wrprterr && gate.err_bank == bank && cr & H7_WRPERRIE != 0;
            let done = gate.eop && gate.eop_bank == bank && cr & H7_EOPIE != 0;
            error || done
        };
        let hit = bank_pending(view.get(H7_CR1), 0) | bank_pending(view.get(H7_CR2), 1);
        drop(gate);
        u32::from(hit)
    }

    fn reset(&mut self) {
        self.gate.lock().unwrap_or_else(|e| e.into_inner()).reset();
        self.key_word = 0;
        self.key_step = 0;
        self.key_word2 = 0;
        self.key_step2 = 0;
        self.opt_word = 0;
        self.opt_step = 0;
        self.opt_unlocked = false;
    }
}

/// The H7 `Flash` register file, table-driven from the SVD.
#[derive(Debug)]
pub struct FlashH7 {
    inner: RegisterFile<FlashH7Behavior>,
}

impl FlashH7 {
    /// A new H7 `Flash` controller on another chip's device tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain the `Flash`
    /// peripheral.
    #[must_use]
    pub fn for_device<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("Flash")
            .or_else(|| D::peripheral("FLASH"))
            .expect("generated tables contain Flash");
        Self {
            inner: RegisterFile::new(def, FlashH7Behavior::new(gate)),
        }
    }
}

impl Peripheral for FlashH7 {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn name(&self) -> &'static str {
        "flash"
    }
}

impl InterruptSource for FlashH7 {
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

/// L4 `KEYR` at `0x08`, `SR` at `0x10`, `CR` at `0x14`.
const L4_KEYR: u32 = 0x08;
const L4_SR: u32 = 0x10;
const L4_CR: u32 = 0x14;
/// L4 `CR` bits: `PG` 0, `PER` 1, `MER1` 2, `PNB` 3:8, `BKER` 11,
/// `MER2` 15, `START` 16, `EOPIE` 24, `ERRIE` 25, `LOCK` 31.
const L4_PG: u32 = 1 << 0;
const L4_PER: u32 = 1 << 1;
const L4_MER1: u32 = 1 << 2;
const L4_MER2: u32 = 1 << 15;
const L4_START: u32 = 1 << 16;
const L4_EOPIE: u32 = 1 << 24;
const L4_ERRIE: u32 = 1 << 25;
const L4_LOCK: u32 = 1 << 31;
/// L4 `SR` bits: `EOP` 0, `WRPERR` 4 (`BSY` reads 0: instant completion).
const L4_EOP: u32 = 1 << 0;
const L4_WRPERR: u32 = 1 << 4;

/// The L4 flash controller's register side effects (single `SR`/`CR` pair
/// over two 256-page banks; pages are `gate.page_size`).
const G0_OPTKEYR: u32 = 0x0C;
const G0_OPTSTRT: u32 = 1 << 17;
const G0_OPTLOCK: u32 = 1 << 30;
const G0_OPTKEY1: u32 = 0x0819_2A3B;
const G0_OPTKEY2: u32 = 0x4C5D_6E7F;

#[derive(Debug)]
struct FlashL4Behavior {
    gate: Arc<Mutex<FlashGate>>,
    /// The `KEYR` word being assembled from byte-lane writes.
    key_word: u32,
    /// Which key of the unlock sequence has been seen (`0`, `1`, or `2`).
    key_step: u8,
    /// Option-byte unlock word/step/state (G0 `OPTKEYR@0x0C`, `OPTLOCK@30`).
    opt_key_word: u32,
    opt_key_step: u8,
    opt_unlocked: bool,
    /// STM32G0 layout (`BKER@13`, `PNB` 10-bit mask, single-bank mass erase).
    is_g0: bool,
    /// STM32U5 layout (`OPTKEYR@0x10`, `NSSR@0x20`, `NSCR@0x28`, RM0456 §7).
    is_u5: bool,
    /// STM32L5 layout (same offsets as U5, 7-bit `NSPNB[9:3]` mask `0x7F`, RM0438 §6).
    is_l5: bool,
    is_wba: bool,
    /// STM32H5 layout (`NSKEYR@0x04`, `OPTKEYR@0x0C`, `NSSR@0x20`, `NSCR@0x28`,
    /// `NSCCR@0x30`, `LOCK@0`, `PG@1`, `SER@2`, `BER@3`, `STRT@5`, `SNB[12:6]`,
    /// `MER@15`, `BKSEL@31`, RM0481 §7 / RM0492 §7).
    is_h5: bool,
    /// Latched `NSCR.STRT@5` from byte-lane 0 so a single 32-bit `NSCR` write
    /// executes erase after `SNB` (byte 1) and `BKSEL` (byte 3) have landed.
    h5_start_latched: bool,
}

impl FlashL4Behavior {
    const fn new(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            opt_key_word: 0,
            opt_key_step: 0,
            opt_unlocked: false,
            is_g0: false,
            is_u5: false,
            is_l5: false,
            is_wba: false,
            is_h5: false,
            h5_start_latched: false,
        }
    }

    const fn new_g0(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            opt_key_word: 0,
            opt_key_step: 0,
            opt_unlocked: false,
            is_g0: true,
            is_u5: false,
            is_l5: false,
            is_wba: false,
            is_h5: false,
            h5_start_latched: false,
        }
    }

    const fn new_u5(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            opt_key_word: 0,
            opt_key_step: 0,
            opt_unlocked: false,
            is_g0: false,
            is_u5: true,
            is_l5: false,
            is_wba: false,
            is_h5: false,
            h5_start_latched: false,
        }
    }

    const fn new_l5(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            opt_key_word: 0,
            opt_key_step: 0,
            opt_unlocked: false,
            is_g0: false,
            is_u5: true,
            is_l5: true,
            is_wba: false,
            is_h5: false,
            h5_start_latched: false,
        }
    }

    const fn new_wba(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            opt_key_word: 0,
            opt_key_step: 0,
            opt_unlocked: false,
            is_g0: false,
            is_u5: true,
            is_l5: false,
            is_wba: true,
            is_h5: false,
            h5_start_latched: false,
        }
    }

    const fn new_h5(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            key_word: 0,
            key_step: 0,
            opt_key_word: 0,
            opt_key_step: 0,
            opt_unlocked: false,
            is_g0: false,
            is_u5: false,
            is_l5: false,
            is_wba: false,
            is_h5: true,
            h5_start_latched: false,
        }
    }

    const fn keyr_off(&self) -> u32 {
        if self.is_h5 {
            0x04
        } else {
            L4_KEYR
        }
    }

    const fn optkeyr_off(&self) -> u32 {
        if self.is_u5 {
            0x10
        } else {
            G0_OPTKEYR
        }
    }

    const fn sr_off(&self) -> u32 {
        if self.is_u5 || self.is_h5 {
            0x20
        } else {
            L4_SR
        }
    }

    const fn cr_off(&self) -> u32 {
        if self.is_u5 || self.is_h5 {
            0x28
        } else {
            L4_CR
        }
    }

    fn unlock_write(&mut self, word: u32) {
        match (self.key_step, word) {
            (0, KEY1) => self.key_step = 1,
            (1, KEY2) => {
                self.gate.lock().unwrap_or_else(|e| e.into_inner()).unlocked = true;
                self.key_step = 0;
            }
            _ => self.key_step = 0,
        }
    }
}

impl Behavior for FlashL4Behavior {
    // Unlock/program/erase complete synchronously; timing is latency math.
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
        let keyr_off = self.keyr_off();
        let optkeyr_off = self.optkeyr_off();
        let sr_off = self.sr_off();
        let cr_off = self.cr_off();
        if self.is_h5 {
            match offset {
                0x04 => {
                    self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                    if shift == 24 {
                        let word = self.key_word;
                        self.unlock_write(word);
                    }
                    return view.merged(0x04, val, shift);
                }
                0x0C => {
                    self.opt_key_word =
                        (self.opt_key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                    if shift == 24 {
                        match (self.opt_key_step, self.opt_key_word) {
                            (0, G0_OPTKEY1) => self.opt_key_step = 1,
                            (1, G0_OPTKEY2) => {
                                self.opt_unlocked = true;
                                self.opt_key_step = 0;
                            }
                            _ => self.opt_key_step = 0,
                        }
                    }
                    return view.merged(0x0C, val, shift);
                }
                0x30 => {
                    // RM0481 §7.9.11: NSCCR@0x30 W1C clears NSSR@0x20 flags (EOP@16, WRPERR@17).
                    let mask = u32::from(val) << shift;
                    let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                    if mask & (1 << 16) != 0 {
                        gate.eop = false;
                    }
                    if mask & (1 << 17) != 0 {
                        gate.wrprterr = false;
                    }
                    drop(gate);
                    if let Some(sr) = view.try_get(0x20) {
                        view.try_set(0x20, sr & !mask);
                    }
                    return 0;
                }
                0x28 => {
                    // RM0481 §7.9.10: NSCR@0x28 LOCK@0, PG@1, SER@2, BER@3, STRT@5,
                    // SNB[12:6], MER@15, EOPIE@16, WRPERRIE@17, BKSEL@31.
                    const H5_LOCK: u32 = 1 << 0;
                    const H5_PG: u32 = 1 << 1;
                    const H5_SER: u32 = 1 << 2;
                    const H5_BER: u32 = 1 << 3;
                    const H5_STRT: u32 = 1 << 5;
                    const H5_MER: u32 = 1 << 15;
                    const H5_BKSEL: u32 = 1 << 31;

                    let lane = u32::from(val) << shift;
                    let word = (view.merged(0x28, val, shift) & !H5_LOCK) | (lane & H5_LOCK);
                    let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                    if !gate.unlocked {
                        let stored = view.get(0x28);
                        drop(gate);
                        return stored;
                    }
                    if shift == 0 && (lane & H5_LOCK != 0) {
                        gate.unlocked = false;
                    }
                    gate.program = word & H5_PG != 0;
                    if shift == 0 && (lane & H5_STRT != 0) {
                        self.h5_start_latched = true;
                    }
                    if shift == 24 && (self.h5_start_latched || word & H5_STRT != 0) {
                        self.h5_start_latched = false;
                        let bank = u8::from(word & H5_BKSEL != 0);
                        let bank_len = gate.region.len / 2;
                        let bank_base = gate.region.base + u32::from(bank) * bank_len;
                        if word & H5_MER != 0 {
                            gate.eop = true;
                            gate.eop_bank = 0;
                            gate.erase = Some(FlashErase::Range(gate.region.base, gate.region.len));
                        } else if word & H5_BER != 0 {
                            gate.eop = true;
                            gate.eop_bank = bank;
                            gate.erase = Some(FlashErase::Range(bank_base, bank_len));
                        } else if word & H5_SER != 0 {
                            let snb = (word >> 6) & 0x7F;
                            gate.eop = true;
                            gate.eop_bank = bank;
                            gate.erase = Some(FlashErase::Page(bank_base + snb * gate.page_size));
                        }
                        drop(gate);
                        return word & !H5_STRT;
                    }
                    drop(gate);
                    return word & !H5_STRT;
                }
                _ => return view.merged(offset, val, shift),
            }
        }
        match offset {
            o if o == keyr_off => {
                // Reassemble the full 32-bit key word from the byte lanes.
                self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    let word = self.key_word;
                    self.unlock_write(word);
                }
                view.merged(keyr_off, val, shift)
            }
            o if o == optkeyr_off => {
                self.opt_key_word =
                    (self.opt_key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    match (self.opt_key_step, self.opt_key_word) {
                        (0, G0_OPTKEY1) => self.opt_key_step = 1,
                        (1, G0_OPTKEY2) => {
                            self.opt_unlocked = true;
                            self.opt_key_step = 0;
                        }
                        _ => self.opt_key_step = 0,
                    }
                }
                view.merged(optkeyr_off, val, shift)
            }
            o if o == sr_off => {
                // Write-1-to-clear on the synthesized status flags.
                let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                let mask = u32::from(val) << shift;
                if mask & L4_EOP != 0 {
                    gate.eop = false;
                }
                if mask & L4_WRPERR != 0 {
                    gate.wrprterr = false;
                }
                let stored = view.get(sr_off) & !mask;
                drop(gate);
                stored
            }
            o if o == cr_off => {
                // `START` (byte 2) always lands after `PNB` (bytes 0-1) in
                // a word store, so per-lane evaluation is exact here.
                // `LOCK` (byte 3) is gate-owned: the stored reset word
                // carries it, so only an explicit lane-3 `LOCK=1` write
                // relocks — otherwise stale storage would re-lock on
                // every control write (reads synthesize `LOCK` anyway).
                let word = view.merged(cr_off, val, shift) & !L4_LOCK
                    | (u32::from(val) << shift) & L4_LOCK;
                let mut gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                if !gate.unlocked {
                    // Locked controllers ignore `CR` writes entirely.
                    let stored = view.get(cr_off);
                    drop(gate);
                    return stored;
                }
                if word & L4_LOCK != 0 {
                    gate.unlocked = false;
                }
                gate.program = word & L4_PG != 0;
                if (u32::from(val) << shift) & G0_OPTLOCK != 0 {
                    self.opt_unlocked = false;
                }
                if word & L4_START != 0 {
                    // `BKER` is bit 13 on G0 vs bit 11 on L4.
                    let bker_bit = if self.is_g0 { 1 << 13 } else { 1 << 11 };
                    let pnb_mask = if self.is_g0 {
                        0x3FF
                    } else if self.is_l5 || self.is_wba {
                        0x7F
                    } else {
                        0xFF
                    };
                    let bank = if self.is_wba {
                        0
                    } else {
                        u8::from(word & bker_bit != 0)
                    };
                    let bank_len = if self.is_wba || (self.is_g0 && !gate.dual_bank) {
                        gate.region.len
                    } else {
                        gate.region.len / 2
                    };
                    let bank_base = gate.region.base + u32::from(bank) * bank_len;
                    let mer1 = word & L4_MER1 != 0;
                    let mer2 = !self.is_wba && (word & L4_MER2 != 0);
                    if mer1 || mer2 {
                        gate.eop = true;
                        if mer1 && mer2 {
                            gate.eop_bank = 0;
                            gate.erase = Some(FlashErase::Range(gate.region.base, gate.region.len));
                        } else if mer2 {
                            gate.eop_bank = 1;
                            gate.erase =
                                Some(FlashErase::Range(gate.region.base + bank_len, bank_len));
                        } else {
                            gate.eop_bank = 0;
                            gate.erase = Some(FlashErase::Range(gate.region.base, bank_len));
                        }
                    } else if word & L4_PER != 0 {
                        let pnb = (word >> 3) & pnb_mask;
                        gate.eop = true;
                        gate.eop_bank = bank;
                        gate.erase = Some(FlashErase::Page(bank_base + pnb * gate.page_size));
                    }
                    // `START` self-clears on silicon.
                    let stored = word & !(L4_START | G0_OPTSTRT);
                    drop(gate);
                    stored
                } else {
                    drop(gate);
                    word & !G0_OPTSTRT
                }
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        let sr_off = self.sr_off();
        let cr_off = self.cr_off();
        let gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        if self.is_h5 {
            let synth = if offset == 0x20 {
                value | if gate.eop { 1 << 16 } else { 0 } | if gate.wrprterr { 1 << 17 } else { 0 }
            } else if offset == 0x28 {
                (value & !((1 << 5) | (1 << 0))) | if gate.unlocked { 0 } else { 1 << 0 }
            } else {
                value
            };
            drop(gate);
            return synth;
        }
        let synth = if offset == sr_off {
            value | if gate.eop { L4_EOP } else { 0 } | if gate.wrprterr { L4_WRPERR } else { 0 }
        } else if offset == cr_off {
            // `LOCK` reflects the gate and `START` never reads back set.
            let mut cr = (value & !(L4_START | L4_LOCK)) | if gate.unlocked { 0 } else { L4_LOCK };
            cr = (cr & !(G0_OPTSTRT | G0_OPTLOCK)) | if self.opt_unlocked { 0 } else { G0_OPTLOCK };
            cr
        } else {
            value
        };
        drop(gate);
        synth
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let cr = view.get(self.cr_off());
        let gate = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        let (done, error) = if self.is_h5 {
            (
                gate.eop && cr & (1 << 16) != 0,
                gate.wrprterr && cr & (1 << 17) != 0,
            )
        } else {
            (
                gate.eop && cr & L4_EOPIE != 0,
                gate.wrprterr && cr & L4_ERRIE != 0,
            )
        };
        drop(gate);
        u32::from(error || done)
    }

    fn reset(&mut self) {
        self.gate.lock().unwrap_or_else(|e| e.into_inner()).reset();
        self.key_word = 0;
        self.key_step = 0;
        self.opt_key_word = 0;
        self.opt_key_step = 0;
        self.opt_unlocked = false;
        self.h5_start_latched = false;
    }
}

/// The L4 `FLASH` register file, table-driven from the SVD.
#[derive(Debug)]
pub struct FlashL4 {
    inner: RegisterFile<FlashL4Behavior>,
}

impl FlashL4 {
    /// A new L4 `FLASH` controller on another chip's device tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain the `FLASH`
    /// peripheral.
    #[must_use]
    pub fn for_device<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("FLASH").expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashL4Behavior::new(gate)),
        }
    }

    /// A new STM32G0 `FLASH` controller (`KEYR@0x08`, `OPTKEYR@0x0C`,
    /// `SR@0x10`, `CR@0x14` with `BKER@13` and `OPTLOCK@30`).
    #[must_use]
    pub fn for_g0<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("FLASH").expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashL4Behavior::new_g0(gate)),
        }
    }

    /// A new STM32U5 `FLASH` controller (`NSKEYR@0x08`, `OPTKEYR@0x10`,
    /// `NSSR@0x20`, `NSCR@0x28`, RM0456 §7).
    #[must_use]
    pub fn for_u5<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("FLASH").expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashL4Behavior::new_u5(gate)),
        }
    }

    /// A new STM32L5 `FLASH` controller (`NSKEYR@0x08`, `OPTKEYR@0x10`,
    /// `NSSR@0x20`, `NSCR@0x28`, 7-bit `NSPNB[9:3]`, RM0438 §6).
    #[must_use]
    pub fn for_l5<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("FLASH").expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashL4Behavior::new_l5(gate)),
        }
    }

    /// A new STM32WBA `FLASH` controller (`FLASH_NSKEYR@0x08`, `FLASH_OPTKEYR@0x10`,
    /// `FLASH_NSSR@0x20`, single-bank `FLASH_NSCR1@0x28` with 7-bit `PNB[9:3]`, RM0493 §7).
    #[must_use]
    pub fn for_wba<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("FLASH").expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashL4Behavior::new_wba(gate)),
        }
    }

    /// A new STM32H5 `FLASH` controller (`NSKEYR@0x04`, `OPTKEYR@0x0C`,
    /// `NSSR@0x20`, `NSCR@0x28`, `NSCCR@0x30`, RM0481 §7 / RM0492 §7).
    #[must_use]
    pub fn for_h5<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("FLASH").expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashL4Behavior::new_h5(gate)),
        }
    }
}

impl Peripheral for FlashL4 {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn name(&self) -> &'static str {
        "flash"
    }
}

impl InterruptSource for FlashL4 {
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

// ---- STM32L0 NVM / Flash controller (RM0367 §3) ----

const L0_ACR: u32 = 0x00;
const L0_PECR: u32 = 0x04;
const L0_PDKEYR: u32 = 0x08;
const L0_PEKEYR: u32 = 0x0C;
const L0_PRGKEYR: u32 = 0x10;
const L0_OPTKEYR: u32 = 0x14;
const L0_SR: u32 = 0x18;

const L0_PDKEY1: u32 = 0x0415_2637;
const L0_PDKEY2: u32 = 0xFAFB_FCFD;
const L0_PEKEY1: u32 = 0x89AB_CDEF;
const L0_PEKEY2: u32 = 0x0203_0405;
const L0_PRGKEY1: u32 = 0x8C9D_AEBF;
const L0_PRGKEY2: u32 = 0x1314_1516;
const L0_OPTKEY1: u32 = 0xFBEA_D9C8;
const L0_OPTKEY2: u32 = 0x2425_2627;

const L0_ACR_RUN_PD: u32 = 1 << 4;
const L0_PELOCK: u32 = 1 << 0;
const L0_PRGLOCK: u32 = 1 << 1;
const L0_OPTLOCK: u32 = 1 << 2;
const L0_PROG: u32 = 1 << 3;
const L0_SR_EOP: u32 = 1 << 1;
const L0_SR_ENDHV: u32 = 1 << 2;
const L0_SR_READY: u32 = 1 << 3;
const L0_SR_WRPERR: u32 = 1 << 8;

#[derive(Debug)]
struct FlashL0Behavior {
    gate: Arc<Mutex<FlashGate>>,
    pelock: bool,
    prglock: bool,
    optlock: bool,
    pd_unlocked: bool,
    key_word: u32,
    pd_step: u8,
    pe_step: u8,
    prg_step: u8,
    opt_step: u8,
}

impl FlashL0Behavior {
    const fn new(gate: Arc<Mutex<FlashGate>>) -> Self {
        Self {
            gate,
            pelock: true,
            prglock: true,
            optlock: true,
            pd_unlocked: false,
            key_word: 0,
            pd_step: 0,
            pe_step: 0,
            prg_step: 0,
            opt_step: 0,
        }
    }
}

impl Behavior for FlashL0Behavior {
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
            L0_ACR => {
                let mut word = view.merged(L0_ACR, val, shift);
                if !self.pd_unlocked {
                    word &= !L0_ACR_RUN_PD;
                } else if word & L0_ACR_RUN_PD == 0 {
                    self.pd_unlocked = false;
                }
                word
            }
            L0_PDKEYR => {
                self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    match (self.pd_step, self.key_word) {
                        (0, L0_PDKEY1) => self.pd_step = 1,
                        (1, L0_PDKEY2) => {
                            self.pd_unlocked = true;
                            self.pd_step = 0;
                        }
                        _ => self.pd_step = 0,
                    }
                }
                0
            }
            L0_PEKEYR => {
                self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 {
                    match (self.pe_step, self.key_word) {
                        (0, L0_PEKEY1) => self.pe_step = 1,
                        (1, L0_PEKEY2) => {
                            self.pelock = false;
                            self.pe_step = 0;
                        }
                        _ => self.pe_step = 0,
                    }
                }
                0
            }
            L0_PRGKEYR => {
                self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 && !self.pelock {
                    match (self.prg_step, self.key_word) {
                        (0, L0_PRGKEY1) => self.prg_step = 1,
                        (1, L0_PRGKEY2) => {
                            self.prglock = false;
                            self.prg_step = 0;
                            let mut g = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                            g.unlocked = true;
                        }
                        _ => self.prg_step = 0,
                    }
                }
                0
            }
            L0_OPTKEYR => {
                self.key_word = (self.key_word & !(0xFF << shift)) | (u32::from(val) << shift);
                if shift == 24 && !self.pelock {
                    match (self.opt_step, self.key_word) {
                        (0, L0_OPTKEY1) => self.opt_step = 1,
                        (1, L0_OPTKEY2) => {
                            self.optlock = false;
                            self.opt_step = 0;
                        }
                        _ => self.opt_step = 0,
                    }
                }
                0
            }
            L0_PECR => {
                if self.pelock {
                    return view.get(L0_PECR);
                }
                let lane = u32::from(val) << shift;
                let word = view.merged(L0_PECR, val, shift);
                if shift == 0 && (lane & L0_PELOCK != 0) {
                    self.pelock = true;
                    self.prglock = true;
                    self.optlock = true;
                    let mut g = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                    g.unlocked = false;
                    g.program = false;
                } else if shift == 0 && (lane & L0_PRGLOCK != 0) {
                    self.prglock = true;
                    let mut g = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                    g.unlocked = false;
                    g.program = false;
                } else {
                    let mut g = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                    g.program = !self.prglock && (word & L0_PROG != 0);
                }
                word
            }
            L0_SR => {
                let mask = u32::from(val) << shift;
                let mut g = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                if mask & L0_SR_EOP != 0 {
                    g.eop = false;
                }
                if mask & L0_SR_WRPERR != 0 {
                    g.wrprterr = false;
                }
                view.get(L0_SR) & !mask
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            L0_PECR => {
                let mut v = value & !(L0_PELOCK | L0_PRGLOCK | L0_OPTLOCK);
                if self.pelock {
                    v |= L0_PELOCK;
                }
                if self.prglock {
                    v |= L0_PRGLOCK;
                }
                if self.optlock {
                    v |= L0_OPTLOCK;
                }
                v
            }
            L0_SR => {
                let g = self.gate.lock().unwrap_or_else(|e| e.into_inner());
                let mut v = (value & !(L0_SR_EOP | L0_SR_WRPERR)) | L0_SR_ENDHV | L0_SR_READY;
                if g.eop {
                    v |= L0_SR_EOP;
                }
                if g.wrprterr {
                    v |= L0_SR_WRPERR;
                }
                v
            }
            _ => value,
        }
    }

    fn reset(&mut self) {
        self.pelock = true;
        self.prglock = true;
        self.optlock = true;
        self.pd_unlocked = false;
        self.key_word = 0;
        self.pd_step = 0;
        self.pe_step = 0;
        self.prg_step = 0;
        self.opt_step = 0;
        let mut g = self.gate.lock().unwrap_or_else(|e| e.into_inner());
        g.reset();
    }
}

/// STM32L0 NVM / Flash controller (`RM0367 §3`).
#[derive(Debug)]
pub struct FlashL0 {
    inner: RegisterFile<FlashL0Behavior>,
}

impl FlashL0 {
    /// Construct an STM32L0 NVM controller from device tables.
    #[must_use]
    pub fn for_device<D: Device>(gate: Arc<Mutex<FlashGate>>) -> Self {
        let def = D::peripheral("FLASH").expect("generated tables contain FLASH");
        Self {
            inner: RegisterFile::new(def, FlashL0Behavior::new(gate)),
        }
    }
}

impl Peripheral for FlashL0 {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }
    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        self.inner.read(addr)
    }
    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }
    fn reset(&mut self) {
        self.inner.reset();
    }
    fn name(&self) -> &'static str {
        "flash"
    }
}

impl InterruptSource for FlashL0 {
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

#[cfg(test)]
mod f4_tests {
    use super::{FlashErase, FlashF4, FlashGate, Region, KEY1, KEY2};
    use crate::device::{InterruptSource, Peripheral};
    use crate::error::BusError;
    use std::sync::{Arc, Mutex};

    const BASE: u32 = 0x4002_3C00;
    const KEYR: u32 = 0x04;
    const SR: u32 = 0x0c;
    const CR: u32 = 0x10;
    const EOP: u32 = 1 << 0;
    const PG: u32 = 1 << 0;
    const SER: u32 = 1 << 1;
    const MER: u32 = 1 << 2;
    const SNB: u32 = 5 << 3;
    const STRT: u32 = 1 << 16;
    const EOPIE: u32 = 1 << 24;
    const LOCK: u32 = 1 << 31;

    fn gate() -> Arc<Mutex<FlashGate>> {
        Arc::new(Mutex::new(FlashGate::new(
            Region::new(0x0800_0000, 0x10_0000),
            16 * 1024,
        )))
    }

    fn device(g: Arc<Mutex<FlashGate>>) -> FlashF4 {
        FlashF4::for_device::<crate::device::svd::stm32f407::Stm32f407>(g)
    }

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(f: &mut FlashF4, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            f.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(f: &mut FlashF4, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = f.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    fn unlock(f: &mut FlashF4) {
        write_word(f, BASE + KEYR, KEY1);
        write_word(f, BASE + KEYR, KEY2);
    }

    #[test]
    fn cr_starts_locked_and_rejects_writes() {
        let g = gate();
        let mut f = device(g.clone());
        assert_eq!(read_word(&mut f, BASE + CR), LOCK, "LOCK set at reset");
        write_word(&mut f, BASE + CR, PG);
        assert_eq!(read_word(&mut f, BASE + CR), LOCK, "locked writes ignored");
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).program);
    }

    #[test]
    fn unlock_sequence_clears_lock() {
        let g = gate();
        let mut f = device(g.clone());
        write_word(&mut f, BASE + KEYR, KEY1);
        assert_eq!(read_word(&mut f, BASE + CR), LOCK, "one key is not enough");
        write_word(&mut f, BASE + KEYR, KEY2);
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
        assert_eq!(read_word(&mut f, BASE + CR), 0, "CR.LOCK reads back clear");
    }

    #[test]
    fn sector_erase_targets_snb_range() {
        let g = gate();
        let mut f = device(g.clone());
        unlock(&mut f);
        write_word(&mut f, BASE + CR, SER | SNB | STRT);
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Range(0x0802_0000, 0x0002_0000)),
            "sector 5 spans 0x20000..=0x3FFFF"
        );
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).eop);
        assert_eq!(read_word(&mut f, BASE + CR) & STRT, 0, "STRT self-clears");
    }

    #[test]
    fn mass_erase_requests_full_region() {
        let g = gate();
        let mut f = device(g.clone());
        unlock(&mut f);
        write_word(&mut f, BASE + CR, MER | STRT);
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Mass)
        );
    }

    #[test]
    fn sr_synthesizes_and_w1c_clears_status() {
        let g = gate();
        let mut f = device(g.clone());
        assert_eq!(read_word(&mut f, BASE + SR) & EOP, 0, "SR reset clear");
        unlock(&mut f);
        write_word(&mut f, BASE + CR, MER | STRT);
        assert_eq!(read_word(&mut f, BASE + SR) & EOP, EOP, "EOP after erase");
        write_word(&mut f, BASE + SR, EOP);
        assert_eq!(read_word(&mut f, BASE + SR) & EOP, 0);
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).eop);
    }

    #[test]
    fn eop_interrupt_pends_when_enabled() {
        let g = gate();
        let mut f = device(g);
        assert_eq!(f.pending(), 0);
        unlock(&mut f);
        write_word(&mut f, BASE + CR, EOPIE | MER | STRT);
        assert_eq!(f.pending(), 1, "EOPIE raises the FLASH line");
        write_word(&mut f, BASE + SR, EOP);
        assert_eq!(f.pending(), 0);
    }

    #[test]
    fn acr_and_optcr_are_pure_latches() {
        let g = gate();
        let mut f = device(g);
        write_word(&mut f, BASE, 0x0000_0502); // ACR: LATENCY+PRFTEN
        assert_eq!(read_word(&mut f, BASE), 0x0000_0502);
        write_word(&mut f, BASE + 0x14, 0x0000_0014); // OPTCR reset
        assert_eq!(read_word(&mut f, BASE + 0x14), 0x0000_0014);
    }

    #[test]
    fn addresses_outside_the_window_are_reserved() {
        let g = gate();
        let mut f = device(g);
        assert!(matches!(f.read(BASE + 0x400), Err(BusError::Reserved)));
        assert!(matches!(f.write(BASE - 4, 0), Err(BusError::Reserved)));
    }
}

#[cfg(test)]
mod tests {
    use super::{FlashErase, FlashF1, FlashGate, Region, KEY1, KEY2};
    use crate::device::stm32::flash::{
        CR_EOPIE, CR_MER, CR_PER, CR_PG, CR_STRT, SR_EOP, SR_WRPRTERR,
    };
    use crate::device::{InterruptSource, Peripheral};
    use crate::error::BusError;
    use std::sync::{Arc, Mutex};

    const BASE: u32 = 0x4002_2000;
    const KEYR: u32 = 0x04;
    const SR: u32 = 0x0c;
    const CR: u32 = 0x10;
    const AR: u32 = 0x14;
    /// `WRPR` (F1): the write-protection register.
    const WRPR: u32 = 0x20;

    fn gate() -> Arc<Mutex<FlashGate>> {
        Arc::new(Mutex::new(FlashGate::new(
            Region::new(0x0800_0000, 0x1_0000),
            1024,
        )))
    }

    fn device(g: Arc<Mutex<FlashGate>>) -> FlashF1 {
        FlashF1::new(g)
    }

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(f: &mut FlashF1, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            f.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(f: &mut FlashF1, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = f.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    fn unlock(f: &mut FlashF1) {
        write_word(f, BASE + KEYR, KEY1);
        write_word(f, BASE + KEYR, KEY2);
    }

    #[test]
    fn cr_starts_locked_and_rejects_writes() {
        let g = gate();
        let mut f = device(g.clone());
        assert_eq!(read_word(&mut f, BASE + CR), 0x80, "LOCK set at reset");
        write_word(&mut f, BASE + CR, CR_PG);
        assert_eq!(
            read_word(&mut f, BASE + CR),
            0x80,
            "locked CR writes are ignored"
        );
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).program);
    }

    #[test]
    fn unlock_sequence_clears_lock() {
        let g = gate();
        let mut f = device(g.clone());
        write_word(&mut f, BASE + KEYR, KEY1);
        assert_eq!(
            read_word(&mut f, BASE + CR),
            0x80,
            "a single key does not unlock"
        );
        write_word(&mut f, BASE + KEYR, KEY2);
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
        assert_eq!(
            read_word(&mut f, BASE + CR),
            0,
            "CR.LOCK reads back cleared once unlocked"
        );
    }

    #[test]
    fn wrong_keys_do_not_unlock() {
        let g = gate();
        let mut f = device(g.clone());
        write_word(&mut f, BASE + KEYR, KEY1);
        write_word(&mut f, BASE + KEYR, 0xDEAD_BEEF);
        write_word(&mut f, BASE + KEYR, KEY2);
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
    }

    #[test]
    fn cr_write_sets_program_mode_after_unlock() {
        let g = gate();
        let mut f = device(g.clone());
        unlock(&mut f);
        write_word(&mut f, BASE + CR, CR_PG);
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).program);
        assert_eq!(read_word(&mut f, BASE + CR), CR_PG);
    }

    #[test]
    fn writing_lock_relocks() {
        let g = gate();
        let mut f = device(g.clone());
        unlock(&mut f);
        write_word(&mut f, BASE + CR, 0x80);
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
        assert_eq!(read_word(&mut f, BASE + CR), 0x80);
        write_word(&mut f, BASE + CR, CR_PG);
        assert!(
            !g.lock().unwrap_or_else(|e| e.into_inner()).program,
            "relocked CR ignores writes"
        );
    }

    #[test]
    fn strt_requests_erase_and_self_clears() {
        let g = gate();
        let mut f = device(g.clone());
        unlock(&mut f);
        write_word(&mut f, BASE + AR, 0x0800_0100);
        write_word(&mut f, BASE + CR, CR_PER | CR_STRT);
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Page(0x0800_0100)),
            "page erase targets AR"
        );
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).eop);
        assert_eq!(
            read_word(&mut f, BASE + CR) & CR_STRT,
            0,
            "STRT never reads back set"
        );
    }

    #[test]
    fn mass_erase_requests_full_region() {
        let g = gate();
        let mut f = device(g.clone());
        unlock(&mut f);
        write_word(&mut f, BASE + CR, CR_MER | CR_STRT);
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Mass)
        );
    }

    #[test]
    fn sr_synthesizes_and_w1c_clears_status() {
        let g = gate();
        let mut f = device(g.clone());
        assert_eq!(read_word(&mut f, BASE + SR), 0, "SR reset clear");
        unlock(&mut f);
        write_word(&mut f, BASE + CR, CR_MER | CR_STRT);
        assert_eq!(
            read_word(&mut f, BASE + SR) & SR_EOP,
            SR_EOP,
            "EOP synthesized after an operation"
        );
        // Write-1-to-clear: writing EOP drops it.
        write_word(&mut f, BASE + SR, SR_EOP);
        assert_eq!(read_word(&mut f, BASE + SR) & SR_EOP, 0);
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).eop);
    }

    #[test]
    fn rejected_writes_latch_wrprterr() {
        let g = gate();
        let mut f = device(g.clone());
        g.lock().unwrap_or_else(|e| e.into_inner()).wrprterr = true;
        assert_eq!(
            read_word(&mut f, BASE + SR) & SR_WRPRTERR,
            SR_WRPRTERR,
            "WRPRTERR reflected from the gate"
        );
        write_word(&mut f, BASE + SR, SR_WRPRTERR);
        assert_eq!(read_word(&mut f, BASE + SR) & SR_WRPRTERR, 0);
    }

    #[test]
    fn eop_interrupt_pends_when_enabled() {
        let g = gate();
        let mut f = device(g);
        assert_eq!(f.pending(), 0);
        unlock(&mut f);
        write_word(&mut f, BASE + CR, CR_EOPIE | CR_MER | CR_STRT);
        assert_eq!(f.pending(), 1, "EOPIE raises the FLASH line");
        write_word(&mut f, BASE + SR, SR_EOP);
        assert_eq!(f.pending(), 0, "clearing EOP drops the line");
    }

    #[test]
    fn addresses_outside_the_window_are_reserved() {
        let g = gate();
        let mut f = device(g);
        assert!(matches!(f.read(BASE + 0x28), Err(BusError::Reserved)));
        assert!(matches!(f.write(BASE - 4, 0), Err(BusError::Reserved)));
    }

    #[test]
    fn reset_relocks_and_clears_status() {
        let g = gate();
        let mut f = device(g.clone());
        unlock(&mut f);
        write_word(&mut f, BASE + CR, CR_MER | CR_STRT);
        f.reset();
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).eop);
        assert_eq!(g.lock().unwrap_or_else(|e| e.into_inner()).erase, None);
        assert_eq!(read_word(&mut f, BASE + CR), 0x80);
    }
}

#[cfg(test)]
mod h7_tests {
    use super::{FlashErase, FlashGate, FlashH7, Region, KEY1, KEY2};
    use crate::device::svd::stm32h743::Stm32h743;
    use crate::device::svd::Device;
    use crate::device::{InterruptSource, Peripheral};
    use std::sync::{Arc, Mutex};

    const BASE: u32 = 0x5200_2000;
    const KEYR1: u32 = 0x04;
    const CR1: u32 = 0x0C;
    const SR1: u32 = 0x10;
    const CCR1: u32 = 0x14;
    const CR2: u32 = 0x10C;
    const SR2: u32 = 0x110;
    const CCR2: u32 = 0x114;
    const FLASH_BASE: u32 = 0x0800_0000;
    const FLASH_LEN: u32 = 0x20_0000;

    fn gate() -> Arc<Mutex<FlashGate>> {
        Arc::new(Mutex::new(
            FlashGate::new(Region::new(FLASH_BASE, FLASH_LEN), 32 * 1024).dual_bank(),
        ))
    }

    fn device(g: Arc<Mutex<FlashGate>>) -> FlashH7 {
        FlashH7::for_device::<Stm32h743>(g)
    }

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(f: &mut FlashH7, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            f.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(f: &mut FlashH7, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = f.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    fn unlock(f: &mut FlashH7) {
        write_word(f, BASE + KEYR1, KEY1);
        write_word(f, BASE + KEYR1, KEY2);
    }

    #[test]
    fn table_matches_silicon_layout() {
        let def = Stm32h743::peripheral("Flash").unwrap();
        assert_eq!(def.base, BASE, "Flash base");
        for (name, offset) in [
            ("ACR", 0x00),
            ("KEYR1", 0x04),
            ("CR1", 0x0C),
            ("SR1", 0x10),
            ("CCR1", 0x14),
            ("CR2", 0x10C),
            ("SR2", 0x110),
            ("CCR2", 0x114),
        ] {
            let r = def
                .registers
                .iter()
                .find(|r| r.name == name)
                .unwrap_or_else(|| panic!("Flash:{name} present"));
            assert_eq!(r.offset, offset, "Flash:{name} offset");
        }
    }

    #[test]
    fn locked_at_reset_ignores_cr() {
        let mut f = device(gate());
        f.reset();
        assert_ne!(read_word(&mut f, BASE + CR1) & 1, 0, "LOCK reads set");
        write_word(&mut f, BASE + CR1, 0x0002_0002); // PG + SER
        assert_ne!(read_word(&mut f, BASE + CR1) & 1, 0, "still locked");
    }

    #[test]
    fn unlock_and_program_mode() {
        let g = gate();
        let mut f = device(g.clone());
        f.reset();
        unlock(&mut f);
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
        assert_eq!(read_word(&mut f, BASE + CR1) & 1, 0, "LOCK clears");
        write_word(&mut f, BASE + CR1, 0x02); // PG
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).program);
        write_word(&mut f, BASE + CR1, 0x01); // LOCK
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
    }

    #[test]
    fn sector_erase_queues_range_and_eop() {
        let g = gate();
        let mut f = device(g.clone());
        f.reset();
        unlock(&mut f);
        // SER + SNB=2 + START (START self-clears).
        write_word(&mut f, BASE + CR1, (2 << 8) | (1 << 2) | (1 << 7));
        let sector = FLASH_LEN / 16;
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Range(FLASH_BASE + 2 * sector, sector))
        );
        assert_eq!(read_word(&mut f, BASE + CR1) & (1 << 7), 0, "START clears");
        assert_ne!(read_word(&mut f, BASE + SR1) & (1 << 16), 0, "EOP1");
        write_word(&mut f, BASE + CCR1, 1 << 16);
        assert_eq!(read_word(&mut f, BASE + SR1) & (1 << 16), 0, "CCR clears");
    }

    #[test]
    fn bank_erase_covers_half() {
        let g = gate();
        let mut f = device(g.clone());
        f.reset();
        unlock(&mut f);
        write_word(&mut f, BASE + CR1, (1 << 3) | (1 << 7)); // BER + START
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Range(FLASH_BASE, FLASH_LEN / 2))
        );
    }

    #[test]
    fn bank2_stays_locked() {
        let g = gate();
        let mut f = device(g.clone());
        f.reset();
        // KEYR2 is read-only in the tables: no unlock sequence can land.
        assert_ne!(read_word(&mut f, BASE + CR2) & 1, 0, "LOCK2 reads set");
        write_word(&mut f, BASE + CR2, 0x02); // PG ignored while locked
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).program2);
        // A locked START is ignored, not an error.
        write_word(&mut f, BASE + CR2, (1 << 2) | (1 << 7));
        assert_eq!(g.lock().unwrap_or_else(|e| e.into_inner()).erase, None);
    }

    #[test]
    fn irq_follows_eopie_per_bank() {
        let mut f = device(gate());
        f.reset();
        unlock(&mut f);
        write_word(
            &mut f,
            BASE + CR1,
            (1 << 16) | (2 << 8) | (1 << 2) | (1 << 7),
        );
        assert_eq!(f.pending(), 1, "EOP1 + EOPIE1 raises the line");
        write_word(&mut f, BASE + CCR1, 1 << 16);
        assert_eq!(f.pending(), 0, "cleared");
    }

    #[test]
    fn reset_relocks_option_bytes() {
        use super::{H7_OPTCR, H7_OPTKEY1, H7_OPTKEY2, H7_OPTKEYR, H7_OPTSR_CUR, H7_OPTSR_PRG};
        let mut f = device(gate());
        f.reset();
        // Unlock option bytes via OPTKEYR (0x08).
        write_word(&mut f, BASE + H7_OPTKEYR, H7_OPTKEY1);
        write_word(&mut f, BASE + H7_OPTKEYR, H7_OPTKEY2);
        assert_eq!(read_word(&mut f, BASE + H7_OPTCR) & 1, 0, "OPTLOCK cleared");
        // Reset must clear opt_unlocked so subsequent OPTCR writes are ignored.
        f.reset();
        write_word(&mut f, BASE + H7_OPTSR_PRG, 0xA5A5_5A5A);
        write_word(&mut f, BASE + H7_OPTCR, 1 << 1); // OPTSTART while locked
        assert_ne!(
            read_word(&mut f, BASE + H7_OPTSR_CUR),
            0xA5A5_5A5A,
            "OPTSTART ignored after reset"
        );
    }
}

#[cfg(test)]
mod l4_tests {
    use super::{FlashErase, FlashGate, FlashL4, Region, KEY1, KEY2};
    use crate::device::svd::stm32l476::Stm32l476;
    use crate::device::svd::Device;
    use crate::device::{InterruptSource, Peripheral};
    use std::sync::{Arc, Mutex};

    const BASE: u32 = 0x4002_2000;
    const KEYR: u32 = 0x08;
    const SR: u32 = 0x10;
    const CR: u32 = 0x14;
    const FLASH_BASE: u32 = 0x0800_0000;
    const FLASH_LEN: u32 = 0x10_0000;

    fn gate() -> Arc<Mutex<FlashGate>> {
        Arc::new(Mutex::new(FlashGate::new(
            Region::new(FLASH_BASE, FLASH_LEN),
            2048,
        )))
    }

    fn device(g: Arc<Mutex<FlashGate>>) -> FlashL4 {
        FlashL4::for_device::<Stm32l476>(g)
    }

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(f: &mut FlashL4, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            f.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(f: &mut FlashL4, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = f.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    fn unlock(f: &mut FlashL4) {
        write_word(f, BASE + KEYR, KEY1);
        write_word(f, BASE + KEYR, KEY2);
    }

    #[test]
    fn table_matches_silicon_layout() {
        let def = Stm32l476::peripheral("FLASH").unwrap();
        assert_eq!(def.base, BASE, "FLASH base");
        for (name, offset) in [
            ("ACR", 0x00),
            ("KEYR", 0x08),
            ("SR", 0x10),
            ("CR", 0x14),
            ("ECCR", 0x18),
            ("OPTR", 0x20),
        ] {
            let r = def
                .registers
                .iter()
                .find(|r| r.name == name)
                .unwrap_or_else(|| panic!("FLASH:{name} present"));
            assert_eq!(r.offset, offset, "FLASH:{name} offset");
        }
    }

    #[test]
    fn locked_at_reset_ignores_cr() {
        let mut f = device(gate());
        f.reset();
        assert_ne!(
            read_word(&mut f, BASE + CR) & (1 << 31),
            0,
            "LOCK reads set"
        );
        write_word(&mut f, BASE + CR, 0x01); // PG
        assert_ne!(read_word(&mut f, BASE + CR) & (1 << 31), 0, "still locked");
    }

    #[test]
    fn unlock_program_and_relock() {
        let g = gate();
        let mut f = device(g.clone());
        f.reset();
        unlock(&mut f);
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
        assert_eq!(read_word(&mut f, BASE + CR) & (1 << 31), 0, "LOCK clears");
        write_word(&mut f, BASE + CR, 0x01); // PG
        assert!(g.lock().unwrap_or_else(|e| e.into_inner()).program);
        write_word(&mut f, BASE + CR, 1 << 31); // LOCK
        assert!(!g.lock().unwrap_or_else(|e| e.into_inner()).unlocked);
    }

    #[test]
    fn page_erase_targets_pnb() {
        let g = gate();
        let mut f = device(g.clone());
        f.reset();
        unlock(&mut f);
        // PER + PNB=3 + START.
        write_word(&mut f, BASE + CR, (3 << 3) | (1 << 1) | (1 << 16));
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Page(FLASH_BASE + 3 * 2048))
        );
        assert_eq!(read_word(&mut f, BASE + CR) & (1 << 16), 0, "START clears");
        assert_ne!(read_word(&mut f, BASE + SR) & 1, 0, "EOP");
        write_word(&mut f, BASE + SR, 1);
        assert_eq!(read_word(&mut f, BASE + SR) & 1, 0, "W1C clears EOP");
    }

    #[test]
    fn bank2_page_selects_upper_half() {
        let g = gate();
        let mut f = device(g.clone());
        f.reset();
        unlock(&mut f);
        // PER + BKER + PNB=1 + START.
        write_word(
            &mut f,
            BASE + CR,
            (1 << 11) | (1 << 3) | (1 << 1) | (1 << 16),
        );
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Page(FLASH_BASE + FLASH_LEN / 2 + 2048))
        );
    }

    #[test]
    fn mass_erase_covers_bank1() {
        let g = gate();
        let mut f = device(g.clone());
        f.reset();
        unlock(&mut f);
        write_word(&mut f, BASE + CR, (1 << 2) | (1 << 16)); // MER1 + START
        assert_eq!(
            g.lock().unwrap_or_else(|e| e.into_inner()).erase,
            Some(FlashErase::Range(FLASH_BASE, FLASH_LEN / 2))
        );
    }

    #[test]
    fn irq_follows_eopie() {
        let mut f = device(gate());
        f.reset();
        unlock(&mut f);
        write_word(
            &mut f,
            BASE + CR,
            (1 << 24) | (3 << 3) | (1 << 1) | (1 << 16),
        );
        assert_eq!(f.pending(), 1, "EOP + EOPIE raises the line");
        write_word(&mut f, BASE + SR, 1);
        assert_eq!(f.pending(), 0, "cleared");
    }
}
