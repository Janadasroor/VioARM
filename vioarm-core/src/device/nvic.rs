//! The ARMv7-M nested vectored interrupt controller.
//!
//! Up to 96 external interrupts (exception `16..=111`) with set/clear enable,
//! set/clear pending (three 32-bit words each, covering the F4 USB OTG lines
//! at IRQ 67 and 74..=77), and one configurable priority byte per line at
//! `IPR`. The "ready to take" decision lives in the `SystemMemory`, which
//! wires device lines into the `pending` register and arbitrates by priority.

use crate::device::Peripheral;
use crate::error::BusError;
use crate::mem::bus::Region;

const ICTR: u32 = 0xE000_E004;
const ISER: u32 = 0xE000_E100;
const ICER: u32 = 0xE000_E180;
const ISPR: u32 = 0xE000_E200;
const ICPR: u32 = 0xE000_E280;
const IABR: u32 = 0xE000_E300;
/// `NVIC_ITNS<n>` (v8-M): the per-line security target. A set bit makes the
/// line target Non-secure; a cleared bit targets Secure. Resets all-set (every
/// external interrupt targets Non-secure, the ARMSSE default).
const ITNS: u32 = 0xE000_E380;
const IPR: u32 = 0xE000_E400;
const STIR: u32 = 0xE000_EF00;

/// Implemented priority bits: ARMv7-M implements priority bytes
/// most-significant-bit first, and every STM32 in the board list wires four
/// (`0xF0`; a `0xFF` write reads back `0xF0`). Cortex-M0 parts only wire two
/// (`0xC0`) — this shared model keeps four, so an M0 read-back probe still
/// sees four bits; real M0 firmware writes top-aligned values (`0x00`,
/// `0x40`, `0x80`, `0xC0`), which survive either mask, so arbitration is
/// unaffected.
pub(crate) const PRIO_MASK: u8 = 0xF0;

/// Seven 32-bit words cover lines 0..223 (exceptions 16..=239, fitting in `u8`
/// while covering STM32F7/H7/U5/H5 interrupt vectors up through IRQ 150+).
pub(crate) const WORDS: usize = 7;
/// Maximum number of external interrupt lines supported by `Nvic`.
pub(crate) const MAX_LINES: u32 = (WORDS as u32) * 32;
/// ARMv7-M §B3.4.3 / ARMv8-M define 16 words (`0..=15`) for each bitmask bank
/// (`ISER`/`ICER`/`ISPR`/`ICPR`/`IABR`/`ITNS`); unimplemented words (`WORDS..16`)
/// are RAZ/WI so standard CMSIS `for (i = 0; i < 8; i++)` loops never fault.
const ARCH_BANK_LEN: u32 = 16 * 4;
const IPR_LEN: u32 = MAX_LINES;

const ISER_END: u32 = ISER + ARCH_BANK_LEN;
const ICER_END: u32 = ICER + ARCH_BANK_LEN;
const ISPR_END: u32 = ISPR + ARCH_BANK_LEN;
const ICPR_END: u32 = ICPR + ARCH_BANK_LEN;
const IABR_END: u32 = IABR + ARCH_BANK_LEN;
const ITNS_END: u32 = ITNS + ARCH_BANK_LEN;
const IPR_END: u32 = IPR + IPR_LEN;

/// The NVIC register file: enabled and latched-pending masks for lines 0..95,
/// the per-line security target (`ITNS`, set = Non-secure, v8-M), plus one
/// configurable 8-bit priority byte per line.
///
/// Lower priority value means higher priority, exactly as the architecture
/// defines it.
#[derive(Debug, Clone)]
pub struct Nvic {
    ranges: [Region; 9],
    enabled: [u32; WORDS],
    pending: [u32; WORDS],
    active: [u32; WORDS],
    itns: [u32; WORDS],
    priority: [u8; WORDS * 32],
    secure: bool,
    stir_pending: u32,
}

impl Nvic {
    /// A new `Nvic`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            ranges: [
                Region::new(ICTR, 4),
                Region::new(ISER, ARCH_BANK_LEN),
                Region::new(ICER, ARCH_BANK_LEN),
                Region::new(ISPR, ARCH_BANK_LEN),
                Region::new(ICPR, ARCH_BANK_LEN),
                Region::new(IABR, ARCH_BANK_LEN),
                Region::new(ITNS, ARCH_BANK_LEN),
                Region::new(IPR, IPR_LEN),
                Region::new(STIR, 4),
            ],
            enabled: [0; WORDS],
            pending: [0; WORDS],
            active: [0; WORDS],
            // Reset: all external interrupts target the Non-secure state (the
            // ARMSSE default), so firmware must clear an `ITNS` bit to claim a
            // line for the Secure state.
            itns: [!0; WORDS],
            priority: [0; WORDS * 32],
            secure: true,
            stir_pending: 0,
        }
    }

    /// Update the accessing security state (gates `ITNS` as RAZ/WI in Non-secure).
    pub fn set_secure(&mut self, secure: bool) {
        self.secure = secure;
    }

    /// Mark external interrupt `line` active (visible in `IABR`).
    pub fn set_active(&mut self, line: u32) {
        if line < MAX_LINES {
            self.active[(line / 32) as usize] |= 1u32 << (line % 32);
        }
    }

    /// Clear external interrupt `line` active bit (visible in `IABR`).
    pub fn clear_active(&mut self, line: u32) {
        if line < MAX_LINES {
            self.active[(line / 32) as usize] &= !(1u32 << (line % 32));
        }
    }

    /// Whether any external interrupt line is currently pending (for `ICSR.ISRPENDING`).
    #[must_use]
    pub const fn any_pending(&self) -> bool {
        let mut i = 0;
        while i < WORDS {
            if self.pending[i] != 0 {
                return true;
            }
            i += 1;
        }
        false
    }

    /// Per-word mask of lines that are both enabled and pending (covering all
    /// `WORDS * 32` external interrupt lines).
    #[must_use]
    pub const fn ready_words(&self) -> [u32; WORDS] {
        let mut out = [0u32; WORDS];
        let mut i = 0;
        while i < WORDS {
            out[i] = self.enabled[i] & self.pending[i];
            i += 1;
        }
        out
    }

    /// Low 128 lines that are both enabled and pending.
    #[must_use]
    pub const fn ready(&self) -> u128 {
        (self.enabled[0] & self.pending[0]) as u128
            | (((self.enabled[1] & self.pending[1]) as u128) << 32)
            | (((self.enabled[2] & self.pending[2]) as u128) << 64)
            | (((self.enabled[3] & self.pending[3]) as u128) << 96)
    }

    /// The configured priority byte for external interrupt `line` (lower is
    /// higher). Defaults to zero (the highest configurable priority).
    #[must_use]
    pub const fn priority(&self, line: u32) -> u8 {
        if line < MAX_LINES {
            self.priority[line as usize]
        } else {
            0
        }
    }

    /// Whether external interrupt `line` targets the Secure state: `ITNS`
    /// clear. A set `ITNS` bit (the reset value) targets Non-secure.
    #[must_use]
    pub const fn targets_secure(&self, line: u32) -> bool {
        if line < MAX_LINES {
            self.itns[(line / 32) as usize] & (1u32 << (line % 32)) == 0
        } else {
            false
        }
    }

    /// Latch a single external interrupt `line` as pending.
    pub fn latch_line(&mut self, line: u32) {
        if line < MAX_LINES {
            self.pending[(line / 32) as usize] |= 1u32 << (line % 32);
        }
    }

    /// Latch low-128 `lines` as pending (device asserts, or software `ISPR`).
    #[allow(clippy::cast_possible_truncation)]
    pub fn latch(&mut self, lines: u128) {
        self.pending[0] |= lines as u32;
        self.pending[1] |= (lines >> 32) as u32;
        self.pending[2] |= (lines >> 64) as u32;
        self.pending[3] |= (lines >> 96) as u32;
    }

    /// The interrupt currently being taken (exception `16 + line`) has been
    /// acknowledged; drop its pending latch.
    pub fn take(&mut self, line: u32) {
        if line < MAX_LINES {
            self.pending[(line / 32) as usize] &= !(1u32 << (line % 32));
        }
    }
}

impl Default for Nvic {
    fn default() -> Self {
        Self::new()
    }
}

impl Peripheral for Nvic {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        // Word index (0..16) and byte lane within the word; words >= WORDS are RAZ.
        #[allow(clippy::cast_possible_truncation)]
        let pick = |bank: &[u32; WORDS], base: u32| -> u8 {
            let idx = ((addr - base) / 4) as usize;
            let word = if idx < WORDS { bank[idx] } else { 0 };
            (word >> (8 * ((addr - base) % 4))) as u8
        };
        if (ICTR..ICTR + 4).contains(&addr) {
            let ictr = (WORDS as u32) - 1;
            Ok((ictr >> (8 * (addr - ICTR))) as u8)
        } else if (ISER..ISER_END).contains(&addr) {
            Ok(pick(&self.enabled, ISER))
        } else if (ICER..ICER_END).contains(&addr) {
            Ok(pick(&self.enabled, ICER))
        } else if (ISPR..ISPR_END).contains(&addr) {
            Ok(pick(&self.pending, ISPR))
        } else if (ICPR..ICPR_END).contains(&addr) {
            Ok(pick(&self.pending, ICPR))
        } else if (IABR..IABR_END).contains(&addr) {
            Ok(pick(&self.active, IABR))
        } else if (ITNS..ITNS_END).contains(&addr) {
            // ARMv8-M: NVIC_ITNS is RAZ from Non-secure state.
            if self.secure {
                Ok(pick(&self.itns, ITNS))
            } else {
                Ok(0)
            }
        } else if (IPR..IPR_END).contains(&addr) {
            Ok(self.priority[(addr - IPR) as usize])
        } else if (STIR..STIR + 4).contains(&addr) {
            // STIR is write-only (RAZ).
            Ok(0)
        } else {
            Err(BusError::Reserved)
        }
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let word_idx = |base: u32| ((addr - base) / 4) as usize;
        let shift = |base: u32| 8 * ((addr - base) % 4);
        match addr {
            ICTR..=0xE000_E007 => {} // ICTR is read-only.
            ISER..ISER_END => {
                let idx = word_idx(ISER);
                if idx < WORDS {
                    self.enabled[idx] |= u32::from(val) << shift(ISER);
                }
            }
            ICER..ICER_END => {
                let idx = word_idx(ICER);
                if idx < WORDS {
                    self.enabled[idx] &= !(u32::from(val) << shift(ICER));
                }
            }
            ISPR..ISPR_END => {
                let idx = word_idx(ISPR);
                if idx < WORDS {
                    self.pending[idx] |= u32::from(val) << shift(ISPR);
                }
            }
            ICPR..ICPR_END => {
                let idx = word_idx(ICPR);
                if idx < WORDS {
                    self.pending[idx] &= !(u32::from(val) << shift(ICPR));
                }
            }
            IABR..IABR_END => {} // IABR is read-only.
            // `ITNS`: direct per-bit assignment, Secure-only (WI from Non-secure).
            ITNS..ITNS_END => {
                let idx = word_idx(ITNS);
                if self.secure && idx < WORDS {
                    let s = shift(ITNS);
                    self.itns[idx] = (self.itns[idx] & !(0xFFu32 << s)) | (u32::from(val) << s);
                }
            }
            // IPR: one priority byte per line, implemented bits kept
            // (top-aligned `PRIO_MASK`; unimplemented low bits read zero).
            IPR..IPR_END => self.priority[(addr - IPR) as usize] = val & PRIO_MASK,
            STIR..=0xE000_EF03 => {
                let off = addr - STIR;
                let s = 8 * off;
                self.stir_pending = (self.stir_pending & !(0xFF << s)) | (u32::from(val) << s);
                if off == 3 {
                    let line = self.stir_pending & 0x1FF;
                    self.stir_pending = 0;
                    self.latch_line(line);
                }
            }
            _ => return Err(BusError::Reserved),
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.enabled.fill(0);
        self.pending.fill(0);
        self.active.fill(0);
        self.itns.fill(!0);
        self.priority.fill(0);
        self.secure = true;
        self.stir_pending = 0;
    }

    fn name(&self) -> &'static str {
        "nvic"
    }
}

#[cfg(test)]
mod tests {
    use super::Nvic;
    use crate::device::Peripheral;
    use crate::error::BusError;

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(n: &mut Nvic, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            n.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(n: &mut Nvic, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = n.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    #[test]
    fn set_and_clear_enable() {
        let mut n = Nvic::new();
        write_word(&mut n, 0xE000_E100, 0x0000_0005);
        assert_eq!(read_word(&mut n, 0xE000_E100), 0x0000_0005);
        write_word(&mut n, 0xE000_E180, 0x0000_0001);
        assert_eq!(read_word(&mut n, 0xE000_E100), 0x0000_0004);
    }

    #[test]
    fn set_and_clear_pending() {
        let mut n = Nvic::new();
        write_word(&mut n, 0xE000_E200, 0x0000_0003);
        assert_eq!(read_word(&mut n, 0xE000_E200), 0x0000_0003);
        write_word(&mut n, 0xE000_E280, 0x0000_0002);
        assert_eq!(read_word(&mut n, 0xE000_E200), 0x0000_0001);
    }

    #[test]
    fn ready_is_enabled_and_pending() {
        let mut n = Nvic::new();
        write_word(&mut n, 0xE000_E200, 0x0000_000A);
        assert_eq!(n.ready(), 0);
        write_word(&mut n, 0xE000_E100, 0x0000_0008);
        assert_eq!(n.ready(), 0x0000_0008);
    }

    #[test]
    fn priority_bytes_store_and_read() {
        let mut n = Nvic::new();
        write_word(&mut n, 0xE000_E400, 0xC0C0_C0C0);
        assert_eq!(read_word(&mut n, 0xE000_E400), 0xC0C0_C0C0);
        assert_eq!(n.priority(0), 0xC0);
        assert_eq!(n.priority(3), 0xC0);
    }

    #[test]
    fn priority_bytes_keep_only_implemented_top_bits() {
        let mut n = Nvic::new();
        write_word(&mut n, 0xE000_E400, 0xFFFF_FFFF);
        assert_eq!(read_word(&mut n, 0xE000_E400), 0xF0F0_F0F0);
        assert_eq!(n.priority(0), 0xF0);
        n.write(0xE000_E400, 0xBF).unwrap();
        assert_eq!(n.priority(0), 0xB0);
        n.write(0xE000_E401, 0x0F).unwrap();
        assert_eq!(n.priority(1), 0x00);
    }

    #[test]
    fn out_of_window_is_reserved() {
        let mut n = Nvic::new();
        assert!(matches!(n.read(0xE000_E500), Err(BusError::Reserved)));
    }

    #[test]
    fn itns_resets_all_nonsecure_and_reads_back() {
        let mut n = Nvic::new();
        assert!(!n.targets_secure(0), "reset ITNS targets Non-secure");
        assert!(!n.targets_secure(95));
        // Claim line 0 for the Secure state: clear its ITNS bit.
        write_word(&mut n, 0xE000_E380, 0xFFFF_FFFE);
        assert!(n.targets_secure(0));
        assert!(!n.targets_secure(1));
        assert_eq!(read_word(&mut n, 0xE000_E380), 0xFFFF_FFFE);
        // Setting the bit back routes it to Non-secure again.
        write_word(&mut n, 0xE000_E380, 0xFFFF_FFFF);
        assert!(!n.targets_secure(0));
    }

    #[test]
    fn ictr_stir_iabr_and_itns_secure_gating() {
        let mut n = Nvic::new();
        // ICTR reports WORDS - 1 = 6.
        assert_eq!(read_word(&mut n, 0xE000_E004), 6);
        // STIR pends IRQ 5.
        write_word(&mut n, 0xE000_E100, 1 << 5);
        write_word(&mut n, 0xE000_EF00, 5);
        assert_eq!(n.ready() & (1 << 5), 1 << 5);
        // IABR reflects active state and ignores writes.
        n.set_active(5);
        assert_eq!(read_word(&mut n, 0xE000_E300), 1 << 5);
        write_word(&mut n, 0xE000_E300, 0);
        assert_eq!(read_word(&mut n, 0xE000_E300), 1 << 5);
        n.clear_active(5);
        assert_eq!(read_word(&mut n, 0xE000_E300), 0);
        // ITNS is RAZ/WI from Non-secure state.
        write_word(&mut n, 0xE000_E380, 0xFFFF_FFFE); // IRQ0 -> Secure
        assert!(n.targets_secure(0));
        n.set_secure(false);
        assert_eq!(read_word(&mut n, 0xE000_E380), 0);
        write_word(&mut n, 0xE000_E380, 0xFFFF_FFFF);
        n.set_secure(true);
        assert!(n.targets_secure(0), "Non-secure ITNS write must be ignored");
    }

    #[test]
    fn unimplemented_bank_words_are_raz_wi() {
        let mut n = Nvic::new();
        for base in [
            0xE000_E100u32, // ISER
            0xE000_E180,    // ICER
            0xE000_E200,    // ISPR
            0xE000_E280,    // ICPR
            0xE000_E300,    // IABR
            0xE000_E380,    // ITNS
        ] {
            for word in [7u32, 15] {
                let addr = base + word * 4;
                write_word(&mut n, addr, 0xFFFF_FFFF);
                assert_eq!(
                    read_word(&mut n, addr),
                    0,
                    "word {word} at {addr:#x} is RAZ/WI"
                );
            }
            assert!(
                matches!(n.read(base + 16 * 4), Err(BusError::Reserved)),
                "word 16 past architectural 16-word bank is reserved"
            );
        }
    }
}
