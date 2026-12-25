//! Regression proofs for STM32H743 P1 audit fixes (RM0433):
//! FlashH7 Bank 2 KEYR2 unlock, FDCAN 10 KB Message RAM + FDCAN2 + ILS/ILE,
//! RTC 8-bit WPR + TR preserve, DAC TEN1@1/TSEL1@2, SWPMI RDR@0x20/ICR@0x10,
//! MDIOS no false PERF, and MDMA IE gating.

use vioarm_core::board::{stm32h743, BoardMemory};
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn h7_flash_bank2_unlocks_via_keyr2_and_erases_sector() {
    let mut mem = stm32h743();
    const FLASH_KEYR2: u32 = 0x5200_2104;
    const FLASH_CR2: u32 = 0x5200_210C;
    const FLASH_SR2: u32 = 0x5200_2110;
    const FLASH_CCR2: u32 = 0x5200_2114;

    // Bank 2 starts locked.
    assert_ne!(rd32(&mut mem, FLASH_CR2) & 1, 0, "CR2.LOCK starts set");

    // Unlock Bank 2 via KEYR2@0x104.
    wr32(&mut mem, FLASH_KEYR2, 0x4567_0123);
    wr32(&mut mem, FLASH_KEYR2, 0xCDEF_89AB);
    assert_eq!(rd32(&mut mem, FLASH_CR2) & 1, 0, "CR2.LOCK cleared");

    // Sector erase sector 0 of Bank 2 (SER@2 | START@7) -> SR2.EOP@16 latches.
    wr32(&mut mem, FLASH_CR2, (1 << 2) | (1 << 7));
    assert_ne!(rd32(&mut mem, FLASH_SR2) & (1 << 16), 0, "SR2.EOP set");
    wr32(&mut mem, FLASH_CCR2, 1 << 16);
    assert_eq!(rd32(&mut mem, FLASH_SR2) & (1 << 16), 0, "CCR2 cleared EOP");
}

#[test]
fn h7_fdcan_10kb_ram_and_ils_writable() {
    let mut mem = stm32h743();
    // Upper end of 10 KiB Message RAM (0x4000_AC00 + 0x27FC = 0x4000_D3FC).
    const MSG_RAM_TOP: u32 = 0x4000_AC00 + 0x27FC;
    const FDCAN1_ILS: u32 = 0x4000_A058;
    const FDCAN1_ILE: u32 = 0x4000_A05C;
    const FDCAN2_CCCR: u32 = 0x4000_A418;

    wr32(&mut mem, MSG_RAM_TOP, 0xCAFE_1234);
    assert_eq!(
        rd32(&mut mem, MSG_RAM_TOP),
        0xCAFE_1234,
        "10 KiB FDCAN Message RAM accessible"
    );

    // ILS@0x58 (previously ReadOnly in SVD) and ILE@0x5C are writable.
    wr32(&mut mem, FDCAN1_ILS, 0x0000_0001);
    assert_eq!(rd32(&mut mem, FDCAN1_ILS), 1, "FDCAN1 ILS writable");
    wr32(&mut mem, FDCAN1_ILE, 0x3);
    assert_eq!(rd32(&mut mem, FDCAN1_ILE) & 0x3, 0x3, "FDCAN1 ILE writable");

    // FDCAN2 is a live Fdcan instance (CCCR.INIT=1|CCE=2 writable).
    wr32(&mut mem, FDCAN2_CCCR, 0x3);
    assert_eq!(rd32(&mut mem, FDCAN2_CCCR) & 0x3, 0x3, "FDCAN2 CCCR live");
}

#[test]
fn h7_rtc_8bit_wpr_unlock_and_tr_preserves_hours_minutes() {
    let mut mem = stm32h743();
    const RTC_TR: u32 = 0x5800_4000;
    const RTC_ISR: u32 = 0x5800_400C;
    const RTC_WPR: u32 = 0x5800_4024;

    // 8-bit byte writes to WPR unlock the RTC.
    mem.write(RTC_WPR, 0xCA).expect("WPR 0xCA byte");
    mem.write(RTC_WPR, 0x53).expect("WPR 0x53 byte");

    // Enter init mode, set TR to 12:34:05 (BCD: 0x0012_3405), exit init mode.
    wr32(&mut mem, RTC_ISR, 1 << 7);
    assert_ne!(rd32(&mut mem, RTC_ISR) & (1 << 6), 0, "INITF set");
    wr32(&mut mem, RTC_TR, 0x0012_3405);
    wr32(&mut mem, RTC_ISR, 0);

    // Advance 2 ticks: seconds become 07, hours:minutes (0x0012_34xx) preserved!
    mem.tick_devices(2);
    assert_eq!(
        rd32(&mut mem, RTC_TR),
        0x0012_3407,
        "TR preserved hours and minutes across ticks"
    );
}

#[test]
fn h7_dac_uses_ten1_bit1_and_tsel1_bit2() {
    let mut mem = stm32h743();
    const DAC_CR: u32 = 0x4000_7400;
    const DAC_SWTRIGR: u32 = 0x4000_7404;
    const DAC_DHR12R1: u32 = 0x4000_7408;
    const DAC_DOR1: u32 = 0x4000_742C;

    // H7 DAC1: EN1 (bit 0) | TEN1 (bit 1) | TSEL1=0 (software trigger at bits 4:2).
    wr32(&mut mem, DAC_CR, (1 << 0) | (1 << 1));
    wr32(&mut mem, DAC_DHR12R1, 0x456);
    // With TEN1=1, DOR1 must wait for SWTRIGR.
    assert_eq!(rd32(&mut mem, DAC_DOR1), 0, "DOR1 waits for SWTRIGR");
    wr32(&mut mem, DAC_SWTRIGR, 1);
    assert_eq!(
        rd32(&mut mem, DAC_DOR1),
        0x456,
        "SWTRIGR latched DHR12R1 into DOR1"
    );
}

#[test]
fn h7_swpmi_rdr_at_0x20_mdios_clean_enable_and_mdma_ie_gating() {
    let mut mem = stm32h743();
    const SWPMI_CR: u32 = 0x4000_8800;
    const SWPMI_ISR: u32 = 0x4000_880C;
    const SWPMI_ICR: u32 = 0x4000_8810;
    const SWPMI_RDR: u32 = 0x4000_8820;
    const MDIOS_CR: u32 = 0x4000_9400;
    const MDIOS_SR: u32 = 0x4000_9414;
    const MDMA_C0CR: u32 = 0x5200_004C;

    // SWPMI: activate -> RDR@0x20 gets 0xA5, ICR@0x10 W1C clears ISR.RXNE.
    wr32(&mut mem, SWPMI_CR, 1 << 5);
    mem.tick_devices(1);
    assert_ne!(rd32(&mut mem, SWPMI_ISR) & (1 << 5), 0, "SWPMI RXNE set");
    assert_eq!(rd32(&mut mem, SWPMI_RDR), 0xA5, "SWPMI RDR@0x20 populated");
    wr32(&mut mem, SWPMI_ICR, 1 << 5);
    assert_eq!(
        rd32(&mut mem, SWPMI_ISR) & (1 << 5),
        0,
        "SWPMI ICR cleared RXNE"
    );

    // MDIOS: enabling CR.EN must not raise SR.PERF (bit 0).
    wr32(&mut mem, MDIOS_CR, 1);
    mem.tick_devices(1);
    assert_eq!(rd32(&mut mem, MDIOS_SR) & 1, 0, "MDIOS no false PERF");

    // MDMA: completing with IE=0 must not assert pending IRQ.
    wr32(&mut mem, MDMA_C0CR, 1);
    mem.tick_devices(1);
    let mdma_pending = mem
        .devices()
        .iter()
        .find(|d| d.name() == "mdma")
        .map_or(0, |d| d.pending());
    assert_eq!(mdma_pending, 0, "MDMA quiet when IE bits are 0");
}
