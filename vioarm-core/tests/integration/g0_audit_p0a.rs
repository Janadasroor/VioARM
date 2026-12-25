//! Regression proofs for STM32G0 P0a audit fixes (RM0444):
//! RCC G0 HSION@8/HSIRDY@10, HSI48ON@22/HSI48RDY@23, BDCR@0x5C, CSR@0x60,
//! HSIDIV[13:11], G0C1 family classification; PWR G0 SR2.FLASH_RDY@7 and clean
//! CR2 reads; FlashG0 KEYR/OPTKEYR/PER/PG; and EXTI RPR1/FPR1 W1C + SWIER1.

use vioarm_core::board::{stm32g071, stm32g0c1, BoardMemory};
use vioarm_core::device::stm32::rcc::{ClockState, Rcc};
use vioarm_core::device::svd::stm32g0c1::Stm32g0c1;
use vioarm_core::device::Peripheral;
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn g0_rcc_hsirdy_bit10_hsi48_bdcr_csr_and_hsidiv() {
    let mut mem = stm32g0c1();
    const RCC_CR: u32 = 0x4002_1000;
    const RCC_BDCR: u32 = 0x4002_105C;
    const RCC_CSR: u32 = 0x4002_1060;

    // G0 CR synthesizes HSION@8 | HSIRDY@10 (never F1 bit 0/1).
    let cr = rd32(&mut mem, RCC_CR);
    assert_ne!(cr & (1 << 8), 0, "HSION@8 set");
    assert_ne!(cr & (1 << 10), 0, "HSIRDY@10 set");
    assert_eq!(cr & 0x3, 0, "F1 HSION/HSIRDY bits 0..1 must stay 0");

    // G0C1 HSI48ON@22 -> HSI48RDY@23.
    wr32(&mut mem, RCC_CR, (1 << 8) | (1 << 22));
    assert_ne!(rd32(&mut mem, RCC_CR) & (1 << 23), 0, "HSI48RDY@23 set");

    // G0 BDCR@0x5C LSEON@0 -> LSERDY@1.
    wr32(&mut mem, RCC_BDCR, 1 << 0);
    assert_ne!(rd32(&mut mem, RCC_BDCR) & (1 << 1), 0, "LSERDY@1 set");

    // G0 CSR@0x60 LSION@0 -> LSIRDY@1 after startup ticks, RMVF@23 clears reset flags.
    wr32(&mut mem, RCC_CSR, 1 << 0);
    mem.tick_devices(512);
    assert_ne!(rd32(&mut mem, RCC_CSR) & (1 << 1), 0, "LSIRDY@1 set");

    // Verify G0C1 Rcc::for_device classifies as G0 and decodes CR.HSIDIV[13:11].
    let clock = ClockState::shared();
    let mut rcc = Rcc::for_device::<Stm32g0c1>().with_clock(clock.clone());
    let base = rcc.ranges()[0].base;
    // HSIDIV = 2 (/4) -> HSISYS = 16 MHz / 4 = 4 MHz.
    let val = (1u32 << 8) | (2u32 << 11);
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        rcc.write(base + i as u32, *b).unwrap();
    }
    assert_eq!(clock.lock().unwrap().sysclk_hz, 4_000_000);
}

#[test]
fn g0_pwr_sr2_flash_rdy_and_cr2_uncorrupted() {
    let mut mem = stm32g071();
    const PWR_CR1: u32 = 0x4000_7000;
    const PWR_CR2: u32 = 0x4000_7004;
    const PWR_SR2: u32 = 0x4000_7014;

    // Writing CR1 with VOS=1 (bit 9) and LPMS bit 2 must not clobber CR2 or synthesize F4 flags.
    wr32(&mut mem, PWR_CR1, (1 << 9) | (1 << 2));
    wr32(&mut mem, PWR_CR2, 1 << 0); // PVDE
    assert_eq!(
        rd32(&mut mem, PWR_CR2),
        1,
        "G0 PWR_CR2 must not be corrupted by F1/F4 CSR shims"
    );

    // SR2@0x14 must report FLASH_RDY@7=1 and VOSF@10=0.
    let sr2 = rd32(&mut mem, PWR_SR2);
    assert_ne!(sr2 & (1 << 7), 0, "SR2.FLASH_RDY@7 set");
    assert_eq!(sr2 & (1 << 10), 0, "SR2.VOSF@10 clear");
}

#[test]
fn g0_flash_unlock_page_erase_program_and_optkeyr() {
    let mut mem = stm32g071();
    const FLASH_KEYR: u32 = 0x4002_2008;
    const FLASH_OPTKEYR: u32 = 0x4002_200C;
    const FLASH_SR: u32 = 0x4002_2010;
    const FLASH_CR: u32 = 0x4002_2014;
    const PAGE2_ADDR: u32 = 0x0800_1000; // page 2 (2 KB pages)

    // Locked at reset (LOCK@31 and OPTLOCK@30).
    let cr0 = rd32(&mut mem, FLASH_CR);
    assert_ne!(cr0 & (1 << 31), 0, "LOCK@31 starts set");
    assert_ne!(cr0 & (1 << 30), 0, "OPTLOCK@30 starts set");

    // Unlock Flash via KEYR@0x08.
    wr32(&mut mem, FLASH_KEYR, 0x4567_0123);
    wr32(&mut mem, FLASH_KEYR, 0xCDEF_89AB);
    assert_eq!(rd32(&mut mem, FLASH_CR) & (1 << 31), 0, "LOCK cleared");

    // Unlock option bytes via OPTKEYR@0x0C.
    wr32(&mut mem, FLASH_OPTKEYR, 0x0819_2A3B);
    wr32(&mut mem, FLASH_OPTKEYR, 0x4C5D_6E7F);
    assert_eq!(rd32(&mut mem, FLASH_CR) & (1 << 30), 0, "OPTLOCK cleared");

    // Erase page 2 (PER=bit 1, PNB=2 at bits [9:3], STRT=bit 16).
    wr32(&mut mem, FLASH_CR, (1 << 1) | (2 << 3) | (1 << 16));
    assert_eq!(rd32(&mut mem, FLASH_CR) & (1 << 16), 0, "STRT self-clears");
    assert_ne!(rd32(&mut mem, FLASH_SR) & 1, 0, "EOP set after erase");
    wr32(&mut mem, FLASH_SR, 1);
    assert_eq!(rd32(&mut mem, FLASH_SR) & 1, 0, "EOP W1C clears");

    // Program a word into erased page 2 (PG=bit 0).
    wr32(&mut mem, FLASH_CR, 1 << 0);
    wr32(&mut mem, PAGE2_ADDR, 0xCAFE_BABE);
    assert_eq!(rd32(&mut mem, PAGE2_ADDR), 0xCAFE_BABE);
}

#[test]
fn g0_exti_rpr1_fpr1_swier1_and_w1c() {
    let mut mem = stm32g071();
    const EXTI_RTSR1: u32 = 0x4002_1800;
    const EXTI_FTSR1: u32 = 0x4002_1804;
    const EXTI_SWIER1: u32 = 0x4002_1808;
    const EXTI_RPR1: u32 = 0x4002_180C;
    const EXTI_FPR1: u32 = 0x4002_1810;

    // Enable rising on line 0, falling on line 1.
    wr32(&mut mem, EXTI_RTSR1, 1 << 0);
    wr32(&mut mem, EXTI_FTSR1, 1 << 1);

    // Trigger both via SWIER1@0x08 -> line 0 lands in RPR1, line 1 lands in FPR1.
    wr32(&mut mem, EXTI_SWIER1, (1 << 0) | (1 << 1));
    assert_eq!(
        rd32(&mut mem, EXTI_RPR1) & (1 << 0),
        1 << 0,
        "RPR1 bit 0 set"
    );
    assert_eq!(
        rd32(&mut mem, EXTI_FPR1) & (1 << 1),
        1 << 1,
        "FPR1 bit 1 set"
    );

    // W1C clears RPR1 and FPR1 independently.
    wr32(&mut mem, EXTI_RPR1, 1 << 0);
    assert_eq!(rd32(&mut mem, EXTI_RPR1) & (1 << 0), 0, "RPR1 W1C cleared");
    assert_eq!(
        rd32(&mut mem, EXTI_FPR1) & (1 << 1),
        1 << 1,
        "FPR1 unaffected"
    );
    wr32(&mut mem, EXTI_FPR1, 1 << 1);
    assert_eq!(rd32(&mut mem, EXTI_FPR1) & (1 << 1), 0, "FPR1 W1C cleared");
}
