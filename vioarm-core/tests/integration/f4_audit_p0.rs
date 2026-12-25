//! Regression proofs for STM32F4 P0 audit fixes (RM0090).

use vioarm_core::board::BoardMemory;
use vioarm_core::board::{stm32f407, stm32f429, stm32f446, stm32f469};
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn f4_rcc_lsirdy_rmvf_and_lserdy() {
    let mut mem = stm32f407();
    const RCC_BDCR: u32 = 0x4002_3870;
    const RCC_CSR: u32 = 0x4002_3874;

    // LSEON -> LSERDY on BDCR.
    assert_eq!(rd32(&mut mem, RCC_BDCR) & (1 << 1), 0);
    wr32(&mut mem, RCC_BDCR, 1 << 0);
    assert_ne!(rd32(&mut mem, RCC_BDCR) & (1 << 1), 0);

    // LSION -> LSIRDY after startup delay on CSR@0x74.
    wr32(&mut mem, RCC_CSR, 1 << 0);
    assert_eq!(rd32(&mut mem, RCC_CSR) & (1 << 1), 0);
    mem.tick_devices(600);
    assert_ne!(rd32(&mut mem, RCC_CSR) & (1 << 1), 0);

    // RMVF (bit 24) clears reset flags (bits 31:25) and self-clears.
    wr32(&mut mem, RCC_CSR, (1 << 24) | (1 << 0));
    let csr = rd32(&mut mem, RCC_CSR);
    assert_eq!(csr & 0xFE00_0000, 0);
    assert_eq!(csr & (1 << 24), 0);
}

#[test]
fn f4_pwr_vosrdy_brr_and_overdrive_ready() {
    let mut mem = stm32f429();
    const PWR_CR: u32 = 0x4000_7000;
    const PWR_CSR: u32 = 0x4000_7004;

    // VOS Scale 1 (bits 15:14 = 0b11) + ODEN (bit 16) + ODSWEN (bit 17).
    wr32(&mut mem, PWR_CR, (0x3 << 14) | (1 << 16) | (1 << 17));
    // BRE (bit 9) on CSR.
    wr32(&mut mem, PWR_CSR, 1 << 9);
    let csr = rd32(&mut mem, PWR_CSR);
    assert_ne!(csr & (1 << 14), 0, "CSR.VOSRDY must assert");
    assert_ne!(csr & (1 << 16), 0, "CSR.ODRDY must assert");
    assert_ne!(csr & (1 << 17), 0, "CSR.ODSWRDY must assert");
    assert_ne!(csr & (1 << 3), 0, "CSR.BRR must assert");
}

#[test]
fn f4_flash_erases_sectors_8_to_11_and_dual_bank_f429() {
    let mut mem = stm32f407();
    const FLASH_KEYR: u32 = 0x4002_3C04;
    const FLASH_CR: u32 = 0x4002_3C10;
    const SECTOR7_ADDR: u32 = 0x0806_0000;
    const SECTOR11_ADDR: u32 = 0x080E_0000;

    // Unlock flash and program sentinel words in sector 7 and sector 11.
    wr32(&mut mem, FLASH_KEYR, 0x4567_0123);
    wr32(&mut mem, FLASH_KEYR, 0xCDEF_89AB);
    wr32(&mut mem, FLASH_CR, 1 << 0); // PG
    wr32(&mut mem, SECTOR7_ADDR, 0xDEAD_BEEF);
    wr32(&mut mem, SECTOR11_ADDR, 0xCAFE_BABE);
    assert_eq!(rd32(&mut mem, SECTOR7_ADDR), 0xDEAD_BEEF);
    assert_eq!(rd32(&mut mem, SECTOR11_ADDR), 0xCAFE_BABE);

    // Erase sector 11 (SNB = 11): must erase 0x080E_0000 without touching sector 7!
    wr32(&mut mem, FLASH_CR, (1 << 1) | (11 << 3) | (1 << 16));
    assert_eq!(rd32(&mut mem, SECTOR11_ADDR), 0);
    assert_eq!(
        rd32(&mut mem, SECTOR7_ADDR),
        0xDEAD_BEEF,
        "erasing sector 11 must not touch sector 7"
    );

    // Dual-bank 2 MiB F429: Bank 2 sector 16 (offset 0x10_0000).
    let mut f429 = stm32f429();
    const BANK2_S16: u32 = 0x0810_0000;
    wr32(&mut f429, FLASH_KEYR, 0x4567_0123);
    wr32(&mut f429, FLASH_KEYR, 0xCDEF_89AB);
    wr32(&mut f429, FLASH_CR, 1 << 0);
    wr32(&mut f429, BANK2_S16, 0x1234_5678);
    assert_eq!(rd32(&mut f429, BANK2_S16), 0x1234_5678);
    wr32(&mut f429, FLASH_CR, (1 << 1) | (16 << 3) | (1 << 16));
    assert_eq!(rd32(&mut f429, BANK2_S16), 0);
}

#[test]
fn f4_usb_grstctl_ahbidl_ready_before_csrst() {
    let mut mem = stm32f407();
    const OTG_FS_GRSTCTL: u32 = 0x5000_0010;
    const OTG_HS_GRSTCTL: u32 = 0x4004_0010;
    assert_ne!(rd32(&mut mem, OTG_FS_GRSTCTL) & (1 << 31), 0);
    assert_ne!(rd32(&mut mem, OTG_HS_GRSTCTL) & (1 << 31), 0);
}

#[test]
fn f4_board_tim3_gpioi_and_ram_sizes() {
    // F429 (via f4_full_board) has behavioral TIM3 and GPIOI at 0x4002_2000.
    let mut f429 = stm32f429();
    const TIM3_CR1: u32 = 0x4000_0400;
    const TIM3_CNT: u32 = 0x4000_0424;
    const TIM3_ARR: u32 = 0x4000_042C;
    wr32(&mut f429, TIM3_ARR, 10);
    wr32(&mut f429, TIM3_CR1, 1); // CEN
    for _ in 0..100_000 {
        f429.tick_devices(1);
    }
    const TIM3_SR: u32 = 0x4000_0410;
    assert!(
        rd32(&mut f429, TIM3_CNT) > 0 || (rd32(&mut f429, TIM3_SR) & 1) != 0,
        "TIM3 must count on F429"
    );

    const GPIOI_MODER: u32 = 0x4002_2000;
    const GPIOI_ODR: u32 = 0x4002_2014;
    const GPIOI_IDR: u32 = 0x4002_2010;
    wr32(&mut f429, GPIOI_MODER, 0x1); // PI0 output
    wr32(&mut f429, GPIOI_ODR, 0x1);
    assert_eq!(
        rd32(&mut f429, GPIOI_IDR) & 1,
        1,
        "GPIOI@0x4002_2000 must work"
    );

    // F469 has full 384 KiB RAM (0x2000_0000..0x2006_0000).
    let mut f469 = stm32f469();
    wr32(&mut f469, 0x2005_FFFC, 0xA5A5_5A5A);
    assert_eq!(rd32(&mut f469, 0x2005_FFFC), 0xA5A5_5A5A);

    // F446 has 128 KiB RAM (0x2000_0000..0x2002_0000).
    let mut f446 = stm32f446();
    wr32(&mut f446, 0x2001_FFFC, 0x55AA_33CC);
    assert_eq!(rd32(&mut f446, 0x2001_FFFC), 0x55AA_33CC);
}
