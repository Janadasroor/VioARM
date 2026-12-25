//! Regression proofs for STM32G4 P0 audit fixes (RM0440).

use vioarm_core::board::{stm32g474xx, BoardMemory};
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn g4_flash_uses_l4_offsets_keyr_08_sr_10_cr_14() {
    let mut mem = stm32g474xx();
    const FLASH_KEYR: u32 = 0x4002_2008;
    const FLASH_SR: u32 = 0x4002_2010;
    const FLASH_CR: u32 = 0x4002_2014;
    const PAGE_ADDR: u32 = 0x0807_F800;

    assert_ne!(rd32(&mut mem, FLASH_CR) & (1 << 31), 0);
    wr32(&mut mem, FLASH_KEYR, 0x4567_0123);
    wr32(&mut mem, FLASH_KEYR, 0xCDEF_89AB);
    assert_eq!(rd32(&mut mem, FLASH_CR) & (1 << 31), 0);
    wr32(&mut mem, FLASH_CR, 1 << 0);
    wr32(&mut mem, PAGE_ADDR, 0x1234_5678);
    assert_eq!(rd32(&mut mem, PAGE_ADDR), 0x1234_5678);
    assert_ne!(rd32(&mut mem, FLASH_SR) & 1, 0);
}

#[test]
fn g4_rcc_170mhz_pll_lsirdy_lserdy_and_hsi48rdy() {
    let mut mem = stm32g474xx();
    const RCC_CR: u32 = 0x4002_1000;
    const RCC_CFGR: u32 = 0x4002_1008;
    const RCC_PLLCFGR: u32 = 0x4002_100C;
    const RCC_BDCR: u32 = 0x4002_1090;
    const RCC_CSR: u32 = 0x4002_1094;
    const RCC_CRRCR: u32 = 0x4002_1098;

    wr32(&mut mem, RCC_PLLCFGR, 2 | (3 << 4) | (85 << 8) | (1 << 24));
    let cr = rd32(&mut mem, RCC_CR);
    wr32(&mut mem, RCC_CR, cr | (1 << 24));
    for _ in 0..200 {
        mem.tick_devices(1);
    }
    assert_ne!(rd32(&mut mem, RCC_CR) & (1 << 25), 0);
    wr32(&mut mem, RCC_CFGR, 3);
    assert_eq!((rd32(&mut mem, RCC_CFGR) >> 2) & 0x3, 3);
    wr32(&mut mem, RCC_BDCR, 1);
    assert_ne!(rd32(&mut mem, RCC_BDCR) & (1 << 1), 0);
    wr32(&mut mem, RCC_CSR, 1);
    for _ in 0..600 {
        mem.tick_devices(1);
    }
    assert_ne!(rd32(&mut mem, RCC_CSR) & (1 << 1), 0);
    wr32(&mut mem, RCC_CSR, (1 << 23) | 1);
    assert_eq!(rd32(&mut mem, RCC_CSR) & 0xFE00_0000, 0);
    wr32(&mut mem, RCC_CRRCR, 1);
    assert_ne!(rd32(&mut mem, RCC_CRRCR) & (1 << 1), 0);
}

#[test]
fn g4_gpio_brr_resets_odr_bits() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x4800_0000, 0x0555);
    wr32(&mut mem, 0x4800_0014, 0x00FF);
    wr32(&mut mem, 0x4800_0028, 0x000A);
    assert_eq!(rd32(&mut mem, 0x4800_0014) & 0x00FF, 0x00F5);
    assert_eq!(rd32(&mut mem, 0x4800_0028), 0);
}

#[test]
fn g4_usart_teack_reack_and_tdr_zero_preserves_rxne() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x4001_3800, (1 << 0) | (1 << 2) | (1 << 3));
    let isr = rd32(&mut mem, 0x4001_381C);
    assert_ne!(isr & (1 << 21), 0);
    assert_ne!(isr & (1 << 22), 0);
    wr32(&mut mem, 0x4001_3828, 0);
    assert_ne!(rd32(&mut mem, 0x4001_381C) & (1 << 7), 0);
}

#[test]
fn g4_hrtim_common_dll_calibration_sets_dllrdy() {
    let mut mem = stm32g474xx();
    assert_eq!(rd32(&mut mem, 0x4001_6B88) & (1 << 16), 0);
    wr32(&mut mem, 0x4001_6BCC, 1);
    for _ in 0..5 {
        mem.tick_devices(1);
    }
    assert_ne!(rd32(&mut mem, 0x4001_6B88) & (1 << 16), 0);
}

#[test]
fn g4_ccm_sram_mapped_at_0x1000_0000() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x1000_0000, 0xDEAD_C0DE);
    wr32(&mut mem, 0x1000_7FFC, 0xBEEF_CAFE);
    assert_eq!(rd32(&mut mem, 0x1000_0000), 0xDEAD_C0DE);
    assert_eq!(rd32(&mut mem, 0x1000_7FFC), 0xBEEF_CAFE);
}
