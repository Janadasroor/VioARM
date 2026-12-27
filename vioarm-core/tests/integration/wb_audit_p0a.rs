//! STM32WB55 P0a RM0434 / `stm32wb55xx.h` audit regression tests:
//! memory map (1 MB Flash with 4 KB pages, 256 KB contiguous SRAM1+SRAM2a+SRAM2b,
//! no L4 0x1000_0000 alias), DBGMCU@0xE004_2000 (DEV_ID 0x495),
//! GPIOA..E + GPIOH with BRR (no GPIOF/G), RCC@0x5800_0000 (32 MHz HSE, CRRCR HSI48,
//! CSR LSI2RDY, EXTCFGR), PWR@0x5800_0400 (CR5 SMPS), FLASH@0x5800_4000 (4 KB pages),
//! SYSCFG@0x4001_0000 (+ VREFBUF), EXTI@0x5800_0800 (WL/WB layout, EXTI9_5=23, EXTI15_10=40),
//! RTC v2 (20 BKP at +0x50..+0x9C, IRQ 41), HSEM 32-semaphore (R31/RLR31, IRQ 46),
//! and IPCC@0x5800_0C00 (IRQs 44/45).

use vioarm_core::board;
use vioarm_core::mem::{Bus, PeripheralBus};

#[test]
fn wb55_memory_map_dbgmcu_and_gpio_a_to_e_h() {
    let mut mem = board::stm32wb55();
    // 1 MB Flash at 0x0800_0000..0x080F_FFFF.
    assert!(mem.read_word(0x080F_FFFC).is_ok());
    assert!(mem.read_word(0x0810_0000).is_err());
    // 256 KB contiguous SRAM1 (192K) + SRAM2a (32K @ 0x2003_0000) + SRAM2b (32K @ 0x2003_8000).
    mem.write_word(0x2003_0000, 0xAAAA_5555).unwrap();
    mem.write_word(0x2003_FFFC, 0xBEEF_CAFE).unwrap();
    assert_eq!(mem.read_word(0x2003_0000).unwrap(), 0xAAAA_5555);
    assert_eq!(mem.read_word(0x2003_FFFC).unwrap(), 0xBEEF_CAFE);
    assert!(mem.read_word(0x2004_0000).is_err());
    // No L4 SRAM2 alias at 0x1000_0000.
    assert!(mem.read_word(0x1000_0000).is_err());

    // DBGMCU@0xE004_2000: DEV_ID = 0x495.
    assert_eq!(mem.read_word(0xE004_2000).unwrap() & 0xFFF, 0x495);

    // GPIOA..E and GPIOH mounted with BRR@0x28; GPIOF/G absent.
    for base in [
        0x4800_0000u32,
        0x4800_0400,
        0x4800_0800,
        0x4800_0C00,
        0x4800_1000,
        0x4800_1C00,
    ] {
        mem.write_word(base + 0x18, 1).unwrap();
        assert_eq!(mem.read_word(base + 0x14).unwrap() & 1, 1);
        mem.write_word(base + 0x28, 1).unwrap();
        assert_eq!(mem.read_word(base + 0x14).unwrap() & 1, 0);
    }
    assert!(mem.read_word(0x4800_1400).is_err(), "GPIOF absent on WB55");
    assert!(mem.read_word(0x4800_1800).is_err(), "GPIOG absent on WB55");
}

#[test]
fn wb55_rcc_hse32_hsi48_lsi2_extcfgr_and_pwr_cr5() {
    let mut mem = board::stm32wb55();
    const RCC: u32 = 0x5800_0000;
    // Enable HSE32 (bit 16) -> HSERDY@17 after startup ticks.
    mem.write_word(RCC + 0x00, (1 << 16) | (1 << 0)).unwrap();
    mem.tick_by(512);
    assert_ne!(mem.read_word(RCC + 0x00).unwrap() & (1 << 17), 0);
    // CRRCR@0x98: HSI48ON@0 -> HSI48RDY@1.
    mem.write_word(RCC + 0x98, 1).unwrap();
    assert_ne!(mem.read_word(RCC + 0x98).unwrap() & (1 << 1), 0);
    // CSR@0x94: LSI2ON@2 -> LSI2RDY@3.
    mem.write_word(RCC + 0x94, 1 << 2).unwrap();
    assert_ne!(mem.read_word(RCC + 0x94).unwrap() & (1 << 3), 0);
    // EXTCFGR@0x108: SHDHPREF@16 | C2HPREF@17.
    mem.write_word(RCC + 0x108, 0).unwrap();
    assert_eq!(
        mem.read_word(RCC + 0x108).unwrap() & 0x0003_0000,
        0x0003_0000
    );
    // PWR@0x5800_0400 CR5@0x1C SMPS reset 0x4270.
    assert_eq!(mem.read_word(0x5800_041C).unwrap(), 0x0000_4270);
}

#[test]
fn wb55_flash_4kb_page_erase_and_syscfg_vrefbuf() {
    let mut mem = board::stm32wb55();
    const FLASH: u32 = 0x5800_4000;
    // Unlock Flash and program page 0, page 1 (+4 KB = 0x0800_1000), page 2 (+8 KB = 0x0800_2000).
    mem.write_word(FLASH + 0x08, 0x4567_0123).unwrap();
    mem.write_word(FLASH + 0x08, 0xCDEF_89AB).unwrap();
    mem.write_word(FLASH + 0x14, 1 << 0).unwrap(); // PG
    mem.write_word(0x0800_0000, 0x1111_2222).unwrap();
    mem.write_word(0x0800_1000, 0x3333_4444).unwrap();
    mem.write_word(0x0800_2000, 0x5555_6666).unwrap();
    // Erase 4 KB page 1 (PER=bit1, PNB=1 at bits [10:3], STRT=bit16).
    mem.write_word(FLASH + 0x14, (1 << 1) | (1 << 3) | (1 << 16))
        .unwrap();
    assert_eq!(mem.read_word(0x0800_0000).unwrap(), 0x1111_2222);
    assert_eq!(mem.read_word(0x0800_1000).unwrap(), 0x0000_0000);
    assert_eq!(mem.read_word(0x0800_2000).unwrap(), 0x5555_6666);

    // SYSCFG VREFBUF_CSR@+0x30 reset 0x02.
    assert_eq!(mem.read_word(0x4001_0030).unwrap(), 0x0000_0002);
}

#[test]
fn wb55_exti_rtc_v2_hsem32_and_ipcc_irqs() {
    let mut mem = board::stm32wb55();

    // EXTI@0x5800_0800: EXTI9_5=IRQ 23, EXTI15_10=IRQ 40.
    const EXTI: u32 = 0x5800_0800;
    mem.write_word(0xE000_E100, 1 << 23).unwrap();
    mem.write_word(0xE000_E104, 1 << (40 - 32)).unwrap();
    mem.write_word(EXTI + 0x80, (1 << 5) | (1 << 12)).unwrap();
    mem.write_word(EXTI + 0x08, 1 << 5).unwrap();
    mem.tick_by(1);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 23));
    mem.write_word(EXTI + 0x0C, 1 << 5).unwrap();
    mem.write_word(0xE000_E280, 1 << 23).unwrap();
    mem.write_word(EXTI + 0x08, 1 << 12).unwrap();
    mem.tick_by(1);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 40));
    mem.write_word(EXTI + 0x0C, 1 << 12).unwrap();
    mem.write_word(0xE000_E284, 1 << (40 - 32)).unwrap();

    // RTC v2 at 0x4000_2800: BKP19R@+0x9C round-trips.
    mem.write_word(0x4000_289C, 0xCAFE_1234).unwrap();
    assert_eq!(mem.read_word(0x4000_289C).unwrap(), 0xCAFE_1234);

    // HSEM@0x5800_1400: 32 semaphores (R31@0x7C and RLR31@0xFC).
    const HSEM: u32 = 0x5800_1400;
    let rlr31 = mem.read_word(HSEM + 0xFC).unwrap();
    assert_ne!(rlr31 & (1 << 31), 0);
    assert_eq!(mem.read_word(HSEM + 0x7C).unwrap(), rlr31);

    // IPCC@0x5800_0C00: IPCC_C1_RX = IRQ 44 (exc 60).
    const IPCC: u32 = 0x5800_0C00;
    mem.write_word(0xE000_E104, 1 << (44 - 32)).unwrap();
    mem.write_word(IPCC + 0x00, 1 << 0).unwrap(); // RXOIE
    mem.write_word(IPCC + 0x04, 0xFFFF_FFFE).unwrap(); // unmask RX ch0
    mem.write_word(IPCC + 0x18, 1 << 16).unwrap(); // C2SCR set ch0
    mem.tick_by(1);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 44));
}
