//! STM32WL P0a RM0453 / `stm32wl55xx.h` audit regression tests:
//! memory sizing (256 KB Flash / 64 KB contiguous SRAM1+SRAM2, no L4 0x1000_0000 alias),
//! GPIOA/B/C/H with BRR (no GPIOD..G), RCC@0x5800_0000 (32 MHz HSE + EXTCFGR),
//! PWR@0x5800_0400 (SUBGHZSPICR), FLASH@0x5800_4000 (single-bank 2 KB pages),
//! SYSCFG@0x4001_0000, EXTI@0x5800_0800 (WL/WB layout, EXTI9_5=22, EXTI15_10=41),
//! DBGMCU@0xE004_2000 (DEV_ID 0x497), RTC v3 + TAMP (20 BKP), WWDG/IWDG/CRC,
//! HSEM@0x5800_1400 (2-step lock/unlock + 1-step RLR read-lock),
//! IPCC@0x5800_0C00 (WL55 only, IRQs 45/46), and SUBGHZSPI@0x5801_0000 (IRQ 44).

use vioarm_core::board;
use vioarm_core::mem::{Bus, PeripheralBus};

#[test]
fn wl_memory_map_and_dbgmcu_idcode() {
    let mut wl55 = board::stm32wl55();
    // 256 KB Flash at 0x0800_0000; byte past 256 KB faults.
    assert!(wl55.read_word(0x0803_FFFC).is_ok());
    assert!(wl55.read_word(0x0804_0000).is_err());
    // 64 KB contiguous SRAM1+SRAM2 at 0x2000_0000..0x2000_FFFF; no L4 SRAM2 alias at 0x1000_0000.
    wl55.write_word(0x2000_FFFC, 0xCAFE_BABE).unwrap();
    assert_eq!(wl55.read_word(0x2000_FFFC).unwrap(), 0xCAFE_BABE);
    assert!(wl55.read_word(0x2001_0000).is_err());
    assert!(wl55.read_word(0x1000_0000).is_err());
    // DBGMCU at 0xE004_2000: DEV_ID = 0x497.
    assert_eq!(wl55.read_word(0xE004_2000).unwrap() & 0xFFF, 0x497);
    wl55.write_word(0xE004_203C, 0x0000_1800).unwrap();
    assert_eq!(wl55.read_word(0xE004_203C).unwrap(), 0x0000_1800);

    // WL33 has 32 KB SRAM.
    let mut wl33 = board::stm32wl33();
    wl33.write_word(0x2000_7FFC, 0x1234_5678).unwrap();
    assert_eq!(wl33.read_word(0x2000_7FFC).unwrap(), 0x1234_5678);
    assert!(wl33.read_word(0x2000_8000).is_err());
}

#[test]
fn wl_gpio_only_a_b_c_h_with_brr() {
    let mut mem = board::stm32wl55();
    for base in [0x4800_0000u32, 0x4800_0400, 0x4800_0800, 0x4800_1C00] {
        // Set bit 0 via BSRR (+0x18), then clear via BRR (+0x28).
        mem.write_word(base + 0x18, 1).unwrap();
        assert_eq!(mem.read_word(base + 0x14).unwrap() & 1, 1);
        mem.write_word(base + 0x28, 1).unwrap();
        assert_eq!(mem.read_word(base + 0x14).unwrap() & 1, 0);
    }
    // GPIOD..G must not be mapped on STM32WL.
    for absent in [0x4800_0C00u32, 0x4800_1000, 0x4800_1400, 0x4800_1800] {
        assert!(mem.read_word(absent).is_err());
    }
}

#[test]
fn wl_rcc_32mhz_hse_and_extcfgr() {
    let mut mem = board::stm32wl55();
    const RCC: u32 = 0x5800_0000;
    // Enable HSE32 (bit 16) -> HSERDY (bit 17) synthesizes after startup ticks.
    mem.write_word(RCC + 0x00, (1 << 16) | (1 << 0)).unwrap();
    mem.tick_by(512);
    let cr = mem.read_word(RCC + 0x00).unwrap();
    assert_ne!(cr & (1 << 17), 0, "HSERDY must set");
    // Switch SYSCLK to HSE (SW = 2) -> SWS = 2 and clock = 32 MHz.
    mem.write_word(RCC + 0x08, 2).unwrap();
    assert_eq!((mem.read_word(RCC + 0x08).unwrap() >> 2) & 3, 2);
    // EXTCFGR@0x108 reports SHDHPREF (bit 16) and C2HPREF (bit 17) ready.
    mem.write_word(RCC + 0x108, 0x0000_0000).unwrap();
    let extcfgr = mem.read_word(RCC + 0x108).unwrap();
    assert_eq!(extcfgr & 0x0003_0000, 0x0003_0000);
}

#[test]
fn wl_pwr_syscfg_and_flash_2kb_page_erase() {
    let mut mem = board::stm32wl55();
    // PWR@0x5800_0400 including SUBGHZSPICR@0x90 (reset NSS=1 at bit 15).
    assert_eq!(mem.read_word(0x5800_0490).unwrap(), 0x0000_8000);
    mem.write_word(0x5800_0490, 0).unwrap();
    assert_eq!(mem.read_word(0x5800_0490).unwrap(), 0);
    // SYSCFG@0x4001_0000 RFDCR@0x208.
    mem.write_word(0x4001_0208, 1).unwrap();
    assert_eq!(mem.read_word(0x4001_0208).unwrap(), 1);
    // FLASH@0x5800_4000 unlock and 2 KB page erase (page 1 = 0x0800_0800..0x0800_0FFF).
    const FLASH: u32 = 0x5800_4000;
    assert_eq!(mem.read_word(FLASH + 0x00).unwrap(), 0x0000_0600);
    mem.write_word(FLASH + 0x08, 0x4567_0123).unwrap();
    mem.write_word(FLASH + 0x08, 0xCDEF_89AB).unwrap();
    assert_eq!(mem.read_word(FLASH + 0x14).unwrap() & (1 << 31), 0);
    // Program page 0, page 1 (+2 KB), and page 2 (+4 KB), then erase page 1.
    mem.write_word(FLASH + 0x14, 1 << 0).unwrap(); // PG
    mem.write_word(0x0800_0000, 0xAAAA_BBBB).unwrap();
    mem.write_word(0x0800_0800, 0x1122_3344).unwrap();
    mem.write_word(0x0800_1000, 0x5555_6666).unwrap();
    assert_eq!(mem.read_word(0x0800_0800).unwrap(), 0x1122_3344);
    mem.write_word(FLASH + 0x14, (1 << 1) | (1 << 3) | (1 << 16))
        .unwrap();
    assert_eq!(mem.read_word(0x0800_0000).unwrap(), 0xAAAA_BBBB);
    assert_eq!(mem.read_word(0x0800_0800).unwrap(), 0x0000_0000);
    assert_eq!(mem.read_word(0x0800_1000).unwrap(), 0x5555_6666);
}

#[test]
fn wl_exti_layout_and_irq_numbers() {
    let mut mem = board::stm32wl55();
    const EXTI: u32 = 0x5800_0800;
    // Enable NVIC IRQs 22 (EXTI9_5) and 41 (EXTI15_10).
    mem.write_word(0xE000_E100, 1 << 22).unwrap();
    mem.write_word(0xE000_E104, 1 << (41 - 32)).unwrap();
    // Unmask line 5 (EXTI9_5 -> IRQ 22 -> exc 38) and line 10 (EXTI15_10 -> IRQ 41 -> exc 57).
    mem.write_word(EXTI + 0x80, (1 << 5) | (1 << 10)).unwrap();
    // Trigger line 5 via SWIER1@0x08 -> latches PR1@0x0C and raises exc 16+22 = 38.
    mem.write_word(EXTI + 0x08, 1 << 5).unwrap();
    assert_eq!(mem.read_word(EXTI + 0x0C).unwrap() & (1 << 5), 1 << 5);
    mem.tick_by(1);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 22),
        "EXTI line 5 must raise IRQ 22 (EXTI9_5) on STM32WL"
    );
    // W1C PR1@0x0C clears line 5 and clear NVIC ICPR.
    mem.write_word(EXTI + 0x0C, 1 << 5).unwrap();
    mem.write_word(0xE000_E280, 1 << 22).unwrap();
    mem.tick_by(1);
    assert_eq!(mem.next_exception(false, false, 0, 0), None);

    // Trigger line 10 -> raises IRQ 41 (EXTI15_10 -> exc 57).
    mem.write_word(EXTI + 0x08, 1 << 10).unwrap();
    mem.tick_by(1);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 41),
        "EXTI line 10 must raise IRQ 41 (EXTI15_10) on STM32WL"
    );
}

#[test]
fn wl_hsem_and_ipcc_dual_vs_single_core() {
    let mut wl55 = board::stm32wl55();
    const HSEM: u32 = 0x5800_1400;
    // 2-step lock on semaphore 0 (COREID=4, PROCID=1, LOCK=1).
    wl55.write_word(HSEM + 0x00, 0x8000_0401).unwrap();
    assert_eq!(wl55.read_word(HSEM + 0x00).unwrap(), 0x8000_0401);
    // Wrong PROCID cannot unlock.
    wl55.write_word(HSEM + 0x00, 0x0000_0402).unwrap();
    assert_eq!(wl55.read_word(HSEM + 0x00).unwrap(), 0x8000_0401);
    // Matching COREID/PROCID unlocks.
    wl55.write_word(HSEM + 0x00, 0x0000_0401).unwrap();
    assert_eq!(wl55.read_word(HSEM + 0x00).unwrap(), 0);
    // 1-step read-lock on RLR1@0x84 locks R1@0x04.
    let rlr1 = wl55.read_word(HSEM + 0x84).unwrap();
    assert_ne!(rlr1 & (1 << 31), 0);
    assert_eq!(wl55.read_word(HSEM + 0x04).unwrap(), rlr1);

    // IPCC@0x5800_0C00 exists on WL55 and raises IRQs 45 (RX) / 46 (TX).
    const IPCC: u32 = 0x5800_0C00;
    assert_eq!(wl55.read_word(IPCC + 0x04).unwrap(), 0xFFFF_FFFF);
    // Enable NVIC IRQ 45 (IPCC_C1_RX) and 46 (IPCC_C1_TX).
    wl55.write_word(0xE000_E104, (1 << (45 - 32)) | (1 << (46 - 32)))
        .unwrap();
    // Enable RXOIE (bit 0) and unmask RX ch 0 (clear C1MR bit 0).
    wl55.write_word(IPCC + 0x00, 1 << 0).unwrap();
    wl55.write_word(IPCC + 0x04, 0xFFFF_FFFE).unwrap();
    // CPU2 sets C2TOC1SR ch 0 via C2SCR bit 16 -> IPCC_C1_RX (IRQ 45 -> exc 61).
    wl55.write_word(IPCC + 0x18, 1 << 16).unwrap();
    assert_eq!(wl55.read_word(IPCC + 0x1C).unwrap() & 1, 1);
    wl55.tick_by(1);
    assert_eq!(wl55.next_exception(false, false, 0, 0), Some(16 + 45));
    // CPU1 clears RX ch 0 via C1SCR bit 0.
    wl55.write_word(IPCC + 0x08, 1 << 0).unwrap();
    wl55.write_word(0xE000_E284, 1 << (45 - 32)).unwrap();
    assert_eq!(wl55.read_word(IPCC + 0x1C).unwrap() & 1, 0);
    wl55.tick_by(1);
    assert_eq!(wl55.next_exception(false, false, 0, 0), None);

    // Single-core WLE5/WLE4 do NOT mount IPCC at 0x5800_0C00.
    let mut wle5 = board::stm32wle5();
    assert!(wle5.read_word(IPCC).is_err());
    let mut wle4 = board::stm32wle4();
    assert!(wle4.read_word(IPCC).is_err());
}

#[test]
fn wl_rtc_v3_tamp_and_subghzspi_base() {
    let mut mem = board::stm32wl55();
    // TAMP@0x4000_B000: 20 backup registers BKP0R..BKP19R (+0x100..+0x14C).
    mem.write_word(0x4000_B14C, 0xA5A5_5A5A).unwrap();
    assert_eq!(mem.read_word(0x4000_B14C).unwrap(), 0xA5A5_5A5A);
    assert!(mem.read_word(0x4000_B150).is_err());
    // RTC@0x4000_2800 v3 ICSR@0x0C reset 0x7.
    assert_eq!(mem.read_word(0x4000_280C).unwrap() & 0x7, 0x7);
    // SUBGHZSPI at real RM0453 base 0x5801_0000.
    mem.write_word(0x5801_0000, 1).unwrap();
    assert_ne!(mem.read_word(0x5801_0010).unwrap() & 1, 0);
}
