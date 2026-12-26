//! Regression tests for STM32F7 P0a audit fixes (RM0385 / RM0410 / RM0431).

use std::sync::{Arc, Mutex};
use vioarm_core::board::{
    stm32f722, stm32f730, stm32f746, stm32f767, stm32f769, stm32f777, STM32_F722_RAM_LEN,
    STM32_F730_RAM_LEN, STM32_F756_FLASH_LEN, STM32_F777_FLASH_LEN,
};
use vioarm_core::device::stm32::exti::Exti;
use vioarm_core::device::stm32::watchdog::Iwdg;
use vioarm_core::device::svd::stm32f722::Stm32f722;
use vioarm_core::device::svd::stm32f767::Stm32f767;
use vioarm_core::device::{InterruptSource, Peripheral};
use vioarm_core::mem::bus::{Bus, PeripheralBus};

fn wr32(mem: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        mem.write(addr + i as u32, *b).unwrap();
    }
}

fn rd32(mem: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = mem.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

fn pwr32(dev: &mut impl Peripheral, off: u32, val: u32) {
    let base = dev.ranges()[0].base;
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        dev.write(base + off + i as u32, *b).unwrap();
    }
}

fn prd32(dev: &mut impl Peripheral, off: u32) -> u32 {
    let base = dev.ranges()[0].base;
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = dev.read(base + off + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

#[test]
fn f7_memory_map_itcm_bkpsram_dbgmcu_sizes_gpio_i_k_and_lptim1() {
    const DBGMCU_IDCODE: u32 = 0xE004_2000;
    const F7_ITCM_FLASH: u32 = 0x0020_0000;
    const F7_BKPSRAM: u32 = 0x4002_4000;

    // Board size fixes (RM0385/RM0410/RM0431).
    assert_eq!(STM32_F756_FLASH_LEN, 0x0010_0000, "F756 is 1 MiB Flash");
    assert_eq!(STM32_F777_FLASH_LEN, 0x0020_0000, "F777 is 2 MiB Flash");
    assert_eq!(STM32_F722_RAM_LEN, 0x0004_0000, "F722 is 256 KiB RAM");
    assert_eq!(STM32_F730_RAM_LEN, 0x0004_0000, "F730 is 256 KiB RAM");

    let mut f746 = stm32f746();
    // ITCM RAM (0x0000_0000), Flash ITCM alias (0x0020_0000), and 4 KiB BKPSRAM (0x4002_4000).
    wr32(&mut f746, 0x0000_0100, 0xDEAD_BEEF);
    assert_eq!(rd32(&mut f746, 0x0000_0100), 0xDEAD_BEEF);
    wr32(&mut f746, F7_ITCM_FLASH, 0x1234_5678);
    assert_eq!(rd32(&mut f746, F7_ITCM_FLASH), 0x1234_5678);
    wr32(&mut f746, F7_BKPSRAM + 0xFFC, 0xCAFE_BABE);
    assert_eq!(rd32(&mut f746, F7_BKPSRAM + 0xFFC), 0xCAFE_BABE);

    // DBGMCU IDCODEs across F7 subfamilies.
    assert_eq!(rd32(&mut f746, DBGMCU_IDCODE), 0x1000_6449);
    let mut f767 = stm32f767();
    assert_eq!(rd32(&mut f767, DBGMCU_IDCODE), 0x1000_6451);
    let mut f769 = stm32f769();
    assert_eq!(rd32(&mut f769, DBGMCU_IDCODE), 0x1000_6451);
    let mut f722 = stm32f722();
    assert_eq!(rd32(&mut f722, DBGMCU_IDCODE), 0x1000_6452);
    let mut f730 = stm32f730();
    assert_eq!(rd32(&mut f730, DBGMCU_IDCODE), 0x1000_6452);
    // Verify F730 256 KiB RAM top and F777 2 MiB Flash top are mapped.
    wr32(&mut f730, 0x2003_FFFC, 0x55AA_33CC);
    assert_eq!(rd32(&mut f730, 0x2003_FFFC), 0x55AA_33CC);
    let mut f777 = stm32f777();
    assert!(f777.read(0x081F_FFFF).is_ok(), "F777 2 MiB Flash top");

    // GPIOI (0x4002_2000), GPIOJ (0x4002_2400), GPIOK (0x4002_2800) active GpioF4 (BSRR -> ODR).
    for (base, label) in [
        (0x4002_2000u32, "GPIOI"),
        (0x4002_2400, "GPIOJ"),
        (0x4002_2800, "GPIOK"),
    ] {
        wr32(&mut f746, base + 0x18, 1 << 3); // BSRR set pin 3
        assert_eq!(
            rd32(&mut f746, base + 0x14) & (1 << 3),
            1 << 3,
            "{label} BSRR must update ODR"
        );
    }

    // LPTIM1 (0x4000_2400) must be active (not shadowed by fallback NoBehavior latch).
    const LPTIM1: u32 = 0x4000_2400;
    wr32(&mut f746, LPTIM1 + 0x10, 1); // CR.ENABLE
    wr32(&mut f746, LPTIM1 + 0x18, 4); // ARR = 4
    wr32(&mut f746, LPTIM1 + 0x10, 1 | (1 << 2)); // ENABLE | CNTSTRT
    f746.tick_by(8);
    assert_ne!(
        rd32(&mut f746, LPTIM1) & (1 << 1),
        0,
        "LPTIM1 ISR.ARRM@1 must latch when counting"
    );
}

#[test]
fn f7_iwdg_winr_reset_0x0fff_allows_normal_refresh_without_false_reset() {
    let reset = Arc::new(Mutex::new(false));
    let mut iwdg = Iwdg::for_device::<Stm32f767>(reset.clone());

    // RM0410 §32.4.5: WINR resets to 0x0FFF even though the SVD declares reset 0.
    assert_eq!(prd32(&mut iwdg, 0x10) & 0x0FFF, 0x0FFF);

    // Unlock, program RLR=0x100, start, tick briefly, and refresh (KR=0xAAAA) without writing WINR.
    pwr32(&mut iwdg, 0x00, 0x5555);
    pwr32(&mut iwdg, 0x08, 0x0100);
    pwr32(&mut iwdg, 0x00, 0xCCCC);
    iwdg.tick(8);
    pwr32(&mut iwdg, 0x00, 0xAAAA);
    assert!(
        !*reset.lock().unwrap(),
        "normal IWDG refresh without writing WINR must not trigger a window reset"
    );

    // Explicitly programming WINR=0x0080 enables window mode; refreshing while counter > 0x0080 resets.
    pwr32(&mut iwdg, 0x00, 0x5555);
    pwr32(&mut iwdg, 0x10, 0x0080);
    assert_eq!(prd32(&mut iwdg, 0x10) & 0x0FFF, 0x0080);
    pwr32(&mut iwdg, 0x00, 0xAAAA);
    assert!(
        *reset.lock().unwrap(),
        "refresh above explicit WINR must trigger window reset"
    );
}

#[test]
fn f7_flash_casing_on_f767_and_32k_128k_256k_sector_geometry() {
    const FLASH_BASE: u32 = 0x4002_3C00;
    const KEYR: u32 = FLASH_BASE + 0x04;
    const CR: u32 = FLASH_BASE + 0x10;
    const KEY1: u32 = 0x4567_0123;
    const KEY2: u32 = 0xCDEF_89AB;
    const CR_PG: u32 = 1 << 0;
    const CR_SER: u32 = 1 << 1;
    const CR_STRT: u32 = 1 << 16;
    const CR_LOCK: u32 = 1 << 31;

    // 1. stm32f767 ("Flash" SVD casing) + 32 KiB Sector 0 & 128 KiB Sector 4.
    let mut f767 = stm32f767();
    assert_ne!(
        rd32(&mut f767, CR) & CR_LOCK,
        0,
        "F767 FlashF4 must mount and start locked"
    );
    wr32(&mut f767, KEYR, KEY1);
    wr32(&mut f767, KEYR, KEY2);
    assert_eq!(rd32(&mut f767, CR) & CR_LOCK, 0, "F767 Flash unlocks");

    wr32(&mut f767, CR, CR_PG);
    wr32(&mut f767, 0x0800_0000, 0x1111_2222);
    wr32(&mut f767, 0x0800_7FFC, 0x3333_4444); // end of 32 KiB Sector 0
    wr32(&mut f767, 0x0800_8000, 0x5555_6666); // start of Sector 1
    wr32(&mut f767, 0x0802_0000, 0x7777_8888); // start of 128 KiB Sector 4
    wr32(&mut f767, 0x0803_FFFC, 0x9999_AAAA); // end of 128 KiB Sector 4
    wr32(&mut f767, 0x0804_0000, 0xBBBB_CCCC); // start of 256 KiB Sector 5

    // Erase Sector 0 (SNB=0): must erase 32 KiB (0x0800_0000..0x0800_7FFF) and keep Sector 1.
    wr32(&mut f767, CR, CR_SER | CR_STRT);
    f767.tick_by(1);
    assert_eq!(rd32(&mut f767, 0x0800_0000), 0);
    assert_eq!(rd32(&mut f767, 0x0800_7FFC), 0, "F767 Sector 0 is 32 KiB");
    assert_eq!(
        rd32(&mut f767, 0x0800_8000),
        0x5555_6666,
        "Sector 1 preserved"
    );

    // Erase Sector 4 (SNB=4): must erase 128 KiB (0x0802_0000..0x0803_FFFF) and keep Sector 5.
    wr32(&mut f767, CR, CR_SER | (4 << 3) | CR_STRT);
    f767.tick_by(1);
    assert_eq!(rd32(&mut f767, 0x0802_0000), 0);
    assert_eq!(rd32(&mut f767, 0x0803_FFFC), 0, "F767 Sector 4 is 128 KiB");
    assert_eq!(
        rd32(&mut f767, 0x0804_0000),
        0xBBBB_CCCC,
        "Sector 5 preserved"
    );

    // 2. stm32f722 (RM0431 value line): Sector 0 stays 16 KiB (0x0800_0000..0x0800_3FFF).
    let mut f722 = stm32f722();
    wr32(&mut f722, KEYR, KEY1);
    wr32(&mut f722, KEYR, KEY2);
    wr32(&mut f722, CR, CR_PG);
    wr32(&mut f722, 0x0800_3FFC, 0xCAFE_0001);
    wr32(&mut f722, 0x0800_4000, 0xCAFE_0002);
    wr32(&mut f722, CR, CR_SER | CR_STRT);
    f722.tick_by(1);
    assert_eq!(rd32(&mut f722, 0x0800_3FFC), 0);
    assert_eq!(
        rd32(&mut f722, 0x0800_4000),
        0xCAFE_0002,
        "F722 Sector 0 is 16 KiB"
    );
}

#[test]
fn f7_exti_f722_fallback_and_rtc_f767_alarm_irq41() {
    // RM0431 Table 43: stm32f722 SVD omits EXTI4 (10), EXTI9_5 (23), EXTI15_10 (40).
    let exti = Exti::for_device::<Stm32f722>();
    assert_eq!(exti.exception_for_line(4), Some(16 + 10));
    assert_eq!(exti.exception_for_line(5), Some(16 + 23));
    assert_eq!(exti.exception_for_line(6), Some(16 + 40));

    // RM0410 Table 46: stm32f767 RTC Alarm must route to IRQ 41 (exception 57), not IRQ 3 (RTC_WKUP).
    const RTC: u32 = 0x4000_2800;
    const NVIC_ISER1: u32 = 0xE000_E104;
    const NVIC_ISPR1: u32 = 0xE000_E204;
    let mut f767 = stm32f767();
    // Enable IRQ 41 (bit 9 of ISER1).
    wr32(&mut f767, NVIC_ISER1, 1 << (41 - 32));
    // Unlock RTC WPR, enter INIT, set ALRMAR to match 00:00:00, enable ALRAE@8 + ALRAIE@12.
    wr32(&mut f767, RTC + 0x24, 0xCA);
    wr32(&mut f767, RTC + 0x24, 0x53);
    wr32(&mut f767, RTC + 0x1C, 0); // ALRMAR = 00:00:00
    wr32(&mut f767, RTC + 0x08, (1 << 8) | (1 << 12)); // CR: ALRAE | ALRAIE
    f767.tick_by(40_000);
    assert_ne!(
        rd32(&mut f767, NVIC_ISPR1) & (1 << (41 - 32)),
        0,
        "F767 RTC Alarm must pend NVIC IRQ 41"
    );
}
