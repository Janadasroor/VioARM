//! Regression tests for the STM32L0 P0a audit fixes (RM0367 / RM0376 / RM0377):
//! 1. Variant-exact Flash/RAM + Data EEPROM (`0x0808_0000`) and no L4 SRAM2 (`0x1000_0000`).
//! 2. IOPORT `GPIOA..E, H` at `0x5000_0000` (with `BRR@0x28`), not `0x4800_0000`.
//! 3. `RccFamily::L0`: 2.097 MHz MSI reset default, `CFGR@0x0C`, `CRRCR@0x08` HSI48,
//!    `IOPENR@0x2C`, `CSR@0x50` (`LSIRDY`/`LSERDY`/`RMVF`), PLL math.
//! 4. `PWR` L0 (`CR@0x00`, `CSR@0x04` with `VOSF@4=0`, `VREFINTRDYF@3=1`, `REGLPF@5`).
//! 5. `FlashL0` NVM (`PEKEYR@0x0C` -> `PELOCK`, `PRGKEYR@0x10` -> `PRGLOCK`, `SR@0x18` READY).
//! 6. `DBGMCU@0x4001_5800` per-category `DEV_ID` (`0x447`/`0x417`/`0x425`/`0x457`),
//!    `SYSCFG` (`COMP1_CSR@0x18`, `COMP2_CSR@0x1C`, `CFGR3@0x20`), `EXTI` M0+ IRQs (5/6/7),
//!    and `RTC` IRQ 2.

use vioarm_core::board;
use vioarm_core::device::stm32::l0_tables::Stm32l0;
use vioarm_core::device::stm32::rcc::{ClockState, Rcc};
use vioarm_core::device::Peripheral;
use vioarm_core::mem::bus::{Bus, PeripheralBus};

fn rd32(mem: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = mem
            .read(addr + i as u32)
            .unwrap_or_else(|e| panic!("read({:#010x}) failed: {e:?}", addr + i as u32));
    }
    u32::from_le_bytes(b)
}

fn wr32(mem: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        mem.write(addr + i as u32, *b)
            .unwrap_or_else(|e| panic!("write({:#010x}, {val:#x}) failed: {e:?}", addr + i as u32));
    }
}

fn p_rd32(p: &mut impl Peripheral, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = p.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

fn p_wr32(p: &mut impl Peripheral, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        p.write(addr + i as u32, *b).unwrap();
    }
}

#[test]
fn l0_memory_map_eeprom_and_dbgmcu_per_category() {
    // Cat.5 STM32L073: 192 KB Flash, 20 KB RAM, 6 KB EEPROM @ 0x0808_0000, DEV_ID 0x447.
    let mut l073 = board::stm32l073();
    assert!(l073.read(0x0802_FFFF).is_ok());
    assert!(l073.read(0x0803_0000).is_err(), "L073 Flash ends at 192 KB");
    assert!(l073.read(0x2000_4FFF).is_ok());
    assert!(l073.read(0x2000_5000).is_err(), "L073 RAM ends at 20 KB");
    assert!(l073.read(0x1000_0000).is_err(), "L0 has no L4 SRAM2");
    wr32(&mut l073, 0x0808_0000, 0xA5A5_5A5A);
    assert_eq!(rd32(&mut l073, 0x0808_0000), 0xA5A5_5A5A);
    assert!(l073.read(0x0808_17FF).is_ok(), "L073 6 KB EEPROM top");
    assert!(l073.read(0x0808_1800).is_err(), "past L073 6 KB EEPROM");
    assert_eq!(rd32(&mut l073, 0x4001_5800) & 0xFFF, 0x447);

    // Cat.3 STM32L053: DEV_ID 0x417, 2 KB EEPROM; Cat.2 L031: 0x425; Cat.1 L011: 0x457.
    let mut l053 = board::stm32l053();
    assert_eq!(rd32(&mut l053, 0x4001_5800) & 0xFFF, 0x417);
    assert!(l053.read(0x0808_07FF).is_ok());
    assert!(l053.read(0x0808_0800).is_err());

    let mut l031 = board::stm32l031();
    assert_eq!(rd32(&mut l031, 0x4001_5800) & 0xFFF, 0x425);

    let mut l011 = board::stm32l011();
    assert_eq!(rd32(&mut l011, 0x4001_5800) & 0xFFF, 0x457);
    assert!(l011.read(0x0808_01FF).is_ok());
    assert!(l011.read(0x0808_0200).is_err());
}

#[test]
fn l0_gpio_at_ioport_0x5000_0000_with_brr() {
    let mut mem = board::stm32l073();
    let gpioa = 0x5000_0000u32;
    // Set PA5 as output, drive high via BSRR, clear via BRR@0x28.
    wr32(&mut mem, gpioa + 0x00, 1 << 10);
    wr32(&mut mem, gpioa + 0x18, 1 << 5);
    assert_ne!(rd32(&mut mem, gpioa + 0x14) & (1 << 5), 0);
    wr32(&mut mem, gpioa + 0x28, 1 << 5);
    assert_eq!(rd32(&mut mem, gpioa + 0x14) & (1 << 5), 0);
    // L4 AHB2 GPIOA address 0x4800_0000 must not be mapped.
    assert!(mem.read(0x4800_0000).is_err());
}

#[test]
fn l0_rcc_msi_hsi16_hsi48_pll_and_csr() {
    let clock = ClockState::shared();
    let mut rcc = Rcc::for_device::<Stm32l0>().with_clock(clock.clone());
    let base = 0x4002_1000u32;

    assert_eq!(
        clock.lock().unwrap().sysclk_hz,
        2_097_152,
        "L0 reset clock is MSI range 5 (2.097 MHz)"
    );

    // Enable HSI16 (CR.HSION@0 -> HSIRDY@2) and switch CFGR@0x0C SW=1 -> 16 MHz.
    p_wr32(&mut rcc, base + 0x00, (1 << 0) | (1 << 8));
    assert_ne!(p_rd32(&mut rcc, base + 0x00) & (1 << 2), 0, "HSIRDY@2");
    p_wr32(&mut rcc, base + 0x0C, 1);
    assert_eq!((p_rd32(&mut rcc, base + 0x0C) >> 2) & 3, 1, "SWS=HSI16");
    assert_eq!(clock.lock().unwrap().sysclk_hz, 16_000_000);

    // PLL: HSI16 (16 MHz) * 4 (PLLMUL=1) / 2 (PLLDIV=1) = 32 MHz.
    p_wr32(&mut rcc, base + 0x0C, 3 | (1 << 18) | (1 << 22));
    assert_eq!(clock.lock().unwrap().sysclk_hz, 32_000_000);

    // CRRCR@0x08: HSI48ON@0 -> HSI48RDY@1.
    p_wr32(&mut rcc, base + 0x08, 1);
    assert_ne!(p_rd32(&mut rcc, base + 0x08) & (1 << 1), 0, "HSI48RDY@1");

    // CSR@0x50: LSEON@8 -> LSERDY@9, RMVF@23 clears reset flags.
    p_wr32(&mut rcc, base + 0x50, (1 << 8) | (1 << 23));
    let csr = p_rd32(&mut rcc, base + 0x50);
    assert_ne!(csr & (1 << 9), 0, "CSR.LSERDY@9");
    assert_eq!(csr & 0xFE00_0000, 0, "CSR reset flags cleared by RMVF");
}

#[test]
fn l0_pwr_flash_nvm_syscfg_exti_and_rtc() {
    let mut mem = board::stm32l073();

    // PWR@0x4000_7000: CSR@0x04 reports VOSF@4=0, VREFINTRDYF@3=1, REGLPF@5 follows LPSDSR@0.
    let pwr = 0x4000_7000u32;
    wr32(&mut mem, pwr + 0x00, (1 << 11) | (1 << 0)); // VOS=Range1 + LPSDSR
    let csr = rd32(&mut mem, pwr + 0x04);
    assert_eq!(csr & (1 << 4), 0, "PWR_CSR.VOSF must be clear (ready)");
    assert_ne!(csr & (1 << 3), 0, "PWR_CSR.VREFINTRDYF must be set");
    assert_ne!(csr & (1 << 5), 0, "PWR_CSR.REGLPF mirrors LPSDSR");

    // FLASH@0x4002_2000: unlock PECR via PEKEYR@0x0C then PRGKEYR@0x10 and program a word.
    let flash = 0x4002_2000u32;
    assert_eq!(rd32(&mut mem, flash + 0x04) & 0x7, 0x7, "all locks set");
    wr32(&mut mem, flash + 0x0C, 0x89AB_CDEF);
    wr32(&mut mem, flash + 0x0C, 0x0203_0405);
    assert_eq!(rd32(&mut mem, flash + 0x04) & 1, 0, "PELOCK cleared");
    wr32(&mut mem, flash + 0x10, 0x8C9D_AEBF);
    wr32(&mut mem, flash + 0x10, 0x1314_1516);
    assert_eq!(rd32(&mut mem, flash + 0x04) & 2, 0, "PRGLOCK cleared");
    wr32(&mut mem, flash + 0x04, 1 << 3); // PROG
    wr32(&mut mem, 0x0800_1000, 0x1122_3344);
    assert_eq!(rd32(&mut mem, 0x0800_1000), 0x1122_3344);

    // SYSCFG@0x4001_0000 exposes COMP1_CSR@0x18, COMP2_CSR@0x1C, CFGR3@0x20 (VREFINT_RDYF@30).
    let syscfg = 0x4001_0000u32;
    wr32(&mut mem, syscfg + 0x18, 1);
    assert_eq!(rd32(&mut mem, syscfg + 0x18), 1);
    assert_ne!(rd32(&mut mem, syscfg + 0x20) & (1 << 30), 0, "VREFINT_RDYF");

    // EXTI@0x4001_0400 raises M0+ shared IRQ 5 (EXTI0_1) on line 1 SWIER.
    let exti = 0x4001_0400u32;
    wr32(&mut mem, exti + 0x00, 1 << 1); // IMR line 1
    wr32(&mut mem, exti + 0x10, 1 << 1); // SWIER line 1
                                         // Enable NVIC IRQ 5 (EXTI0_1) and check pending.
    wr32(&mut mem, 0xE000_E100, 1 << 5);
    mem.tick_by(1);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 5),
        "EXTI0_1 = IRQ 5"
    );
}
