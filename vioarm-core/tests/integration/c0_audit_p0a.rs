//! Regression tests for the STM32C0 P0a audit fixes (RM0490 / DS13866 / DS13867):
//! 1. Variant-exact Flash/RAM (C011: 32 KB / 6 KB; C031: 32 KB / 12 KB) and DBGMCU IDCODE
//!    (`0x1001_6443` C011 / `0x1001_6453` C031).
//! 2. IOPORT `GPIOA..D, F` at `0x5000_0000` (with `BRR@0x28`, no F0 `0x4800_0000`, `GPIOD` C031-only).
//! 3. `RccFamily::C0`: 48 MHz `HSI48` with `HSIDIV=0b010` (`/4` -> 12 MHz default), `HSIDIV=0` -> 48 MHz,
//!    no PLL, `CSR1@0x5C` (`LSEON`/`LSERDY`), `CSR2@0x60` (`LSION`/`LSIRDY`/`RMVF`).
//! 4. `PWR` (`SR2.FLASH_RDY@7`, `BKP0R..3R`), `FlashL4::for_g0` (2 KB pages), `SYSCFG`,
//!    `EXTI@0x4002_1800` shared M0+ IRQs 5 (`EXTI0_1`), 6 (`EXTI2_3`), 7 (`EXTI4_15`), and `RTC` v3 (IRQ 2).

use vioarm_core::board;
use vioarm_core::device::stm32::c0_tables::Stm32c0;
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

fn check_irq(mem: &mut board::BoardMemory, irq: u8) -> bool {
    wr32(mem, 0xE000_E180, 0xFFFF_FFFF);
    wr32(mem, 0xE000_E280, 0xFFFF_FFFF);
    wr32(mem, 0xE000_E100, 1u32 << irq);
    mem.tick_by(1);
    let fired = mem.next_exception(false, false, 0, 0) == Some(16 + irq);
    wr32(mem, 0xE000_E180, 1u32 << irq);
    wr32(mem, 0xE000_E280, 1u32 << irq);
    fired
}

#[test]
fn c0_memory_map_dbgmcu_and_ioport_gpio() {
    // STM32C011: 32 KB Flash, 6 KB RAM, DEV_ID 0x443, no GPIOD.
    let mut c011 = board::stm32c011();
    assert!(c011.read(0x0800_7FFF).is_ok());
    assert!(c011.read(0x0800_8000).is_err(), "C011 Flash ends at 32 KB");
    assert!(c011.read(0x2000_17FF).is_ok());
    assert!(c011.read(0x2000_1800).is_err(), "C011 RAM ends at 6 KB");
    assert_eq!(rd32(&mut c011, 0x4001_5800), 0x1001_6443, "C011 DBGMCU");
    assert!(c011.read(0x4800_0000).is_err(), "No F0 GPIO at 0x4800_0000");
    assert!(c011.read(0x5000_0C00).is_err(), "C011 has no GPIOD");
    assert!(c011.read(0x5000_1400).is_ok(), "C011 has GPIOF");

    // STM32C031: 32 KB Flash, 12 KB RAM, DEV_ID 0x453, GPIOD present, BRR@0x28 works.
    let mut c031 = board::stm32c031();
    assert!(c031.read(0x2000_2FFF).is_ok());
    assert!(c031.read(0x2000_3000).is_err(), "C031 RAM ends at 12 KB");
    assert_eq!(rd32(&mut c031, 0x4001_5800), 0x1001_6453, "C031 DBGMCU");
    assert!(c031.read(0x5000_0C00).is_ok(), "C031 has GPIOD");
    assert!(c031.read(0x5000_1000).is_err(), "C031 has no GPIOE");
    wr32(&mut c031, 0x5000_0018, 1 << 5); // GPIOA.BSRR set PA5
    assert_eq!(rd32(&mut c031, 0x5000_0014) & (1 << 5), 1 << 5);
    wr32(&mut c031, 0x5000_0028, 1 << 5); // GPIOA.BRR clear PA5
    assert_eq!(rd32(&mut c031, 0x5000_0014) & (1 << 5), 0);
}

#[test]
fn c0_rcc_hsi48_div4_default_no_pll_and_csr1_csr2() {
    let clock = ClockState::shared();
    let mut rcc = Rcc::for_device::<Stm32c0>().with_clock(clock.clone());
    let base = 0x4002_1000u32;

    // Reset default: 48 MHz HSI48 / 4 (HSIDIV = 0b010) = 12 MHz.
    assert_eq!(clock.lock().unwrap().sysclk_hz, 12_000_000);
    let cr = p_rd32(&mut rcc, base + 0x00);
    assert_ne!(cr & (1 << 10), 0, "CR.HSIRDY@10 set");
    assert_eq!(cr & (1 << 25), 0, "C0 has no PLLRDY@25");
    assert_eq!(cr & (1 << 23), 0, "C0 has no G0 HSI48RDY@23");

    // Set HSIDIV = 0 (/1) -> 48 MHz.
    p_wr32(&mut rcc, base + 0x00, 1 << 8); // HSION=1, HSIDIV=0
    assert_eq!(clock.lock().unwrap().sysclk_hz, 48_000_000);

    // Switch to HSE (SW=1): SWS[5:3] reflects 1.
    p_wr32(&mut rcc, base + 0x00, (1 << 16) | (1 << 8));
    rcc.tick(10_000);
    assert_ne!(p_rd32(&mut rcc, base + 0x00) & (1 << 17), 0, "CR.HSERDY@17");
    p_wr32(&mut rcc, base + 0x08, 1); // CFGR.SW = HSE
    assert_eq!((p_rd32(&mut rcc, base + 0x08) >> 3) & 0x7, 1);
    assert_eq!(clock.lock().unwrap().sysclk_hz, 8_000_000);

    // CSR1@0x5C (LSEON@0->LSERDY@1) & CSR2@0x60 (LSION@0->LSIRDY@1, RMVF@23).
    p_wr32(&mut rcc, base + 0x5C, 1);
    assert_ne!(p_rd32(&mut rcc, base + 0x5C) & 2, 0, "CSR1.LSERDY@1");
    p_wr32(&mut rcc, base + 0x60, (1 << 23) | 1);
    rcc.tick(10_000);
    let csr2 = p_rd32(&mut rcc, base + 0x60);
    assert_ne!(csr2 & 2, 0, "CSR2.LSIRDY@1");
    assert_eq!(csr2 & 0xFE00_0000, 0, "CSR2 reset flags cleared by RMVF");
}

#[test]
fn c0_pwr_flash_syscfg_exti_shared_irqs_and_rtc_v3() {
    let mut mem = board::stm32c031();

    // PWR@0x4000_7000: SR2.FLASH_RDY@7 = 1, BKP0R..3R round-trip.
    assert_ne!(
        rd32(&mut mem, 0x4000_7014) & (1 << 7),
        0,
        "PWR.SR2.FLASH_RDY"
    );
    wr32(&mut mem, 0x4000_7070, 0x55AA_1234);
    assert_eq!(rd32(&mut mem, 0x4000_7070), 0x55AA_1234);

    // FLASH@0x4002_2000: unlock KEYR@0x08, program word in 32 KB Flash.
    let flash = 0x4002_2000u32;
    wr32(&mut mem, flash + 0x08, 0x4567_0123);
    wr32(&mut mem, flash + 0x08, 0xCDEF_89AB);
    assert_eq!(
        rd32(&mut mem, flash + 0x14) & (1 << 31),
        0,
        "FLASH unlocked"
    );
    wr32(&mut mem, flash + 0x14, 1); // CR.PG
    wr32(&mut mem, 0x0800_1000, 0xCAFE_1234);
    assert_eq!(rd32(&mut mem, 0x0800_1000), 0xCAFE_1234);

    // EXTI@0x4002_1800: shared M0+ IRQs 5 (line 1), 6 (line 3), 7 (line 10).
    let exti = 0x4002_1800u32;
    for (line, irq) in [(1u32, 5u8), (3, 6), (10, 7)] {
        wr32(&mut mem, exti + 0x80, 1 << line); // IMR1
        wr32(&mut mem, exti + 0x00, 1 << line); // RTSR1
        wr32(&mut mem, exti + 0x08, 1 << line); // SWIER1
        assert!(
            check_irq(&mut mem, irq),
            "EXTI line {line} should assert IRQ {irq}"
        );
        wr32(&mut mem, exti + 0x0C, 1 << line); // RPR1 W1C
        assert!(!check_irq(&mut mem, irq));
    }

    // RTC v3 @ 0x4000_2800 (IRQ 2) & SYSCFG @ 0x4001_0000.
    wr32(&mut mem, 0x4001_003C, 0x15); // SYSCFG.CFGR3
    assert_eq!(rd32(&mut mem, 0x4001_003C), 0x15);
    assert_eq!(rd32(&mut mem, 0x4000_280C) & 0x7, 0x7, "RTC.ICSR reset");
}
