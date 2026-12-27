//! STM32L1 P0a audit regression tests (RM0038 / `stm32l152xe.h` / `stm32l100xc.h`).

use vioarm_core::board::{self, stm32l100, stm32l151, stm32l152, stm32l162};
use vioarm_core::device::stm32::l1_tables::Stm32l1;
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
    let reg = u32::from(irq / 32) * 4;
    let bit = 1u32 << (irq % 32);
    wr32(mem, 0xE000_E180 + reg, 0xFFFF_FFFF);
    wr32(mem, 0xE000_E280 + reg, 0xFFFF_FFFF);
    wr32(mem, 0xE000_E100 + reg, bit);
    mem.tick_by(1);
    let fired = mem.next_exception(false, false, 0, 0) == Some(16 + irq);
    wr32(mem, 0xE000_E180 + reg, bit);
    wr32(mem, 0xE000_E280 + reg, bit);
    fired
}

#[test]
fn l1_memory_sizes_eeprom_and_dbgmcu_idcodes() {
    // Cat.5 (L152/L151/L162): 512 KB Flash, 80 KB RAM, 16 KB Data EEPROM, DEV_ID 0x437.
    for (name, mut mem) in [
        ("stm32l152", stm32l152()),
        ("stm32l151", stm32l151()),
        ("stm32l162", stm32l162()),
    ] {
        assert_eq!(
            rd32(&mut mem, 0xE004_2000) & 0xFFF,
            0x437,
            "{name} DBGMCU DEV_ID"
        );
        // Flash 512 KB: last byte valid.
        assert!(mem.read(0x0807_FFFF).is_ok(), "{name} 512 KB flash end");
        // Data EEPROM 16 KB at 0x0808_0000..0x0808_4000.
        wr32(&mut mem, 0x0808_3FFC, 0xCAFE_BABE);
        assert_eq!(rd32(&mut mem, 0x0808_3FFC), 0xCAFE_BABE);
        assert!(
            mem.read(0x0808_4000).is_err(),
            "{name} EEPROM end should fault"
        );
        // RAM 80 KB at 0x2000_0000..0x2001_4000.
        wr32(&mut mem, 0x2001_3FFC, 0x1234_5678);
        assert_eq!(rd32(&mut mem, 0x2001_3FFC), 0x1234_5678);
        assert!(mem.read(0x2001_4000).is_err());
        // No L4 SRAM2 at 0x1000_0000.
        assert!(
            mem.read(0x1000_0000).is_err(),
            "{name} must not map L4 SRAM2"
        );
    }

    // Cat.3 (L100): 256 KB Flash, 16 KB RAM, 4 KB Data EEPROM, DEV_ID 0x427.
    let mut l100 = stm32l100();
    assert_eq!(rd32(&mut l100, 0xE004_2000) & 0xFFF, 0x427);
    assert!(l100.read(0x0803_FFFF).is_ok());
    assert!(l100.read(0x0804_0000).is_err());
    wr32(&mut l100, 0x0808_0FFC, 0xDEAD_BEEF);
    assert_eq!(rd32(&mut l100, 0x0808_0FFC), 0xDEAD_BEEF);
    assert!(l100.read(0x0808_1000).is_err());
    wr32(&mut l100, 0x2000_3FFC, 0xA5A5_5A5A);
    assert_eq!(rd32(&mut l100, 0x2000_3FFC), 0xA5A5_5A5A);
    assert!(l100.read(0x2000_4000).is_err());
    assert!(l100.read(0x1000_0000).is_err());
}

#[test]
fn l1_ahb_gpio_h_before_fg_and_brr() {
    let mut mem = stm32l152();
    // GPIOH@0x4002_1400, GPIOF@0x4002_1800, GPIOG@0x4002_1C00 all live on Cat.5.
    for base in [
        0x4002_0000u32, // A
        0x4002_0400,    // B
        0x4002_0800,    // C
        0x4002_0C00,    // D
        0x4002_1000,    // E
        0x4002_1400,    // H
        0x4002_1800,    // F
        0x4002_1C00,    // G
    ] {
        // BSRR sets bit 3, BRR@0x28 clears bit 3.
        wr32(&mut mem, base + 0x18, 1 << 3);
        assert_eq!(rd32(&mut mem, base + 0x14) & (1 << 3), 1 << 3);
        wr32(&mut mem, base + 0x28, 1 << 3);
        assert_eq!(rd32(&mut mem, base + 0x14) & (1 << 3), 0);
    }

    // L100 has GPIOA..D + GPIOH, no E/F/G.
    let mut l100 = stm32l100();
    assert!(l100.read(0x4002_1400).is_ok()); // GPIOH
    assert!(l100.read(0x4002_1000).is_err()); // GPIOE absent
    assert!(l100.read(0x4002_1800).is_err()); // GPIOF absent
    assert!(l100.read(0x4002_1C00).is_err()); // GPIOG absent
}

#[test]
fn l1_rcc_msi_hsi_hse_pll_and_csr() {
    const RCC: u32 = 0x4002_3800;
    let clock = ClockState::shared();
    let mut rcc = Rcc::for_device::<Stm32l1>().with_clock(clock.clone());

    // Reset: MSI range 5 = 2_097_152 Hz, MSION@8 & MSIRDY@9 set.
    assert_eq!(clock.lock().unwrap().sysclk_hz, 2_097_152);
    let cr = p_rd32(&mut rcc, RCC);
    assert_eq!(cr & ((1 << 8) | (1 << 9)), (1 << 8) | (1 << 9));

    // Change ICSCR.MSIRANGE[15:13] = 6 -> 4_194_304 Hz.
    p_wr32(&mut rcc, RCC + 0x04, 6 << 13);
    assert_eq!(clock.lock().unwrap().sysclk_hz, 4_194_304);

    // Enable HSI (HSION@0 -> HSIRDY@1 on L1) and switch SW=1 -> 16 MHz.
    p_wr32(&mut rcc, RCC, cr | 1);
    assert_ne!(p_rd32(&mut rcc, RCC) & (1 << 1), 0);
    p_wr32(&mut rcc, RCC + 0x08, 0x01);
    assert_eq!((p_rd32(&mut rcc, RCC + 0x08) >> 2) & 0x3, 1);
    assert_eq!(clock.lock().unwrap().sysclk_hz, 16_000_000);

    // Enable HSE + PLL (PLLSRC=0 HSI 16MHz, PLLMUL=0010 x6, PLLDIV=10 /3 -> 32 MHz).
    p_wr32(&mut rcc, RCC, cr | 1 | (1 << 16) | (1 << 24));
    for _ in 0..600 {
        rcc.tick(1);
    }
    let cr_rdy = p_rd32(&mut rcc, RCC);
    assert_ne!(cr_rdy & (1 << 17), 0, "HSERDY");
    assert_ne!(cr_rdy & (1 << 25), 0, "PLLRDY");

    p_wr32(&mut rcc, RCC + 0x08, (2 << 22) | (2 << 18) | 0x03);
    assert_eq!(clock.lock().unwrap().sysclk_hz, 32_000_000);

    // CSR@0x34: LSION@0 -> LSIRDY@1, LSEON@8 -> LSERDY@9, RMVF@24 clears reset flags.
    p_wr32(&mut rcc, RCC + 0x34, (1 << 0) | (1 << 8));
    for _ in 0..600 {
        rcc.tick(1);
    }
    let csr = p_rd32(&mut rcc, RCC + 0x34);
    assert_ne!(csr & (1 << 1), 0, "LSIRDY");
    assert_ne!(csr & (1 << 9), 0, "LSERDY");
    p_wr32(&mut rcc, RCC + 0x34, csr | (1 << 24));
    assert_eq!(p_rd32(&mut rcc, RCC + 0x34) & 0xFE00_0000, 0);
}

#[test]
fn l1_flash_pdkeyr_pwr_syscfg_exti_and_rtc() {
    let mut mem = stm32l152();

    // FLASH@0x4002_3C00: RUN_PD@4 blocked until PDKEYR@0x08 receives PDKEY1/PDKEY2.
    const FLASH: u32 = 0x4002_3C00;
    wr32(&mut mem, FLASH, 1 << 4);
    assert_eq!(rd32(&mut mem, FLASH) & (1 << 4), 0);
    wr32(&mut mem, FLASH + 0x08, 0x0415_2637);
    wr32(&mut mem, FLASH + 0x08, 0xFAFB_FCFD);
    wr32(&mut mem, FLASH, 1 << 4);
    assert_eq!(rd32(&mut mem, FLASH) & (1 << 4), 1 << 4);

    // PWR@0x4000_7000: VREFINTRDYF@3=1, VOSF@4=0.
    let pwr_csr = rd32(&mut mem, 0x4000_7004);
    assert_ne!(pwr_csr & (1 << 3), 0);
    assert_eq!(pwr_csr & (1 << 4), 0);

    // SYSCFG@0x4001_0000: MEMRMP + EXTICR1..4 roundtrip.
    wr32(&mut mem, 0x4001_0000, 0x0000_0003);
    assert_eq!(rd32(&mut mem, 0x4001_0000), 0x0000_0003);
    wr32(&mut mem, 0x4001_0014, 0x0000_1234);
    assert_eq!(rd32(&mut mem, 0x4001_0014), 0x0000_1234);

    // EXTI@0x4001_0400: Cortex-M3 IRQs (EXTI0=6, EXTI9_5=23, EXTI15_10=40).
    wr32(&mut mem, 0x4001_0400, (1 << 0) | (1 << 7) | (1 << 13));
    wr32(&mut mem, 0x4001_0410, 1 << 0);
    assert!(check_irq(&mut mem, 6), "EXTI0 -> IRQ 6");
    wr32(&mut mem, 0x4001_0414, 1 << 0);
    wr32(&mut mem, 0x4001_0410, 1 << 7);
    assert!(check_irq(&mut mem, 23), "EXTI9_5 -> IRQ 23");
    wr32(&mut mem, 0x4001_0414, 1 << 7);
    wr32(&mut mem, 0x4001_0410, 1 << 13);
    assert!(check_irq(&mut mem, 40), "EXTI15_10 -> IRQ 40");
    wr32(&mut mem, 0x4001_0414, 1 << 13);

    // RTC@0x4000_2800: 32 backup registers BKP0R@0x50..BKP31R@0xCC.
    wr32(&mut mem, 0x4000_2850, 0x1111_2222);
    wr32(&mut mem, 0x4000_28CC, 0x3333_4444);
    assert_eq!(rd32(&mut mem, 0x4000_2850), 0x1111_2222);
    assert_eq!(rd32(&mut mem, 0x4000_28CC), 0x3333_4444);
}
