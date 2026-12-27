//! Regression tests for STM32MP157 P0a audit fixes (RM0436 / `stm32mp157cxx_cm4.h`):
//! - Cortex-M4 memory map: RETRAM (`0x0000_0000`/`0x3800_0000`, 64 KB), MCU SRAM1–4
//!   (`0x1000_0000`/`0x3000_0000`, 384 KB), AXI SYSRAM (`0x2FFC_0000`, 256 KB),
//!   BKPSRAM (`0x5400_0000`, 4 KB), and NO internal Flash at `0x0800_0000`
//! - `DBGMCU@0x5008_1000` `IDCODE` (`DEV_ID = 0x500`)
//! - `RCC@0x5000_0000` SET/CLR oscillators (`OCENSETR`/`OCENCLRR`/`OCRDYR`), `MC_AHB4ENSETR/ENCLRR`,
//!   `MSSCKSELR`, `PLL3CR`, `BDCR`, `RDLSICR`
//! - `PWR@0x5000_1000` (`CR2.BRRDY`, `CR3.USB33RDY`, `MCUCR.CSSF`, `WKUPCR`/`WKUPFR`)
//! - `SYSCFG@0x5002_0000` SET/CLR pairs (`PMCSETR`/`PMCCLRR`, `CMPENSETR`/`CMPENCLRR` -> `CMPCR.READY`)
//! - `GPIOA..GPIOK@0x5000_2000..0x5000_C000` + `GPIOZ@0x5400_4000`
//! - `EXTI@0x5000_D000` 3-bank split `RPR`/`FPR`, `C2IMR1@0xC0`, per-line CM4 IRQs (`EXTI0..15`)
//! - `RTC@0x5C00_4000` (v3), `TAMP@0x5C00_A000` (`BKP0R..BKP31R`), `WWDG1@0x4000_A000`, `IWDG1/2`
//! - `HSEM@0x4C00_0000` (32 semaphores + RLR 1-step lock) & `IPCC@0x4C00_1000` (C2 RX1=103 / TX1=104)

use vioarm_core::board;
use vioarm_core::device::stm32::exti::Exti;
use vioarm_core::device::stm32::ipcc::Ipcc;
use vioarm_core::device::stm32::mp1_tables::Stm32mp157;
use vioarm_core::device::{InterruptSource, Peripheral};
use vioarm_core::error::BusError;
use vioarm_core::mem::Bus;

#[test]
fn mp157_memory_map_and_dbgmcu_idcode() {
    let mut mem = board::stm32mp157();
    assert_eq!(board::STM32_MP157_FLASH_LEN, 0);
    assert_eq!(board::STM32_MP157_RAM_LEN, 0x0006_0000);

    // No internal Flash at 0x0800_0000 and no DTCM at 0x2000_0000.
    assert!(matches!(mem.read(0x0800_0000), Err(BusError::Reserved)));
    assert!(matches!(mem.read(0x2000_0000), Err(BusError::Reserved)));

    // RETRAM (64 KB at 0x0000_0000 and 0x3800_0000), MCU SRAM1-4 (384 KB at 0x1000_0000 and 0x3000_0000),
    // AXI SYSRAM (256 KB at 0x2FFC_0000), BKPSRAM (4 KB at 0x5400_0000).
    for (addr, pat) in [
        (0x0000_0000u32, 0x1111_2222u32),
        (0x0000_FFFC, 0x2222_3333),
        (0x1000_0000, 0x3333_4444),
        (0x1005_FFFC, 0x4444_5555),
        (0x2FFC_0000, 0x5555_6666),
        (0x2FFF_FFFC, 0x6666_7777),
        (0x3000_0000, 0x7777_8888),
        (0x3800_0000, 0x8888_9999),
        (0x5400_0000, 0x9999_AAAA),
        (0x5400_0FFC, 0xAAAA_BBBB),
    ] {
        mem.write_word(addr, pat).unwrap();
        assert_eq!(mem.read_word(addr).unwrap(), pat, "at {addr:#010x}");
    }
    assert!(matches!(mem.read(0x0001_0000), Err(BusError::Reserved)));
    assert!(matches!(mem.read(0x1006_0000), Err(BusError::Reserved)));
    assert!(matches!(mem.read(0x5400_5000), Err(BusError::Reserved)));

    // DBGMCU@0x5008_1000 IDCODE DEV_ID = 0x500.
    let idcode = mem.read_word(0x5008_1000).unwrap();
    assert_eq!(idcode & 0xFFF, 0x500);
}

#[test]
fn mp157_rcc_set_clr_pwr_and_syscfg() {
    let mut mem = board::stm32mp157();

    // RCC@0x5000_0000: HSI ready at reset; enable HSE (bit 8) via OCENSETR@0x0C, verify OCRDYR@0x808.
    let rdy0 = mem.read_word(0x5000_0808).unwrap();
    assert_ne!(rdy0 & 1, 0, "HSIRDY must be set at reset");
    mem.write_word(0x5000_000C, 1 << 8).unwrap();
    assert_ne!(mem.read_word(0x5000_0808).unwrap() & (1 << 8), 0, "HSERDY");
    mem.write_word(0x5000_0010, 1 << 8).unwrap();
    assert_eq!(
        mem.read_word(0x5000_0808).unwrap() & (1 << 8),
        0,
        "HSERDY clears via OCENCLRR"
    );

    // MC_AHB4ENSETR@0xAA8 / MC_AHB4ENCLRR@0xAAC SET/CLR pair.
    mem.write_word(0x5000_0AA8, 0x0000_0003).unwrap();
    assert_eq!(mem.read_word(0x5000_0AA8).unwrap(), 0x3);
    assert_eq!(mem.read_word(0x5000_0AAC).unwrap(), 0x3);
    mem.write_word(0x5000_0AAC, 0x0000_0001).unwrap();
    assert_eq!(mem.read_word(0x5000_0AA8).unwrap(), 0x2);

    // PLL3CR@0x880 PLLON->PLLRDY.
    mem.write_word(0x5000_0880, 1).unwrap();
    assert_ne!(mem.read_word(0x5000_0880).unwrap() & (1 << 1), 0);

    // PWR@0x5000_1000: CR2.BREN->BRRDY, CR3.USB33DEN->USB33RDY.
    mem.write_word(0x5000_1008, 1 << 0).unwrap();
    assert_ne!(mem.read_word(0x5000_1008).unwrap() & (1 << 16), 0);
    mem.write_word(0x5000_100C, (1 << 1) | (1 << 24)).unwrap();
    assert_ne!(mem.read_word(0x5000_100C).unwrap() & (1 << 26), 0);

    // SYSCFG@0x5002_0000: CMPENSETR@0x24 -> CMPCR@0x20 READY@8, PMCSETR/PMCCLRR.
    mem.write_word(0x5002_0004, 0x0010_0000).unwrap();
    assert_eq!(mem.read_word(0x5002_0004).unwrap(), 0x0010_0000);
    mem.write_word(0x5002_0044, 0x0010_0000).unwrap();
    assert_eq!(mem.read_word(0x5002_0004).unwrap(), 0);
    mem.write_word(0x5002_0024, 1 << 1).unwrap();
    assert_ne!(mem.read_word(0x5002_0020).unwrap() & (1 << 8), 0);
}

#[test]
fn mp157_gpio_exti_rtc_tamp_wdg_hsem_ipcc() {
    let mut mem = board::stm32mp157();

    // GPIOA..GPIOK + GPIOZ BSRR -> ODR.
    for base in [0x5000_2000u32, 0x5000_C000, 0x5400_4000] {
        mem.write_word(base + 0x18, 1 << 5).unwrap();
        assert_eq!(mem.read_word(base + 0x14).unwrap() & (1 << 5), 1 << 5);
    }

    // WWDG1 at 0x4000_A000 (not 0x4000_3000) and IWDG1/2.
    assert_eq!(mem.read_word(0x4000_A000).unwrap() & 0x7F, 0x7F);
    assert_eq!(mem.read_word(0x5C00_3008).unwrap() & 0xFFF, 0xFFF);
    assert_eq!(mem.read_word(0x5A00_2008).unwrap() & 0xFFF, 0xFFF);

    // RTC@0x5C00_4000 (v3) & TAMP@0x5C00_A000 (BKP31R at +0x17C).
    assert_eq!(mem.read_word(0x5C00_4010).unwrap(), 0x007F_00FF);
    mem.write_word(0x5C00_A17C, 0xCAFE_BABE).unwrap();
    assert_eq!(mem.read_word(0x5C00_A17C).unwrap(), 0xCAFE_BABE);

    // HSEM@0x4C00_0000: 32 semaphores (RLR31 at +0xFC).
    let rlr31 = mem.read_word(0x4C00_00FC).unwrap();
    assert_ne!(rlr31 & (1 << 31), 0, "RLR31 1-step lock");

    // EXTI@0x5000_D000: per-line CM4 IRQs & C2IMR1@0xC0.
    let mut exti = Exti::for_device::<Stm32mp157>();
    assert_eq!(exti.exception_for_line(5), Some(16 + 23));
    assert_eq!(exti.exception_for_line(6), Some(16 + 64));
    assert_eq!(exti.exception_for_line(14), Some(16 + 121));
    assert_eq!(exti.exception_for_line(15), Some(16 + 127));
    let b = 0x5000_D000u32;
    // Unmask line 14 in C2IMR1@0xC0 and trigger via SWIER1@0x08.
    for i in 0..4 {
        exti.write(b + 0xC0 + i, (((1u32 << 14) >> (8 * i)) & 0xFF) as u8)
            .unwrap();
        exti.write(b + 0x08 + i, (((1u32 << 14) >> (8 * i)) & 0xFF) as u8)
            .unwrap();
    }
    assert_ne!(exti.pending() & (1 << 14), 0);

    // IPCC@0x4C00_1000: C2 RX1=103, TX1=104.
    let mut ipcc = Ipcc::new_for::<Stm32mp157>();
    assert_eq!(ipcc.exception_for_line(0), Some(16 + 100));
    assert_eq!(ipcc.exception_for_line(1), Some(16 + 101));
    assert_eq!(ipcc.exception_for_line(2), Some(16 + 103));
    assert_eq!(ipcc.exception_for_line(3), Some(16 + 104));
    let ib = 0x4C00_1000u32;
    // Unmask C2 RX ch0 in C2MR@0x14, enable C2CR.RXOIE@0, set C1->C2 ch0 via C1SCR@0x08 bit 16.
    for i in 0..4 {
        ipcc.write(ib + 0x14 + i, (((!1u32) >> (8 * i)) & 0xFF) as u8)
            .unwrap();
        ipcc.write(ib + 0x10 + i, ((1u32 >> (8 * i)) & 0xFF) as u8)
            .unwrap();
        ipcc.write(ib + 0x08 + i, (((1u32 << 16) >> (8 * i)) & 0xFF) as u8)
            .unwrap();
    }
    assert_ne!(ipcc.pending() & (1 << 2), 0, "IPCC_RX1 pending");
}
