//! STM32WB55 P0b/P1 RM0434 / `stm32wb55xx.h` audit regression tests:
//! DMA1/DMA2 (7ch each, offset 7) + DMAMUX1 (14ch, IRQ 62, WB DMAREQ_IDs),
//! USART1/LPUART1 (v3 + PRESC), SPI1/2, I2C1/3, USB@0x4000_6800 + 1 KB PMA@0x4000_6C00,
//! CRS, QUADSPI@0xA000_1000, TIM1/2/16/17, LPTIM1/2, SAI1,
//! ADC1@0x5004_0000 (v3 L4-style + CCR@+0x308), COMP1/2, TSC, LCD,
//! RNG@0x5800_1000, dual AES1@0x5006_0000 + AES2@0x5800_1800, PKA@0x5800_2000 (IRQ 29, RAM[894]),
//! and zero phantom L476 peripherals.

use vioarm_core::board;
use vioarm_core::mem::{Bus, PeripheralBus};

#[test]
fn wb55_dma1_dma2_dmamux1_usart1_and_lpuart1() {
    let mut mem = board::stm32wb55();
    const DMAMUX1: u32 = 0x4002_0800;
    const DMA1: u32 = 0x4002_0000;
    const DMA2: u32 = 0x4002_0400;
    const USART1: u32 = 0x4001_3800;
    const LPUART1: u32 = 0x4000_8000;

    // 1. USART1_TX (DMAREQ_ID=15) -> DMAMUX1 ch0 -> DMA1 ch1.
    let src1 = 0x2000_0100u32;
    for (i, &b) in b"WB1!".iter().enumerate() {
        mem.write(src1 + i as u32, b).unwrap();
    }
    mem.write_word(DMAMUX1 + 0x00, 15).unwrap();
    mem.write_word(USART1 + 0x08, 1 << 7).unwrap();
    mem.write_word(USART1 + 0x00, (1 << 0) | (1 << 3)).unwrap();
    mem.write_word(DMA1 + 0x10, USART1 + 0x28).unwrap();
    mem.write_word(DMA1 + 0x14, src1).unwrap();
    mem.write_word(DMA1 + 0x0C, 4).unwrap();
    mem.write_word(DMA1 + 0x08, (1 << 0) | (1 << 4) | (1 << 7))
        .unwrap();
    for _ in 0..32 {
        mem.tick_by(1);
    }
    assert_eq!(mem.read_word(DMA1 + 0x0C).unwrap(), 0);
    assert_eq!(mem.drain_channel("usart1"), b"WB1!");

    // 2. LPUART1_TX (DMAREQ_ID=17) -> DMAMUX1 ch7 (offset 7) -> DMA2 ch1.
    let src2 = 0x2000_0200u32;
    for (i, &b) in b"LPW".iter().enumerate() {
        mem.write(src2 + i as u32, b).unwrap();
    }
    mem.write_word(DMAMUX1 + 0x1C, 17).unwrap();
    mem.write_word(LPUART1 + 0x08, 1 << 7).unwrap();
    mem.write_word(LPUART1 + 0x00, (1 << 0) | (1 << 3)).unwrap();
    mem.write_word(DMA2 + 0x10, LPUART1 + 0x28).unwrap();
    mem.write_word(DMA2 + 0x14, src2).unwrap();
    mem.write_word(DMA2 + 0x0C, 3).unwrap();
    mem.write_word(DMA2 + 0x08, (1 << 0) | (1 << 4) | (1 << 7))
        .unwrap();
    for _ in 0..32 {
        mem.tick_by(1);
    }
    assert_eq!(mem.read_word(DMA2 + 0x0C).unwrap(), 0);
    assert_eq!(mem.drain_channel("lpuart1"), b"LPW");
}

#[test]
fn wb55_comms_usb_pma_crs_qspi_timers_and_no_phantom_l476() {
    let mut mem = board::stm32wb55();

    // SPI1/2, I2C1/3 mounted.
    assert_eq!(mem.read_word(0x4001_3004).unwrap(), 0x0000_0700);
    assert_eq!(mem.read_word(0x4000_3804).unwrap(), 0x0000_0700);
    assert_eq!(mem.read_word(0x4000_5418).unwrap() & 1, 1);
    assert_eq!(mem.read_word(0x4000_5C18).unwrap() & 1, 1);

    // USB@0x4000_6800 + 1 KB PMA at 0x4000_6C00..0x4000_6FFF.
    assert_eq!(mem.read_word(0x4000_6840).unwrap(), 0x0000_0003);
    mem.write_word(0x4000_6FFC, 0xABCD_1234).unwrap();
    assert_eq!(mem.read_word(0x4000_6FFC).unwrap(), 0xABCD_1234);
    assert!(mem.read_word(0x4000_7000).is_err(), "past 1 KB USB PMA");

    // CRS@0x4000_6000 and QUADSPI@0xA000_1000.
    assert_eq!(mem.read_word(0x4000_6000).unwrap(), 0x0000_2000);
    mem.write_word(0xA000_1000, 1).unwrap();
    assert_eq!(mem.read_word(0xA000_1000).unwrap() & 1, 1);

    // TIM2 32-bit, TIM1 UP IRQ 25, LPTIM1/2, SAI1.
    const TIM2: u32 = 0x4000_0000;
    mem.write_word(TIM2 + 0x2C, 0x0003_0000).unwrap();
    assert_eq!(mem.read_word(TIM2 + 0x2C).unwrap(), 0x0003_0000);
    const TIM1: u32 = 0x4001_2C00;
    mem.write_word(0xE000_E100, 1 << 25).unwrap();
    mem.write_word(TIM1 + 0x2C, 2).unwrap();
    mem.write_word(TIM1 + 0x0C, 1).unwrap();
    mem.write_word(TIM1 + 0x00, 1).unwrap();
    mem.tick_by(5);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 25));

    assert!(mem.read_word(0x4000_7C18).is_ok()); // LPTIM1
    assert!(mem.read_word(0x4000_9418).is_ok()); // LPTIM2
    assert!(mem.read_word(0x4001_5404).is_ok()); // SAI1

    // Zero phantom L476 peripherals (USART2/3, I2C2, CAN1, DAC, TIM3, OTG_FS).
    for absent in [
        0x4000_0400u32, // TIM3
        0x4000_4400,    // USART2
        0x4000_4800,    // USART3
        0x4000_5800,    // I2C2
        0x4000_6400,    // CAN1
        0x4000_7400,    // DAC
        0x5000_0000,    // OTG_FS
    ] {
        assert!(
            mem.read_word(absent).is_err(),
            "phantom L476 peripheral at {absent:#010x} must not be mapped on WB55"
        );
    }
}

#[test]
fn wb55_adc1_comp_tsc_lcd_rng_dual_aes_and_pka() {
    let mut mem = board::stm32wb55();

    // ADC1@0x5004_0000 (v3 L4-style): exit DEEPPWD, ADVREGEN, ADCAL, ADEN->ADRDY, ADSTART->EOC.
    const ADC1: u32 = 0x5004_0000;
    mem.write_word(ADC1 + 0x308, 1 << 22).unwrap(); // ADC1_COMMON CCR
    assert_eq!(mem.read_word(ADC1 + 0x308).unwrap(), 1 << 22);
    mem.write_word(ADC1 + 0x08, 1 << 28).unwrap(); // clear DEEPPWD, set ADVREGEN
    mem.write_word(ADC1 + 0x08, (1 << 28) | (1 << 31)).unwrap(); // ADCAL
    mem.tick_by(4);
    assert_eq!(mem.read_word(ADC1 + 0x08).unwrap() & (1 << 31), 0);
    mem.write_word(ADC1 + 0x08, (1 << 28) | 1).unwrap(); // ADEN
    mem.tick_by(4);
    assert_ne!(mem.read_word(ADC1 + 0x00).unwrap() & 1, 0, "ADC1 ADRDY");
    mem.write_word(ADC1 + 0x08, (1 << 28) | (1 << 2) | 1)
        .unwrap(); // ADSTART
    mem.tick_by(20);
    assert_ne!(
        mem.read_word(ADC1 + 0x00).unwrap() & (1 << 2),
        0,
        "ADC1 EOC"
    );

    // COMP1/2@0x4001_0200, TSC@0x4002_4000, LCD@0x4000_2400.
    mem.write_word(0x4001_0200, 1).unwrap();
    mem.write_word(0x4001_0204, 1).unwrap();
    assert_eq!(mem.read_word(0x4001_0200).unwrap() & 1, 1);
    assert_eq!(mem.read_word(0x4002_4010).unwrap(), 0xFFFF_FFFF); // TSC IOHCR
    mem.write_word(0x4000_2400, 1).unwrap(); // LCD CR.LCDEN
    mem.tick_by(2);
    assert_ne!(mem.read_word(0x4000_2408).unwrap() & 1, 0, "LCD ENS");

    // RNG@0x5800_1000.
    mem.write_word(0x5800_1000, 1 << 2).unwrap();
    mem.tick_by(4);
    assert_ne!(mem.read_word(0x5800_1004).unwrap() & 1, 0, "RNG DRDY");

    // Dual AES1@0x5006_0000 and AES2@0x5800_1800: FIPS-197 AES-256 ECB on both!
    let key: [u32; 8] = [
        0x0001_0203,
        0x0405_0607,
        0x0809_0A0B,
        0x0C0D_0E0F,
        0x1011_1213,
        0x1415_1617,
        0x1819_1A1B,
        0x1C1D_1E1F,
    ];
    for aes in [0x5006_0000u32, 0x5800_1800u32] {
        for i in 0..4 {
            mem.write_word(aes + 0x10 + (i as u32) * 4, key[i]).unwrap();
            mem.write_word(aes + 0x30 + (i as u32) * 4, key[i + 4])
                .unwrap();
        }
        mem.write_word(aes + 0x00, (1 << 18) | 1).unwrap();
        for w in [0x0011_2233u32, 0x4455_6677, 0x8899_AABB, 0xCCDD_EEFF] {
            mem.write_word(aes + 0x08, w).unwrap();
        }
        let ct = [
            mem.read_word(aes + 0x0C).unwrap(),
            mem.read_word(aes + 0x0C).unwrap(),
            mem.read_word(aes + 0x0C).unwrap(),
            mem.read_word(aes + 0x0C).unwrap(),
        ];
        assert_eq!(ct, [0x8EA2_B7CA, 0x5167_45BF, 0xEAFC_4990, 0x4B49_6089]);
    }

    // PKA@0x5800_2000: 894-word RAM (+0x400..+0x11F8) and WB55 IRQ 29 (exc 45).
    const PKA: u32 = 0x5800_2000;
    mem.write_word(PKA + 0x11F4, 0xCAFE_BABE).unwrap();
    assert_eq!(mem.read_word(PKA + 0x11F4).unwrap(), 0xCAFE_BABE);
    assert!(mem.read_word(PKA + 0x11F8).is_err());
    mem.write_word(0xE000_E100, 1 << 29).unwrap();
    mem.write_word(PKA + 0x00, (1 << 0) | (1 << 1) | (1 << 17))
        .unwrap();
    mem.tick_by(1);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 29));
}
