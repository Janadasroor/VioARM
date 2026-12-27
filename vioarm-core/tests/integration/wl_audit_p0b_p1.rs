//! STM32WL P0b/P1 RM0453 / `stm32wl55xx.h` audit regression tests:
//! DMA1/DMA2 (7ch each) + DMAMUX1 (14ch, offset 7 for DMA2, WL DMAREQ_IDs),
//! USART1/2 + LPUART1 (v3 with PRESC), SPI1/2 v2, I2C1–3 v2,
//! TIM1 (4-IRQ) / TIM2 (32-bit) / TIM16–17 / LPTIM1–3 (with RCR),
//! ADC (G0/WL single-ADC CHSELR@0x28 + CCR@0x308), DAC (1-ch), COMP1/2,
//! RNG (HTCR@0x10), AES (256-bit FIPS-197), and PKA (RAM[894] = 3,576 B, IRQ 53).

use vioarm_core::board;
use vioarm_core::mem::{Bus, PeripheralBus};

#[test]
fn wl_dma1_dma2_dmamux1_usart1_and_lpuart1_offset7() {
    let mut mem = board::stm32wl55();
    const DMAMUX1: u32 = 0x4002_0800;
    const DMA1: u32 = 0x4002_0000;
    const DMA2: u32 = 0x4002_0400;
    const USART1: u32 = 0x4001_3800;
    const LPUART1: u32 = 0x4000_8000;

    // 1. Route USART1_TX (DMAREQ_ID=18) -> DMAMUX1 ch0 -> DMA1 ch1.
    let src1 = 0x2000_0100u32;
    for (i, &b) in b"WL1!".iter().enumerate() {
        mem.write(src1 + i as u32, b).unwrap();
    }
    mem.write_word(DMAMUX1 + 0x00, 18).unwrap(); // C0CR = USART1_TX
    mem.write_word(USART1 + 0x08, 1 << 7).unwrap(); // CR3.DMAT
    mem.write_word(USART1 + 0x00, (1 << 0) | (1 << 3)).unwrap(); // CR1.UE | TE
    mem.write_word(DMA1 + 0x10, USART1 + 0x28).unwrap(); // CPAR1 = USART1_TDR
    mem.write_word(DMA1 + 0x14, src1).unwrap(); // CMAR1
    mem.write_word(DMA1 + 0x0C, 4).unwrap(); // CNDTR1
    mem.write_word(DMA1 + 0x08, (1 << 0) | (1 << 4) | (1 << 7))
        .unwrap(); // EN | DIR(M2P) | MINC
    for _ in 0..32 {
        mem.tick_by(1);
    }
    assert_eq!(mem.read_word(DMA1 + 0x0C).unwrap(), 0, "DMA1 ch1 completed");
    assert_eq!(mem.drain_channel("usart1"), b"WL1!");

    // 2. Route LPUART1_TX (DMAREQ_ID=22) -> DMAMUX1 ch7 (offset 7) -> DMA2 ch1.
    let src2 = 0x2000_0200u32;
    for (i, &b) in b"LP2".iter().enumerate() {
        mem.write(src2 + i as u32, b).unwrap();
    }
    mem.write_word(DMAMUX1 + 0x1C, 22).unwrap(); // C7CR = LPUART1_TX
    mem.write_word(LPUART1 + 0x08, 1 << 7).unwrap(); // CR3.DMAT
    mem.write_word(LPUART1 + 0x00, (1 << 0) | (1 << 3)).unwrap(); // CR1.UE | TE
    mem.write_word(DMA2 + 0x10, LPUART1 + 0x28).unwrap(); // CPAR1 = LPUART1_TDR
    mem.write_word(DMA2 + 0x14, src2).unwrap();
    mem.write_word(DMA2 + 0x0C, 3).unwrap();
    mem.write_word(DMA2 + 0x08, (1 << 0) | (1 << 4) | (1 << 7))
        .unwrap();
    for _ in 0..32 {
        mem.tick_by(1);
    }
    assert_eq!(
        mem.read_word(DMA2 + 0x0C).unwrap(),
        0,
        "DMA2 ch1 (DMAMUX offset 7) completed"
    );
    assert_eq!(mem.drain_channel("lpuart1"), b"LP2");
}

#[test]
fn wl_usart_spi_i2c_and_timers_lptim() {
    let mut mem = board::stm32wl55();

    // USART2 PRESC@0x2C round-trips and transmits.
    const USART2: u32 = 0x4000_4400;
    mem.write_word(USART2 + 0x2C, 0x03).unwrap();
    assert_eq!(mem.read_word(USART2 + 0x2C).unwrap(), 0x03);
    mem.write_word(USART2 + 0x00, (1 << 0) | (1 << 3)).unwrap();
    mem.write_word(USART2 + 0x28, u32::from(b'Z')).unwrap();
    mem.tick_by(4);
    assert_eq!(mem.drain_channel("usart2"), b"Z");

    // SPI1 and SPI2 mounted (v2 CR2 reset 0x0700).
    assert_eq!(mem.read_word(0x4001_3004).unwrap(), 0x0000_0700);
    assert_eq!(mem.read_word(0x4000_3804).unwrap(), 0x0000_0700);

    // I2C1, I2C2, I2C3 mounted (new-gen ISR reset TXE=1).
    for base in [0x4000_5400u32, 0x4000_5800, 0x4000_5C00] {
        assert_eq!(mem.read_word(base + 0x18).unwrap() & 1, 1);
    }

    // TIM2 is 32-bit (ARR accepts >16-bit values), TIM16/TIM17 are 16-bit.
    const TIM2: u32 = 0x4000_0000;
    mem.write_word(TIM2 + 0x2C, 0x0005_0000).unwrap();
    assert_eq!(mem.read_word(TIM2 + 0x2C).unwrap(), 0x0005_0000);
    mem.write_word(TIM2 + 0x24, 0x0004_FFFE).unwrap();
    mem.write_word(TIM2 + 0x00, 1).unwrap();
    mem.tick_by(4);
    assert!(mem.read_word(TIM2 + 0x10).unwrap() & 1 != 0);

    // TIM1 UP raises IRQ 24 (exc 40).
    const TIM1: u32 = 0x4001_2C00;
    mem.write_word(0xE000_E100, 1 << 24).unwrap();
    mem.write_word(TIM1 + 0x2C, 2).unwrap();
    mem.write_word(TIM1 + 0x0C, 1).unwrap(); // UIE
    mem.write_word(TIM1 + 0x00, 1).unwrap(); // CEN
    mem.tick_by(5);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 24));

    // LPTIM1, LPTIM2, LPTIM3 mounted with RCR@0x28.
    for base in [0x4000_7C00u32, 0x4000_9400, 0x4000_9800] {
        mem.write_word(base + 0x28, 5).unwrap();
        assert_eq!(mem.read_word(base + 0x28).unwrap(), 5);
    }
}

#[test]
fn wl_adc_dac_comp_rng_aes256_and_pka() {
    let mut mem = board::stm32wl55();

    // ADC G0/WL single-ADC: ADCAL self-clears, CHSELR@0x28 + CCR@0x308 accessible.
    const ADC: u32 = 0x4001_2400;
    mem.write_word(ADC + 0x308, 1 << 22).unwrap(); // CCR.VREFEN
    assert_eq!(mem.read_word(ADC + 0x308).unwrap(), 1 << 22);
    mem.write_word(ADC + 0x08, 1 << 31).unwrap(); // ADCAL
    mem.tick_by(4);
    assert_eq!(mem.read_word(ADC + 0x08).unwrap() & (1 << 31), 0);
    assert_ne!(
        mem.read_word(ADC + 0x00).unwrap() & (1 << 11),
        0,
        "ADC EOCAL"
    );
    mem.write_word(ADC + 0x28, 1 << 0).unwrap(); // CHSELR ch0
    assert_ne!(
        mem.read_word(ADC + 0x00).unwrap() & (1 << 13),
        0,
        "ADC CCRDY"
    );
    mem.write_word(ADC + 0x00, (1 << 11) | (1 << 13)).unwrap(); // W1C
    mem.write_word(ADC + 0x08, 1 << 0).unwrap(); // ADEN
    mem.tick_by(4);
    assert_ne!(mem.read_word(ADC + 0x00).unwrap() & 1, 0, "ADC ADRDY");
    mem.write_word(ADC + 0x08, (1 << 0) | (1 << 2)).unwrap(); // ADSTART | ADEN
    mem.tick_by(20);
    assert_ne!(mem.read_word(ADC + 0x00).unwrap() & (1 << 2), 0, "ADC EOC");

    // DAC 1-ch at 0x4000_7400.
    const DAC: u32 = 0x4000_7400;
    mem.write_word(DAC + 0x00, 1).unwrap(); // EN1
    mem.write_word(DAC + 0x08, 0x0ABC).unwrap(); // DHR12R1
    mem.tick_by(2);
    assert_eq!(mem.read_word(DAC + 0x2C).unwrap(), 0x0ABC);

    // COMP1/2 at 0x4001_0200.
    mem.write_word(0x4001_0200, 1).unwrap();
    mem.write_word(0x4001_0204, 1).unwrap();
    assert_eq!(mem.read_word(0x4001_0200).unwrap() & 1, 1);
    assert_eq!(mem.read_word(0x4001_0204).unwrap() & 1, 1);

    // RNG at 0x5800_1000 with HTCR@0x10.
    const RNG: u32 = 0x5800_1000;
    assert_eq!(mem.read_word(RNG + 0x10).unwrap(), 0x0000_72AC);
    mem.write_word(RNG + 0x00, 1 << 2).unwrap(); // RNGEN
    mem.tick_by(4);
    assert_ne!(mem.read_word(RNG + 0x04).unwrap() & 1, 0, "RNG DRDY");

    // AES 256-bit at 0x5800_1800: FIPS-197 Appendix C.3 AES-256 ECB encrypt.
    const AES: u32 = 0x5800_1800;
    // Key 00010203..1f (MSB in KEYR7, LSB in KEYR0).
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
    for i in 0..4 {
        mem.write_word(AES + 0x10 + (i as u32) * 4, key[i]).unwrap();
        mem.write_word(AES + 0x30 + (i as u32) * 4, key[i + 4])
            .unwrap();
    }
    mem.write_word(AES + 0x00, (1 << 18) | (1 << 0)).unwrap(); // KEYSIZE=256 | EN
    for w in [0x0011_2233u32, 0x4455_6677, 0x8899_AABB, 0xCCDD_EEFF] {
        mem.write_word(AES + 0x08, w).unwrap();
    }
    assert_ne!(mem.read_word(AES + 0x04).unwrap() & 1, 0, "AES CCF");
    let ct = [
        mem.read_word(AES + 0x0C).unwrap(),
        mem.read_word(AES + 0x0C).unwrap(),
        mem.read_word(AES + 0x0C).unwrap(),
        mem.read_word(AES + 0x0C).unwrap(),
    ];
    assert_eq!(ct, [0x8EA2_B7CA, 0x5167_45BF, 0xEAFC_4990, 0x4B49_6089]);

    // PKA at 0x5800_2000: 894-word (3,576 B) RAM window (+0x400..+0x11F8) and IRQ 53.
    const PKA: u32 = 0x5800_2000;
    mem.write_word(PKA + 0x0400, 0xDEAD_BEEF).unwrap();
    assert_eq!(mem.read_word(PKA + 0x0400).unwrap(), 0xDEAD_BEEF);
    mem.write_word(PKA + 0x11F4, 0x1234_5678).unwrap(); // last valid word (word 893)
    assert_eq!(mem.read_word(PKA + 0x11F4).unwrap(), 0x1234_5678);
    assert!(
        mem.read_word(PKA + 0x11F8).is_err(),
        "word 894 is past WL PKA RAM"
    );
    // Enable PKA (EN=1, PROCENDIE=bit17) + START (bit1) -> INITOK + PROCENDF + IRQ 53 (exc 69).
    mem.write_word(0xE000_E104, 1 << (53 - 32)).unwrap();
    mem.write_word(PKA + 0x00, (1 << 0) | (1 << 1) | (1 << 17))
        .unwrap();
    let sr = mem.read_word(PKA + 0x04).unwrap();
    assert_ne!(sr & (1 << 0), 0, "PKA INITOK");
    assert_ne!(sr & (1 << 17), 0, "PKA PROCENDF");
    mem.tick_by(1);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 53));
}
