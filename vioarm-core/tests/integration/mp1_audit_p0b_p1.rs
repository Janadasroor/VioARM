//! Regression tests for STM32MP157 P0b/P1 audit fixes (RM0436 / `stm32mp157cxx_cm4.h`):
//! - `DMA1@0x4800_0000`, `DMA2@0x4800_1000`, `DMAMUX1@0x4800_2000` (16 channels, IRQ 102, no H743 `0x4002_0000`!)
//! - `MDMA@0x5800_0000` (IRQ 122)
//! - `USART1..3`, `UART4..5`, `USART6`, `UART7..8` (exact MP157 bases & IRQs, DMAMUX1 TX/RX routing)
//! - `SPI1..6` (SPI v3 H7-style), `I2C1..6` (exact bases + EV/ER IRQs)
//! - `FDCAN1/2` (`0x4400_E000`/`0x4400_F000`) + `FDCAN_CCU@0x4401_0000` + 10 KB message RAM (`0x4401_1000`)
//! - `TIM1..8, 12..17`, `LPTIM1..5`, `SAI1..4`
//! - `ADC1/2` (`0x4800_3000`/`0x4800_3100`, split IRQs 18 & 90) + `ADC12_COMMON@0x4800_3300` + `DAC1@0x4001_7000` (IRQ 132)
//! - Dual crypto/CRC: `RNG1/2`, `CRYP1/2`, `HASH1/2`, `CRC1/2`

use vioarm_core::board;
use vioarm_core::device::stm32::mp1_tables::Stm32mp157;
use vioarm_core::device::svd::Device;
use vioarm_core::error::BusError;
use vioarm_core::mem::{Bus, PeripheralBus};

#[test]
fn mp157_dma_dmamux_and_no_h743_donor_bases() {
    let mut mem = board::stm32mp157();

    // H743 DMA/DMAMUX bases (0x4002_0000..0800) must NOT exist on MP157.
    assert!(matches!(mem.read(0x4002_0000), Err(BusError::Reserved)));
    assert!(matches!(mem.read(0x4002_0400), Err(BusError::Reserved)));
    assert!(matches!(mem.read(0x4002_0800), Err(BusError::Reserved)));

    // MP157 DMA1@0x4800_0000, DMA2@0x4800_1000, DMAMUX1@0x4800_2000, MDMA@0x5800_0000.
    mem.write_word(0x4800_0014, 0x10).unwrap(); // DMA1 S0NDTR
    assert_eq!(mem.read_word(0x4800_0014).unwrap(), 0x10);
    mem.write_word(0x4800_1014, 0x20).unwrap(); // DMA2 S0NDTR
    assert_eq!(mem.read_word(0x4800_1014).unwrap(), 0x20);
    mem.write_word(0x4800_2020, 44).unwrap(); // DMAMUX1 C8CR = USART2_TX (ID 44)
    assert_eq!(mem.read_word(0x4800_2020).unwrap() & 0x7F, 44);
    assert!(mem.read_word(0x5800_0000).is_ok(), "MDMA GISR0");

    // Verify exact NVIC IRQ numbers in Stm32mp157 table.
    let dma1 = Stm32mp157::peripheral("DMA1").unwrap();
    assert_eq!(dma1.irqs[7].number, 47);
    let dma2 = Stm32mp157::peripheral("DMA2").unwrap();
    assert_eq!(dma2.irqs[0].number, 56);
    assert_eq!(dma2.irqs[7].number, 70);
    let mux = Stm32mp157::peripheral("DMAMUX1").unwrap();
    assert_eq!(mux.irqs[0].number, 102);
}

#[test]
fn mp157_usart_spi_v3_i2c_and_fdcan() {
    let mut mem = board::stm32mp157();

    // USART1@0x5C00_0000 (APB5), USART2@0x4000_E000, USART6@0x4400_3000, UART8@0x4001_9000.
    for base in [
        0x5C00_0000u32,
        0x4000_E000,
        0x4000_F000,
        0x4001_0000,
        0x4001_1000,
        0x4400_3000,
        0x4001_8000,
        0x4001_9000,
    ] {
        mem.write_word(base, (1 << 0) | (1 << 3)).unwrap(); // UE | TE
        let isr = mem.read_word(base + 0x1C).unwrap();
        assert_ne!(isr & (1 << 7), 0, "USART TXE at {base:#010x}");
    }

    // SPI1..6 (SPI v3 CFG1@0x08 reset 0x0007_0007).
    for base in [
        0x4400_4000u32,
        0x4000_B000,
        0x4000_C000,
        0x4400_5000,
        0x4400_9000,
        0x5C00_1000,
    ] {
        assert_eq!(
            mem.read_word(base + 0x08).unwrap(),
            0x0007_0007,
            "SPI v3 CFG1 at {base:#010x}"
        );
    }

    // I2C1..6 (including I2C5@0x4001_5000 and I2C6@0x5C00_9000).
    for base in [
        0x4001_2000u32,
        0x4001_3000,
        0x4001_4000,
        0x5C00_2000,
        0x4001_5000,
        0x5C00_9000,
    ] {
        assert_ne!(
            mem.read_word(base + 0x18).unwrap() & 1,
            0,
            "I2C TXE at {base:#010x}"
        );
    }

    // FDCAN1@0x4400_E000, FDCAN2@0x4400_F000, FDCAN_CCU@0x4401_0000, SRAMCAN@0x4401_1000 (10 KB).
    assert_eq!(mem.read_word(0x4400_E004).unwrap(), 0x8765_4321);
    assert_eq!(mem.read_word(0x4400_F004).unwrap(), 0x8765_4321);
    assert_eq!(mem.read_word(0x4401_0000).unwrap(), 0x1114_1218);
    mem.write_word(0x4401_1000, 0xDEAD_C0DE).unwrap();
    assert_eq!(mem.read_word(0x4401_1000).unwrap(), 0xDEAD_C0DE);
    mem.write_word(0x4401_37FC, 0x1234_5678).unwrap();
    assert_eq!(mem.read_word(0x4401_37FC).unwrap(), 0x1234_5678);
    assert!(matches!(mem.read(0x4401_3800), Err(BusError::Reserved)));
}

#[test]
fn mp157_timers_lptim_sai_adc_dac_and_dual_crypto_crc() {
    let mut mem = board::stm32mp157();

    // TIM1..8, 12..17 + LPTIM1..5 + SAI1..4.
    for base in [
        0x4400_0000u32,
        0x4000_0000,
        0x4000_1000,
        0x4000_2000,
        0x4000_3000,
        0x4000_4000,
        0x4000_5000,
        0x4400_1000,
        0x4000_6000,
        0x4000_7000,
        0x4000_8000,
        0x4400_6000,
        0x4400_7000,
        0x4400_8000,
    ] {
        mem.write_word(base + 0x2C, 0x1234).unwrap();
        assert_eq!(
            mem.read_word(base + 0x2C).unwrap(),
            0x1234,
            "TIM ARR {base:#010x}"
        );
    }
    for base in [
        0x4000_9000u32,
        0x5002_1000,
        0x5002_2000,
        0x5002_3000,
        0x5002_4000,
    ] {
        assert_eq!(
            mem.read_word(base + 0x18).unwrap(),
            1,
            "LPTIM ARR {base:#010x}"
        );
    }
    for base in [0x4400_A000u32, 0x4400_B000, 0x4400_C000, 0x5002_7000] {
        assert_eq!(
            mem.read_word(base + 0x04).unwrap(),
            0x40,
            "SAI ACR1 {base:#010x}"
        );
    }

    // ADC1@0x4800_3000 (IRQ 18), ADC2@0x4800_3100 (IRQ 90), ADC12_COMMON@0x4800_3300, DAC1@0x4001_7000 (IRQ 132).
    assert_eq!(Stm32mp157::peripheral("ADC1").unwrap().irqs[0].number, 18);
    assert_eq!(Stm32mp157::peripheral("ADC2").unwrap().irqs[0].number, 90);
    assert_eq!(Stm32mp157::peripheral("DAC1").unwrap().irqs[0].number, 132);
    assert!(mem.read_word(0x4800_3008).is_ok());
    assert!(mem.read_word(0x4800_3108).is_ok());
    assert!(mem.read_word(0x4800_3300).is_ok());
    mem.write_word(0x4001_7000, 1).unwrap(); // DAC1 CR.EN1
    mem.write_word(0x4001_7008, 0x0ABC).unwrap(); // DAC1 DHR12R1
    assert_eq!(mem.read_word(0x4001_702C).unwrap(), 0x0ABC);

    // RNG1/2, CRYP1/2, HASH1/2, CRC1/2.
    for base in [0x5400_3000u32, 0x4C00_3000] {
        mem.write_word(base, 1 << 2).unwrap(); // RNGEN
        mem.tick_by(4);
        assert_ne!(
            mem.read_word(base + 0x04).unwrap() & 1,
            0,
            "RNG DRDY {base:#010x}"
        );
    }
    for base in [0x5400_1000u32, 0x4C00_5000] {
        assert_ne!(
            mem.read_word(base + 0x04).unwrap() & 1,
            0,
            "CRYP SR {base:#010x}"
        );
    }
    for base in [0x5400_2000u32, 0x4C00_2000] {
        mem.write_word(base, 1 << 2).unwrap(); // CR.INIT
        assert_ne!(
            mem.read_word(base + 0x24).unwrap() & 1,
            0,
            "HASH SR {base:#010x}"
        );
    }
    for base in [0x5800_9000u32, 0x4C00_4000] {
        assert_eq!(
            mem.read_word(base).unwrap(),
            0xFFFF_FFFF,
            "CRC DR {base:#010x}"
        );
    }
}
