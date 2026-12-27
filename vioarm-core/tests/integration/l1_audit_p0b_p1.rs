//! STM32L1 P0b/P1 audit regression tests (RM0038 / `stm32l152xe.h` / `stm32l162xe.h` / `stm32l100xc.h`).

use vioarm_core::board::{self, stm32l100, stm32l151, stm32l152, stm32l162};
use vioarm_core::device::analog::AnalogBusState;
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
fn l1_dma1_dma2_usart1_and_uart5_dma2_ch1() {
    let mut mem = stm32l152();

    // 1. USART1 TX via static DMA1 Ch4 (RM0038 Table 55, IRQ 14).
    const SRAM_BUF1: u32 = 0x2000_0100;
    const USART1: u32 = 0x4001_3800;
    const DMA1: u32 = 0x4002_6000;
    for (i, &b) in b"L1!".iter().enumerate() {
        mem.write(SRAM_BUF1 + i as u32, b).unwrap();
    }
    // Enable USART1 UE|TE and DMAT@7 in CR3.
    wr32(&mut mem, USART1 + 0x0C, (1 << 13) | (1 << 3));
    wr32(&mut mem, USART1 + 0x14, 1 << 7);
    // DMA1 Ch4 (offset 0x44): CPAR=USART1->DR (0x04), CMAR=SRAM_BUF1, CNDTR=3, CCR=MINC|DIR|TCIE|EN.
    wr32(&mut mem, DMA1 + 0x4C, USART1 + 0x04);
    wr32(&mut mem, DMA1 + 0x50, SRAM_BUF1);
    wr32(&mut mem, DMA1 + 0x48, 3);
    wr32(&mut mem, DMA1 + 0x44, (1 << 7) | (1 << 4) | (1 << 1) | 1);
    for _ in 0..8 {
        mem.tick_by(1);
    }
    assert_eq!(rd32(&mut mem, DMA1 + 0x48), 0, "DMA1 Ch4 CNDTR drained");
    assert!(check_irq(&mut mem, 14), "DMA1_Channel4 IRQ 14");

    // 2. UART5 TX via static DMA2 Ch1 (RM0038 Table 56, IRQ 50).
    const SRAM_BUF2: u32 = 0x2000_0200;
    const UART5: u32 = 0x4000_5000;
    const DMA2: u32 = 0x4002_6400;
    for (i, &b) in b"OK".iter().enumerate() {
        mem.write(SRAM_BUF2 + i as u32, b).unwrap();
    }
    wr32(&mut mem, UART5 + 0x0C, (1 << 13) | (1 << 3));
    wr32(&mut mem, UART5 + 0x14, 1 << 7);
    // DMA2 Ch1 (offset 0x08): CPAR=UART5->DR, CMAR=SRAM_BUF2, CNDTR=2, CCR=MINC|DIR|TCIE|EN.
    wr32(&mut mem, DMA2 + 0x10, UART5 + 0x04);
    wr32(&mut mem, DMA2 + 0x14, SRAM_BUF2);
    wr32(&mut mem, DMA2 + 0x0C, 2);
    wr32(&mut mem, DMA2 + 0x08, (1 << 7) | (1 << 4) | (1 << 1) | 1);
    for _ in 0..8 {
        mem.tick_by(1);
    }
    assert_eq!(rd32(&mut mem, DMA2 + 0x0C), 0, "DMA2 Ch1 CNDTR drained");
    assert!(check_irq(&mut mem, 50), "DMA2_Channel1 IRQ 50");
}

#[test]
fn l1_spi_v1_i2c_legacy_usb_fs_pma_and_timers() {
    let mut mem = stm32l152();

    // SPI1..3 v1: CR2 resets to 0x0000 (not SPI v2's 0x0700).
    for base in [0x4001_3000u32, 0x4000_3800, 0x4000_3C00] {
        assert_eq!(rd32(&mut mem, base + 0x04), 0x0000, "SPI v1 CR2 reset");
    }

    // I2C1/2 legacy: START on absent slave -> SB -> address -> AF error (I2C1_ER=32).
    const I2C1: u32 = 0x4000_5400;
    wr32(&mut mem, I2C1 + 0x04, (1 << 8) | 8); // ITERREN + FREQ=8
    wr32(&mut mem, I2C1 + 0x00, 1 | (1 << 8)); // PE | START
    for _ in 0..8 {
        mem.tick_by(1);
    }
    assert_ne!(rd32(&mut mem, I2C1 + 0x14) & 1, 0, "I2C1 SB");
    wr32(&mut mem, I2C1 + 0x10, 0xA0);
    for _ in 0..16 {
        mem.tick_by(1);
    }
    assert_ne!(rd32(&mut mem, I2C1 + 0x14) & (1 << 10), 0, "I2C1 AF");
    assert!(check_irq(&mut mem, 32), "I2C1_ER IRQ 32");

    // USB_FS@0x4000_5C00 + 1 KB PMA at 0x4000_6000..0x4000_6400, USB_LP = IRQ 20.
    wr32(&mut mem, 0x4000_63FC, 0xBEEF_CAFE);
    assert_eq!(rd32(&mut mem, 0x4000_63FC), 0xBEEF_CAFE);
    assert!(mem.read(0x4000_6400).is_err(), "PMA is 1 KB, no CAN1");
    // Unmask RESETM@10 and drop PDWN/FRES so USB_FS latches RESET -> IRQ 20.
    wr32(&mut mem, 0x4000_5C40, 1 << 10);
    mem.tick_by(4);
    assert!(check_irq(&mut mem, 20), "USB_LP IRQ 20");

    // TIM2 is 16-bit on STM32L1; TIM5 is 32-bit.
    wr32(&mut mem, 0x4000_002C, 0x1234_5678); // TIM2->ARR
    wr32(&mut mem, 0x4000_0024, 0x0002_0010); // TIM2->CNT
    assert_eq!(rd32(&mut mem, 0x4000_0024), 0x0010, "TIM2 is 16-bit");

    wr32(&mut mem, 0x4000_0C2C, 0x1234_5678); // TIM5->ARR
    wr32(&mut mem, 0x4000_0C24, 0x0005_4321); // TIM5->CNT
    assert_eq!(rd32(&mut mem, 0x4000_0C24), 0x0005_4321, "TIM5 is 32-bit");

    // Phantom L476 peripherals absent: TIM1@0x4001_2C00, RNG@0x5006_0800, LPUART1@0x4000_8000.
    assert!(mem.read(0x4001_2C00).is_err(), "no TIM1 on L1");
    assert!(mem.read(0x5006_0800).is_err(), "no RNG on L1");
    assert!(mem.read(0x4000_8000).is_err(), "no LPUART1 on L1");
}

#[test]
fn l1_adc1_offsets_adons_dac_comp_lcd_ram_and_variant_gating() {
    let mut mem = stm32l152();

    // ADC1@0x4001_2400: SR.ADONS@6 tracks CR2.ADON@0; SQR5@0x40 + SWSTART@30 -> DR@0x58 + IRQ 18.
    const ADC1: u32 = 0x4001_2400;
    assert_eq!(rd32(&mut mem, ADC1) & (1 << 6), 0, "ADONS off at reset");
    // Enable EOCIE@5 in CR1, set SQR5 SQ1 = ch 1, power on ADON@0.
    wr32(&mut mem, ADC1 + 0x04, 1 << 5);
    wr32(&mut mem, ADC1 + 0x40, 1);
    wr32(&mut mem, ADC1 + 0x08, 1);
    assert_ne!(rd32(&mut mem, ADC1) & (1 << 6), 0, "ADONS mirrors ADON");
    // Drive analog bus to 1650 mV (~2048 at 3300 mV VDDA) and start conversion (SWSTART@30).
    let bus = mem.analog_handle();
    AnalogBusState::set_millivolts(&bus, 1650);
    wr32(&mut mem, ADC1 + 0x08, 1 | (1 << 30));
    for _ in 0..32 {
        mem.tick_by(1);
    }
    assert_ne!(rd32(&mut mem, ADC1) & (1 << 1), 0, "ADC1 EOC");
    assert!(check_irq(&mut mem, 18), "ADC1 IRQ 18");
    let sample = rd32(&mut mem, ADC1 + 0x58);
    assert!(
        (2000..=2100).contains(&sample),
        "ADC1 DR@0x58 expected ~2048, got {sample}"
    );
    // ADC_Common@0x4001_2700 answers.
    assert!(mem.read(0x4001_2704).is_ok());

    // COMP@0x4000_7C00: CMP1EN@4 -> CMP1OUT@7 when analog bus > VDDA/2 (2500 mV).
    const COMP: u32 = 0x4000_7C00;
    AnalogBusState::set_millivolts(&bus, 2500);
    wr32(&mut mem, COMP, (1 << 4) | (1 << 18)); // CMP1EN | COMP2 INSEL=1
    mem.tick_by(2);
    let csr = rd32(&mut mem, COMP);
    assert_ne!(csr & (1 << 7), 0, "CMP1OUT@7");
    assert_ne!(csr & (1 << 13), 0, "CMP2OUT@13");

    // LCD@0x4000_2400: writing RAM_COM7H@0x50 sets SR.UDD@3 (validates is_ram() fix).
    const LCD: u32 = 0x4000_2400;
    wr32(&mut mem, LCD, 1); // LCDEN
    wr32(&mut mem, LCD + 0x50, 0xA5A5_5A5A); // RAM_COM7H
    assert_ne!(
        rd32(&mut mem, LCD + 0x08) & (1 << 3),
        0,
        "LCD SR.UDD set on RAM_COM7H@0x50"
    );

    // Variant gating: L151 has no LCD/AES, L152 has LCD but no AES, L162 has AES, L100 has no TIM5/UART4/UART5/AES.
    let mut l151 = stm32l151();
    assert!(l151.read(0x4000_2400).is_err(), "L151 has no LCD");
    assert!(l151.read(0x5006_0000).is_err(), "L151 has no AES");

    assert!(mem.read(0x5006_0000).is_err(), "L152 has no AES");

    let mut l162 = stm32l162();
    const AES: u32 = 0x5006_0000;
    // FIPS-197 Appendix C.1 AES-128 ECB on L162 (KEYR0..3 = key[0..16]).
    wr32(&mut l162, AES + 0x10, 0x0001_0203);
    wr32(&mut l162, AES + 0x14, 0x0405_0607);
    wr32(&mut l162, AES + 0x18, 0x0809_0a0b);
    wr32(&mut l162, AES + 0x1C, 0x0c0d_0e0f);
    wr32(&mut l162, AES + 0x00, 1 | (1 << 9)); // EN | CCFIE
    wr32(&mut l162, AES + 0x08, 0x0011_2233);
    wr32(&mut l162, AES + 0x08, 0x4455_6677);
    wr32(&mut l162, AES + 0x08, 0x8899_aabb);
    wr32(&mut l162, AES + 0x08, 0xccdd_eeff);
    assert_ne!(rd32(&mut l162, AES + 0x04) & 1, 0, "AES CCF");
    assert!(check_irq(&mut l162, 55), "L162 AES IRQ 55");
    assert_eq!(rd32(&mut l162, AES + 0x0C), 0x69c4_e0d8);

    let mut l100 = stm32l100();
    assert!(l100.read(0x4000_2400).is_ok(), "L100 has LCD");
    assert!(l100.read(0x4000_0C00).is_err(), "L100 has no TIM5");
    assert!(l100.read(0x4000_4C00).is_err(), "L100 has no UART4");
    assert!(l100.read(0x4000_5000).is_err(), "L100 has no UART5");
    assert!(l100.read(0x5006_0000).is_err(), "L100 has no AES");
}
