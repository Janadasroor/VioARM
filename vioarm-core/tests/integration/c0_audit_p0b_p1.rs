//! Regression tests for the STM32C0 P0b/P1 audit fixes (RM0490 / stm32c031xx.h):
//! 1. `DMA1@0x4002_0000` (exact 3 channels: CH1=IRQ 9, CH2/3=IRQ 10) + `DMAMUX1@0x4002_0800`
//!    (IRQ 11) routing `USART1` TX (`DMAREQ_ID=51`) and `TIM1_UP` (`DMAREQ_ID=25`, not G0's 24).
//! 2. `USART1@0x4001_3800` (IRQ 27, `PRESC@0x2C`), `USART2@0x4000_4400` (IRQ 28),
//!    `SPI1@0x4001_3000` v2 (`CR2.DS`/`FRXTH` 16-bit vs 8-bit, IRQ 25), `I2C1@0x4000_5400` (IRQ 23).
//! 3. `TIM1` 2-IRQ split (`13` UP/BRK, `14` CC), `TIM3` (16), `TIM14` (19), `TIM16` (21), `TIM17` (22),
//!    and `ADC1@0x4001_2400` (`ADCAL->EOCAL@11`, `CHSELR->CCRDY@13`, `ADEN->ADRDY@0`, `EOC` IRQ 12).
//! 4. Zero phantom F072 peripherals (`USB`/PMA, `CAN`, `DAC`, `TSC`, `CEC`, `TIM2/6/7/15`, `SPI2`, `I2C2`).

use vioarm_core::board;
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
fn c0_dma1_3ch_dmamux1_usart1_and_tim1_up_req25() {
    let mut mem = board::stm32c031();
    let dma = 0x4002_0000u32;
    let mux = 0x4002_0800u32;

    // 1. M2M on CH1 (IRQ 9) and CH3 (IRQ 10); CH4 does not exist on C011/C031.
    assert!(mem.read(dma + 0x44).is_err(), "C0 DMA1 has only 3 channels");
    wr32(&mut mem, 0x2000_0000, 0x1122_3344);
    for (ch, expected_irq) in [(0u32, 9u8), (2, 10)] {
        let base = dma + 0x08 + ch * 0x14;
        let dst = 0x2000_0100 + ch * 4;
        wr32(&mut mem, base + 0x04, 1);
        wr32(&mut mem, base + 0x08, 0x2000_0000);
        wr32(&mut mem, base + 0x0C, dst);
        wr32(
            &mut mem,
            base,
            (1 << 14) | (2 << 10) | (2 << 8) | (1 << 1) | 1,
        );
        mem.tick_by(4);
        assert_eq!(rd32(&mut mem, dst), 0x1122_3344);
        assert!(
            check_irq(&mut mem, expected_irq),
            "DMA1 CH{} should assert IRQ {expected_irq}",
            ch + 1
        );
        wr32(&mut mem, dma + 0x04, 0xF << (4 * ch));
    }

    // 2. DMAMUX1 C0CR -> DMAREQ_ID=51 (USART1_TX) transfers byte to USART1.TDR.
    let usart1 = 0x4001_3800u32;
    mem.write(0x2000_0200, b'C').unwrap();
    wr32(&mut mem, mux + 0x00, 51); // C0CR.DMAREQ_ID = 51 (USART1_TX)
    let ch1 = dma + 0x08;
    wr32(&mut mem, ch1 + 0x04, 1);
    wr32(&mut mem, ch1 + 0x08, usart1 + 0x28);
    wr32(&mut mem, ch1 + 0x0C, 0x2000_0200);
    wr32(&mut mem, ch1, (1 << 4) | 1); // DIR=M2P | EN
    wr32(&mut mem, usart1 + 0x00, (1 << 3) | 1); // TE | UE
    wr32(&mut mem, usart1 + 0x08, 1 << 7); // CR3.DMAT
    for _ in 0..8 {
        mem.tick_by(1);
    }
    assert_eq!(
        rd32(&mut mem, ch1 + 0x04),
        0,
        "DMAMUX1 51 completed USART1 TX"
    );

    // 3. TIM1_UP is DMAREQ_ID=25 on STM32C0 (NOT G0's 24).
    let tim1 = 0x4001_2C00u32;
    let ch2 = dma + 0x1C;
    wr32(&mut mem, 0x2000_0210, 0xABCD);
    wr32(&mut mem, mux + 0x04, 24); // wrong G0 ID=24
    wr32(&mut mem, ch2 + 0x04, 1);
    wr32(&mut mem, ch2 + 0x08, 0x2000_0220);
    wr32(&mut mem, ch2 + 0x0C, 0x2000_0210);
    wr32(&mut mem, ch2, (2 << 10) | (2 << 8) | (1 << 4) | 1);
    wr32(&mut mem, tim1 + 0x2C, 2); // ARR = 2
    wr32(&mut mem, tim1 + 0x0C, 1 << 8); // DIER.UDE
    wr32(&mut mem, tim1 + 0x00, 1); // CR1.CEN
    for _ in 0..8 {
        mem.tick_by(1);
    }
    assert_eq!(
        rd32(&mut mem, ch2 + 0x04),
        1,
        "G0 ID=24 must NOT match C0 TIM1_UP"
    );
    wr32(&mut mem, mux + 0x04, 25); // true C0 ID=25
    for _ in 0..8 {
        mem.tick_by(1);
    }
    assert_eq!(
        rd32(&mut mem, ch2 + 0x04),
        0,
        "C0 ID=25 must complete TIM1_UP DMA"
    );
}

#[test]
fn c0_usart1_usart2_spi1_v2_and_i2c1() {
    let mut mem = board::stm32c031();

    // USART1 (IRQ 27, PRESC@0x2C) & USART2 (IRQ 28)
    wr32(&mut mem, 0x4001_382C, 0x5); // USART1.PRESC
    assert_eq!(rd32(&mut mem, 0x4001_382C), 0x5);
    assert!(mem.read(0x4000_442C).is_err(), "USART2 BASIC has no PRESC");
    for (name, expected_irq) in [("usart1", 27u8), ("usart2", 28)] {
        let dev = mem.devices().iter().find(|d| d.name() == name).unwrap();
        assert_eq!(dev.exception_number(), Some(16 + expected_irq));
    }

    // SPI1 @ 0x4001_3000 (v2: CR2 reset 0x0700 with DS[11:8] & FRXTH@12, IRQ 25)
    let spi1 = 0x4001_3000u32;
    assert_eq!(rd32(&mut mem, spi1 + 0x04), 0x0700, "SPI1.CR2 reset=0x0700");
    // Enable SPI1 in 8-bit v2 master mode with TXEIE@7 -> asserts IRQ 25.
    wr32(&mut mem, spi1 + 0x04, 0x1780); // FRXTH | DS=8b | TXEIE
    wr32(
        &mut mem,
        spi1 + 0x00,
        (1 << 9) | (1 << 8) | (1 << 6) | (1 << 2),
    );
    assert!(check_irq(&mut mem, 25), "SPI1 should assert IRQ 25");
    wr32(&mut mem, spi1 + 0x04, 0x0700);

    // I2C1 @ 0x4000_5400 (new-gen TIMINGR, single combined IRQ 23)
    wr32(&mut mem, 0x4000_5410, 0x0030_3D5B);
    assert_eq!(rd32(&mut mem, 0x4000_5410), 0x0030_3D5B);
    assert_eq!(rd32(&mut mem, 0x4000_5418) & 1, 1, "I2C1.ISR.TXE reset=1");
    let i2c1 = mem.devices().iter().find(|d| d.name() == "i2c").unwrap();
    assert_eq!(i2c1.exception_number(), Some(16 + 23));
}

#[test]
fn c0_timers_adc1_g0_mode_and_no_phantom_f072_peripherals() {
    let mut mem = board::stm32c031();

    // TIM1 2-IRQ split: UP -> IRQ 13, CC1 -> IRQ 14.
    let tim1 = 0x4001_2C00u32;
    wr32(&mut mem, tim1 + 0x2C, 4); // ARR = 4
    wr32(&mut mem, tim1 + 0x18, 6 << 4); // CCMR1.OC1M = PWM1
    wr32(&mut mem, tim1 + 0x20, 1); // CCER.CC1E
    wr32(&mut mem, tim1 + 0x34, 2); // CCR1 = 2
    wr32(&mut mem, tim1 + 0x0C, 1); // DIER.UIE
    wr32(&mut mem, tim1 + 0x00, 1); // CR1.CEN
    mem.tick_by(10);
    assert!(check_irq(&mut mem, 13), "TIM1 UP should assert IRQ 13");
    wr32(&mut mem, tim1 + 0x10, 0); // clear SR
    wr32(&mut mem, tim1 + 0x0C, 1 << 1); // DIER.CC1IE
    mem.tick_by(10);
    assert!(check_irq(&mut mem, 14), "TIM1 CC should assert IRQ 14");
    wr32(&mut mem, tim1 + 0x00, 0);
    wr32(&mut mem, tim1 + 0x10, 0);

    // TIM3 (16), TIM14 (19), TIM16 (21), TIM17 (22).
    for (base, irq) in [
        (0x4000_0400u32, 16u8),
        (0x4000_2000, 19),
        (0x4001_4400, 21),
        (0x4001_4800, 22),
    ] {
        wr32(&mut mem, base + 0x2C, 4);
        wr32(&mut mem, base + 0x0C, 1);
        wr32(&mut mem, base + 0x00, 1);
        mem.tick_by(10);
        assert!(
            check_irq(&mut mem, irq),
            "Timer at {base:#010x} should assert IRQ {irq}"
        );
        wr32(&mut mem, base + 0x00, 0);
        wr32(&mut mem, base + 0x10, 0);
    }

    // ADC1 @ 0x4001_2400: ADCAL -> EOCAL@11, CHSELR -> CCRDY@13, ADEN -> ADRDY@0, ADSTART -> EOC@2 & IRQ 12.
    let adc = 0x4001_2400u32;
    wr32(&mut mem, adc + 0x08, 1 << 31); // CR.ADCAL
    assert_ne!(
        rd32(&mut mem, adc + 0x00) & (1 << 11),
        0,
        "ADC1.ISR.EOCAL@11"
    );
    wr32(&mut mem, adc + 0x28, 1 << 0); // CHSELR ch0
    assert_ne!(
        rd32(&mut mem, adc + 0x00) & (1 << 13),
        0,
        "ADC1.ISR.CCRDY@13"
    );
    wr32(&mut mem, adc + 0x00, (1 << 11) | (1 << 13)); // W1C
    wr32(&mut mem, adc + 0x04, 1 << 2); // IER.EOCIE
    wr32(&mut mem, adc + 0x08, 1); // CR.ADEN
    mem.tick_by(4);
    assert_ne!(rd32(&mut mem, adc + 0x00) & 1, 0, "ADC1.ISR.ADRDY@0");
    wr32(&mut mem, adc + 0x08, (1 << 2) | 1); // ADSTART | ADEN
    mem.tick_by(20);
    assert_ne!(rd32(&mut mem, adc + 0x00) & (1 << 2), 0, "ADC1.ISR.EOC@2");
    assert!(check_irq(&mut mem, 12), "ADC1 should assert IRQ 12");

    // Zero phantom F072 peripherals on STM32C031 / STM32C011.
    for (name, addr) in [
        ("TIM2", 0x4000_0000u32),
        ("TIM6", 0x4000_1000),
        ("TIM7", 0x4000_1400),
        ("SPI2", 0x4000_3800),
        ("USART3", 0x4000_4800),
        ("I2C2", 0x4000_5800),
        ("USB", 0x4000_5C00),
        ("USB_PMA", 0x4000_6000),
        ("CAN", 0x4000_6400),
        ("CRS", 0x4000_6C00),
        ("DAC", 0x4000_7400),
        ("CEC", 0x4000_7800),
        ("TSC", 0x4002_4000),
    ] {
        assert!(
            mem.read(addr).is_err(),
            "Phantom F072 peripheral {name} at {addr:#010x} must NOT exist on STM32C0"
        );
    }
}
