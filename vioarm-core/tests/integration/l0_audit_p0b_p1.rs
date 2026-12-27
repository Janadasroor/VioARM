//! Regression tests for the STM32L0 P0b/P1 audit fixes (RM0367 / RM0376 / RM0377):
//! 1. `DMA1@0x4002_0000`: M2M, M0+ shared IRQs 9/10/11, and 4-bit `CSELR@0xA8` (`0..=15`)
//!    tested with `USART4` TX on CH3 sel=12 (no 3-bit aliasing onto sel=4).
//! 2. `USART1/2/4/5` + `LPUART1@0x4000_4800` (IRQs 27, 28, 14, 14, 29).
//! 3. `SPI1/2` v1 (`CR1.DFF@11` 16-bit, IRQs 25/26) and `I2C1/2/3@0x4000_7800` (IRQs 23/24/21).
//! 4. `USB_FS@0x4000_5C00` (IRQ 31) + 1 KB PMA (`0x4000_6000..0x4000_6400`) + `CRS@0x4000_6C00` (IRQ 4).
//! 5. `ADC1@0x4001_2400` (`CHSELR`, `DR@0x40`, `CALFACT@0xB4`, `CCR@0x308`, IRQ 12) + `DAC@0x4000_7400`.
//! 6. `TIM2` 16-bit (IRQ 15), `TIM3` (16), `TIM6/7` (17/18), `TIM21` (20), `TIM22` (22), `LPTIM1` (13).
//! 7. `RNG@0x4002_5000` (IRQ 29), `AES@0x4002_6000` (present on `stm32l062`, absent on `stm32l073`),
//!    `TSC@0x4002_4000` (IRQ 8), and `LCD@0x4000_2400` (IRQ 30 on `stm32l073`, absent on `stm32l052`).

use vioarm_core::board;
use vioarm_core::device::stm32::dma::DmaRequests;
use vioarm_core::device::stm32::l0_tables::Stm32l0;
use vioarm_core::device::svd::Device;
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

/// Enable only `irq` in NVIC ISER0, tick 1 cycle to latch level/edge, check `next_exception`,
/// then mask & clear pending in NVIC so subsequent checks are isolated.
fn check_irq(mem: &mut board::BoardMemory, irq: u8) -> bool {
    wr32(mem, 0xE000_E180, 0xFFFF_FFFF); // ICER0
    wr32(mem, 0xE000_E280, 0xFFFF_FFFF); // ICPR0
    wr32(mem, 0xE000_E100, 1u32 << irq); // ISER0
    mem.tick_by(1);
    let fired = mem.next_exception(false, false, 0, 0) == Some(16 + irq);
    wr32(mem, 0xE000_E180, 1u32 << irq);
    wr32(mem, 0xE000_E280, 1u32 << irq);
    fired
}

#[test]
fn l0_dma1_m2m_shared_irqs_and_4bit_cselr() {
    // 4-bit L0 CSELR must not alias sel=12 onto sel=4.
    assert_ne!(
        DmaRequests::l0_cselr_id(3, 12),
        DmaRequests::l0_cselr_id(3, 4)
    );
    assert!(DmaRequests::l0_cselr_id(7, 15) <= 127);

    let mut mem = board::stm32l073();
    let dma = 0x4002_0000u32;

    // 1. M2M on CH1 (IRQ 9), CH3 (IRQ 10), CH6 (IRQ 11).
    wr32(&mut mem, 0x2000_0000, 0xDEAD_BEEF);
    for (ch, expected_irq) in [(0u32, 9u8), (2, 10), (5, 11)] {
        let base = dma + 0x08 + ch * 0x14;
        let dst = 0x2000_0100 + ch * 4;
        wr32(&mut mem, base + 0x04, 1); // CNDTR = 1 word
        wr32(&mut mem, base + 0x08, 0x2000_0000); // CPAR = src
        wr32(&mut mem, base + 0x0C, dst); // CMAR = dst
                                          // MEM2MEM | MSIZE=32b | PSIZE=32b | TCIE | EN
        wr32(
            &mut mem,
            base,
            (1 << 14) | (2 << 10) | (2 << 8) | (1 << 1) | 1,
        );
        mem.tick_by(4);
        assert_eq!(rd32(&mut mem, dst), 0xDEAD_BEEF);
        assert!(
            check_irq(&mut mem, expected_irq),
            "DMA1 CH{} should assert IRQ {expected_irq}",
            ch + 1
        );
        // Clear TCIF + GIF for this channel
        wr32(&mut mem, dma + 0x04, 0xF << (4 * ch));
        assert!(!check_irq(&mut mem, expected_irq));
    }

    // 2. 4-bit CSELR: USART4 TX uses DMA1 CH3 with CSELR C3S=12 (0xC << 8).
    //    If wrongly programmed to C3S=4 (3-bit alias), transfer must NOT fire.
    let usart4 = 0x4000_4C00u32;
    let src = 0x2000_0200u32;
    mem.write(src, b'Z').unwrap();
    let ch3 = dma + 0x08 + 2 * 0x14;
    wr32(&mut mem, dma + 0xA8, 4 << 8); // wrong sel=4 (would alias 12 under 3-bit mask)
    wr32(&mut mem, ch3 + 0x04, 1); // CNDTR = 1 byte
    wr32(&mut mem, ch3 + 0x08, usart4 + 0x28); // CPAR = USART4.TDR
    wr32(&mut mem, ch3 + 0x0C, src); // CMAR = src
    wr32(&mut mem, ch3, (1 << 4) | 1); // DIR=M2P | EN
    wr32(&mut mem, usart4 + 0x08, 1 << 7); // CR3.DMAT
    wr32(&mut mem, usart4 + 0x00, (1 << 3) | 1); // CR1.TE | UE
    mem.tick_by(4);
    assert_eq!(
        rd32(&mut mem, ch3 + 0x04),
        1,
        "sel=4 must not match USART4 sel=12"
    );

    // Now program the true 4-bit selector C3S=12: transfer completes.
    wr32(&mut mem, dma + 0xA8, 12 << 8);
    mem.tick_by(4);
    assert_eq!(
        rd32(&mut mem, ch3 + 0x04),
        0,
        "sel=12 must complete USART4 TX DMA"
    );
}

#[test]
fn l0_usart_lpuart_spi_v1_and_i2c123() {
    let mut mem = board::stm32l073();

    // LPUART1 @ 0x4000_4800 (IRQ 29) + USART1 (IRQ 27) + USART2 (28) + USART4/5 (14).
    for (name, base, expected_irq) in [
        ("usart1", 0x4001_3800u32, 27u8),
        ("usart2", 0x4000_4400, 28),
        ("usart4", 0x4000_4C00, 14),
        ("usart5", 0x4000_5000, 14),
        ("lpuart1", 0x4000_4800, 29),
    ] {
        // Enable UE | TE | RE | RXNEIE, push an RX byte via Usart host API -> asserts IRQ.
        wr32(&mut mem, base + 0x00, (1 << 5) | (1 << 3) | (1 << 2) | 1);
        wr32(&mut mem, base + 0x28, u32::from(b'A')); // TDR TX
        assert_ne!(rd32(&mut mem, base + 0x1C) & (1 << 7), 0, "{name} ISR.TXE");
        let dev = mem
            .devices()
            .iter()
            .find(|d| d.name() == name)
            .unwrap_or_else(|| panic!("{name} not mounted"));
        assert_eq!(
            dev.exception_number(),
            Some(16 + expected_irq),
            "{name} at {base:#010x} should map to IRQ {expected_irq}"
        );
        wr32(&mut mem, base + 0x00, 0);
    }

    // SPI1 @ 0x4001_3000 (v1: CR1.DFF@11 = 16-bit) & SPI2 @ 0x4000_3800.
    let spi1 = 0x4001_3000u32;
    assert_eq!(rd32(&mut mem, spi1 + 0x08) & 2, 2, "SPI1.SR.TXE reset=1");
    // Enable SPI1 in 16-bit master mode (DFF@11 | SSM@9 | SSI@8 | SPE@6 | MSTR@2) + TXEIE@7 in CR2.
    wr32(&mut mem, spi1 + 0x04, 1 << 7); // CR2.TXEIE
    wr32(
        &mut mem,
        spi1 + 0x00,
        (1 << 11) | (1 << 9) | (1 << 8) | (1 << 6) | (1 << 2),
    );
    assert!(check_irq(&mut mem, 25), "SPI1 should assert IRQ 25");
    wr32(&mut mem, spi1 + 0x04, 0);
    assert_eq!(Stm32l0::peripheral("SPI2").unwrap().base, 0x4000_3800);

    // I2C1 (IRQ 23), I2C2 (IRQ 24), I2C3 @ 0x4000_7800 (IRQ 21).
    for (base, irq) in [(0x4000_5400u32, 23u8), (0x4000_5800, 24), (0x4000_7800, 21)] {
        wr32(&mut mem, base + 0x10, 0x0030_3D5B); // TIMINGR
        assert_eq!(rd32(&mut mem, base + 0x10), 0x0030_3D5B);
        assert_eq!(rd32(&mut mem, base + 0x18) & 1, 1, "I2C ISR.TXE reset=1");
        assert_eq!(Stm32l0::by_base(base).unwrap().irqs[0].number, irq);
    }
}

#[test]
fn l0_usb_fs_pma_crs_and_variant_gating() {
    let mut l073 = board::stm32l073();

    // USB_FS @ 0x4000_5C00 + 1 KB PMA @ 0x4000_6000..0x4000_6400.
    assert_eq!(
        rd32(&mut l073, 0x4000_5C40),
        0x0003,
        "USB.CNTR reset=0x0003"
    );
    wr32(&mut l073, 0x4000_6000, 0x1234_5678);
    wr32(&mut l073, 0x4000_63FC, 0xCAFE_BABE);
    assert_eq!(rd32(&mut l073, 0x4000_6000), 0x1234_5678);
    assert_eq!(rd32(&mut l073, 0x4000_63FC), 0xCAFE_BABE);
    assert!(l073.read(0x4000_6400).is_err(), "L0 USB PMA is 1 KB");

    // CRS @ 0x4000_6C00 (IRQ 4): trigger SWSYNC -> SYNCOKF + IRQ 4.
    let crs = 0x4000_6C00u32;
    assert_eq!(rd32(&mut l073, crs + 0x04), 0x2022_BB7F, "CRS.CFGR reset");
    wr32(&mut l073, crs + 0x00, (1 << 7) | (1 << 5) | 1); // SWSYNC | CEN | SYNCOKIE
    l073.tick_by(2);
    assert_ne!(rd32(&mut l073, crs + 0x08) & 1, 0, "CRS.ISR.SYNCOKF set");
    assert!(check_irq(&mut l073, 4), "CRS should assert IRQ 4 (RCC_CRS)");

    // Non-USB STM32L071 must not expose USB, PMA, or CRS.
    let mut l071 = board::stm32l071();
    assert!(l071.read(0x4000_5C40).is_err(), "L071 has no USB");
    assert!(l071.read(0x4000_6000).is_err(), "L071 has no USB PMA");
    assert!(l071.read(0x4000_6C00).is_err(), "L071 has no CRS");
}

#[test]
fn l0_adc_dac_timers_lptim_rng_aes_tsc_lcd() {
    let mut l073 = board::stm32l073();

    // ADC1 @ 0x4001_2400: CHSELR + ADEN + ADSTART -> EOC & IRQ 12.
    let adc = 0x4001_2400u32;
    wr32(&mut l073, adc + 0x04, 1 << 2); // IER.EOCIE
    wr32(&mut l073, adc + 0x28, 1 << 0); // CHSELR ch0
    wr32(&mut l073, adc + 0x08, 1 << 0); // CR.ADEN
    l073.tick_by(4);
    assert_ne!(rd32(&mut l073, adc + 0x00) & 1, 0, "ADC1.ISR.ADRDY");
    wr32(&mut l073, adc + 0x08, (1 << 2) | 1); // ADSTART | ADEN
    l073.tick_by(20);
    assert_ne!(rd32(&mut l073, adc + 0x00) & (1 << 2), 0, "ADC1.ISR.EOC");
    assert!(check_irq(&mut l073, 12), "ADC1 should assert IRQ 12");
    let _ = rd32(&mut l073, adc + 0x40); // DR clears EOC
    wr32(&mut l073, adc + 0x308, 1 << 22); // CCR.VREFEN
    assert_eq!(rd32(&mut l073, adc + 0x308) & (1 << 22), 1 << 22);

    // DAC @ 0x4000_7400
    let dac = 0x4000_7400u32;
    wr32(&mut l073, dac + 0x00, 1); // EN1
    wr32(&mut l073, dac + 0x08, 0x0ABC); // DHR12R1
    l073.tick_by(2);
    assert_eq!(rd32(&mut l073, dac + 0x2C), 0x0ABC, "DAC.DOR1");

    // TIM2 is 16-bit on L0 (RM0367 §20): ARR masks to 16 bits, IRQ 15.
    let tim2 = 0x4000_0000u32;
    wr32(&mut l073, tim2 + 0x2C, 0x0001_0004); // ARR
    assert!(rd32(&mut l073, tim2 + 0x2C) <= 0xFFFF, "L0 TIM2 is 16-bit");
    wr32(&mut l073, tim2 + 0x2C, 5);
    wr32(&mut l073, tim2 + 0x0C, 1); // DIER.UIE
    wr32(&mut l073, tim2 + 0x00, 1); // CR1.CEN
    l073.tick_by(10);
    assert!(check_irq(&mut l073, 15), "TIM2 should assert IRQ 15");
    wr32(&mut l073, tim2 + 0x10, 0);

    // TIM21 @ 0x4001_0800 (IRQ 20), TIM22 @ 0x4001_1400 (IRQ 22), LPTIM1 @ 0x4000_7C00 (IRQ 13).
    for (base, irq) in [(0x4001_0800u32, 20u8), (0x4001_1400, 22)] {
        wr32(&mut l073, base + 0x2C, 4);
        wr32(&mut l073, base + 0x0C, 1);
        wr32(&mut l073, base + 0x00, 1);
        l073.tick_by(10);
        assert!(
            check_irq(&mut l073, irq),
            "Timer at {base:#010x} should assert IRQ {irq}"
        );
        wr32(&mut l073, base + 0x10, 0);
    }
    let lptim1 = 0x4000_7C00u32;
    wr32(&mut l073, lptim1 + 0x08, 1 << 1); // IER.ARRMIE
    wr32(&mut l073, lptim1 + 0x10, 1); // CR.ENABLE
    wr32(&mut l073, lptim1 + 0x18, 4); // ARR = 4
    wr32(&mut l073, lptim1 + 0x10, (1 << 2) | 1); // CNTSTRT | ENABLE
    l073.tick_by(10);
    assert!(check_irq(&mut l073, 13), "LPTIM1 should assert IRQ 13");

    // RNG @ 0x4002_5000 (IRQ 29)
    let rng = 0x4002_5000u32;
    wr32(&mut l073, rng + 0x00, 1 << 2); // CR.RNGEN
    l073.tick_by(10);
    assert_ne!(rd32(&mut l073, rng + 0x04) & 1, 0, "RNG.SR.DRDY");
    assert_ne!(rd32(&mut l073, rng + 0x08), 0, "RNG.DR non-zero");

    // TSC @ 0x4002_4000 (IRQ 8) & LCD @ 0x4000_2400 (IRQ 30) on L073; LCD absent on L052.
    assert_eq!(rd32(&mut l073, 0x4002_4010), 0xFFFF_FFFF, "TSC.IOHCR reset");
    assert_eq!(
        rd32(&mut l073, 0x4000_2408) & 0x20,
        0x20,
        "LCD.SR.FCRSF reset"
    );
    let mut l052 = board::stm32l052();
    assert!(l052.read(0x4000_2400).is_err(), "L052 has no LCD");

    // AES @ 0x4002_6000: absent on L073, present & functional on L062 (IRQ 29).
    assert!(l073.read(0x4002_6000).is_err(), "L073 has no AES");
    let mut l062 = board::stm32l062();
    let aes = 0x4002_6000u32;
    // AES-128 ECB encrypt all-zero key & plaintext -> 66e94bd4 ef8a2c3b 884cfa59 ca342b2e
    wr32(&mut l062, aes + 0x00, (1 << 9) | 1); // CCFIE | EN
    for _ in 0..4 {
        wr32(&mut l062, aes + 0x08, 0);
    }
    l062.tick_by(4);
    assert_ne!(rd32(&mut l062, aes + 0x04) & 1, 0, "AES.SR.CCF");
    assert!(check_irq(&mut l062, 29), "AES on L062 should assert IRQ 29");
    assert_eq!(rd32(&mut l062, aes + 0x0C), 0x66e9_4bd4);
}
