//! Regression tests for STM32F0 P0b audit fixes (RM0091).

use std::sync::{Arc, Mutex};
use vioarm_core::board::{stm32f042, stm32f072};
use vioarm_core::device::stm32::adc::Adc;
use vioarm_core::device::stm32::can::Can;
use vioarm_core::device::stm32::crs::Crs;
use vioarm_core::device::stm32::dma::{DmaF1, DmaRequests};
use vioarm_core::device::stm32::flash::{FlashF1, FlashGate};
use vioarm_core::device::stm32::i2c::I2c;
use vioarm_core::device::stm32::rtc::Rtc;
use vioarm_core::device::stm32::spi::Spi;
use vioarm_core::device::stm32::timer::Timer;
use vioarm_core::device::stm32::usart::Usart;
use vioarm_core::device::stm32::usb_fs::UsbFs;
use vioarm_core::device::stm32::watchdog::Wwdg;
use vioarm_core::device::svd::stm32f030::Stm32f030;
use vioarm_core::device::svd::stm32f042::Stm32f042;
use vioarm_core::device::svd::stm32f072::Stm32f072;
use vioarm_core::device::svd::stm32f091::Stm32f091;
use vioarm_core::device::{InterruptSource, Peripheral};
use vioarm_core::mem::bus::{Bus, PeripheralBus, Region};

fn wr32(mem: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        mem.write(addr + i as u32, *b).unwrap();
    }
}

fn rd32(mem: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = mem.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

#[test]
fn f0_dma1_shared_irqs_5ch_cap_and_usart1_dma1_ch2_tx() {
    // F072 DMA1: 7 channels sharing IRQs 9 (ch1), 10 (ch2-3), 11 (ch4-7).
    let dma_f072 = DmaF1::dma_for::<Stm32f072>(
        "DMA",
        Arc::new(Mutex::new(Vec::new())),
        Arc::new(Mutex::new(DmaRequests::new())),
    );
    assert_eq!(dma_f072.lines(), 0x7F);
    assert_eq!(dma_f072.exception_for_line(0), Some(16 + 9));
    assert_eq!(dma_f072.exception_for_line(1), Some(16 + 10));
    assert_eq!(dma_f072.exception_for_line(2), Some(16 + 10));
    for line in 3..=6 {
        assert_eq!(dma_f072.exception_for_line(line), Some(16 + 11));
    }

    // F030 DMA1: 5 channels + F0 shared IRQ override.
    let dma_f030 = DmaF1::dma_for::<Stm32f030>(
        "DMA",
        Arc::new(Mutex::new(Vec::new())),
        Arc::new(Mutex::new(DmaRequests::new())),
    )
    .with_f0_irqs()
    .with_channels(5);
    assert_eq!(dma_f030.lines(), 0x1F);
    assert_eq!(dma_f030.exception_for_line(0), Some(16 + 9));
    assert_eq!(dma_f030.exception_for_line(1), Some(16 + 10));
    assert_eq!(dma_f030.exception_for_line(4), Some(16 + 11));

    // End-to-end on stm32f072(): USART1 TX -> DMA1 Channel 2 (RM0091 Table 31).
    let mut mem = stm32f072();
    const USART1: u32 = 0x4001_3800;
    const USART1_CR1: u32 = USART1 + 0x00;
    const USART1_CR3: u32 = USART1 + 0x08;
    const USART1_TDR: u32 = USART1 + 0x28;
    const DMA1_CH2_CCR: u32 = 0x4002_001C;
    const DMA1_CH2_CNDTR: u32 = 0x4002_0020;
    const DMA1_CH2_CPAR: u32 = 0x4002_0024;
    const DMA1_CH2_CMAR: u32 = 0x4002_0028;
    const SRC: u32 = 0x2000_0400;

    for (i, &b) in b"F0!".iter().enumerate() {
        mem.write(SRC + i as u32, b).unwrap();
    }
    wr32(&mut mem, USART1_CR3, 1 << 7); // DMAT
    wr32(&mut mem, USART1_CR1, (1 << 3) | 1); // TE | UE
    wr32(&mut mem, DMA1_CH2_CPAR, USART1_TDR);
    wr32(&mut mem, DMA1_CH2_CMAR, SRC);
    wr32(&mut mem, DMA1_CH2_CNDTR, 3);
    // MINC@7 | DIR(mem->periph)@4 | EN@0
    wr32(&mut mem, DMA1_CH2_CCR, (1 << 7) | (1 << 4) | 1);

    for _ in 0..8 {
        mem.tick_by(1);
    }
    assert_eq!(rd32(&mut mem, DMA1_CH2_CNDTR), 0);
    let mut drained = Vec::new();
    for d in mem.devices_mut() {
        if d.name() == "usart1" {
            drained = d.drain_output();
        }
    }
    assert_eq!(drained, b"F0!");
}

#[test]
fn f0_i2c_can_combined_single_irq_and_tim1_2irq_split() {
    // I2C1 (IRQ 23) and I2C2 (IRQ 24) share a single combined EV+ER IRQ.
    let i2c1 = I2c::for_device::<Stm32f072>();
    assert_eq!(i2c1.exception_for_line(0), Some(16 + 23));
    assert_eq!(i2c1.exception_for_line(1), Some(16 + 23));

    let i2c2 = I2c::i2c2_for::<Stm32f072>();
    assert_eq!(i2c2.exception_for_line(0), Some(16 + 24));
    assert_eq!(i2c2.exception_for_line(1), Some(16 + 24));

    // CAN shares CEC_CAN IRQ 30 across all 4 lines (TX, RX0, RX1, SCE).
    let can = Can::new_for::<Stm32f072>();
    for line in 0..4 {
        assert_eq!(
            can.exception_for_line(line),
            Some(16 + 30),
            "F0 bxCAN line {line} must route to CEC_CAN IRQ 30"
        );
    }

    // TIM1 splits into 2 IRQs: line 0 = TIM1_BRK_UP_TRG_COM (13), line 1 = TIM1_CC (14).
    let mut tim1 = Timer::tim1_for::<Stm32f072>();
    assert_eq!(tim1.lines(), 0b11);
    assert_eq!(tim1.exception_number(), Some(16 + 13));
    assert_eq!(tim1.exception_for_line(0), Some(16 + 13));
    assert_eq!(tim1.exception_for_line(1), Some(16 + 14));

    // Software UG with UIE=1 asserts line 0 (IRQ 13); CC1G with CC1IE=1 asserts line 1 (IRQ 14).
    const TIM1: u32 = 0x4001_2C00;
    for (i, b) in (1u32 << 0).to_le_bytes().iter().enumerate() {
        tim1.write(TIM1 + 0x0C + i as u32, *b).unwrap(); // DIER.UIE
    }
    for (i, b) in (1u32 << 0).to_le_bytes().iter().enumerate() {
        tim1.write(TIM1 + 0x14 + i as u32, *b).unwrap(); // EGR.UG
    }
    assert_eq!(tim1.pending(), 0b01, "UIF+UIE must assert line 0 (IRQ 13)");

    for (i, b) in 0u32.to_le_bytes().iter().enumerate() {
        tim1.write(TIM1 + 0x10 + i as u32, *b).unwrap(); // clear SR
    }
    for (i, b) in (1u32 << 1).to_le_bytes().iter().enumerate() {
        tim1.write(TIM1 + 0x0C + i as u32, *b).unwrap(); // DIER.CC1IE
    }
    for (i, b) in (1u32 << 1).to_le_bytes().iter().enumerate() {
        tim1.write(TIM1 + 0x14 + i as u32, *b).unwrap(); // EGR.CC1G
    }
    assert_eq!(
        tim1.pending(),
        0b10,
        "CC1IF+CC1IE must assert line 1 (IRQ 14)"
    );
}

#[test]
fn f0_usb_fs_1kb_pma_and_f030_f042_f091_irq_overrides() {
    // 1 KiB contiguous USB PMA at 0x4000_6000..0x4000_6400 on F072 and F042.
    for mut mem in [stm32f072(), stm32f042()] {
        wr32(&mut mem, 0x4000_6000, 0xA5A5_5A5A);
        wr32(&mut mem, 0x4000_63FC, 0xDEAD_BEEF);
        assert_eq!(rd32(&mut mem, 0x4000_6000), 0xA5A5_5A5A);
        assert_eq!(rd32(&mut mem, 0x4000_63FC), 0xDEAD_BEEF);
    }

    // F042 IRQ overrides (USB=31, CRS=4, CAN=30).
    assert_eq!(
        UsbFs::new_for::<Stm32f042>()
            .with_irq(31)
            .exception_number(),
        Some(16 + 31)
    );
    assert_eq!(
        Crs::new_for::<Stm32f042>().with_irq(4).exception_number(),
        Some(16 + 4)
    );
    assert_eq!(
        Can::new_for::<Stm32f042>()
            .with_irq(30)
            .exception_for_line(1),
        Some(16 + 30)
    );

    // F091 USART6..8 override (IRQ 29).
    assert_eq!(
        Usart::usart6_for::<Stm32f091>()
            .with_irq(29)
            .exception_number(),
        Some(16 + 29)
    );

    // F030 RM0360/RM0091 IRQ overrides.
    let reset = Arc::new(Mutex::new(false));
    let gate = Arc::new(Mutex::new(FlashGate::new(
        Region::new(0x0800_0000, 0x8000),
        1024,
    )));
    assert_eq!(
        Wwdg::for_device::<Stm32f030>(reset)
            .with_irq(0)
            .exception_number(),
        Some(16 + 0)
    );
    assert_eq!(
        Rtc::new_for::<Stm32f030>().with_irq(2).exception_number(),
        Some(16 + 2)
    );
    assert_eq!(
        FlashF1::for_device::<Stm32f030>(gate)
            .with_irq(3)
            .exception_number(),
        Some(16 + 3)
    );
    assert_eq!(
        Adc::new_for::<Stm32f030>().with_irq(12).exception_number(),
        Some(16 + 12)
    );
    let f030_tim1 = Timer::tim1_for::<Stm32f030>().with_2_irqs([13, 14]);
    assert_eq!(f030_tim1.exception_for_line(0), Some(16 + 13));
    assert_eq!(f030_tim1.exception_for_line(1), Some(16 + 14));
    assert_eq!(
        I2c::for_device::<Stm32f030>()
            .with_irqs(23, 23)
            .exception_for_line(1),
        Some(16 + 23)
    );
    assert_eq!(
        Spi::spi1_for::<Stm32f030>().with_irq(25).exception_number(),
        Some(16 + 25)
    );
    assert_eq!(
        Usart::for_device::<Stm32f030>()
            .with_irq(27)
            .exception_number(),
        Some(16 + 27)
    );
}
