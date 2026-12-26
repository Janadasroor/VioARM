//! Regression tests for STM32F3 P0b audit fixes (RM0316).

use std::sync::{Arc, Mutex};
use vioarm_core::board::stm32f303xe;
use vioarm_core::device::stm32::dma::{DmaF1, DmaRequests};
use vioarm_core::device::stm32::i2c::I2c;
use vioarm_core::device::stm32::spi::Spi;
use vioarm_core::device::stm32::timer::Timer;
use vioarm_core::device::stm32::usb_fs::UsbFs;
use vioarm_core::device::svd::stm32f303xe::Stm32f303xe;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::bus::Bus;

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
fn f3_dma2_clamped_to_five_channels_and_usart1_dma1_ch4_tx_transfers() {
    // DMA2 has 5 channels (IRQs 56..60), not 7.
    let dma2 = DmaF1::dma_for::<Stm32f303xe>(
        "DMA2",
        Arc::new(Mutex::new(Vec::new())),
        Arc::new(Mutex::new(DmaRequests::new())),
    );
    assert_eq!(dma2.lines(), 0x1F, "DMA2 exposes 5 channels (lines 0..=4)");
    assert_eq!(dma2.exception_for_line(4), Some(16 + 60));

    // USART1 TX -> DMA1 Channel 4 (RM0316 Table 78).
    let mut mem = stm32f303xe();
    const USART1: u32 = 0x4001_3800;
    const USART1_CR1: u32 = USART1 + 0x00;
    const USART1_CR3: u32 = USART1 + 0x08;
    const USART1_TDR: u32 = USART1 + 0x28;

    const DMA1: u32 = 0x4002_0000;
    const DMA1_ISR: u32 = DMA1 + 0x00;
    // Channel 4 registers: CCR4@0x44, CNDTR4@0x48, CPAR4@0x4C, CMAR4@0x50.
    const CCR4: u32 = DMA1 + 0x44;
    const CNDTR4: u32 = DMA1 + 0x48;
    const CPAR4: u32 = DMA1 + 0x4C;
    const CMAR4: u32 = DMA1 + 0x50;

    const BUF: u32 = 0x2000_0300;
    mem.write(BUF, b'F').unwrap();
    mem.write(BUF + 1, b'3').unwrap();

    wr32(&mut mem, CPAR4, USART1_TDR);
    wr32(&mut mem, CMAR4, BUF);
    wr32(&mut mem, CNDTR4, 2);
    // EN(0) | DIR(4, mem->periph) | MINC(7)
    wr32(&mut mem, CCR4, (1 << 0) | (1 << 4) | (1 << 7));
    // Enable USART1 UE(0) | TE(3) and CR3.DMAT(7).
    wr32(&mut mem, USART1_CR3, 1 << 7);
    wr32(&mut mem, USART1_CR1, (1 << 0) | (1 << 3));

    for _ in 0..8 {
        mem.tick_devices(1);
    }

    // Channel 4 TCIF4 is bit 13 of DMA1_ISR.
    assert_ne!(
        rd32(&mut mem, DMA1_ISR) & (1 << 13),
        0,
        "DMA1_CH4 completed USART1 TX transfer"
    );
    let mut drained = Vec::new();
    for d in mem.devices_mut() {
        if d.name() == "usart1" {
            drained = d.drain_output();
        }
    }
    assert_eq!(drained, b"F3");
}

#[test]
fn f3_tim1_tim20_spi4_i2c3_irq_overrides_match_rm0316_table82() {
    let tim1 = Timer::tim1_for::<Stm32f303xe>().with_4_irqs([24, 25, 26, 27]);
    assert_eq!(tim1.lines(), 0b1111);
    assert_eq!(tim1.exception_for_line(0), Some(16 + 24));
    assert_eq!(tim1.exception_for_line(1), Some(16 + 25));
    assert_eq!(tim1.exception_for_line(2), Some(16 + 26));
    assert_eq!(tim1.exception_for_line(3), Some(16 + 27));

    let tim20 = Timer::new_for_name::<Stm32f303xe>("TIM20").with_4_irqs([77, 78, 79, 80]);
    assert_eq!(tim20.lines(), 0b1111);
    assert_eq!(tim20.exception_for_line(0), Some(16 + 77));
    assert_eq!(tim20.exception_for_line(1), Some(16 + 78));
    assert_eq!(tim20.exception_for_line(2), Some(16 + 79));
    assert_eq!(tim20.exception_for_line(3), Some(16 + 80));

    let spi4 = Spi::spi4_for::<Stm32f303xe>().with_irq(84);
    assert_eq!(spi4.exception_number(), Some(16 + 84));

    let i2c1 = I2c::for_device::<Stm32f303xe>();
    assert_eq!(i2c1.exception_for_line(0), Some(16 + 31), "I2C1_EV_EXTI23");
    assert_eq!(i2c1.exception_for_line(1), Some(16 + 32), "I2C1_ER");

    let i2c3 = I2c::i2c3_for::<Stm32f303xe>().with_irqs(72, 73);
    assert_eq!(i2c3.exception_for_line(0), Some(16 + 72), "I2C3_EV");
    assert_eq!(i2c3.exception_for_line(1), Some(16 + 73), "I2C3_ER");
}

#[test]
fn f3_usb_fs_1kb_pma_irq20_and_syscfg_cfgr3() {
    let usb = UsbFs::new_for::<Stm32f303xe>();
    assert_eq!(
        usb.exception_number(),
        Some(16 + 20),
        "USB_FS defaults to USB_LP_CAN_RX0 (IRQ 20), not USB_WKUP (42)"
    );

    let mut mem = stm32f303xe();
    // 1024 B contiguous PMA at 0x4000_6000..0x4000_6400 (RM0316 §32.6.2).
    wr32(&mut mem, 0x4000_6000, 0x1234_5678);
    wr32(&mut mem, 0x4000_63FC, 0x9ABC_DEF0);
    assert_eq!(rd32(&mut mem, 0x4000_6000), 0x1234_5678);
    assert_eq!(rd32(&mut mem, 0x4000_63FC), 0x9ABC_DEF0);

    // SYSCFG_CFGR3 at 0x4001_0050 does not fault and roundtrips cleanly.
    wr32(&mut mem, 0x4001_0050, 0x0000_02A5);
    assert_eq!(rd32(&mut mem, 0x4001_0050), 0x0000_02A5);
}
