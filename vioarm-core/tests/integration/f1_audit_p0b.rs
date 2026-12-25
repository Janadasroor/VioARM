//! Regression proofs for STM32F1 (`stm32f103`) P0b audit fixes (RM0008):
//! ADC CR2.RSTCAL/CAL self-clear; DAC -> DMA2 CH3/CH4; DMA2 5-ch & IRQ 59;
//! USB IRQ 20 + 1 KB PMA at 0x4000_6000 + EP0R..7R toggle/rc_w0;
//! bxCAN MCR.SLEEP/MSR.SLAK & RFxR rc_w1; and I2C 10-bit ADD10 + RX no TXE.

use std::sync::{Arc, Mutex};
use vioarm_core::board::{stm32f103, BoardMemory};
use vioarm_core::device::stm32::dma::{DmaF1, DmaRequests};
use vioarm_core::device::stm32::usb_fs::UsbFs;
use vioarm_core::device::svd::stm32f103::Stm32f103;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn f1_adc_rstcal_and_cal_self_clear() {
    let mut mem = stm32f103();
    const ADC1_CR2: u32 = 0x4001_2408;

    // Power on ADC1, trigger RSTCAL@3 -> self-clears while ADON@0 stays set.
    wr32(&mut mem, ADC1_CR2, 1 << 0);
    wr32(&mut mem, ADC1_CR2, (1 << 0) | (1 << 3));
    assert_eq!(rd32(&mut mem, ADC1_CR2) & (1 << 3), 0, "RSTCAL self-clears");
    assert_ne!(rd32(&mut mem, ADC1_CR2) & (1 << 0), 0, "ADON stays set");

    // Trigger CAL@2 -> self-clears.
    wr32(&mut mem, ADC1_CR2, (1 << 0) | (1 << 2));
    assert_eq!(rd32(&mut mem, ADC1_CR2) & (1 << 2), 0, "CAL self-clears");
}

#[test]
fn f1_dma2_five_channels_irq59_and_dac_dma2_ch3() {
    let dma = Arc::new(Mutex::new(Vec::new()));
    let reqs = Arc::new(Mutex::new(DmaRequests::new()));
    let dma2 = DmaF1::dma_for::<Stm32f103>("DMA2", dma, reqs);

    // RM0008 Table 61/63: DMA2 has 5 channels (lines mask 0x1F), CH5 shares IRQ 59.
    assert_eq!(dma2.lines(), 0x1F, "DMA2 has 5 channels");
    assert_eq!(
        dma2.exception_for_line(3),
        Some(16 + 59),
        "DMA2_CH4 -> IRQ 59"
    );
    assert_eq!(
        dma2.exception_for_line(4),
        Some(16 + 59),
        "DMA2_CH5 -> IRQ 59"
    );

    // DAC_CH1 DMA request routes to DMA2 Ch3 (controller 1, channel 3).
    let mut mem = stm32f103();
    const SRAM_SRC: u32 = 0x2000_0200;
    const DAC_CR: u32 = 0x4000_7400;
    const DAC_SWTRIGR: u32 = 0x4000_7404;
    const DAC_DHR12R1: u32 = 0x4000_7408;
    const DMA2_ISR: u32 = 0x4002_0400;
    const DMA2_CCR3: u32 = 0x4002_0430;
    const DMA2_CNDTR3: u32 = 0x4002_0434;
    const DMA2_CPAR3: u32 = 0x4002_0438;
    const DMA2_CMAR3: u32 = 0x4002_043C;

    wr32(&mut mem, SRAM_SRC, 0x0000_0ABC);
    // Configure DMA2_CH3: PSIZE=16b (1<<8), MSIZE=16b (1<<10), DIR=M2P (1<<4), EN=1.
    wr32(&mut mem, DMA2_CPAR3, DAC_DHR12R1);
    wr32(&mut mem, DMA2_CMAR3, SRAM_SRC);
    wr32(&mut mem, DMA2_CNDTR3, 1);
    wr32(&mut mem, DMA2_CCR3, (1 << 10) | (1 << 8) | (1 << 4) | 1);

    // Enable DAC1: EN1@0, TEN1@2, TSEL1=7 (SW trig), DMAEN1@12; trigger SWTRIGR1.
    wr32(&mut mem, DAC_CR, (1 << 12) | (7 << 3) | (1 << 2) | (1 << 0));
    wr32(&mut mem, DAC_SWTRIGR, 1);
    mem.tick_devices(2);

    assert_eq!(
        rd32(&mut mem, DMA2_CNDTR3),
        0,
        "DMA2_CH3 completed DAC1 DMA"
    );
    assert_ne!(rd32(&mut mem, DMA2_ISR) & (1 << 9), 0, "DMA2 TCIF3 set");
    assert_eq!(rd32(&mut mem, DAC_DHR12R1) & 0xFFF, 0x0ABC);
}

#[test]
fn f1_usb_irq20_pma_1kb_and_ep0r_toggle_semantics() {
    // UsbFs on Stm32f103 overrides IRQ 42 -> IRQ 20 (USB_LP_CAN1_RX0).
    let usb = UsbFs::new_for::<Stm32f103>();
    assert_eq!(usb.exception_number(), Some(16 + 20));

    let mut mem = stm32f103();
    const USB_EP0R: u32 = 0x4000_5C00;
    const USB_PMA_START: u32 = 0x4000_6000;
    const USB_PMA_LAST: u32 = 0x4000_63FC;

    // 1 KB PMA window at 0x4000_6000..0x4000_6400 is backed RAM.
    wr32(&mut mem, USB_PMA_START, 0x0000_BEEF);
    wr32(&mut mem, USB_PMA_LAST, 0x0000_CAFE);
    assert_eq!(rd32(&mut mem, USB_PMA_START), 0x0000_BEEF);
    assert_eq!(rd32(&mut mem, USB_PMA_LAST), 0x0000_CAFE);

    // EP0R toggle semantics: writing STAT_TX=0b11 (0x30) toggles from 0 -> 3;
    // then writing 0x10 toggles bit 4 -> 0b10 (NAK).
    wr32(&mut mem, USB_EP0R, (1 << 9) | (0x3 << 4) | 0x01); // CONTROL, STAT_TX=VALID, EA=1
    assert_eq!(
        rd32(&mut mem, USB_EP0R) & 0x063F,
        (1 << 9) | (0x3 << 4) | 0x01
    );
    wr32(&mut mem, USB_EP0R, (1 << 9) | (0x1 << 4) | 0x01); // toggle bit 4
    assert_eq!(
        (rd32(&mut mem, USB_EP0R) >> 4) & 0x3,
        0x2,
        "STAT_TX toggled to NAK"
    );
}

#[test]
fn f1_bxcan_sleep_slak_and_rf0r_rcw1() {
    let mut mem = stm32f103();
    const CAN_MCR: u32 = 0x4000_6400;
    const CAN_MSR: u32 = 0x4000_6404;
    const CAN_RF0R: u32 = 0x4000_640C;

    // MCR.SLEEP@1 mirrors into MSR.SLAK@1.
    wr32(&mut mem, CAN_MCR, 1 << 1);
    assert_ne!(
        rd32(&mut mem, CAN_MSR) & (1 << 1),
        0,
        "MSR.SLAK set on SLEEP"
    );
    wr32(&mut mem, CAN_MCR, 0);
    assert_eq!(
        rd32(&mut mem, CAN_MSR) & (1 << 1),
        0,
        "MSR.SLAK cleared on wake"
    );

    // Writing FOVR0@4 to RF0R must NOT latch FOVR0 (rc_w1).
    wr32(&mut mem, CAN_RF0R, 1 << 4);
    assert_eq!(rd32(&mut mem, CAN_RF0R) & (1 << 4), 0, "FOVR0 is rc_w1");
}

#[test]
fn f1_i2c_10bit_add10_and_rx_clears_txe() {
    use vioarm_core::device::stm32::i2c::I2c;
    use vioarm_core::device::Peripheral;

    let mut i2c = I2c::new();
    let base = i2c.ranges()[0].base;
    let wr = |d: &mut I2c, off: u32, v: u32| {
        for (i, b) in v.to_le_bytes().iter().enumerate() {
            d.write(base + off + i as u32, *b).unwrap();
        }
    };
    let rd = |d: &mut I2c, off: u32| -> u32 {
        let mut buf = [0u8; 4];
        for (i, b) in buf.iter_mut().enumerate() {
            *b = d.read(base + off + i as u32).unwrap();
        }
        u32::from_le_bytes(buf)
    };

    // Present a slave on the bus (non-zero byte).
    i2c.drive_inputs(0xAB);

    // Enable I2C1, issue START -> SB sets.
    wr(&mut i2c, 0x00, (1 << 8) | 1);
    i2c.tick(20);
    assert_ne!(rd(&mut i2c, 0x14) & 1, 0, "SB set");

    // Write 10-bit header (0xF0) -> ADD10 (bit 3) sets after address shift.
    wr(&mut i2c, 0x10, 0xF0);
    i2c.tick(40);
    assert_ne!(
        rd(&mut i2c, 0x14) & (1 << 3),
        0,
        "ADD10@3 set after 10-bit header"
    );

    // Write second address byte -> ADD10 clears and ADDR (bit 1) + TXE (bit 7) set.
    wr(&mut i2c, 0x10, 0x55);
    i2c.tick(40);
    let sr1 = rd(&mut i2c, 0x14);
    assert_eq!(sr1 & (1 << 3), 0, "ADD10 cleared");
    assert_ne!(sr1 & (1 << 1), 0, "ADDR set");
    assert_ne!(sr1 & (1 << 7), 0, "TXE set in TX mode");

    // Master receive (7-bit addr with R/W=1): ADDR sets, TXE must stay 0.
    i2c.reset();
    i2c.drive_inputs(0xAB);
    wr(&mut i2c, 0x00, (1 << 8) | 1);
    i2c.tick(20);
    wr(&mut i2c, 0x10, 0xA1);
    i2c.tick(40);
    let sr1_rx = rd(&mut i2c, 0x14);
    assert_ne!(sr1_rx & (1 << 1), 0, "ADDR set in RX mode");
    assert_eq!(sr1_rx & (1 << 7), 0, "TXE must stay 0 in RX mode");
}
