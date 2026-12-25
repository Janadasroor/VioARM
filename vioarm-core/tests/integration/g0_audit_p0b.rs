//! Regression proofs for STM32G0 P0b audit fixes (RM0444):
//! ADC G0 ADCAL/EOCAL, CCRDY, ADDIS, W1C ISR, no false OVR;
//! DMA1/DMA2 + DMAMUX Table 56 routing with stride 7 on G0C1 DMA2;
//! and G0B1/G0C1 USB DRD FS 2 KB PMA at 0x4000_9800 + FRES/RESET + IRQ 8.

use vioarm_core::board::{stm32g071, stm32g0c1, BoardMemory};
use vioarm_core::device::svd::stm32g0c1::Stm32g0c1;
use vioarm_core::device::svd::Device;
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn g0_adc_adcal_eocal_ccrdy_addis_and_w1c_isr() {
    let mut mem = stm32g071();
    const ADC_ISR: u32 = 0x4001_2400;
    const ADC_CR: u32 = 0x4001_2408;
    const ADC_CHSELR: u32 = 0x4001_2428;

    // ADCAL (bit 31) self-clears and latches ISR.EOCAL (bit 11).
    wr32(&mut mem, ADC_CR, 1 << 31);
    assert_eq!(rd32(&mut mem, ADC_CR) & (1 << 31), 0, "ADCAL self-clears");
    assert_ne!(rd32(&mut mem, ADC_ISR) & (1 << 11), 0, "EOCAL@11 set");
    wr32(&mut mem, ADC_ISR, 1 << 11);
    assert_eq!(rd32(&mut mem, ADC_ISR) & (1 << 11), 0, "EOCAL W1C clears");

    // Writing CHSELR latches ISR.CCRDY (bit 13); W1C clears it.
    wr32(&mut mem, ADC_CHSELR, 1 << 0);
    assert_ne!(rd32(&mut mem, ADC_ISR) & (1 << 13), 0, "CCRDY@13 set");
    wr32(&mut mem, ADC_ISR, 1 << 13);
    assert_eq!(rd32(&mut mem, ADC_ISR) & (1 << 13), 0, "CCRDY W1C clears");

    // ADEN (bit 0) -> ADRDY (bit 0); ADSTART (bit 2) -> EOC (2) + EOS (3), no false OVR (4).
    wr32(&mut mem, ADC_CR, 1 << 0);
    assert_ne!(rd32(&mut mem, ADC_ISR) & 1, 0, "ADRDY@0 set");
    wr32(&mut mem, ADC_CR, (1 << 0) | (1 << 2));
    mem.tick_devices(20);
    let isr = rd32(&mut mem, ADC_ISR);
    assert_ne!(isr & (1 << 2), 0, "EOC@2 set");
    assert_ne!(isr & (1 << 3), 0, "EOS@3 set");
    assert_eq!(isr & (1 << 4), 0, "OVR@4 must not be falsely set");

    // ADDIS (bit 1) disables ADC and clears ADEN/ADDIS/ADRDY.
    wr32(&mut mem, ADC_CR, 1 << 1);
    assert_eq!(rd32(&mut mem, ADC_CR) & 0x3, 0, "ADEN and ADDIS cleared");
    assert_eq!(rd32(&mut mem, ADC_ISR) & 1, 0, "ADRDY cleared on ADDIS");
}

#[test]
fn g0_dmamux_routes_usart1_tx_to_dma1_ch1() {
    let mut mem = stm32g071();
    const SRAM_BUF: u32 = 0x2000_0200;
    const USART1_CR1: u32 = 0x4001_3800;
    const USART1_CR3: u32 = 0x4001_3808;
    const USART1_TDR: u32 = 0x4001_3828;
    const DMAMUX_C0CR: u32 = 0x4002_0800;
    const DMA_ISR: u32 = 0x4002_0000;
    const DMA_CCR1: u32 = 0x4002_0008;
    const DMA_CNDTR1: u32 = 0x4002_000C;
    const DMA_CPAR1: u32 = 0x4002_0010;
    const DMA_CMAR1: u32 = 0x4002_0014;

    wr32(&mut mem, SRAM_BUF, u32::from_le_bytes(*b"G0OK"));
    // Route DMAMUX channel 0 (DMA1_CH1) to RM0444 Table 56 ID 51 (USART1_TX).
    wr32(&mut mem, DMAMUX_C0CR, 51);

    wr32(&mut mem, DMA_CPAR1, USART1_TDR);
    wr32(&mut mem, DMA_CMAR1, SRAM_BUF);
    wr32(&mut mem, DMA_CNDTR1, 4);
    wr32(&mut mem, DMA_CCR1, (1 << 7) | (1 << 4) | 1);

    // Without USART1 DMAT, DMA1_CH1 stalls.
    mem.tick_devices(4);
    assert_eq!(rd32(&mut mem, DMA_CNDTR1), 4);

    // Enable USART1 UE | TE and DMAT (CR3 bit 7).
    wr32(&mut mem, USART1_CR1, (1 << 0) | (1 << 3));
    wr32(&mut mem, USART1_CR3, 1 << 7);
    for _ in 0..16 {
        mem.tick_devices(1);
    }
    assert_eq!(
        rd32(&mut mem, DMA_CNDTR1),
        0,
        "DMA1_CH1 completed USART1_TX"
    );
    assert_ne!(rd32(&mut mem, DMA_ISR) & (1 << 1), 0, "TCIF1 set");
}

#[test]
fn g0_g0c1_dma2_ch1_uses_dmamux_channel7_stride() {
    let mut mem = stm32g0c1();
    const SRAM_BUF: u32 = 0x2000_0300;
    const USART2_CR1: u32 = 0x4000_4400;
    const USART2_CR3: u32 = 0x4000_4408;
    const USART2_TDR: u32 = 0x4000_4428;
    const DMAMUX_C7CR: u32 = 0x4002_081C; // RM0444: DMA2_CH1 = DMAMUX channel 7!
    const DMA2_ISR: u32 = 0x4002_0400;
    const DMA2_CCR1: u32 = 0x4002_0408;
    const DMA2_CNDTR1: u32 = 0x4002_040C;
    const DMA2_CPAR1: u32 = 0x4002_0410;
    const DMA2_CMAR1: u32 = 0x4002_0414;

    wr32(&mut mem, SRAM_BUF, u32::from_le_bytes(*b"D2OK"));
    // Route DMAMUX channel 7 (DMA2_CH1) to RM0444 Table 56 ID 53 (USART2_TX).
    wr32(&mut mem, DMAMUX_C7CR, 53);

    wr32(&mut mem, DMA2_CPAR1, USART2_TDR);
    wr32(&mut mem, DMA2_CMAR1, SRAM_BUF);
    wr32(&mut mem, DMA2_CNDTR1, 4);
    wr32(&mut mem, DMA2_CCR1, (1 << 7) | (1 << 4) | 1);

    mem.tick_devices(4);
    assert_eq!(
        rd32(&mut mem, DMA2_CNDTR1),
        4,
        "DMA2_CH1 stalls without DMAT"
    );

    wr32(&mut mem, USART2_CR1, (1 << 0) | (1 << 3));
    wr32(&mut mem, USART2_CR3, 1 << 7);
    for _ in 0..16 {
        mem.tick_devices(1);
    }
    assert_eq!(
        rd32(&mut mem, DMA2_CNDTR1),
        0,
        "DMA2_CH1 completed USART2_TX via DMAMUX ch 7"
    );
    assert_ne!(rd32(&mut mem, DMA2_ISR) & (1 << 1), 0, "DMA2 TCIF1 set");
}

#[test]
fn g0_g0c1_usb_pma_2kb_and_fres_reset_irq8() {
    let mut mem = stm32g0c1();
    const USB_CNTR: u32 = 0x4000_5C40;
    const USB_ISTR: u32 = 0x4000_5C44;
    const USB_PMA_START: u32 = 0x4000_9800;
    const USB_PMA_LAST: u32 = 0x4000_9FFC;

    // 2 KB PMA at 0x4000_9800..0x4000_A000 is backed read/write RAM.
    wr32(&mut mem, USB_PMA_START, 0x1122_3344);
    wr32(&mut mem, USB_PMA_LAST, 0x5566_7788);
    assert_eq!(rd32(&mut mem, USB_PMA_START), 0x1122_3344);
    assert_eq!(rd32(&mut mem, USB_PMA_LAST), 0x5566_7788);

    // FRES 1 -> 0 release latches ISTR.RESET (bit 10); rc_w0 clears it.
    wr32(&mut mem, USB_CNTR, 1);
    wr32(&mut mem, USB_CNTR, 1 << 10); // FRES=0, RESETM=1
    assert_ne!(rd32(&mut mem, USB_ISTR) & (1 << 10), 0, "ISTR.RESET@10 set");
    wr32(&mut mem, USB_ISTR, !(1 << 10));
    assert_eq!(
        rd32(&mut mem, USB_ISTR) & (1 << 10),
        0,
        "ISTR.RESET rc_w0 cleared"
    );

    // USB peripheral in stm32g0c1 SVD carries IRQ 8 (UCPD1_UCPD2_USB).
    let usb = Stm32g0c1::peripheral("USB").expect("USB in stm32g0c1");
    assert_eq!(usb.irqs.len(), 1);
    assert_eq!(usb.irqs[0].number, 8);
}
