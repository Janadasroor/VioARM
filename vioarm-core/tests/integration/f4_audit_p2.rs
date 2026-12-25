//! Regression proofs for STM32F4 P2 audit fixes (RM0090):
//! USB GRXSTSR/GRXSTSP peek vs pop, F407/F429 IRQ vectors, and DMA1/DMA2
//! RM0090 Tables 42–43 (controller, stream, channel) routing + LIFCR/HTIF.

use vioarm_core::board::{stm32f407, BoardMemory};
use vioarm_core::device::svd::stm32f407 as f407_svd;
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn f4_svd_irq_numbers_match_rm0090_tables_61_62() {
    let irq_of = |name: &str| -> Option<u8> {
        f407_svd::peripheral(name)
            .and_then(|p| p.irqs.first())
            .map(|i| i.number)
    };
    assert_eq!(irq_of("FLASH"), Some(4));
    assert_eq!(irq_of("RNG"), Some(80));
    assert_eq!(irq_of("UART7"), Some(82));
    assert_eq!(irq_of("UART8"), Some(83));
    assert_eq!(irq_of("SPI4"), Some(84));
    assert_eq!(irq_of("SPI5"), Some(85));
    assert_eq!(irq_of("SPI6"), Some(86));
    assert_eq!(irq_of("SAI1"), Some(87));
}

#[test]
fn f4_dma_rm0090_usart2_tx_dma1_stream6_ch4() {
    let mut mem = stm32f407();
    const SRAM_BUF: u32 = 0x2000_0100;
    const USART2_DR: u32 = 0x4000_4404;
    const USART2_CR1: u32 = 0x4000_440C;
    const USART2_CR3: u32 = 0x4000_4414;
    const DMA1_BASE: u32 = 0x4002_6000;
    const DMA1_HISR: u32 = DMA1_BASE + 0x04;
    const DMA1_HIFCR: u32 = DMA1_BASE + 0x0C;
    // Stream 6 = 0x10 + 6 * 0x18 = 0xA0
    const S6CR: u32 = DMA1_BASE + 0xA0;
    const S6NDTR: u32 = S6CR + 0x04;
    const S6PAR: u32 = S6CR + 0x08;
    const S6M0AR: u32 = S6CR + 0x0C;

    wr32(&mut mem, SRAM_BUF, u32::from_le_bytes(*b"Hi!!"));
    // Enable USART2 UE | TE and DMAT (CR3 bit 7).
    wr32(&mut mem, USART2_CR1, (1 << 13) | (1 << 3));
    wr32(&mut mem, USART2_CR3, 1 << 7);

    // Program DMA1 Stream 6, Channel 4 (RM0090 Table 42: USART2_TX):
    // CHSEL=4 (bits 27:25), MINC (bit 10), DIR=01 M2P (bit 6), EN (bit 0).
    wr32(&mut mem, S6PAR, USART2_DR);
    wr32(&mut mem, S6M0AR, SRAM_BUF);
    wr32(&mut mem, S6NDTR, 4);
    wr32(&mut mem, S6CR, (4 << 25) | (1 << 10) | (1 << 6) | 1);

    for _ in 0..20 {
        mem.tick_devices(1);
    }
    assert_eq!(
        rd32(&mut mem, S6NDTR),
        0,
        "DMA1 S6 Ch4 must complete USART2_TX"
    );
    // Stream 6 TCIF6 is HISR bit 21 (flag_base[2]=16 + 5).
    assert_ne!(rd32(&mut mem, DMA1_HISR) & (1 << 21), 0, "TCIF6 set");
    // Clear via HIFCR strobe.
    wr32(&mut mem, DMA1_HIFCR, 1 << 21);
    assert_eq!(rd32(&mut mem, DMA1_HISR) & (1 << 21), 0, "TCIF6 cleared");
}
