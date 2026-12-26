//! Regression proofs for STM32G4 P2 audit fixes (RM0440):
//! RTC v3 (CR@0x18, SR@0x50, SCR@0x5C), SPI v2 (CR2.DS / FRXTH / FTLVL / FRLVL),
//! and DMAMUX1 -> DMA1/DMA2 request routing.

use vioarm_core::board::{stm32g474xx, BoardMemory};
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn g4_rtc_v3_uses_cr_18_sr_50_and_scr_5c() {
    let mut mem = stm32g474xx();
    const RTC_TR: u32 = 0x4000_2800;
    const RTC_CR: u32 = 0x4000_2818;
    const RTC_WPR: u32 = 0x4000_2824;
    const RTC_ALRMAR: u32 = 0x4000_2840;
    const RTC_SR: u32 = 0x4000_2850;
    const RTC_SCR: u32 = 0x4000_285C;

    // Unlock WPR (0xCA then 0x53).
    wr32(&mut mem, RTC_WPR, 0xCA);
    wr32(&mut mem, RTC_WPR, 0x53);

    // Enable ALRAE (bit 8) + ALRAIE (bit 12) in CR@0x18 and set Alarm A at second = 3 (MSK1=0).
    wr32(&mut mem, RTC_CR, (1 << 8) | (1 << 12));
    assert_eq!(
        rd32(&mut mem, RTC_CR) & ((1 << 8) | (1 << 12)),
        (1 << 8) | (1 << 12)
    );
    wr32(&mut mem, RTC_TR, 0);
    wr32(&mut mem, RTC_ALRMAR, 3);

    // Advance 3 ticks -> second hits 3 -> SR@0x50 bit 0 (ALRAF) latches.
    for _ in 0..3 {
        mem.tick_devices(1);
    }
    assert_ne!(rd32(&mut mem, RTC_SR) & 1, 0, "RTC v3 SR.ALRAF latched");

    // Clear via SCR@0x5C W1C bit 0 (CALRAF).
    wr32(&mut mem, RTC_SCR, 1);
    assert_eq!(rd32(&mut mem, RTC_SR) & 1, 0, "RTC v3 SCR clears ALRAF");
}

#[test]
fn g4_spi_v2_8bit_byte_write_and_fifo_status() {
    let mut mem = stm32g474xx();
    const SPI1_CR1: u32 = 0x4001_3000;
    const SPI1_CR2: u32 = 0x4001_3004;
    const SPI1_SR: u32 = 0x4001_3008;
    const SPI1_DR: u32 = 0x4001_300C;

    // SPI1 v2: CR2.DS = 7 (8-bit, bits 11:8) | FRXTH (bit 12), CR1 = SPE (6) | MSTR (2) | SSM (9) | SSI (8).
    wr32(&mut mem, SPI1_CR2, (7 << 8) | (1 << 12));
    wr32(
        &mut mem,
        SPI1_CR1,
        (1 << 6) | (1 << 2) | (1 << 9) | (1 << 8),
    );

    // Write a single 8-bit byte to SPI1_DR (how CubeG4 HAL sends 8-bit frames).
    mem.write(SPI1_DR, 0x5A).expect("8-bit DR write");
    // In-flight: BSY set and FTLVL (bits 12:11) nonzero.
    let sr_busy = rd32(&mut mem, SPI1_SR);
    assert_ne!(sr_busy & (1 << 7), 0, "BSY set after 8-bit DR write");
    assert_ne!((sr_busy >> 11) & 0x3, 0, "FTLVL nonzero while shifting");

    for _ in 0..64 {
        mem.tick_devices(1);
    }
    let sr_done = rd32(&mut mem, SPI1_SR);
    assert_ne!(sr_done & (1 << 0), 0, "RXNE set after 8-bit shift");
    assert_ne!((sr_done >> 9) & 0x3, 0, "FRLVL nonzero while RXNE set");
    assert_eq!((sr_done >> 11) & 0x3, 0, "FTLVL empty after shift");
}

#[test]
fn g4_dmamux1_routes_usart2_tx_to_dma1_ch1() {
    let mut mem = stm32g474xx();
    const SRAM_BUF: u32 = 0x2000_0200;
    const USART2_CR1: u32 = 0x4000_4400;
    const USART2_CR3: u32 = 0x4000_4408;
    const USART2_TDR: u32 = 0x4000_4428;
    const DMAMUX1_C0CR: u32 = 0x4002_0800;
    const DMA1_ISR: u32 = 0x4002_0000;
    const DMA1_CCR1: u32 = 0x4002_0008;
    const DMA1_CNDTR1: u32 = 0x4002_000C;
    const DMA1_CPAR1: u32 = 0x4002_0010;
    const DMA1_CMAR1: u32 = 0x4002_0014;

    wr32(&mut mem, SRAM_BUF, u32::from_le_bytes(*b"G4OK"));
    // Route DMAMUX1 channel 0 (DMA1_CH1) to RM0440 Table 91 request ID 27 (USART2_TX).
    wr32(&mut mem, DMAMUX1_C0CR, 27);

    // Enable USART2 UE (0) | TE (3) and DMAT (CR3 bit 7).
    wr32(&mut mem, USART2_CR1, (1 << 0) | (1 << 3));
    wr32(&mut mem, USART2_CR3, 1 << 7);

    // Configure DMA1 Channel 1: M2P (DIR=bit 4), MINC (bit 7), EN (bit 0).
    wr32(&mut mem, DMA1_CPAR1, USART2_TDR);
    wr32(&mut mem, DMA1_CMAR1, SRAM_BUF);
    wr32(&mut mem, DMA1_CNDTR1, 4);
    wr32(&mut mem, DMA1_CCR1, (1 << 7) | (1 << 4) | 1);

    for _ in 0..20 {
        mem.tick_devices(1);
    }
    assert_eq!(
        rd32(&mut mem, DMA1_CNDTR1),
        0,
        "DMAMUX1->DMA1_CH1 completed USART2_TX"
    );
    assert_ne!(rd32(&mut mem, DMA1_ISR) & (1 << 1), 0, "TCIF1 set");
}
