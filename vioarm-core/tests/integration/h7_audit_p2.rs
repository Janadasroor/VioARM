//! Regression proofs for STM32H743 P2 audit fixes (RM0433):
//! DMAMUX1 (Table 110) -> DMA1/2, DMAMUX2 (Table 111) -> BDMA,
//! RCC D3CFGR + PLLCFGR output gating, IWDG WINR window mode + KR guard,
//! USART TDR write preserving ISR errors until ICR, and minimal indirect QSPI.

use vioarm_core::board::{stm32h743, BoardMemory};
use vioarm_core::device::stm32::rcc::Rcc;
use vioarm_core::device::stm32::usart::Usart;
use vioarm_core::device::svd::stm32h743::Stm32h743;
use vioarm_core::device::Peripheral;
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn h7_dmamux1_routes_usart1_tx_to_dma1_stream0() {
    let mut mem = stm32h743();
    const SRAM_BUF: u32 = 0x2400_0200;
    const USART1_CR1: u32 = 0x4001_1000;
    const USART1_CR3: u32 = 0x4001_1008;
    const USART1_TDR: u32 = 0x4001_1028;
    const DMAMUX1_C0CR: u32 = 0x4002_0800;
    const DMA1_LISR: u32 = 0x4002_0000;
    const DMA1_S0CR: u32 = 0x4002_0010;
    const DMA1_S0NDTR: u32 = 0x4002_0014;
    const DMA1_S0PAR: u32 = 0x4002_0018;
    const DMA1_S0M0AR: u32 = 0x4002_001C;

    wr32(&mut mem, SRAM_BUF, u32::from_le_bytes(*b"H7OK"));
    // Route DMAMUX1 channel 0 (DMA1_Stream0) to RM0433 Table 110 ID 42 (USART1_TX).
    wr32(&mut mem, DMAMUX1_C0CR, 42);

    // Configure DMA1 Stream 0: M2P (DIR=01 at bit 6), MINC (bit 10), EN (bit 0).
    wr32(&mut mem, DMA1_S0PAR, USART1_TDR);
    wr32(&mut mem, DMA1_S0M0AR, SRAM_BUF);
    wr32(&mut mem, DMA1_S0NDTR, 4);
    wr32(&mut mem, DMA1_S0CR, (1 << 10) | (1 << 6) | 1);

    // Without USART1 DMAT enabled, stream must stall on DMAMUX1 ID 42.
    mem.tick_devices(4);
    assert_eq!(
        rd32(&mut mem, DMA1_S0NDTR),
        4,
        "stream stalls until USART1 asserts DMAMUX1 ID 42"
    );

    // Enable USART1 UE (bit 0) | TE (bit 3) and DMAT (CR3 bit 7).
    wr32(&mut mem, USART1_CR1, (1 << 0) | (1 << 3));
    wr32(&mut mem, USART1_CR3, 1 << 7);

    for _ in 0..16 {
        mem.tick_devices(1);
    }
    assert_eq!(
        rd32(&mut mem, DMA1_S0NDTR),
        0,
        "DMAMUX1->DMA1_Stream0 completed USART1_TX"
    );
    assert_ne!(rd32(&mut mem, DMA1_LISR) & (1 << 5), 0, "TCIF0 set");
}

#[test]
fn h7_dmamux2_routes_lpuart1_tx_to_bdma_ch0() {
    let mut mem = stm32h743();
    const SRAM4_BUF: u32 = 0x3800_0100;
    const LPUART1_CR1: u32 = 0x5800_0C00;
    const LPUART1_CR3: u32 = 0x5800_0C08;
    const LPUART1_TDR: u32 = 0x5800_0C28;
    const DMAMUX2_C0CR: u32 = 0x5802_5800;
    const BDMA_ISR: u32 = 0x5802_5400;
    const BDMA_CCR0: u32 = 0x5802_5408;
    const BDMA_CNDTR0: u32 = 0x5802_540C;
    const BDMA_CPAR0: u32 = 0x5802_5410;
    const BDMA_CM0AR0: u32 = 0x5802_5414;

    wr32(&mut mem, SRAM4_BUF, u32::from_le_bytes(*b"BDMA"));
    // Route DMAMUX2 channel 0 (BDMA_Ch0) to RM0433 Table 111 ID 10 (LPUART1_TX).
    wr32(&mut mem, DMAMUX2_C0CR, 10);

    // Configure BDMA Ch0: DIR=M2P (bit 4), MINC (bit 7), TCIE (bit 1), EN (bit 0).
    wr32(&mut mem, BDMA_CPAR0, LPUART1_TDR);
    wr32(&mut mem, BDMA_CM0AR0, SRAM4_BUF);
    wr32(&mut mem, BDMA_CNDTR0, 2);
    wr32(&mut mem, BDMA_CCR0, (1 << 7) | (1 << 4) | (1 << 1) | 1);

    // Stalls before LPUART1 asserts DMAMUX2 ID 10.
    mem.tick_devices(4);
    assert_eq!(rd32(&mut mem, BDMA_CNDTR0), 2, "BDMA stalls without DMAT");
    assert_eq!(rd32(&mut mem, BDMA_ISR) & 0x3, 0);

    // Enable LPUART1 UE | TE and DMAT (CR3 bit 7).
    wr32(&mut mem, LPUART1_CR1, (1 << 0) | (1 << 3));
    wr32(&mut mem, LPUART1_CR3, 1 << 7);

    for _ in 0..8 {
        mem.tick_devices(1);
    }
    assert_eq!(rd32(&mut mem, BDMA_CNDTR0), 0, "BDMA completed 2 transfers");
    assert_eq!(rd32(&mut mem, BDMA_ISR) & 0x3, 0x3, "GIF0 + TCIF0 set");
}

#[test]
fn h7_rcc_d3cfgr_and_pllcfgr_gate_outputs() {
    let clock = vioarm_core::device::stm32::rcc::ClockState::shared();
    let mut rcc = Rcc::for_device::<Stm32h743>().with_clock(clock.clone());
    let base = rcc.ranges()[0].base;
    let wr = |r: &mut Rcc, off: u32, v: u32| {
        for (i, b) in v.to_le_bytes().iter().enumerate() {
            r.write(base + off + i as u32, *b).unwrap();
        }
    };

    // D3CFGR@0x20: D3PPRE[6:4] = 5 (/4).
    wr(&mut rcc, 0x20, 5 << 4);
    {
        let c = clock.lock().unwrap();
        assert_eq!(c.d3ppre, 4);
        assert_eq!(c.pclk4_hz(), c.hclk_hz() / 4);
    }

    // PLL2 from HSI (64 MHz): DIVM2=4 -> 16 MHz ref, DIVN2=20 (19), P=2 (1), Q=4 (3), R=8 (7).
    wr(&mut rcc, 0x28, 4 << 12); // PLLCKSELR: PLLSRC=HSI, DIVM2=4
    wr(&mut rcc, 0x38, 19 | (1 << 9) | (3 << 16) | (7 << 24)); // PLL2DIVR
    wr(&mut rcc, 0x00, 1 << 26); // CR.PLL2ON
    rcc.tick(128);
    {
        let c = clock.lock().unwrap();
        assert_eq!(c.pll2_p_hz, 160_000_000);
        assert_eq!(c.pll2_q_hz, 80_000_000);
        assert_eq!(c.pll2_r_hz, 40_000_000);
    }

    // Clear DIVQ2EN (bit 20) in PLLCFGR@0x2C: PLL2Q gates to 0 while P and R stay active.
    wr(&mut rcc, 0x2C, 0x01FF_0000 & !(1 << 20));
    {
        let c = clock.lock().unwrap();
        assert_eq!(c.pll2_p_hz, 160_000_000);
        assert_eq!(c.pll2_q_hz, 0, "DIVQ2EN=0 must gate pll2_q_hz");
        assert_eq!(c.pll2_r_hz, 40_000_000);
    }
}

#[test]
fn h7_iwdg_winr_window_mode_and_kr_guard() {
    let mut mem = stm32h743();
    const IWDG_KR: u32 = 0x5800_4800;
    const IWDG_PR: u32 = 0x5800_4804;
    const IWDG_RLR: u32 = 0x5800_4808;
    const IWDG_WINR: u32 = 0x5800_4810;

    // Unlock, configure RLR=20, WINR=10, PR=0 (/4), then start.
    wr32(&mut mem, IWDG_KR, 0x5555);
    wr32(&mut mem, IWDG_PR, 0);
    wr32(&mut mem, IWDG_RLR, 20);
    wr32(&mut mem, IWDG_WINR, 10);
    wr32(&mut mem, IWDG_KR, 0xCCCC);

    // Tick 12 steps (48 cycles) -> counter = 8 <= WINR (10): refresh is valid
    // and 32-bit KR write upper zero lanes must not re-trigger a false reset.
    mem.tick_devices(48);
    wr32(&mut mem, IWDG_KR, 0x0000_AAAA);
    assert!(
        !mem.reset_requested(),
        "valid in-window 32-bit KR reload must not reset"
    );

    // Immediately after reload, counter = 20 > WINR (10): early refresh must reset.
    wr32(&mut mem, IWDG_KR, 0x0000_AAAA);
    assert!(
        mem.reset_requested(),
        "refresh above WINR must latch watchdog reset"
    );
}

#[test]
fn h7_usart_tdr_write_preserves_isr_errors_until_icr() {
    let mut u = Usart::for_device::<Stm32h743>();
    let base = u.ranges()[0].base;
    let wr = |dev: &mut Usart, off: u32, v: u32| {
        for (i, b) in v.to_le_bytes().iter().enumerate() {
            dev.write(base + off + i as u32, *b).unwrap();
        }
    };
    let rd = |dev: &mut Usart, off: u32| -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = dev.read(base + off + i as u32).unwrap();
        }
        u32::from_le_bytes(bytes)
    };

    // Enable UE | RE | TE.
    wr(&mut u, 0x00, (1 << 0) | (1 << 2) | (1 << 3));
    // Push two bytes without reading RDR to trigger ORE (ISR bit 3).
    u.drive_inputs(u32::from(b'A'));
    u.drive_inputs(u32::from(b'B'));
    assert_ne!(rd(&mut u, 0x1C) & (1 << 3), 0, "ORE set in ISR");

    // Writing TDR after reading ISR must NOT clear ORE on new-gen ICR USARTs.
    wr(&mut u, 0x28, u32::from(b'X'));
    assert_ne!(
        rd(&mut u, 0x1C) & (1 << 3),
        0,
        "TDR write must not clear ORE on H7"
    );

    // Writing ICR.ORECF (bit 3) clears ORE.
    wr(&mut u, 0x20, 1 << 3);
    assert_eq!(rd(&mut u, 0x1C) & (1 << 3), 0, "ICR.ORECF clears ORE");
}

#[test]
fn h7_qspi_indirect_write_and_read() {
    let mut mem = stm32h743();
    const QSPI_CR: u32 = 0x5200_5000;
    const QSPI_SR: u32 = 0x5200_5008;
    const QSPI_FCR: u32 = 0x5200_500C;
    const QSPI_DLR: u32 = 0x5200_5010;
    const QSPI_CCR: u32 = 0x5200_5014;
    const QSPI_AR: u32 = 0x5200_5018;
    const QSPI_DR: u32 = 0x5200_5020;

    // Enable QUADSPI.
    wr32(&mut mem, QSPI_CR, 1);

    // Indirect write (FMODE=0, DMODE=1, ADMODE=1, IMODE=1), 4 bytes at AR=0x10.
    wr32(&mut mem, QSPI_DLR, 3);
    wr32(&mut mem, QSPI_CCR, (1 << 24) | (1 << 10) | (1 << 8) | 0x02);
    wr32(&mut mem, QSPI_AR, 0x10);
    assert_ne!(
        rd32(&mut mem, QSPI_SR) & (1 << 2),
        0,
        "FTF set during write"
    );
    assert_eq!(
        rd32(&mut mem, QSPI_SR) & (1 << 1),
        0,
        "TCF clear during write"
    );

    wr32(&mut mem, QSPI_DR, 0xDEAD_BEEF);
    assert_ne!(
        rd32(&mut mem, QSPI_SR) & (1 << 1),
        0,
        "TCF set after 4 bytes"
    );

    // Clear TCF via FCR.CTCF (bit 1).
    wr32(&mut mem, QSPI_FCR, 1 << 1);
    assert_eq!(rd32(&mut mem, QSPI_SR) & (1 << 1), 0, "FCR.CTCF clears TCF");

    // Indirect read (FMODE=1, DMODE=1, ADMODE=1, IMODE=1), 4 bytes at AR=0x10.
    wr32(&mut mem, QSPI_DLR, 3);
    wr32(
        &mut mem,
        QSPI_CCR,
        (1 << 26) | (1 << 24) | (1 << 10) | (1 << 8) | 0x03,
    );
    wr32(&mut mem, QSPI_AR, 0x10);
    let got = rd32(&mut mem, QSPI_DR);
    assert_eq!(got, 0xDEAD_BEEF, "indirect read returns written bytes");
    assert_ne!(rd32(&mut mem, QSPI_SR) & (1 << 1), 0, "TCF set after read");
}
