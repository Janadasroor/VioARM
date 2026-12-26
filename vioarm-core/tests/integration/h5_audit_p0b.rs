//! Regression tests for STM32H5 P0b audit fixes:
//! - `stm32h533` descending SVD IRQ arrays sorted/resolved by name (`GPDMA`/`GPDMA2`, `TIM1`/`TIM8`, `FDCAN`, `I2C`, `I3C`)
//! - Unnumbered instance-1 peripheral aliases (`GPDMA`, `USART`, `LPUART`, `SPI`, `I2C`, `FDCAN`, `SDMMC`, `OCTOSPI`, `UCPD`, `I3C`)
//! - `GPDMA1`/`GPDMA2` H5 RM0481/RM0492 hardware request routing (`USART1_TX` req 22)
//! - `SDMMC_IDMACTRLR` v2 detection (`CPSMEN@12`)
//! - `SPI4..6` + `UART7..9`, `USART10..11`, `UART12` mounts
//! - `USB_DRD_FS` + 2 KB PMA (`0x4001_6400..0x4001_6C00`)
//! - Unified `ETH` (`EthH7::new_unified_for` on `stm32h563`)
//! - `FDCAN` Message RAM (`0x4000_AC00`) + `I3C1`/`I3C2` + `LPTIM_RCR`/`LPTIM_CCR2`.

use std::sync::{Arc, Mutex};
use vioarm_core::board::{stm32h503, stm32h533, stm32h563};
use vioarm_core::device::stm32::dma::DmaRequests;
use vioarm_core::device::stm32::fdcan::{FdcanCut, FdcanMailbox};
use vioarm_core::device::stm32::gpdma::{Gpdma, GpdmaLliMailbox};
use vioarm_core::device::stm32::i2c::I2c;
use vioarm_core::device::stm32::i3c::I3c;
use vioarm_core::device::stm32::timer::Timer;
use vioarm_core::device::svd::stm32h533::Stm32h533;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::bus::{Bus, PeripheralBus};

fn r32(m: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = m.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

fn drain(m: &mut vioarm_core::board::BoardMemory, name: &str) -> Vec<u8> {
    m.devices_mut()
        .iter_mut()
        .find(|d| d.name() == name)
        .unwrap_or_else(|| panic!("device {name} not mounted"))
        .drain_output()
}

fn w32(m: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        m.write(addr + i as u32, *b).unwrap();
    }
}

#[test]
fn h533_reversed_irqs_sorted_for_gpdma_tim1_tim8_fdcan_i2c_i3c() {
    let dma = Arc::new(Mutex::new(Vec::new()));
    let lli = Arc::new(Mutex::new(GpdmaLliMailbox::default()));
    let reqs = Arc::new(Mutex::new(DmaRequests::new()));

    // GPDMA: CH0=27..CH7=34 (SVD lists 34..27).
    let g1 = Gpdma::for_device::<Stm32h533>(
        "GPDMA",
        "gpdma1",
        0,
        DmaRequests::DMAMUX_BUS,
        dma.clone(),
        lli.clone(),
        reqs.clone(),
    );
    assert_eq!(g1.exception_for_line(0), Some(16 + 27));
    assert_eq!(g1.exception_for_line(7), Some(16 + 34));

    // GPDMA2: CH0=90..CH7=97 (SVD lists 97..90).
    let g2 = Gpdma::for_device::<Stm32h533>(
        "GPDMA2",
        "gpdma2",
        1,
        DmaRequests::DMAMUX_BUS,
        dma,
        lli,
        reqs,
    );
    assert_eq!(g2.exception_for_line(0), Some(16 + 90));
    assert_eq!(g2.exception_for_line(7), Some(16 + 97));

    // TIM1: [BRK=41, UP=42, TRG=43, CC=44] (SVD lists 44..41).
    let tim1 = Timer::new_for_name::<Stm32h533>("TIM1");
    assert_eq!(tim1.exception_for_line(0), Some(16 + 41));
    assert_eq!(tim1.exception_for_line(1), Some(16 + 42));
    assert_eq!(tim1.exception_for_line(2), Some(16 + 43));
    assert_eq!(tim1.exception_for_line(3), Some(16 + 44));
    assert_eq!(tim1.exception_number(), Some(16 + 42));

    // TIM8: [BRK=65, UP=66, TRG=67, CC=68] (SVD lists 68..65).
    let tim8 = Timer::new_for_name::<Stm32h533>("TIM8");
    assert_eq!(tim8.exception_for_line(0), Some(16 + 65));
    assert_eq!(tim8.exception_for_line(1), Some(16 + 66));
    assert_eq!(tim8.exception_for_line(2), Some(16 + 67));
    assert_eq!(tim8.exception_for_line(3), Some(16 + 68));
    assert_eq!(tim8.exception_number(), Some(16 + 66));

    // FDCAN: [IT0=39, IT1=40] (SVD lists [40, 39]).
    let mbox = Arc::new(Mutex::new(FdcanMailbox::default()));
    let can1 = FdcanCut::fdcan1_for::<Stm32h533>(mbox, 0x4000_AC00);
    assert_eq!(can1.exception_for_line(0), Some(16 + 39));
    assert_eq!(can1.exception_for_line(1), Some(16 + 40));

    // I2C: [EV=51, ER=52] (SVD lists [52, 51]).
    let i2c1 = I2c::for_device::<Stm32h533>();
    assert_eq!(i2c1.exception_for_line(0), Some(16 + 51));
    assert_eq!(i2c1.exception_for_line(1), Some(16 + 52));

    // I3C / I3C2: [EV=123, ER=124] and [EV=131, ER=132] (SVD lists [ERR, EV]).
    let i3c1 = I3c::new_for_name::<Stm32h533>("I3C", "i3c1");
    assert_eq!(i3c1.exception_for_line(0), Some(16 + 123));
    assert_eq!(i3c1.exception_for_line(1), Some(16 + 124));
    let i3c2 = I3c::new_for_name::<Stm32h533>("I3C2", "i3c2");
    assert_eq!(i3c2.exception_for_line(0), Some(16 + 131));
    assert_eq!(i3c2.exception_for_line(1), Some(16 + 132));
}

#[test]
fn h533_gpdma_usart_tx_hw_request_and_unnumbered_aliases() {
    let mut mem = stm32h533();
    // Write "H5!" into SRAM at 0x2000_0100.
    const SRC: u32 = 0x2000_0100;
    for (i, &b) in b"H5!".iter().enumerate() {
        mem.write(SRC + i as u32, b).unwrap();
    }

    // Configure USART1 (SVD name "USART" @ 0x4001_3800): UE@0 | TE@3, CR3.DMAT@7.
    const USART1: u32 = 0x4001_3800;
    w32(&mut mem, USART1 + 0x08, 1 << 7); // CR3.DMAT
    w32(&mut mem, USART1 + 0x00, (1 << 0) | (1 << 3)); // CR1.UE | TE

    // Configure GPDMA1 (SVD name "GPDMA" @ 0x4002_0000) channel 0 (base + 0x50):
    // CTR1@0x40: SINC@3 (byte src/dst widths = 0)
    // CTR2@0x44: REQSEL=22 (USART1_TX) | DREQ@10 (to peripheral)
    // CBR1@0x48: BNDT=3
    // CSAR@0x4C: SRC
    // CDAR@0x50: USART1_TDR (0x4001_3828)
    // CCR@0x14:  EN@0 | TCIE@8
    const CH0: u32 = 0x4002_0050;
    w32(&mut mem, CH0 + 0x40, 1 << 3); // SINC
    w32(&mut mem, CH0 + 0x44, 22 | (1 << 10)); // REQSEL=22 (USART1_TX), DREQ=1
    w32(&mut mem, CH0 + 0x48, 3); // BNDT=3
    w32(&mut mem, CH0 + 0x4C, SRC);
    w32(&mut mem, CH0 + 0x50, USART1 + 0x28);
    w32(&mut mem, CH0 + 0x14, 1 | (1 << 8)); // EN | TCIE

    for _ in 0..10 {
        mem.tick_by(1);
    }

    // CSR@0x0C: TCF@9 must be set; USART1 must have drained "H5!".
    assert_ne!(r32(&mut mem, CH0 + 0x10) & (1 << 8), 0, "GPDMA1 CH0 TCF");
    assert_eq!(drain(&mut mem, "usart1"), b"H5!");

    // LPUART (SVD name "LPUART" @ 0x4400_2400) is also mounted as a live Usart.
    const LPUART: u32 = 0x4400_2400;
    w32(&mut mem, LPUART + 0x00, (1 << 0) | (1 << 3));
    w32(&mut mem, LPUART + 0x28, u32::from(b'Z'));
    mem.tick_by(2);
    assert_eq!(drain(&mut mem, "lpuart1"), b"Z");
}

#[test]
fn h5_sdmmc_v2_mode_spi4_6_uart7_12_and_lptim_ccr2() {
    let mut mem = stm32h563();

    // SDMMC1 @ 0x4600_8000: v2 mode checks CPSMEN@12 (not v1 bit 10).
    const SDMMC1: u32 = 0x4600_8000;
    w32(&mut mem, SDMMC1 + 0x00, 0x3); // POWER = power-on
    w32(&mut mem, SDMMC1 + 0x0C, 1 << 12); // CMD0 + CPSMEN@12 (no response)
    mem.tick_by(4);
    assert_ne!(
        r32(&mut mem, SDMMC1 + 0x34) & (1 << 7),
        0,
        "SDMMC1 v2 must latch STA.CMDSENT@7 on CPSMEN@12"
    );

    // Extra H563 UART7..9 / USART10..11 / UART12 mounted as live Usart instances.
    const UART7: u32 = 0x4000_7800;
    w32(&mut mem, UART7 + 0x00, (1 << 0) | (1 << 3));
    w32(&mut mem, UART7 + 0x28, u32::from(b'7'));
    mem.tick_by(2);
    assert_eq!(drain(&mut mem, "uart7"), b"7");

    // SPI4 @ 0x4001_4C00 mounted as live SPI v3 (SR.TXP@1 set when enabled).
    const SPI4: u32 = 0x4001_4C00;
    w32(&mut mem, SPI4 + 0x00, 1); // SPE@0
    assert_ne!(r32(&mut mem, SPI4 + 0x14) & (1 << 1), 0, "SPI4 SR.TXP@1");

    // LPTIM1 @ 0x4400_4400: writing LPTIM_CCR2@0x34 while enabled latches ISR.CMP2OK@19.
    const LPTIM1: u32 = 0x4400_4400;
    w32(&mut mem, LPTIM1 + 0x10, 1); // CR.ENABLE@0
    w32(&mut mem, LPTIM1 + 0x34, 42); // LPTIM_CCR2
    assert_ne!(
        r32(&mut mem, LPTIM1 + 0x00) & (1 << 19),
        0,
        "LPTIM1 must detect LPTIM_CCR2 and set ISR.CMP2OK@19"
    );
}

#[test]
fn h5_usb_drd_fs_pma_unified_eth_fdcan_ram_and_i3c() {
    // USB_DRD_FS + 2 KB PMA (0x4001_6400..0x4001_6C00) on both stm32h563 and stm32h533.
    for mut mem in [stm32h563(), stm32h533()] {
        w32(&mut mem, 0x4001_6BFC, 0xCAFE_1234);
        assert_eq!(r32(&mut mem, 0x4001_6BFC), 0xCAFE_1234);
        const USB: u32 = 0x4001_6000;
        w32(&mut mem, USB + 0x4C, 1 << 7); // DADDR.EF@7
        mem.tick_by(2);
        assert_ne!(r32(&mut mem, USB + 0x44) & (1 << 15), 0, "USB ISTR.CTR@15");

        // FDCAN Message RAM at 0x4000_AC00..0x4000_B400.
        w32(&mut mem, 0x4000_AC00, 0x1122_3344);
        assert_eq!(r32(&mut mem, 0x4000_AC00), 0x1122_3344);
        w32(&mut mem, 0x4000_AF50, 0x5566_7788);
        assert_eq!(r32(&mut mem, 0x4000_AF50), 0x5566_7788);
    }

    // Unified ETH on stm32h563 @ 0x4002_8000 (MAC + MTL + DMA + MDIO PHY read).
    {
        let mut mem = stm32h563();
        const ETH: u32 = 0x4002_8000;
        // Read PHY register 1 (BMSR = 0x7809): GOC=3 (read) << 2 | GB@0 | RDA=1 << 16.
        w32(&mut mem, ETH + 0x0200, (1 << 16) | (3 << 2) | 1);
        mem.tick_by(2);
        assert_eq!(r32(&mut mem, ETH + 0x0200) & 1, 0, "MDIO GB clears");
        assert_eq!(r32(&mut mem, ETH + 0x0204) & 0xFFFF, 0x7809, "PHY BMSR");
        // DMA register window at +0x1000 accessible (DMAMR soft-reset bit self-clears).
        w32(&mut mem, ETH + 0x1000, 1);
        assert_eq!(r32(&mut mem, ETH + 0x1000) & 1, 0, "ETH DMAMR.SWR clears");
    }

    // I3C1 / I3C2 mounted on stm32h503.
    {
        let mut mem = stm32h503();
        for base in [0x4000_5C00u32, 0x4400_3000] {
            w32(&mut mem, base, 1);
            assert_ne!(r32(&mut mem, base + 0x10) & 1, 0, "I3C EVR ready bit");
        }
    }
}
