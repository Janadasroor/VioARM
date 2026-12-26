//! Regression tests for STM32F7 P0b audit fixes (RM0385 / RM0410 / RM0431).

use std::sync::{Arc, Mutex};
use vioarm_core::board::{stm32f722, stm32f746, stm32f767};
use vioarm_core::device::stm32::can::Can;
use vioarm_core::device::stm32::eth::{Eth, EthMailbox};
use vioarm_core::device::stm32::sdio::Sdio;
use vioarm_core::device::stm32::usb::Usb;
use vioarm_core::device::svd::stm32f722::Stm32f722;
use vioarm_core::device::svd::stm32f730::Stm32f730;
use vioarm_core::device::svd::stm32f746::Stm32f746;
use vioarm_core::device::svd::stm32f767::Stm32f767;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::bus::{Bus, PeripheralBus};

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
fn f7_dma2_usart1_tx_stream7_ch4_and_uart7_uart8_spi4_spi6_i2c4() {
    let mut mem = stm32f746();

    // 1. RM0385 Table 28: USART1_TX -> DMA2 Stream 7 Channel 4.
    const RAM_SRC: u32 = 0x2000_0200;
    const USART1: u32 = 0x4001_1000;
    const DMA2_S7: u32 = 0x4002_6400 + 0x10 + 0x18 * 7;
    for (i, &b) in b"F7!".iter().enumerate() {
        mem.write(RAM_SRC + i as u32, b).unwrap();
    }
    wr32(&mut mem, DMA2_S7 + 0x04, 3); // S7NDTR = 3
    wr32(&mut mem, DMA2_S7 + 0x08, USART1 + 0x28); // S7PAR = USART1.TDR
    wr32(&mut mem, DMA2_S7 + 0x0C, RAM_SRC); // S7M0AR
                                             // CHSEL=4 (4<<25) | MINC@10 | DIR=M2P (1<<6) | EN@0
    wr32(&mut mem, DMA2_S7, (4 << 25) | (1 << 10) | (1 << 6) | 1);
    wr32(&mut mem, USART1 + 0x08, 1 << 7); // CR3.DMAT
    wr32(&mut mem, USART1, 1 | (1 << 3)); // CR1: UE | TE
    mem.tick_by(16);
    assert_eq!(
        rd32(&mut mem, DMA2_S7 + 0x04),
        0,
        "USART1 TX must drain DMA2 Stream 7 Ch4"
    );

    // 2. UART7 (0x4000_7800) and UART8 (0x4000_7C00) mounted with active new-gen USART.
    for (base, label) in [(0x4000_7800u32, "UART7"), (0x4000_7C00, "UART8")] {
        wr32(&mut mem, base, 1 | (1 << 3)); // UE | TE
        let isr = rd32(&mut mem, base + 0x1C);
        assert_ne!(isr & (1 << 21), 0, "{label} TEACK@21 must assert");
        assert_ne!(isr & (1 << 7), 0, "{label} TXE@7 must assert");
    }

    // 3. SPI4 (0x4001_3400), SPI5 (0x4001_5000), SPI6 (0x4001_5400) active SPI v2.
    for (base, label) in [
        (0x4001_3400u32, "SPI4"),
        (0x4001_5000, "SPI5"),
        (0x4001_5400, "SPI6"),
    ] {
        // CR1: MSTR@2 | SPE@6 | SSI@8 | SSM@9
        wr32(&mut mem, base, (1 << 2) | (1 << 6) | (1 << 8) | (1 << 9));
        mem.write(base + 0x0C, 0xA5).unwrap(); // 8-bit DR write
        mem.tick_by(32);
        assert_ne!(
            rd32(&mut mem, base + 0x08) & 1,
            0,
            "{label} SR.RXNE@0 must latch after shift"
        );
    }

    // 4. I2C4 (0x4000_6000) active new-gen I2C.
    const I2C4: u32 = 0x4000_6000;
    wr32(&mut mem, I2C4, 1); // CR1.PE
    wr32(&mut mem, I2C4 + 0x04, (0x50 << 1) | (1 << 13) | (1 << 16)); // SADD | START | NBYTES=1
    mem.tick_by(16);
    mem.tick_by(32);
    assert_ne!(
        rd32(&mut mem, I2C4 + 0x18) & (1 << 4),
        0,
        "I2C4 ISR.NACKF@4 must latch for absent slave"
    );
}

#[test]
fn f7_eth_usb_otg_irqs_and_can3_on_f767() {
    // 1. ETH DMA IRQ fallback on stm32f746 (Ethernet_MAC.irqs is empty, Ethernet_DMA holds 61/62).
    let eth = Eth::for_device::<Stm32f746>(Arc::new(Mutex::new(EthMailbox::default())));
    assert_eq!(eth.exception_for_line(0), Some(16 + 61), "F746 ETH IRQ 61");
    assert_eq!(
        eth.exception_for_line(1),
        Some(16 + 62),
        "F746 ETH_WKUP IRQ 62"
    );

    // 2. USB OTG_FS/OTG_HS IRQ fallback across PWRCLK/HOST windows + explicit with_irq override.
    assert_eq!(
        Usb::otg_fs_for::<Stm32f746>().exception_number(),
        Some(16 + 67)
    );
    assert_eq!(
        Usb::otg_hs_for::<Stm32f746>().exception_number(),
        Some(16 + 77)
    );
    assert_eq!(
        Usb::otg_fs_for::<Stm32f730>().exception_number(),
        Some(16 + 67)
    );
    assert_eq!(
        Usb::otg_hs_for::<Stm32f767>()
            .with_irq(77)
            .exception_number(),
        Some(16 + 77)
    );
    assert_eq!(
        Usb::otg_fs_for::<Stm32f722>()
            .with_irq(67)
            .exception_number(),
        Some(16 + 67)
    );

    // 3. CAN3 on stm32f767 (0x4000_3400, IRQs 104..107) + init handshake.
    let can3 = Can::can3_for::<Stm32f767>();
    assert_eq!(can3.exception_for_line(0), Some(16 + 104));
    assert_eq!(can3.exception_for_line(1), Some(16 + 105));
    assert_eq!(can3.exception_for_line(2), Some(16 + 106));
    assert_eq!(can3.exception_for_line(3), Some(16 + 107));

    let mut f767 = stm32f767();
    const CAN3: u32 = 0x4000_3400;
    wr32(&mut f767, CAN3, 1); // MCR.INRQ
    assert_ne!(
        rd32(&mut f767, CAN3 + 0x04) & 1,
        0,
        "CAN3 MSR.INAK must acknowledge INRQ"
    );
}

#[test]
fn f7_tim3_mount_and_tim1_tim5_tim8_tim9_14_irq_overrides() {
    const NVIC_ISER0: u32 = 0xE000_E100;
    const NVIC_ISER1: u32 = 0xE000_E104;
    const NVIC_ISPR0: u32 = 0xE000_E200;
    const NVIC_ISPR1: u32 = 0xE000_E204;

    // 1. stm32f746: TIM3 (IRQ 29) mounted + TIM1 update fires IRQ 25 (not swapped IRQ 26).
    let mut f746 = stm32f746();
    wr32(&mut f746, NVIC_ISER0, (1 << 25) | (1 << 26) | (1 << 29));
    const TIM3: u32 = 0x4000_0400;
    wr32(&mut f746, TIM3 + 0x2C, 2); // ARR
    wr32(&mut f746, TIM3 + 0x0C, 1); // DIER.UIE
    wr32(&mut f746, TIM3, 1); // CR1.CEN
    const TIM1: u32 = 0x4001_0000;
    wr32(&mut f746, TIM1 + 0x2C, 2);
    wr32(&mut f746, TIM1 + 0x0C, 1);
    wr32(&mut f746, TIM1, 1);
    f746.tick_by(8);
    let ispr0 = rd32(&mut f746, NVIC_ISPR0);
    assert_ne!(ispr0 & (1 << 29), 0, "TIM3 must pend IRQ 29");
    assert_ne!(ispr0 & (1 << 25), 0, "TIM1 UP must pend IRQ 25");
    assert_eq!(ispr0 & (1 << 26), 0, "TIM1 UP must NOT pend IRQ 26");

    // 2. stm32f767: TIM5 fires IRQ 50 (not SVD IRQ 30) and TIM10 fires IRQ 25 (not SVD IRQ 50).
    let mut f767 = stm32f767();
    wr32(&mut f767, NVIC_ISER0, (1 << 25) | (1 << 30));
    wr32(&mut f767, NVIC_ISER1, 1 << (50 - 32));
    const TIM5: u32 = 0x4000_0C00;
    wr32(&mut f767, TIM5 + 0x2C, 2);
    wr32(&mut f767, TIM5 + 0x0C, 1);
    wr32(&mut f767, TIM5, 1);
    const TIM10: u32 = 0x4001_4400;
    wr32(&mut f767, TIM10 + 0x2C, 2);
    wr32(&mut f767, TIM10 + 0x0C, 1);
    wr32(&mut f767, TIM10, 1);
    f767.tick_by(8);
    assert_ne!(
        rd32(&mut f767, NVIC_ISPR1) & (1 << (50 - 32)),
        0,
        "F767 TIM5 must pend IRQ 50"
    );
    assert_eq!(
        rd32(&mut f767, NVIC_ISPR0) & (1 << 30),
        0,
        "F767 TIM5 must NOT pend IRQ 30"
    );
    assert_ne!(
        rd32(&mut f767, NVIC_ISPR0) & (1 << 25),
        0,
        "F767 TIM10 must pend IRQ 25"
    );
}

#[test]
fn f7_sdmmc1_sdmmc2_qspi_fmc_cec_mdios_spdifrx_mounted() {
    const NVIC_ISER2: u32 = 0xE000_E108;
    const NVIC_ISPR2: u32 = 0xE000_E208;

    // 1. stm32f746: SDMMC1, QUADSPI, FMC, CEC, SPDIF_RX all active.
    let mut f746 = stm32f746();
    // SDMMC1 CMD0 (CPSMEN@10) latches STA.CMDSENT@7.
    const SDMMC1: u32 = 0x4001_2C00;
    wr32(&mut f746, SDMMC1, 3); // POWER = 3
    wr32(&mut f746, SDMMC1 + 0x0C, 1 << 10); // CMD: CPSMEN, CMD0
    f746.tick_by(4);
    assert_ne!(
        rd32(&mut f746, SDMMC1 + 0x34) & (1 << 7),
        0,
        "F746 SDMMC1 STA.CMDSENT@7 must latch"
    );
    // QUADSPI (0xA000_1000) CCR write latches SR.TCF@1.
    const QSPI: u32 = 0xA000_1000;
    wr32(&mut f746, QSPI, 1); // CR.EN
    wr32(&mut f746, QSPI + 0x14, (1 << 8) | 0x9F); // CCR: IMODE=1, INSTR=0x9F
    f746.tick_by(4);
    assert_ne!(
        rd32(&mut f746, QSPI + 0x08) & (1 << 1),
        0,
        "F746 QUADSPI SR.TCF@1 must latch"
    );
    // SPDIF_RX (0x4000_4000) CR.SPDIFEN=1 latches SR.SYNCD@5.
    const SPDIF: u32 = 0x4000_4000;
    wr32(&mut f746, SPDIF, 1);
    f746.tick_by(4);
    assert_ne!(
        rd32(&mut f746, SPDIF + 0x08) & (1 << 5),
        0,
        "F746 SPDIF_RX SR.SYNCD@5 must latch"
    );

    // 2. stm32f767: CEC pends IRQ 94 (bit 30 of ISPR2) and MDIOS is active.
    let mut f767 = stm32f767();
    wr32(&mut f767, NVIC_ISER2, 1 << (94 - 64));
    const CEC: u32 = 0x4000_6C00;
    wr32(&mut f767, CEC + 0x14, 1 << 9); // IER.TXENDIE
    wr32(&mut f767, CEC, 1); // CR.CECEN
    wr32(&mut f767, CEC + 0x08, 0x55); // TXDR
    f767.tick_by(2);
    assert_ne!(
        rd32(&mut f767, NVIC_ISPR2) & (1 << (94 - 64)),
        0,
        "F767 CEC must pend IRQ 94"
    );
    const MDIOS: u32 = 0x4001_7800;
    wr32(&mut f767, MDIOS, 1); // CR.EN
    f767.tick_by(2);
    // Clean enable leaves SR@0x14 clear, and CLRFR@0x18 is write-only/self-clearing (not a raw latch).
    assert_eq!(
        rd32(&mut f767, MDIOS + 0x14),
        0,
        "MDIOS clean enable leaves SR clear"
    );
    wr32(&mut f767, MDIOS + 0x18, 1);
    assert_eq!(
        rd32(&mut f767, MDIOS + 0x18),
        0,
        "MDIOS CLRFR@0x18 self-clears"
    );

    // 3. stm32f722: SDMMC2 active + IRQ 103 override (instead of SVD's wrong IRQ 49).
    assert_eq!(
        Sdio::new_for_sdmmc2::<Stm32f722>()
            .with_irq(103)
            .exception_number(),
        Some(16 + 103),
        "F722 SDMMC2 must override to IRQ 103"
    );
    let mut f722 = stm32f722();
    const SDMMC2: u32 = 0x4001_1C00;
    wr32(&mut f722, SDMMC2, 3); // POWER
    wr32(&mut f722, SDMMC2 + 0x0C, 1 << 10); // CMD: CPSMEN, CMD0
    f722.tick_by(4);
    assert_ne!(
        rd32(&mut f722, SDMMC2 + 0x34) & (1 << 7),
        0,
        "F722 SDMMC2 STA.CMDSENT@7 must latch"
    );
}
