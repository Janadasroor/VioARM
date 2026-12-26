//! Regression tests for STM32U5 P1 and P2 audit fixes (RM0456).

use std::sync::{Arc, Mutex};
use vioarm_core::board::stm32u575;
use vioarm_core::device::stm32::dma::DmaRequests;
use vioarm_core::device::stm32::gpdma::{Gpdma, GpdmaLliMailbox};
use vioarm_core::device::svd::stm32u575::Stm32u575;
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
fn u5_gpdma1_m2m_block_htf_tcf_misr_and_irq29() {
    let mut mem = stm32u575();
    const GPDMA1: u32 = 0x4002_0000;
    const MISR: u32 = GPDMA1 + 0x0C;
    const C0FCR: u32 = GPDMA1 + 0x5C;
    const C0SR: u32 = GPDMA1 + 0x60;
    const C0CR: u32 = GPDMA1 + 0x64;
    const C0TR1: u32 = GPDMA1 + 0x90;
    const C0TR2: u32 = GPDMA1 + 0x94;
    const C0BR1: u32 = GPDMA1 + 0x98;
    const C0SAR: u32 = GPDMA1 + 0x9C;
    const C0DAR: u32 = GPDMA1 + 0xA0;

    const SRC: u32 = 0x2000_0100;
    const DST: u32 = 0x2000_0200;
    wr32(&mut mem, SRC, 0x1122_3344);
    wr32(&mut mem, SRC + 4, 0x5566_7788);
    wr32(&mut mem, DST, 0);
    wr32(&mut mem, DST + 4, 0);

    // 32-bit SINC + DINC, SWREQ=1, BNDT=8 bytes.
    wr32(&mut mem, C0TR1, 2 | (1 << 3) | (2 << 16) | (1 << 19));
    wr32(&mut mem, C0TR2, 1 << 9); // SWREQ
    wr32(&mut mem, C0BR1, 8);
    wr32(&mut mem, C0SAR, SRC);
    wr32(&mut mem, C0DAR, DST);
    // Enable channel + TCIE (bit 8) + HTIE (bit 9).
    wr32(&mut mem, C0CR, 1 | (1 << 8) | (1 << 9));

    mem.tick_devices(1);

    assert_eq!(rd32(&mut mem, DST), 0x1122_3344);
    assert_eq!(rd32(&mut mem, DST + 4), 0x5566_7788);
    let sr = rd32(&mut mem, C0SR);
    assert_ne!(sr & (1 << 8), 0, "GPDMA1 C0SR.TCF set");
    assert_ne!(sr & (1 << 9), 0, "GPDMA1 C0SR.HTF set");
    assert_ne!(sr & 1, 0, "GPDMA1 C0SR.IDLEF set after completion");
    assert_eq!(rd32(&mut mem, C0CR) & 1, 0, "GPDMA1 C0CR.EN auto-cleared");
    assert_eq!(rd32(&mut mem, MISR) & 1, 1, "GPDMA1 MISR.MIS0 set");

    // W1C clears TCF & HTF and drops MISR.MIS0.
    wr32(&mut mem, C0FCR, (1 << 8) | (1 << 9));
    assert_eq!(rd32(&mut mem, C0SR) & ((1 << 8) | (1 << 9)), 0);
    assert_eq!(rd32(&mut mem, MISR) & 1, 0);

    // Verify IRQ 29 mapping on channel 0.
    let dma = Gpdma::for_device::<Stm32u575>(
        "GPDMA1",
        "gpdma1",
        0,
        DmaRequests::DMAMUX_BUS,
        Arc::new(Mutex::new(Vec::new())),
        Arc::new(Mutex::new(GpdmaLliMailbox::default())),
        Arc::new(Mutex::new(DmaRequests::new())),
    );
    assert_eq!(dma.lines(), 0xFFFF, "GPDMA1 exposes 16 channel IRQ lines");
    assert_eq!(dma.exception_for_line(0), Some(16 + 29));
}

#[test]
fn u5_gpdma1_linked_list_two_node_chain() {
    let mut mem = stm32u575();
    const GPDMA1: u32 = 0x4002_0000;
    const C0LBAR: u32 = GPDMA1 + 0x50;
    const C0SR: u32 = GPDMA1 + 0x60;
    const C0CR: u32 = GPDMA1 + 0x64;
    const C0BR1: u32 = GPDMA1 + 0x98;
    const C0LLR: u32 = GPDMA1 + 0xCC;

    const NODE0: u32 = 0x2000_0400;
    const NODE1: u32 = 0x2000_0440;
    const SRC0: u32 = 0x2000_0500;
    const DST0: u32 = 0x2000_0510;
    const SRC1: u32 = 0x2000_0520;
    const DST1: u32 = 0x2000_0530;

    wr32(&mut mem, SRC0, 0xDEAD_BEEF);
    wr32(&mut mem, SRC1, 0xCAFE_F00D);
    wr32(&mut mem, DST0, 0);
    wr32(&mut mem, DST1, 0);

    let tr1 = 2 | (1 << 3) | (2 << 16) | (1 << 19); // 32-bit SINC+DINC
    let tr2 = 1 << 9; // SWREQ
    let update_all = (1 << 31) | (1 << 30) | (1 << 29) | (1 << 28) | (1 << 27) | (1 << 16);

    // Node 0 -> links to Node 1.
    wr32(&mut mem, NODE0 + 0x00, tr1);
    wr32(&mut mem, NODE0 + 0x04, tr2);
    wr32(&mut mem, NODE0 + 0x08, 4); // BNDT = 4
    wr32(&mut mem, NODE0 + 0x0C, SRC0);
    wr32(&mut mem, NODE0 + 0x10, DST0);
    wr32(&mut mem, NODE0 + 0x14, (NODE1 & 0xFFFC) | update_all);

    // Node 1 -> terminal node (LLR = 0).
    wr32(&mut mem, NODE1 + 0x00, tr1);
    wr32(&mut mem, NODE1 + 0x04, tr2);
    wr32(&mut mem, NODE1 + 0x08, 4); // BNDT = 4
    wr32(&mut mem, NODE1 + 0x0C, SRC1);
    wr32(&mut mem, NODE1 + 0x10, DST1);
    wr32(&mut mem, NODE1 + 0x14, 0);

    wr32(&mut mem, C0LBAR, 0x2000_0000);
    wr32(&mut mem, C0BR1, 0);
    wr32(&mut mem, C0LLR, (NODE0 & 0xFFFC) | update_all);
    wr32(&mut mem, C0CR, 1 | (1 << 8)); // EN | TCIE

    for _ in 0..6 {
        mem.tick_devices(1);
    }

    assert_eq!(rd32(&mut mem, DST0), 0xDEAD_BEEF, "LLI node 0 copied");
    assert_eq!(rd32(&mut mem, DST1), 0xCAFE_F00D, "LLI node 1 copied");
    assert_ne!(rd32(&mut mem, C0SR) & (1 << 8), 0, "LLI chain latched TCF");
    assert_eq!(rd32(&mut mem, C0CR) & 1, 0, "LLI chain halted at null link");
}

#[test]
fn u5_lpdma1_mounted_4ch_m2m_and_irq114() {
    let mut mem = stm32u575();
    const LPDMA1: u32 = 0x4602_5000;
    const MISR: u32 = LPDMA1 + 0x0C;
    const C0CR: u32 = LPDMA1 + 0x64;
    const C0TR1: u32 = LPDMA1 + 0x90;
    const C0TR2: u32 = LPDMA1 + 0x94;
    const C0BR1: u32 = LPDMA1 + 0x98;
    const C0SAR: u32 = LPDMA1 + 0x9C;
    const C0DAR: u32 = LPDMA1 + 0xA0;

    // SRAM4 @ 0x2800_0000 is LPDMA1's native SmartRun memory domain.
    const SRC: u32 = 0x2800_0100;
    const DST: u32 = 0x2800_0120;
    wr32(&mut mem, SRC, 0xA5A5_5A5A);
    wr32(&mut mem, DST, 0);

    wr32(&mut mem, C0TR1, 2 | (1 << 3) | (2 << 16) | (1 << 19));
    wr32(&mut mem, C0TR2, 1 << 9); // SWREQ
    wr32(&mut mem, C0BR1, 4);
    wr32(&mut mem, C0SAR, SRC);
    wr32(&mut mem, C0DAR, DST);
    wr32(&mut mem, C0CR, 1 | (1 << 8));

    mem.tick_devices(1);

    assert_eq!(rd32(&mut mem, DST), 0xA5A5_5A5A, "LPDMA1 copied in SRAM4");
    assert_eq!(rd32(&mut mem, MISR) & 1, 1, "LPDMA1 MISR.MIS0 set");

    let lpdma = Gpdma::for_device::<Stm32u575>(
        "LPDMA1",
        "lpdma1",
        2,
        DmaRequests::DMAMUX2_BUS,
        Arc::new(Mutex::new(Vec::new())),
        Arc::new(Mutex::new(GpdmaLliMailbox::default())),
        Arc::new(Mutex::new(DmaRequests::new())),
    );
    assert_eq!(lpdma.lines(), 0x000F, "LPDMA1 exposes 4 channel IRQ lines");
    assert_eq!(lpdma.exception_for_line(0), Some(16 + 114));
}

#[test]
fn u5_rtc_v3_alrae_gates_alarm_and_misr_reflects_masked_status() {
    let mut mem = stm32u575();
    const RTC: u32 = 0x4600_7800;
    const TR: u32 = RTC + 0x00;
    const CR: u32 = RTC + 0x18;
    const WPR: u32 = RTC + 0x24;
    const ALRMAR: u32 = RTC + 0x40;
    const SR: u32 = RTC + 0x50;
    const MISR: u32 = RTC + 0x54;
    const SCR: u32 = RTC + 0x5C;

    wr32(&mut mem, WPR, 0xCA);
    wr32(&mut mem, WPR, 0x53);

    // Enable ALRAIE (bit 12) WITHOUT ALRAE (bit 8): alarm must NOT fire.
    wr32(&mut mem, CR, 1 << 12);
    wr32(&mut mem, TR, 0);
    wr32(&mut mem, ALRMAR, 3);
    for _ in 0..3 {
        mem.tick_devices(1);
    }
    assert_eq!(rd32(&mut mem, SR) & 1, 0, "ALRAF gated off when ALRAE=0");
    assert_eq!(rd32(&mut mem, MISR) & 1, 0, "MISR.ALRAMF=0 when ALRAF=0");

    // Now set ALRAE (bit 8) | ALRAIE (bit 12): alarm fires at second 3.
    wr32(&mut mem, CR, (1 << 8) | (1 << 12));
    wr32(&mut mem, TR, 0);
    for _ in 0..3 {
        mem.tick_devices(1);
    }
    assert_eq!(rd32(&mut mem, SR) & 1, 1, "ALRAF set when ALRAE=1");
    assert_eq!(
        rd32(&mut mem, MISR) & 1,
        1,
        "MISR.ALRAMF=1 when ALRAF & ALRAIE"
    );

    // Clearing ALRAIE masks MISR while SR.ALRAF remains set.
    wr32(&mut mem, CR, 1 << 8);
    assert_eq!(rd32(&mut mem, SR) & 1, 1, "SR.ALRAF still set");
    assert_eq!(
        rd32(&mut mem, MISR) & 1,
        0,
        "MISR.ALRAMF masked when ALRAIE=0"
    );

    // Re-enable ALRAIE, clear via SCR@0x5C.
    wr32(&mut mem, CR, (1 << 8) | (1 << 12));
    wr32(&mut mem, SCR, 1);
    assert_eq!(rd32(&mut mem, SR) & 1, 0);
    assert_eq!(rd32(&mut mem, MISR) & 1, 0);
}

#[test]
fn u5_lptim1_ok_flags_dierok_arrok_cmp1ok_repok_and_icr_w1c() {
    let mut mem = stm32u575();
    const LPTIM1: u32 = 0x4600_4400;
    const ISR: u32 = LPTIM1 + 0x00;
    const ICR: u32 = LPTIM1 + 0x04;
    const DIER: u32 = LPTIM1 + 0x08;
    const CR: u32 = LPTIM1 + 0x10;
    const CCR1: u32 = LPTIM1 + 0x14;
    const ARR: u32 = LPTIM1 + 0x18;
    const RCR: u32 = LPTIM1 + 0x28;

    const OK_MASK: u32 = (1 << 24) | (1 << 8) | (1 << 4) | (1 << 3);

    // Enable LPTIM1 first (RM0456: *OK flags latch on writes while ENABLE=1).
    wr32(&mut mem, CR, 1);
    wr32(&mut mem, DIER, 1 << 1); // ARRMIE
    wr32(&mut mem, ARR, 100);
    wr32(&mut mem, CCR1, 50);
    wr32(&mut mem, RCR, 3);

    let isr = rd32(&mut mem, ISR);
    assert_ne!(isr & (1 << 24), 0, "LPTIM1 ISR.DIEROK latched");
    assert_ne!(isr & (1 << 4), 0, "LPTIM1 ISR.ARROK latched");
    assert_ne!(isr & (1 << 3), 0, "LPTIM1 ISR.CMP1OK latched");
    assert_ne!(isr & (1 << 8), 0, "LPTIM1 ISR.REPOK latched");

    // Clear all four *OK flags via ICR W1C.
    wr32(&mut mem, ICR, OK_MASK);
    assert_eq!(
        rd32(&mut mem, ISR) & OK_MASK,
        0,
        "ICR cleared all *OK flags"
    );
}

#[test]
fn u5_spi1_v3_cstart_tsize_countdown_and_32bit_transfer() {
    let mut mem = stm32u575();
    const SPI1: u32 = 0x4001_3000;
    const CR1: u32 = SPI1 + 0x00;
    const CR2: u32 = SPI1 + 0x04;
    const CFG1: u32 = SPI1 + 0x08;
    const CFG2: u32 = SPI1 + 0x0C;
    const SR: u32 = SPI1 + 0x14;
    const TXDR: u32 = SPI1 + 0x20;
    const RXDR: u32 = SPI1 + 0x30;

    // Stage 32-bit MISO response 0xCAFE_BABE.
    for d in mem.devices_mut() {
        if d.name() == "spi1" {
            d.drive_inputs(0xCAFE_BABE);
        }
    }

    // 32-bit frames (DSIZE=31), MASTER, TSIZE=2.
    wr32(&mut mem, CFG1, 31);
    wr32(&mut mem, CFG2, 1 << 22);
    wr32(&mut mem, CR2, 2);
    wr32(&mut mem, CR1, 1); // SPE=1, CSTART=0

    // Pre-load frame 1 into TXDR before CSTART, then assert CSTART.
    wr32(&mut mem, TXDR, 0x1122_3344);
    wr32(&mut mem, CR1, 1 | (1 << 9)); // SPE | CSTART
    assert_eq!(
        rd32(&mut mem, SR) >> 16,
        2,
        "SR.CTSIZE loaded from CR2.TSIZE"
    );

    // Complete frame 1 (32 bits * 2 cycles = 64 cycles).
    mem.tick_devices(64);
    let sr1 = rd32(&mut mem, SR);
    assert_ne!(sr1 & (1 << 0), 0, "SR.RXP set after frame 1");
    assert_eq!(sr1 & (1 << 3), 0, "SR.EOT stays 0 until final TSIZE frame");
    assert_eq!(sr1 >> 16, 1, "SR.CTSIZE decremented to 1");
    assert_ne!(
        rd32(&mut mem, CR1) & (1 << 9),
        0,
        "CSTART stays 1 mid-transfer"
    );
    assert_eq!(rd32(&mut mem, RXDR), 0xCAFE_BABE, "32-bit RXDR readback");

    // Frame 2 completes the TSIZE=2 transaction.
    wr32(&mut mem, TXDR, 0x5566_7788);
    mem.tick_devices(64);
    let sr2 = rd32(&mut mem, SR);
    assert_ne!(sr2 & (1 << 3), 0, "SR.EOT set after frame 2");
    assert_ne!(sr2 & (1 << 12), 0, "SR.TXC set after frame 2");
    assert_eq!(sr2 >> 16, 0, "SR.CTSIZE reached 0");
    assert_eq!(
        rd32(&mut mem, CR1) & (1 << 9),
        0,
        "CSTART auto-cleared on EOT"
    );

    let mut mosi = Vec::new();
    for d in mem.devices_mut() {
        if d.name() == "spi1" {
            mosi = d.drain_output();
        }
    }
    assert_eq!(
        mosi,
        vec![0x44, 0x33, 0x22, 0x11, 0x88, 0x77, 0x66, 0x55],
        "SPI1 v3 drained both 32-bit MOSI frames little-endian"
    );
}

#[test]
fn u5_wwdg_3bit_wdgtb_supports_div64_and_div128() {
    let mut mem = stm32u575();
    const WWDG: u32 = 0x4000_2C00;
    const CR: u32 = WWDG + 0x00;
    const CFR: u32 = WWDG + 0x04;
    const SR: u32 = WWDG + 0x08;

    // WDGTB = 7 (/128) at bits 13:11, W = 0x7F.
    wr32(&mut mem, CFR, (7 << 11) | 0x7F);
    // Enable WWDG with T = 0x41 (1 tick to 0x40 -> EWIF).
    wr32(&mut mem, CR, 0x80 | 0x41);

    // 4096 * 64 cycles is half of /128 (would have expired under 2-bit /8 mask).
    mem.tick_devices(4096 * 64);
    assert_eq!(
        rd32(&mut mem, SR) & 1,
        0,
        "WWDG WDGTB=7 (/128) must not fire at 4096*64 cycles"
    );

    // Completing the remaining 4096 * 64 cycles reaches 4096 * 128 -> EWIF=1.
    mem.tick_devices(4096 * 64);
    assert_eq!(
        rd32(&mut mem, SR) & 1,
        1,
        "WWDG WDGTB=7 (/128) fires EWIF at 4096*128 cycles"
    );
}
