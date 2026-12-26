//! Regression tests for STM32F2 P0 audit fixes (RM0033):
//! - `DBGMCU` (`DBG@0xE004_2000`, `IDCODE = 0x1000_6411`) & `SYSCFG_CMPCR@0x20` (`CMP_PD@0 -> READY@8`)
//! - RM0033 Table 20/21 DMA1/DMA2 `f4_slot(stream, ch)` routing (`USART1_TX` DMA2 S7 Ch4)
//! - `TIM3` mount (IRQ 29) and `TIM1`/`TIM8`/`TIM9..14` IRQ overrides across `stm32f207` & `stm32f217`
//! - `RNG` (IRQ 80), `CRYP` (AES-ECB on `stm32f217`), and `HASH` F2 (`ALGO@7:1`, `HR0..4@0x0C..0x1C` SHA-1).

use vioarm_core::board::{stm32f207, stm32f217, BoardMemory};
use vioarm_core::mem::bus::{Bus, PeripheralBus};

fn r32(m: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = m.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

fn w32(m: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        m.write(addr + i as u32, *b).unwrap();
    }
}

fn drain(m: &mut BoardMemory, name: &str) -> Vec<u8> {
    m.devices_mut()
        .iter_mut()
        .find(|d| d.name() == name)
        .unwrap_or_else(|| panic!("device {name} not mounted"))
        .drain_output()
}

#[test]
fn f2_dbgmcu_and_syscfg_cmpcr_ready() {
    for mut mem in [stm32f207(), stm32f217()] {
        // DBGMCU_IDCODE @ 0xE004_2000 -> DEV_ID = 0x411 (0x1000_6411).
        assert_eq!(r32(&mut mem, 0xE004_2000) & 0xFFF, 0x411);
        // SYSCFG_CMPCR @ 0x4001_3820: CMP_PD@0 -> READY@8.
        const CMPCR: u32 = 0x4001_3820;
        assert_eq!(r32(&mut mem, CMPCR) & (1 << 8), 0);
        w32(&mut mem, CMPCR, 1);
        assert_ne!(r32(&mut mem, CMPCR) & (1 << 8), 0, "CMPCR.READY@8");
        w32(&mut mem, CMPCR, 0);
        assert_eq!(r32(&mut mem, CMPCR) & (1 << 8), 0);
    }
}

#[test]
fn f2_dma2_usart1_tx_f4_slot_tim3_and_timer_irqs() {
    let mut mem = stm32f207();
    const SRC: u32 = 0x2000_0100;
    for (i, &b) in b"F2!".iter().enumerate() {
        mem.write(SRC + i as u32, b).unwrap();
    }

    // USART1 @ 0x4001_1000: CR3.DMAT@7, CR1.UE@13 | TE@3.
    const USART1: u32 = 0x4001_1000;
    w32(&mut mem, USART1 + 0x14, 1 << 7); // CR3.DMAT
    w32(&mut mem, USART1 + 0x0C, (1 << 13) | (1 << 3)); // CR1.UE | TE

    // DMA2 Stream 7 @ 0x4002_64B8: CHSEL=4 (USART1_TX), DIR=1 (M2P), MINC@10, EN@0.
    const DMA2: u32 = 0x4002_6400;
    const S7: u32 = DMA2 + 0x10 + 7 * 0x18;
    w32(&mut mem, S7 + 0x04, 3); // NDTR
    w32(&mut mem, S7 + 0x08, USART1 + 0x04); // PAR = USART1_DR
    w32(&mut mem, S7 + 0x0C, SRC); // M0AR
    w32(&mut mem, S7 + 0x00, (4 << 25) | (1 << 10) | (1 << 6) | 1);

    for _ in 0..10 {
        mem.tick_by(1);
    }
    assert_ne!(
        r32(&mut mem, DMA2 + 0x04) & (1 << 27),
        0,
        "DMA2 HISR.TCIF7@27"
    );
    assert_eq!(drain(&mut mem, "usart1"), b"F2!");

    // TIM3 @ 0x4000_0400 (IRQ 29 -> exception 45).
    w32(&mut mem, 0xE000_E100, 1 << 29);
    const TIM3: u32 = 0x4000_0400;
    w32(&mut mem, TIM3 + 0x2C, 5); // ARR
    w32(&mut mem, TIM3 + 0x0C, 1); // DIER.UIE
    w32(&mut mem, TIM3 + 0x00, 1); // CR1.CEN
    mem.tick_by(10);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 29));

    // TIM1 UP (IRQ 25) and TIM8 UP (IRQ 44) and TIM14 (IRQ 45) across both F207 & F217.
    for mut m in [stm32f207(), stm32f217()] {
        // Enable IRQ 25 (ISER0 bit 25), IRQ 44 (ISER1 bit 12), IRQ 45 (ISER1 bit 13).
        w32(&mut m, 0xE000_E100, 1 << 25);
        const TIM1: u32 = 0x4001_0000;
        w32(&mut m, TIM1 + 0x2C, 3);
        w32(&mut m, TIM1 + 0x0C, 1);
        w32(&mut m, TIM1 + 0x00, 1);
        m.tick_by(8);
        assert_eq!(
            m.next_exception(false, false, 0, 0),
            Some(16 + 25),
            "TIM1 UP must fire IRQ 25"
        );
    }
    for mut m in [stm32f207(), stm32f217()] {
        w32(&mut m, 0xE000_E104, 1 << (44 - 32));
        const TIM8: u32 = 0x4001_0400;
        w32(&mut m, TIM8 + 0x2C, 3);
        w32(&mut m, TIM8 + 0x0C, 1);
        w32(&mut m, TIM8 + 0x00, 1);
        m.tick_by(8);
        assert_eq!(
            m.next_exception(false, false, 0, 0),
            Some(16 + 44),
            "TIM8 UP must fire IRQ 44"
        );
    }
    for mut m in [stm32f207(), stm32f217()] {
        w32(&mut m, 0xE000_E104, 1 << (45 - 32));
        const TIM14: u32 = 0x4000_2000;
        w32(&mut m, TIM14 + 0x2C, 3);
        w32(&mut m, TIM14 + 0x0C, 1);
        w32(&mut m, TIM14 + 0x00, 1);
        m.tick_by(8);
        assert_eq!(
            m.next_exception(false, false, 0, 0),
            Some(16 + 45),
            "TIM14 must fire IRQ 45"
        );
    }
}

#[test]
fn f2_rng_irq80_cryp_and_hash_sha1() {
    // RNG @ 0x5006_0800 with IRQ 80 on both F207 & F217.
    for mut mem in [stm32f207(), stm32f217()] {
        w32(&mut mem, 0xE000_E108, 1 << (80 - 64)); // ISER2 bit 16 = IRQ 80
        const RNG: u32 = 0x5006_0800;
        w32(&mut mem, RNG + 0x00, (1 << 2) | (1 << 3)); // RNGEN | IE
        mem.tick_by(2);
        assert_ne!(r32(&mut mem, RNG + 0x04) & 1, 0, "RNG SR.DRDY@0");
        assert_eq!(
            mem.next_exception(false, false, 0, 0),
            Some(16 + 80),
            "RNG must raise IRQ 80"
        );
        assert_ne!(r32(&mut mem, RNG + 0x08), 0);
    }

    // CRYP @ 0x5006_0000 and HASH @ 0x5006_0400 on stm32f217.
    let mut mem = stm32f217();
    const CRYP: u32 = 0x5006_0000;
    // AES-ECB encrypt (ALGOMODE=4 << 3 | CRYPEN@15) with all-zero 128-bit key & plaintext.
    w32(&mut mem, CRYP + 0x00, (4 << 3) | (1 << 15));
    for _ in 0..4 {
        w32(&mut mem, CRYP + 0x08, 0);
    }
    for _ in 0..4 {
        mem.tick_by(32);
    }
    assert_ne!(r32(&mut mem, CRYP + 0x04) & (1 << 2), 0, "CRYP SR.OFNE@2");
    // AES-128-ECB(0, 0) = 66e94bd4 ef8a2c3b 884cfa59 ca342b2e.
    assert_eq!(r32(&mut mem, CRYP + 0x0C), 0x66e9_4bd4);

    // HASH @ 0x5006_0400: SHA-1("abc") = a9993e36 4706816a ba3e2571 7850c26c 9cd0d89d.
    const HASH: u32 = 0x5006_0400;
    w32(&mut mem, HASH + 0x00, (2 << 4) | (1 << 2)); // ALGO=0 (SHA-1) | DATATYPE=2 | INIT@2
    w32(&mut mem, HASH + 0x04, u32::from_le_bytes(*b"abc\0"));
    w32(&mut mem, HASH + 0x08, 24 | (1 << 8)); // NBLW=24 | DCAL@8
    assert_ne!(r32(&mut mem, HASH + 0x24) & (1 << 1), 0, "HASH SR.DCIS@1");
    assert_eq!(r32(&mut mem, HASH + 0x0C), 0xa999_3e36);
    assert_eq!(r32(&mut mem, HASH + 0x10), 0x4706_816a);
    assert_eq!(r32(&mut mem, HASH + 0x14), 0xba3e_2571);
    assert_eq!(r32(&mut mem, HASH + 0x18), 0x7850_c26c);
    assert_eq!(r32(&mut mem, HASH + 0x1C), 0x9cd0_d89d);
}
