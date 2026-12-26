//! Regression tests for STM32H5 P1 and P2 audit fixes:
//! - `COMP` on `stm32h503` using H7/H5 `COMP_SR`/`COMP_ICFR`/`COMP_CFGR1` layout + `OPAMP1` mount
//! - `ADC1`/`ADC`/`ADC2`/`ADCC` + `ADC_CFGR` (`ALIGN@15`) + `DAC` + GPDMA wiring
//! - `SBS_CCCSR@0x110` (`EN1->RDY1`, `EN2->RDY2`), `ICACHE`/`DCACHE` (`BUSYF=0`, `CACHEINV`/`STARTCMD`, `FCR`), `CRS`
//! - `RNG` `RNG_*` prefix (`CED@5`), `HASH` H5 SHA-256 (`ALGO@17:4`, `HR0@0x310`), and `stm32h533` `AES`/`SAES`/`OTFDEC`.

use vioarm_core::board::{stm32h503, stm32h533, stm32h563};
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

#[test]
fn h503_comp_cfgr1_layout_and_opamp1_mount() {
    let mut mem = stm32h503();
    // COMP @ 0x4000_4000: COMP_SR@0x00, COMP_ICFR@0x04, COMP_CFGR1@0x0C.
    const COMP: u32 = 0x4000_4000;
    w32(&mut mem, COMP + 0x0C, 1); // COMP_CFGR1.EN@0
    mem.tick_by(2);
    let sr = r32(&mut mem, COMP);
    assert_ne!(sr & 1, 0, "COMP_SR.C1VAL@0 must assert when enabled");
    assert_ne!(sr & (1 << 16), 0, "COMP_SR.C1IF@16 must assert on edge");
    w32(&mut mem, COMP + 0x04, 1 << 16); // COMP_ICFR.CC1IF@16
    assert_eq!(r32(&mut mem, COMP) & (1 << 16), 0, "C1IF cleared by ICFR");

    // OPAMP1 @ 0x4000_3400 is mounted as a live Opamp driver (not a NoBehavior latch).
    assert!(
        mem.devices().iter().any(|d| d.name() == "opamp"),
        "stm32h503 must mount OPAMP1"
    );
}

#[test]
fn h5_adc1_adc2_adcc_cfgr_align_and_dac_mount() {
    // Test unnumbered "ADC" on stm32h503 and "ADC1"/"ADC2"/"ADCC"/"DAC" on stm32h563.
    for mut mem in [stm32h503(), stm32h563()] {
        const ADC1: u32 = 0x4202_8000;
        // Exit DEEPPWD@29, enable ADVREGEN@28, run ADCAL@31.
        w32(&mut mem, ADC1 + 0x08, 1 << 28);
        w32(&mut mem, ADC1 + 0x08, (1 << 28) | (1 << 31));
        assert_eq!(r32(&mut mem, ADC1 + 0x08) & (1 << 31), 0, "ADCAL clears");
        // Enable ADEN@0 -> ISR.ADRDY@0 sets.
        w32(&mut mem, ADC1 + 0x08, (1 << 28) | 1);
        assert_ne!(r32(&mut mem, ADC1) & 1, 0, "ISR.ADRDY@0 must assert");
        // Left-align via ADC_CFGR@0x0C ALIGN@15, start conversion via ADSTART@2.
        w32(&mut mem, ADC1 + 0x0C, 1 << 15);
        w32(&mut mem, ADC1 + 0x08, (1 << 28) | 1 | (1 << 2));
        mem.tick_by(64);
        assert_ne!(r32(&mut mem, ADC1) & (1 << 2), 0, "ISR.EOC@2");
        let dr = r32(&mut mem, ADC1 + 0x40);
        // 12-bit left-aligned result has low 4 bits zero.
        assert_eq!(dr & 0xF, 0, "ADC_CFGR.ALIGN@15 must left-align DR");
    }

    // stm32h563: ADC2 @ 0x4202_8100, ADCC @ 0x4202_8300, DAC @ 0x4202_8400.
    let mut mem = stm32h563();
    assert!(mem.devices().iter().any(|d| d.name() == "adc2"));
    assert!(mem.devices().iter().any(|d| d.name() == "adcc"));
    const ADC2: u32 = 0x4202_8100;
    w32(&mut mem, ADC2 + 0x08, (1 << 28) | 1);
    assert_ne!(r32(&mut mem, ADC2) & 1, 0, "ADC2 ISR.ADRDY@0");

    const DAC: u32 = 0x4202_8400;
    w32(&mut mem, DAC + 0x00, 1); // CR.EN1@0
    w32(&mut mem, DAC + 0x08, 0x0ABC); // DHR12R1
    mem.tick_by(2);
    assert_eq!(r32(&mut mem, DAC + 0x2C) & 0xFFF, 0x0ABC, "DAC DOR1");
}

#[test]
fn h5_sbs_cccsr_ready_icache_dcache_and_crs() {
    let mut mem = stm32h563();

    // SBS_CCCSR @ 0x4400_0510: EN1@0 -> RDY1@8, EN2@2 -> RDY2@9.
    const SBS_CCCSR: u32 = 0x4400_0510;
    w32(&mut mem, SBS_CCCSR, (1 << 0) | (1 << 2));
    let v = r32(&mut mem, SBS_CCCSR);
    assert_ne!(v & (1 << 8), 0, "SBS_CCCSR.RDY1@8");
    assert_ne!(v & (1 << 9), 0, "SBS_CCCSR.RDY2@9");
    w32(&mut mem, SBS_CCCSR, 1 << 2);
    assert_eq!(r32(&mut mem, SBS_CCCSR) & (1 << 8), 0, "RDY1 clears");

    // ICACHE @ 0x4003_0400: SR.BUSYF@0 idle = 0, CACHEINV@1 -> BSYENDF@1, FCR clears.
    const ICACHE: u32 = 0x4003_0400;
    assert_eq!(r32(&mut mem, ICACHE + 0x04) & 1, 0, "ICACHE BUSYF idle");
    w32(&mut mem, ICACHE + 0x00, 1 << 1); // CACHEINV
    assert_eq!(r32(&mut mem, ICACHE + 0x00) & (1 << 1), 0);
    assert_ne!(r32(&mut mem, ICACHE + 0x04) & (1 << 1), 0, "BSYENDF");
    w32(&mut mem, ICACHE + 0x0C, 1 << 1); // FCR.CBSYENDF
    assert_eq!(r32(&mut mem, ICACHE + 0x04) & (1 << 1), 0);

    // DCACHE @ 0x4003_1400: STARTCMD@11 -> CMDENDF@4, FCR.CCMDENDF@4 clears.
    const DCACHE: u32 = 0x4003_1400;
    assert_eq!(r32(&mut mem, DCACHE + 0x04) & 1, 0, "DCACHE BUSYF idle");
    w32(&mut mem, DCACHE + 0x00, 1 << 11); // STARTCMD
    assert_ne!(r32(&mut mem, DCACHE + 0x04) & (1 << 4), 0, "CMDENDF");
    w32(&mut mem, DCACHE + 0x0C, 1 << 4); // FCR.CCMDENDF
    assert_eq!(r32(&mut mem, DCACHE + 0x04) & (1 << 4), 0);

    // CRS @ 0x4000_6000: CEN@5 latches SYNCOKF@0.
    const CRS: u32 = 0x4000_6000;
    w32(&mut mem, CRS + 0x00, (1 << 5) | (1 << 6));
    mem.tick_by(2);
    assert_ne!(r32(&mut mem, CRS + 0x08) & 1, 0, "CRS ISR.SYNCOKF@0");
}

#[test]
fn h5_rng_hash_sha256_and_h533_aes_saes_otfdec() {
    // RNG & HASH SHA-256 on stm32h563.
    {
        let mut mem = stm32h563();
        const RNG: u32 = 0x420C_0800;
        w32(&mut mem, RNG + 0x00, (1 << 2) | (1 << 5)); // RNGEN | CED
        mem.tick_by(2);
        assert_ne!(r32(&mut mem, RNG + 0x04) & 1, 0, "RNG_SR.DRDY@0");
        assert_ne!(r32(&mut mem, RNG + 0x08), 0, "RNG_DR non-zero");

        // HASH @ 0x420C_0400: SHA-256("abc") = ba7816bf 8f01cfea ...
        const HASH: u32 = 0x420C_0400;
        // ALGO=3 (SHA-256) << 17 | DATATYPE=2 (8-bit) << 4 | INIT@2.
        w32(&mut mem, HASH + 0x00, (3 << 17) | (2 << 4) | (1 << 2));
        w32(&mut mem, HASH + 0x04, u32::from_le_bytes(*b"abc\0"));
        w32(&mut mem, HASH + 0x08, 24 | (1 << 8)); // NBLW=24 bits | DCAL@8
        assert_ne!(r32(&mut mem, HASH + 0x24) & (1 << 1), 0, "HASH_SR.DCIS@1");
        assert_eq!(r32(&mut mem, HASH + 0x310), 0xba78_16bf);
        assert_eq!(r32(&mut mem, HASH + 0x314), 0x8f01_cfea);
    }

    // stm32h533: AES @ 0x420C_0000, SAES @ 0x420C_0C00, OTFDEC @ 0x4600_5000 mounted.
    {
        let mut mem = stm32h533();
        for base in [0x420C_0000u32, 0x420C_0C00] {
            // Enable AES/SAES ECB encrypt with all-zero 128-bit key and plaintext.
            w32(&mut mem, base + 0x00, 1); // CR.EN@0
            for _ in 0..4 {
                w32(&mut mem, base + 0x08, 0); // DINR
            }
            assert_ne!(r32(&mut mem, base + 0x04) & 1, 0, "AES/SAES SR.CCF@0");
        }
        assert!(mem.devices().iter().any(|d| d.name() == "otfdec"));
    }
}
