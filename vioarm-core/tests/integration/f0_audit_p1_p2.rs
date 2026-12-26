//! Regression tests for STM32F0 P1 and P2 audit fixes (RM0091).

use vioarm_core::board::{stm32f072, stm32f091};
use vioarm_core::device::stm32::adc::Adc;
use vioarm_core::device::stm32::cec::Cec;
use vioarm_core::device::stm32::crs::Crs;
use vioarm_core::device::svd::stm32f072::Stm32f072;
use vioarm_core::device::{InterruptSource, Peripheral};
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

fn pwr32(dev: &mut impl Peripheral, off: u32, val: u32) {
    let base = dev.ranges()[0].base;
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        dev.write(base + off + i as u32, *b).unwrap();
    }
}

fn prd32(dev: &mut impl Peripheral, off: u32) -> u32 {
    let base = dev.ranges()[0].base;
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = dev.read(base + off + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

#[test]
fn f0_comp1_comp2_csr_out_isolation_and_analog_bus() {
    const COMP_CSR: u32 = 0x4001_001C;
    const DAC_BASE: u32 = 0x4000_7400;
    const DAC_CR: u32 = DAC_BASE;
    const DAC_DHR12R1: u32 = DAC_BASE + 0x08;
    const CSR_EN1: u32 = 1 << 0;
    const CSR_OUT1: u32 = 1 << 14;
    const CSR_EN2: u32 = 1 << 16;
    const CSR_OUT2: u32 = 1 << 30;

    for mut mem in [stm32f072(), stm32f091()] {
        // Legacy path (bus not yet driven): enabling COMP1 must set only OUT1@14, never OUT2@30.
        wr32(&mut mem, COMP_CSR, CSR_EN1);
        mem.tick_by(1);
        let csr = rd32(&mut mem, COMP_CSR);
        assert_ne!(csr & CSR_OUT1, 0, "COMP1OUT@14 should assert");
        assert_eq!(
            csr & CSR_OUT2,
            0,
            "COMP2OUT@30 must stay clear when COMP2 is disabled"
        );

        // Enabling only COMP2 must set only OUT2@30, never OUT1@14.
        wr32(&mut mem, COMP_CSR, CSR_EN2);
        mem.tick_by(1);
        let csr = rd32(&mut mem, COMP_CSR);
        assert_eq!(
            csr & CSR_OUT1,
            0,
            "COMP1OUT@14 must stay clear when COMP1 is disabled"
        );
        assert_ne!(csr & CSR_OUT2, 0, "COMP2OUT@30 should assert");

        // Analog bus path: DAC CH1 drives COMP1 via shared analog bus while COMP2 stays disabled.
        wr32(&mut mem, COMP_CSR, CSR_EN1);
        wr32(&mut mem, DAC_CR, 1); // EN1
        wr32(&mut mem, DAC_DHR12R1, 3000); // ~2417 mV > VDDA/2
        mem.tick_by(1);
        let csr_hi = rd32(&mut mem, COMP_CSR);
        assert_ne!(csr_hi & CSR_OUT1, 0, "DAC high drives COMP1OUT high");
        assert_eq!(
            csr_hi & CSR_OUT2,
            0,
            "COMP2OUT stays 0 on analog bus when COMP2 is disabled"
        );

        wr32(&mut mem, DAC_DHR12R1, 1000); // ~805 mV < VDDA/2
        mem.tick_by(1);
        let csr_lo = rd32(&mut mem, COMP_CSR);
        assert_eq!(csr_lo & CSR_OUT1, 0, "DAC low drives COMP1OUT low");
        assert_eq!(csr_lo & CSR_OUT2, 0);
    }
}

#[test]
fn f0_adc_scandir_watchdog_dr_ovr_and_ovrmod() {
    const ISR: u32 = 0x00;
    const CR: u32 = 0x08;
    const CFGR1: u32 = 0x0C;
    const TR: u32 = 0x20;
    const CHSELR: u32 = 0x28;
    const DR: u32 = 0x40;

    let mut adc = Adc::new_for::<Stm32f072>();
    adc.drive_inputs(((1 + 1) << 16) | 0x111);
    adc.drive_inputs(((5 + 1) << 16) | 0x555);

    // Enable ADC (ADEN@0) and select CH1 + CH5.
    pwr32(&mut adc, CR, 1);
    pwr32(&mut adc, CHSELR, (1 << 1) | (1 << 5));
    // Clear ADRDY@0 so we can verify watchdog sets AWD@7, not ADRDY@0.
    pwr32(&mut adc, ISR, 1);
    assert_eq!(prd32(&mut adc, ISR) & 1, 0);

    // 1. SCANDIR=0 (upward): CH1 (0x111) then CH5 (0x555), with TR watchdog on CH5 (LT=0x100, HT=0x400).
    // CFGR1: AWDEN@23 | AWDSGL@22 | AWDCH=5 (@26) | OVRMOD=0 (@12) | SCANDIR=0 (@2).
    pwr32(&mut adc, TR, (0x0400 << 16) | 0x0100);
    pwr32(&mut adc, CFGR1, (1 << 23) | (1 << 22) | (5 << 26));
    pwr32(&mut adc, CR, 1 | (1 << 2)); // ADEN | ADSTART
    adc.tick(14);
    assert_eq!(
        prd32(&mut adc, DR),
        0x111,
        "upward scan first sample is CH1"
    );
    assert_eq!(
        prd32(&mut adc, ISR) & (1 << 7),
        0,
        "CH1 is not watched and is in-range"
    );
    adc.tick(14);
    assert_eq!(
        prd32(&mut adc, DR),
        0x555,
        "upward scan second sample is CH5"
    );
    let isr = prd32(&mut adc, ISR);
    assert_ne!(isr & (1 << 7), 0, "F0 TR watchdog must set ISR.AWD@7");
    assert_eq!(isr & 1, 0, "watchdog must not set ADRDY@0");
    pwr32(&mut adc, ISR, 0x07FF); // W1C all flags

    // 2. SCANDIR=1 (downward): CH5 (0x555) first, then CH1 (0x111).
    // Leave DR unread between conversions with OVRMOD=0: DR must preserve 0x555 and latch OVR@4.
    pwr32(&mut adc, CFGR1, 1 << 2); // SCANDIR=1, OVRMOD=0
    pwr32(&mut adc, CR, 1 | (1 << 2));
    adc.tick(14); // CH5 lands -> DR = 0x555, EOC@2 set
    adc.tick(14); // CH1 lands while EOC still set -> OVR@4 set, DR preserved (OVRMOD=0)
    let isr_ovr = prd32(&mut adc, ISR);
    assert_ne!(isr_ovr & (1 << 2), 0, "EOC set");
    assert_ne!(isr_ovr & (1 << 4), 0, "OVR@4 set on overrun");
    assert_eq!(
        prd32(&mut adc, DR),
        0x555,
        "SCANDIR=1 starts at CH5 and OVRMOD=0 preserves DR on overrun"
    );
    // Reading DR clears EOC@2 but MUST preserve OVR@4 (W1C only).
    let isr_after_dr = prd32(&mut adc, ISR);
    assert_eq!(isr_after_dr & (1 << 2), 0, "DR read clears EOC@2");
    assert_ne!(
        isr_after_dr & (1 << 4),
        0,
        "DR read must preserve F0 ISR.OVR@4"
    );
    pwr32(&mut adc, ISR, 1 << 4);
    assert_eq!(prd32(&mut adc, ISR) & (1 << 4), 0, "W1C clears OVR@4");

    // 3. OVRMOD=1: overrun overwrites DR with the latest conversion (CH1 = 0x111).
    pwr32(&mut adc, CFGR1, (1 << 2) | (1 << 12)); // SCANDIR=1, OVRMOD=1
    pwr32(&mut adc, CR, 1 | (1 << 2));
    adc.tick(14); // CH5 lands -> DR = 0x555
    adc.tick(14); // CH1 lands -> OVR@4 set, DR overwritten with 0x111
    assert_ne!(prd32(&mut adc, ISR) & (1 << 4), 0, "OVR@4 still sets");
    assert_eq!(
        prd32(&mut adc, DR),
        0x111,
        "OVRMOD=1 overwrites DR on overrun"
    );
}

#[test]
fn f0_dac_dma1_ch3_crs_syncokie_and_cec_w1c_ier() {
    // 1. DAC CH1 -> DMA1 Ch3 on stm32f072 (RM0091 Table 31).
    const RAM_SRC: u32 = 0x2000_0200;
    const DAC_BASE: u32 = 0x4000_7400;
    const DAC_CR: u32 = DAC_BASE;
    const DAC_SWTRIGR: u32 = DAC_BASE + 0x04;
    const DAC_DHR12R1: u32 = DAC_BASE + 0x08;
    const DAC_DOR1: u32 = DAC_BASE + 0x2C;
    const DMA1_CH3_CCR: u32 = 0x4002_0000 + 0x08 + 20 * 2;
    const DMA1_CH3_CNDTR: u32 = DMA1_CH3_CCR + 4;
    const DMA1_CH3_CPAR: u32 = DMA1_CH3_CCR + 8;
    const DMA1_CH3_CMAR: u32 = DMA1_CH3_CCR + 12;

    let mut mem = stm32f072();
    wr32(&mut mem, RAM_SRC, 0x0ABC);
    wr32(&mut mem, DMA1_CH3_CPAR, DAC_DHR12R1);
    wr32(&mut mem, DMA1_CH3_CMAR, RAM_SRC);
    wr32(&mut mem, DMA1_CH3_CNDTR, 1);
    // EN@0 | DIR(M2P)@4 | PSIZE=32b (2<<8) | MSIZE=32b (2<<10)
    wr32(&mut mem, DMA1_CH3_CCR, 1 | (1 << 4) | (2 << 8) | (2 << 10));
    // DAC EN1@0 | TEN1@2 | TSEL1=7 (SWTRIG, 7<<3) | DMAEN1@12
    wr32(&mut mem, DAC_CR, 1 | (1 << 2) | (7 << 3) | (1 << 12));
    wr32(&mut mem, DAC_SWTRIGR, 1);
    mem.tick_by(4);
    assert_eq!(
        rd32(&mut mem, DMA1_CH3_CNDTR),
        0,
        "DAC_CH1 must trigger DMA1 Ch3"
    );
    assert_eq!(rd32(&mut mem, DAC_DOR1), 0x0ABC, "DMA1 Ch3 loaded DAC DOR1");

    // 2. CRS pending() gated on CR.SYNCOKIE@0 (not CR.CEN@5).
    let mut crs = Crs::new_for::<Stm32f072>();
    // CEN@5 | AUTOTRIMEN@6 without SYNCOKIE@0
    pwr32(&mut crs, 0x00, (1 << 5) | (1 << 6));
    crs.tick(1);
    assert_ne!(prd32(&mut crs, 0x08) & 1, 0, "SYNCOKF latches");
    assert_eq!(
        crs.pending(),
        0,
        "CRS IRQ must stay masked when SYNCOKIE@0 is clear"
    );
    pwr32(&mut crs, 0x00, (1 << 0) | (1 << 5) | (1 << 6));
    assert_eq!(crs.pending(), 1, "CRS IRQ asserts once SYNCOKIE@0 is set");

    // 3. CEC full W1C (including TXBR@8) + full IER masking.
    let mut cec = Cec::new_for::<Stm32f072>();
    pwr32(&mut cec, 0x14, 1 << 8); // IER = TXBRIE@8 only
    pwr32(&mut cec, 0x00, 1); // CR.CECEN
    pwr32(&mut cec, 0x08, 0x42); // TXDR
    cec.tick(1);
    let isr = prd32(&mut cec, 0x10);
    assert_ne!(isr & (1 << 8), 0, "TXBR@8 set");
    assert_ne!(isr & (1 << 9), 0, "TXEND@9 set");
    assert_eq!(cec.pending(), 1, "TXBRIE@8 gates pending() on TXBR@8");
    // W1C clears TXBR@8 without touching TXEND@9, dropping pending() to 0.
    pwr32(&mut cec, 0x10, 1 << 8);
    assert_eq!(prd32(&mut cec, 0x10) & (1 << 8), 0, "W1C clears TXBR@8");
    assert_ne!(prd32(&mut cec, 0x10) & (1 << 9), 0, "TXEND@9 preserved");
    assert_eq!(cec.pending(), 0, "pending() clears once TXBR@8 is cleared");
    pwr32(&mut cec, 0x10, 1 << 9);
    assert_eq!(prd32(&mut cec, 0x10) & (1 << 9), 0, "W1C clears TXEND@9");
}
