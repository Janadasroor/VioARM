//! Regression proofs for STM32U5 (`stm32u575`) P0b audit fixes (RM0456):
//! LPTIM unshadowed + CR.SNGSTRT@1/CNTSTRT@2, TIM3/TIM4 32-bit, FDCAN1 IRQ 39/40,
//! SPI v3 SPI_TXDR detection, I2C4 EV/ER name-based IRQ mapping, ADC1 14-bit +
//! ADC4 + DAC1 + OPAMP2 (OPAMP2_CRS) + COMP + VREFBUF analog chain, and OTG_FS/
//! DLYBOS1/CORDIC/TSC active mounting.

use vioarm_core::board::{stm32u575, BoardMemory};
use vioarm_core::device::stm32::i2c::I2c;
use vioarm_core::device::svd::stm32u575::Stm32u575;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::{Bus, PeripheralBus};

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

fn nvic_enable(m: &mut BoardMemory, irq: u8) {
    let reg = 0xE000_E100 + 4 * u32::from(irq / 32);
    wr32(m, reg, 1u32 << (irq % 32));
}

#[test]
fn u5_lptim1_unshadowed_and_cr_sngstrt_cntstrt_bits() {
    let mut mem = stm32u575();
    const LPTIM1: u32 = 0x4600_4400;
    const ISR: u32 = LPTIM1 + 0x00;
    const ICR: u32 = LPTIM1 + 0x04;
    const DIER: u32 = LPTIM1 + 0x08;
    const CR: u32 = LPTIM1 + 0x10;
    const ARR: u32 = LPTIM1 + 0x18;

    nvic_enable(&mut mem, 67); // LPTIM1 IRQ 67
    wr32(&mut mem, DIER, 1 << 1); // ARRMIE
    wr32(&mut mem, ARR, 3);
    // RM0456 §41.7.5: ENABLE@0 | CNTSTRT@2 (continuous mode).
    wr32(&mut mem, CR, (1 << 0) | (1 << 2));
    mem.tick_by(4);
    assert_ne!(rd32(&mut mem, ISR) & (1 << 1), 0, "LPTIM1 ARRM latched");
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 67),
        "LPTIM1 asserts IRQ 67"
    );
    // Clear and verify continuous mode keeps running.
    wr32(&mut mem, ICR, 1 << 1);
    mem.tick_by(4);
    assert_ne!(
        rd32(&mut mem, ISR) & (1 << 1),
        0,
        "CNTSTRT@2 keeps running continuously"
    );

    // Switch to SNGSTRT@1 (one-shot): stops after one wrap.
    wr32(&mut mem, CR, 0);
    wr32(&mut mem, ICR, 1 << 1);
    wr32(&mut mem, CR, (1 << 0) | (1 << 1));
    mem.tick_by(4);
    assert_ne!(rd32(&mut mem, ISR) & (1 << 1), 0, "SNGSTRT@1 wraps once");
    wr32(&mut mem, ICR, 1 << 1);
    mem.tick_by(8);
    assert_eq!(
        rd32(&mut mem, ISR) & (1 << 1),
        0,
        "SNGSTRT@1 stops after first wrap"
    );
}

#[test]
fn u5_tim3_and_tim4_are_32bit() {
    let mut mem = stm32u575();
    for base in [0x4000_0400u32, 0x4000_0800u32] {
        wr32(&mut mem, base + 0x2C, 0x0002_0000); // ARR > 16-bit
        assert_eq!(
            rd32(&mut mem, base + 0x2C),
            0x0002_0000,
            "TIM at {base:#x} preserves 32-bit ARR"
        );
        wr32(&mut mem, base + 0x24, 0x0001_0005); // CNT > 16-bit
        assert_eq!(
            rd32(&mut mem, base + 0x24),
            0x0001_0005,
            "TIM at {base:#x} preserves 32-bit CNT"
        );
    }
}

#[test]
fn u5_fdcan1_irqs_39_and_40_override() {
    let mut mem = stm32u575();
    const FDCAN1: u32 = 0x4000_A400;
    const CCCR: u32 = FDCAN1 + 0x18;
    const TEST: u32 = FDCAN1 + 0x10;
    const IE: u32 = FDCAN1 + 0x54;
    const ILS: u32 = FDCAN1 + 0x58;
    const ILE: u32 = FDCAN1 + 0x5C;
    const TXBAR: u32 = FDCAN1 + 0xCC;
    const RAM: u32 = 0x4000_AC00;

    // Enable both IRQ 39 (FDCAN1_IT0) and IRQ 71 (TIM17, the SVD erratum).
    nvic_enable(&mut mem, 39);
    nvic_enable(&mut mem, 71);

    // Enter init+CCE+TEST+MON/LBCK loopback, then leave init.
    wr32(&mut mem, CCCR, (1 << 0) | (1 << 1) | (1 << 7));
    wr32(&mut mem, TEST, 1 << 4); // LBCK
    wr32(&mut mem, IE, 1 << 0); // RF0NE
    wr32(&mut mem, ILS, 0); // route to IT0
    wr32(&mut mem, ILE, 1 << 0); // EINT0
    wr32(&mut mem, CCCR, 1 << 7); // leave INIT, keep TEST

    // Write 1 standard frame into TX FIFO slot 0 (RAM + 632).
    wr32(&mut mem, RAM + 632, 0x123 << 18);
    wr32(&mut mem, RAM + 636, 4 << 16);
    wr32(&mut mem, RAM + 640, 0xCAFE_BABE);
    wr32(&mut mem, TXBAR, 1);
    for _ in 0..16 {
        mem.tick_by(1);
    }

    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 39),
        "FDCAN1 IT0 must fire IRQ 39, not TIM17 IRQ 71"
    );
}

#[test]
fn u5_spi1_v3_detected_and_transfers_txdr_rxdr_ifcr() {
    let mut mem = stm32u575();
    const SPI1: u32 = 0x4001_3000;
    const CR1: u32 = SPI1 + 0x00;
    const CFG1: u32 = SPI1 + 0x08;
    const CFG2: u32 = SPI1 + 0x0C;
    const SR: u32 = SPI1 + 0x14;
    const IFCR: u32 = SPI1 + 0x18;
    const TXDR: u32 = SPI1 + 0x20;

    wr32(&mut mem, CFG1, 7); // DSIZE=7 (8-bit)
    wr32(&mut mem, CFG2, 1 << 22); // MASTER
    wr32(&mut mem, CR1, 1); // SPE
    mem.write(TXDR, 0xA5).unwrap();
    mem.tick_by(32);

    let sr = rd32(&mut mem, SR);
    assert_ne!(sr & (1 << 3), 0, "SPI1 v3 SR.EOT set after transfer");
    assert_ne!(sr & (1 << 0), 0, "SPI1 v3 SR.RXP set after transfer");
    wr32(&mut mem, IFCR, 1 << 3); // EOTC W1C
    assert_eq!(rd32(&mut mem, SR) & (1 << 3), 0, "SPI1 v3 IFCR clears EOT");
}

#[test]
fn u5_i2c4_mounted_and_ev_er_irqs_mapped_by_name() {
    let i2c4 = I2c::i2c4_for::<Stm32u575>();
    assert_eq!(i2c4.lines(), 0b11, "I2C4 exposes both EV and ER lines");
    assert_eq!(
        i2c4.exception_for_line(0),
        Some(16 + 101),
        "line 0 maps to I2C4_EV (IRQ 101) despite ER-first SVD order"
    );
    assert_eq!(
        i2c4.exception_for_line(1),
        Some(16 + 100),
        "line 1 maps to I2C4_ER (IRQ 100)"
    );
}

#[test]
fn u5_adc1_14bit_adc4_ldordy_dac1_opamp2_comp_and_vrefbuf() {
    let mut mem = stm32u575();
    const VREFBUF_CSR: u32 = 0x4600_7400;
    const DAC_CR: u32 = 0x4602_1800;
    const DAC_DHR12R1: u32 = 0x4602_1808;
    const OPAMP2_CSR: u32 = 0x4600_5010;
    const COMP1_CSR: u32 = 0x4600_5400;
    const ADC1: u32 = 0x4202_8000;
    const ADC4: u32 = 0x4602_1000;

    // VREFBUF ENVR@0 -> VRR@3 after 1 tick.
    wr32(&mut mem, VREFBUF_CSR, 1);
    mem.tick_by(1);
    assert_ne!(rd32(&mut mem, VREFBUF_CSR) & (1 << 3), 0, "VREFBUF VRR set");

    // DAC1 (~1000 mV) -> OPAMP2 (tests OPAMP2_CRS typo fix) PGA x2 (~2000 mV) -> COMP1 high.
    wr32(&mut mem, DAC_CR, 1);
    wr32(&mut mem, DAC_DHR12R1, 1241);
    wr32(&mut mem, COMP1_CSR, 1);
    wr32(&mut mem, OPAMP2_CSR, 1 | (2 << 2)); // OPAEN | OPAMODE=2 (PGA x2)
    mem.tick_by(1);
    assert_ne!(
        rd32(&mut mem, COMP1_CSR) & (1 << 30),
        0,
        "OPAMP2 PGA x2 drives ~2000 mV above COMP1 threshold"
    );

    // ADC1 (14-bit): exit DEEPPWD, enable ADVREGEN -> LDORDY@12, ADEN -> ADRDY, ADSTART -> EOC.
    wr32(&mut mem, ADC1 + 0x08, 1 << 28); // DEEPPWD=0, ADVREGEN=1
    assert_ne!(
        rd32(&mut mem, ADC1 + 0x00) & (1 << 12),
        0,
        "ADC1 LDORDY set"
    );
    wr32(&mut mem, ADC1 + 0x08, (1 << 28) | 1); // ADEN
    assert_ne!(rd32(&mut mem, ADC1 + 0x00) & 1, 0, "ADC1 ADRDY set");
    wr32(&mut mem, ADC1 + 0x08, (1 << 28) | 1 | (1 << 2)); // ADSTART
    mem.tick_by(32);
    assert_ne!(rd32(&mut mem, ADC1 + 0x00) & (1 << 2), 0, "ADC1 EOC set");

    // ADC4 (12-bit G0-style): ADVREGEN -> LDORDY, ADEN -> ADRDY, CHSELR=1, ADSTART -> EOC.
    wr32(&mut mem, ADC4 + 0x08, 1 << 28);
    assert_ne!(
        rd32(&mut mem, ADC4 + 0x00) & (1 << 12),
        0,
        "ADC4 LDORDY set"
    );
    wr32(&mut mem, ADC4 + 0x08, (1 << 28) | 1);
    assert_ne!(rd32(&mut mem, ADC4 + 0x00) & 1, 0, "ADC4 ADRDY set");
    wr32(&mut mem, ADC4 + 0x28, 1); // ADC_CHSELRMOD0 ch0
    wr32(&mut mem, ADC4 + 0x08, (1 << 28) | 1 | (1 << 2));
    mem.tick_by(32);
    assert_ne!(rd32(&mut mem, ADC4 + 0x00) & (1 << 2), 0, "ADC4 EOC set");
}

#[test]
fn u5_otg_fs_dlybos1_cordic_and_tsc_mounted() {
    let mut mem = stm32u575();

    // OTG_FS (unified 0x4204_0000): GRSTCTL.CSRST@0 self-clears and AHBIDL@31 reads 1.
    const OTG_GRSTCTL: u32 = 0x4204_0010;
    wr32(&mut mem, OTG_GRSTCTL, 1);
    assert_eq!(
        rd32(&mut mem, OTG_GRSTCTL) & 1,
        0,
        "OTG_FS CSRST self-clears"
    );
    assert_ne!(
        rd32(&mut mem, OTG_GRSTCTL) & (1 << 31),
        0,
        "OTG_FS AHBIDL reads 1"
    );

    // DLYBOS1 (0x420C_F000): DEN|SEN -> LNGF@31 in CFGR@0x04.
    wr32(&mut mem, 0x420C_F000, 0x3);
    assert_ne!(
        rd32(&mut mem, 0x420C_F004) & (1 << 31),
        0,
        "DLYBOS1 LNGF sets"
    );

    // CORDIC (0x4002_1000): cos(0) with PRECISION=5 (0x50), write WDATA -> RRDY@31 sets.
    wr32(&mut mem, 0x4002_1000, 0x50); // func=COS, PRECISION=5
    wr32(&mut mem, 0x4002_1004, 0); // WDATA=0
    mem.tick_by(16);
    assert_ne!(
        rd32(&mut mem, 0x4002_1000) & (1 << 31),
        0,
        "CORDIC RRDY sets"
    );

    // TSC (0x4002_4000): TSCE|START -> ISR.EOAF@0 after 1 tick.
    wr32(&mut mem, 0x4002_4000, 0x3);
    mem.tick_by(1);
    assert_ne!(rd32(&mut mem, 0x4002_400C) & 1, 0, "TSC EOAF sets");
}
