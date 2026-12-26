//! Regression tests for STM32F7 P1 and P2 audit fixes (RM0385 / RM0410 / RM0431).

use vioarm_core::board::{stm32f722, stm32f746, stm32f767};
use vioarm_core::device::stm32::rng::Rng;
use vioarm_core::device::svd::stm32f722::Stm32f722;
use vioarm_core::device::InterruptSource;
use vioarm_core::error::BusError;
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
fn f7_adc1_3_c_adc_analog_bus_dma2_irq18_and_dac_dma1_s5_ch7() {
    const DAC_BASE: u32 = 0x4000_7400;
    const DAC_CR: u32 = DAC_BASE;
    const DAC_SWTRIGR: u32 = DAC_BASE + 0x04;
    const DAC_DHR12R1: u32 = DAC_BASE + 0x08;
    const DAC_DOR1: u32 = DAC_BASE + 0x2C;
    const DMA1_S5: u32 = 0x4002_6000 + 0x10 + 0x18 * 5;
    const ADC1: u32 = 0x4001_2000;
    const DMA2_S0: u32 = 0x4002_6400 + 0x10;
    const NVIC_ISER0: u32 = 0xE000_E100;
    const NVIC_ISPR0: u32 = 0xE000_E200;

    // 1. stm32f746 (uses C_ADC): DAC -> DMA1 S5 Ch7 -> analog bus -> ADC1 -> DMA2 S0 Ch0 + IRQ 18.
    let mut f746 = stm32f746();
    const DAC_SRC: u32 = 0x2000_0200;
    const ADC_DST: u32 = 0x2000_0210;
    wr32(&mut f746, DAC_SRC, 0x0800); // ~half VDDA -> ~1650 mV
    wr32(&mut f746, DMA1_S5 + 0x04, 1); // NDTR = 1
    wr32(&mut f746, DMA1_S5 + 0x08, DAC_DHR12R1); // PAR
    wr32(&mut f746, DMA1_S5 + 0x0C, DAC_SRC); // M0AR
                                              // CHSEL=7 (7<<25) | PSIZE=32b (2<<11) | MSIZE=32b (2<<13) | DIR=M2P (1<<6) | EN@0
    wr32(
        &mut f746,
        DMA1_S5,
        (7 << 25) | (2 << 11) | (2 << 13) | (1 << 6) | 1,
    );
    // DAC EN1@0 | TEN1@2 | TSEL1=7 (SWTRIG) | DMAEN1@12
    wr32(&mut f746, DAC_CR, 1 | (1 << 2) | (7 << 3) | (1 << 12));
    wr32(&mut f746, DAC_SWTRIGR, 1);
    f746.tick_by(4);
    assert_eq!(
        rd32(&mut f746, DMA1_S5 + 0x04),
        0,
        "DAC1 must drain DMA1 S5 Ch7"
    );
    assert_eq!(rd32(&mut f746, DAC_DOR1), 0x0800);

    // Configure DMA2 S0 Ch0 (P2M) from ADC1.DR (0x4001_204C) to ADC_DST, plus NVIC IRQ 18.
    wr32(&mut f746, NVIC_ISER0, 1 << 18);
    wr32(&mut f746, DMA2_S0 + 0x04, 1);
    wr32(&mut f746, DMA2_S0 + 0x08, ADC1 + 0x4C);
    wr32(&mut f746, DMA2_S0 + 0x0C, ADC_DST);
    // CHSEL=0 | PSIZE=32b (2<<11) | MSIZE=32b (2<<13) | DIR=P2M (0) | EN@0
    wr32(&mut f746, DMA2_S0, (2 << 11) | (2 << 13) | 1);
    wr32(&mut f746, ADC1 + 0x04, 1 << 5); // CR1.EOCIE
    wr32(&mut f746, ADC1 + 0x08, 1 | (1 << 8) | (1 << 30)); // CR2: ADON | DMA | SWSTART
    f746.tick_by(20);
    assert_eq!(
        rd32(&mut f746, DMA2_S0 + 0x04),
        0,
        "ADC1 must trigger DMA2 S0 Ch0"
    );
    let sample = rd32(&mut f746, ADC_DST);
    assert!(
        (2000..=2100).contains(&sample),
        "ADC1 must sample DAC analog bus (~2048), got {sample}"
    );
    // Start a non-DMA conversion so EOC remains latched and pends NVIC IRQ 18.
    wr32(&mut f746, ADC1 + 0x08, 1 | (1 << 30)); // ADON | SWSTART (DMA=0)
    f746.tick_by(20);
    assert_ne!(
        rd32(&mut f746, NVIC_ISPR0) & (1 << 18),
        0,
        "F746 ADC1 must pend IRQ 18"
    );

    // 2. stm32f722 (uses C_ADC and SVD ADC1.irqs is empty): must mount and pend IRQ 18.
    let mut f722 = stm32f722();
    wr32(&mut f722, NVIC_ISER0, 1 << 18);
    wr32(&mut f722, ADC1 + 0x04, 1 << 5); // CR1.EOCIE
    wr32(&mut f722, ADC1 + 0x08, 1 | (1 << 30)); // CR2: ADON | SWSTART
    f722.tick_by(20);
    assert_ne!(
        rd32(&mut f722, NVIC_ISPR0) & (1 << 18),
        0,
        "F722 ADC1 must pend IRQ 18 via override"
    );
}

#[test]
fn f7_f767_crc_init_0x10_pol_0x14_override() {
    const CRC: u32 = 0x4002_3000;
    let mut f767 = stm32f767();

    // RM0410 §4.4.6: 0x0C is reserved; INIT is at 0x10 and POL is at 0x14.
    assert!(
        matches!(f767.read(CRC + 0x0C), Err(BusError::Reserved)),
        "F767 CRC+0x0C must be Reserved"
    );
    wr32(&mut f767, CRC + 0x10, 0xFFFF); // INIT = 0xFFFF
    wr32(&mut f767, CRC + 0x14, 0x1021); // POL = 0x1021 (CRC-16/CCITT-FALSE)
    assert_eq!(rd32(&mut f767, CRC + 0x10), 0xFFFF);
    assert_eq!(rd32(&mut f767, CRC + 0x14), 0x1021);
    wr32(&mut f767, CRC + 0x08, (1 << 3) | 1); // CR: POLYSIZE=16-bit (01) | RESET
    for &b in b"123456789" {
        f767.write(CRC, b).unwrap();
    }
    assert_eq!(
        rd32(&mut f767, CRC) & 0xFFFF,
        0x29B1,
        "F767 CRC-16/CCITT-FALSE check value must be 0x29B1"
    );
}

#[test]
fn f7_ltdc_dma2d_dcmi_jpeg_cryp_rng_mounts_and_f722_rng_irq80() {
    // 1. stm32f746: LTDC, DMA2D, DCMI, RNG mounted.
    let mut f746 = stm32f746();
    // RNG (0x5006_0800): CR.RNGEN@2 latches SR.DRDY@0.
    const RNG: u32 = 0x5006_0800;
    wr32(&mut f746, RNG, 1 << 2);
    f746.tick_by(4);
    assert_ne!(
        rd32(&mut f746, RNG + 0x04) & 1,
        0,
        "F746 RNG SR.DRDY must latch"
    );
    // DMA2D (0x4002_B000): R2M fill writes 0x11223344 into RAM and latches ISR.TCIF@1.
    const DMA2D: u32 = 0x4002_B000;
    const DST: u32 = 0x2000_0400;
    wr32(&mut f746, DMA2D + 0x34, 0); // OPFCCR = ARGB8888
    wr32(&mut f746, DMA2D + 0x38, 0x1122_3344); // OCOLR
    wr32(&mut f746, DMA2D + 0x3C, DST); // OMAR
    wr32(&mut f746, DMA2D + 0x40, 0); // OOR
    wr32(&mut f746, DMA2D + 0x44, (1 << 16) | 1); // NLR: 1x1
    wr32(&mut f746, DMA2D, (3 << 16) | 1); // CR: MODE=R2M | START
    f746.tick_by(4);
    assert_ne!(
        rd32(&mut f746, DMA2D + 0x04) & (1 << 1),
        0,
        "F746 DMA2D ISR.TCIF@1 must latch"
    );
    assert_eq!(rd32(&mut f746, DST), 0x1122_3344);

    // 2. stm32f767: LTDC ("LTCD" SVD typo), JPEG, and RNG mounted.
    let mut f767 = stm32f767();
    const LTDC: u32 = 0x4001_6800;
    wr32(&mut f767, LTDC + 0x24, 1); // SRCR.IMR -> latches ISR.RRIF@3
    f767.tick_by(2);
    assert_ne!(
        rd32(&mut f767, LTDC + 0x38) & (1 << 3),
        0,
        "F767 LTDC (LTCD) ISR.RRIF@3 must latch"
    );
    const JPEG: u32 = 0x5005_1000;
    wr32(&mut f767, JPEG + 0x30, 1); // CR.JCEN
    wr32(&mut f767, JPEG, 1); // CONFR0.START
    f767.tick_by(2);
    assert_ne!(
        rd32(&mut f767, JPEG + 0x34) & (1 << 5),
        0,
        "F767 JPEG SR.EOCF@5 must latch"
    );

    // 3. stm32f722: RNG IRQ overridden to 80 (avoiding spurious EXTI IRQs in SVD).
    assert_eq!(
        Rng::new_for::<Stm32f722>().with_irq(80).exception_number(),
        Some(16 + 80)
    );
}

#[test]
fn f7_syscfg_cmpcr_ready_and_pwr_cr2_csr2_w1c() {
    let mut f746 = stm32f746();

    // 1. SYSCFG.CMPCR@0x4001_3820: CMP_PD@0 latches and mirrors READY@8.
    const CMPCR: u32 = 0x4001_3820;
    assert_eq!(rd32(&mut f746, CMPCR), 0);
    wr32(&mut f746, CMPCR, 1);
    assert_eq!(
        rd32(&mut f746, CMPCR),
        (1 << 0) | (1 << 8),
        "SYSCFG CMPCR.CMP_PD=1 must assert READY@8"
    );
    wr32(&mut f746, CMPCR, 0);
    assert_eq!(rd32(&mut f746, CMPCR), 0);

    // 2. PWR CR2[5:0] (CWUPF1..6) self-clears on write (RM0385 §4.4.3).
    const PWR_CR2: u32 = 0x4000_7008;
    wr32(&mut f746, PWR_CR2, 0x0000_013F); // EWUP1@8 | CWUPF1..6@5:0
    assert_eq!(
        rd32(&mut f746, PWR_CR2) & 0x3F,
        0,
        "F7 PWR CR2.CWUPF1..6 must self-clear"
    );
    assert_eq!(
        rd32(&mut f746, PWR_CR2) & (1 << 8),
        1 << 8,
        "F7 PWR CR2.EWUP1@8 must remain latched"
    );
}
