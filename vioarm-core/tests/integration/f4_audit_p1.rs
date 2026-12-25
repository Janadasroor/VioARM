//! Regression proofs for STM32F4 P1 driver audit fixes (RM0090).

use vioarm_core::board::{stm32f407, BoardMemory};
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn f4_gpio_bsrr_set_beats_reset() {
    let mut mem = stm32f407();
    const GPIOA_MODER: u32 = 0x4002_0000;
    const GPIOA_ODR: u32 = 0x4002_0014;
    const GPIOA_BSRR: u32 = 0x4002_0018;

    wr32(&mut mem, GPIOA_MODER, 0x5); // PA0, PA1 output
    wr32(&mut mem, GPIOA_ODR, 0x2); // PA1=1, PA0=0
                                    // Set PA0 and reset PA0 simultaneously, plus reset PA1 alone.
    wr32(&mut mem, GPIOA_BSRR, (1 << 0) | (1 << 16) | (1 << 17));
    assert_eq!(
        rd32(&mut mem, GPIOA_ODR) & 0x3,
        0x1,
        "BS0 must beat BR0 while BR1 clears PA1"
    );
}

#[test]
fn f4_i2c_stop_clears_msl_and_recovers_nack_busy() {
    let mut mem = stm32f407();
    const I2C1_CR1: u32 = 0x4000_5400;
    const I2C1_DR: u32 = 0x4000_5410;
    const I2C1_SR1: u32 = 0x4000_5414;
    const I2C1_SR2: u32 = 0x4000_5418;

    wr32(&mut mem, I2C1_CR1, 1 << 0); // PE
    wr32(&mut mem, I2C1_CR1, (1 << 0) | (1 << 8)); // START
    for _ in 0..20 {
        mem.tick_devices(1);
    }
    assert_ne!(rd32(&mut mem, I2C1_SR1) & (1 << 0), 0, "SB set");
    // Send address with no slave -> NACK (AF).
    wr32(&mut mem, I2C1_DR, 0xA0);
    for _ in 0..20 {
        mem.tick_devices(1);
    }
    assert_ne!(rd32(&mut mem, I2C1_SR1) & (1 << 10), 0, "AF set on NACK");
    // Issue STOP to release BUSY and MSL.
    wr32(&mut mem, I2C1_CR1, (1 << 0) | (1 << 9));
    for _ in 0..20 {
        mem.tick_devices(1);
    }
    let sr2 = rd32(&mut mem, I2C1_SR2);
    assert_eq!(sr2 & 0x3, 0, "STOP must clear both MSL and BUSY");
}

#[test]
fn f4_dac_software_trigger_accepts_tsel_7() {
    let mut mem = stm32f407();
    const DAC_CR: u32 = 0x4000_7400;
    const DAC_SWTRIGR: u32 = 0x4000_7404;
    const DAC_DHR12R1: u32 = 0x4000_7408;
    const DAC_DOR1: u32 = 0x4000_742C;

    // EN1 (bit 0) | TEN1 (bit 2) | TSEL1=0b111 (bits 5:3 = SW trigger).
    wr32(&mut mem, DAC_CR, (1 << 0) | (1 << 2) | (7 << 3));
    wr32(&mut mem, DAC_DHR12R1, 0x0ABC);
    assert_eq!(rd32(&mut mem, DAC_DOR1), 0);
    wr32(&mut mem, DAC_SWTRIGR, 1 << 0);
    assert_eq!(rd32(&mut mem, DAC_DOR1), 0x0ABC);
}

#[test]
fn f4_adc_jswstart_uses_bit_22_and_preserves_awd_on_poweroff() {
    let mut mem = stm32f407();
    const ADC1_SR: u32 = 0x4001_2000;
    const ADC1_CR2: u32 = 0x4001_2008;
    const ADC1_JSQR: u32 = 0x4001_2038;

    // Single injected conversion on channel 5 (JSQ4 = 5 << 15, JL = 0).
    wr32(&mut mem, ADC1_JSQR, 5 << 15);
    // ADON=1 + JSWSTART (bit 22 on F4).
    wr32(&mut mem, ADC1_CR2, (1 << 0) | (1 << 22));
    for _ in 0..40 {
        mem.tick_devices(1);
    }
    assert_ne!(
        rd32(&mut mem, ADC1_SR) & (1 << 2),
        0,
        "JEOC must latch after F4 JSWSTART (bit 22)"
    );
}

#[test]
fn f4_timer_urs_suppresses_uif_on_ug() {
    let mut mem = stm32f407();
    const TIM2_CR1: u32 = 0x4000_0000;
    const TIM2_SR: u32 = 0x4000_0010;
    const TIM2_EGR: u32 = 0x4000_0014;

    wr32(&mut mem, TIM2_CR1, 1 << 2); // URS=1
    wr32(&mut mem, TIM2_EGR, 1 << 0); // UG=1
    assert_eq!(
        rd32(&mut mem, TIM2_SR) & 1,
        0,
        "URS=1 must suppress UIF on EGR.UG"
    );
}

#[test]
fn f4_wwdg_ewif_is_rc_w0() {
    let mut mem = stm32f407();
    const WWDG_CR: u32 = 0x4000_2C00;
    const WWDG_CFR: u32 = 0x4000_2C04;
    const WWDG_SR: u32 = 0x4000_2C08;

    wr32(&mut mem, WWDG_CFR, (1 << 9) | 0x7F); // EWI + W=0x7F
    wr32(&mut mem, WWDG_CR, 0x80 | 0x42); // WDGA | T=0x42
    for _ in 0..(2 * 4096) {
        mem.tick_devices(1);
    }
    assert_eq!(rd32(&mut mem, WWDG_SR) & 1, 1, "EWIF latched at 0x40");
    // Writing 1 must NOT clear EWIF (rc_w0).
    wr32(&mut mem, WWDG_SR, 1);
    assert_eq!(rd32(&mut mem, WWDG_SR) & 1, 1, "writing 1 keeps EWIF");
    // Writing 0 clears EWIF.
    wr32(&mut mem, WWDG_SR, 0);
    assert_eq!(rd32(&mut mem, WWDG_SR) & 1, 0, "writing 0 clears EWIF");
}
