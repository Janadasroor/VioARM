//! Regression proofs for STM32G0 P1/P2 audit fixes (RM0444):
//! USART FIFO_ENABLED/LPUART prefix detection & mounting, SPI_CR2 v2 & SPI3,
//! I2C_TIMINGR new-gen & I2C1..3, DAC_CR TEN1@1/TSEL1@2:4 & 4-bit TSEL mask,
//! COMP separate COMP1/2/3_CSR (EN@0, VALUE@30), TAMP/UCPD/HDMI_CEC mounts,
//! and stm32g0c1 SVD IRQ/reset fixes.

use vioarm_core::board::{stm32g071, stm32g0c1, BoardMemory};
use vioarm_core::device::svd::stm32g0c1::Stm32g0c1;
use vioarm_core::device::svd::Device;
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn g0c1_usart5_lpuart2_spi3_and_i2c3_active_behaviors() {
    let mut mem = stm32g0c1();

    // USART5 (0x4000_5000): new-gen CR1@0x00 UE|TE -> ISR@0x1C TXE@7 & TEACK@21.
    const USART5_CR1: u32 = 0x4000_5000;
    const USART5_ISR: u32 = 0x4000_501C;
    wr32(&mut mem, USART5_CR1, (1 << 0) | (1 << 3));
    let isr5 = rd32(&mut mem, USART5_ISR);
    assert_ne!(isr5 & (1 << 7), 0, "USART5 TXE@7 set (new-gen layout)");
    assert_ne!(isr5 & (1 << 21), 0, "USART5 TEACK@21 set");

    // LPUART2 (0x4000_8400): LPUART_CR1_enabled -> new-gen ISR TXE@7.
    const LPUART2_CR1: u32 = 0x4000_8400;
    const LPUART2_ISR: u32 = 0x4000_841C;
    wr32(&mut mem, LPUART2_CR1, (1 << 0) | (1 << 3));
    assert_ne!(
        rd32(&mut mem, LPUART2_ISR) & (1 << 7),
        0,
        "LPUART2 TXE@7 set"
    );

    // SPI3 (0x4000_3C00): SPI_CR2 detected as v2 (8-bit DS=7 + FRXTH@12).
    const SPI3_CR1: u32 = 0x4000_3C00;
    const SPI3_CR2: u32 = 0x4000_3C04;
    const SPI3_SR: u32 = 0x4000_3C08;
    const SPI3_DR: u32 = 0x4000_3C0C;
    mem.write_half(SPI3_CR2, (7 << 8) | (1 << 12))
        .expect("SPI3_CR2");
    mem.write_half(SPI3_CR1, (1 << 2) | (1 << 6) | (1 << 8) | (1 << 9))
        .expect("SPI3_CR1");
    mem.write(SPI3_DR, 0xA5).expect("8-bit SPI3 DR write");
    mem.tick_devices(64);
    assert_ne!(
        mem.read_half(SPI3_SR).expect("SPI3_SR") & 1,
        0,
        "SPI3 v2 RXNE set"
    );

    // I2C3 (0x4000_8800): I2C_TIMINGR detected as new-gen (CR1.PE -> ISR.TXE@0).
    const I2C3_CR1: u32 = 0x4000_8800;
    const I2C3_ISR: u32 = 0x4000_8818;
    wr32(&mut mem, I2C3_CR1, 1);
    assert_ne!(
        rd32(&mut mem, I2C3_ISR) & 1,
        0,
        "I2C3 new-gen ISR.TXE@0 set"
    );
}

#[test]
fn g0_dac_ten1_bit1_4bit_tsel_and_comp_separate_csrs() {
    let mut mem = stm32g0c1();

    // DAC (0x4000_7400): DAC_CR has EN1@0, TEN1@1, TSEL1@2:4.
    const DAC_CR: u32 = 0x4000_7400;
    const DAC_SWTRGR: u32 = 0x4000_7404;
    const DAC_DHR12R1: u32 = 0x4000_7408;
    const DAC_DOR1: u32 = 0x4000_742C;

    // TSEL1 = 7 is a hardware trigger on 4-bit G0 DAC (not SW trigger 0): SWTRGR must not load.
    wr32(&mut mem, DAC_CR, (1 << 0) | (1 << 1) | (7 << 2));
    wr32(&mut mem, DAC_DHR12R1, 0x0CCC);
    wr32(&mut mem, DAC_SWTRGR, 1);
    assert_eq!(
        rd32(&mut mem, DAC_DOR1),
        0,
        "TSEL1=7 must not SW-trigger on G0"
    );

    // TSEL1 = 0 (SW trigger) loads DHR12R1 into DOR1.
    wr32(&mut mem, DAC_CR, (1 << 0) | (1 << 1));
    wr32(&mut mem, DAC_SWTRGR, 1);
    assert_eq!(rd32(&mut mem, DAC_DOR1), 0x0CCC, "TSEL1=0 SW-triggers DOR1");

    // COMP (0x4001_0200): separate COMP1_CSR@0x00, COMP2_CSR@0x04, COMP3_CSR@0x08 (EN@0, VALUE@30).
    const COMP1_CSR: u32 = 0x4001_0200;
    const COMP2_CSR: u32 = 0x4001_0204;
    const COMP3_CSR: u32 = 0x4001_0208;
    wr32(&mut mem, COMP2_CSR, 1);
    wr32(&mut mem, COMP3_CSR, 1);
    mem.tick_devices(2);
    assert_eq!(rd32(&mut mem, COMP1_CSR) & (1 << 30), 0, "COMP1 disabled");
    assert_ne!(
        rd32(&mut mem, COMP2_CSR) & (1 << 30),
        0,
        "COMP2 VALUE@30 set"
    );
    assert_ne!(
        rd32(&mut mem, COMP3_CSR) & (1 << 30),
        0,
        "COMP3 VALUE@30 set"
    );
}

#[test]
fn g0_tamp_backup_survives_reset_and_svd_irqs_fixed() {
    let mut mem = stm32g071();
    const TAMP_BKP0R: u32 = 0x4000_B100;
    wr32(&mut mem, TAMP_BKP0R, 0xA55A_1234);
    mem.reset_devices();
    assert_eq!(
        rd32(&mut mem, TAMP_BKP0R),
        0xA55A_1234,
        "TAMP BKP0R survives system reset"
    );

    // Verify stm32g0c1 SVD IRQ & reset fixes.
    let fdcan1 = Stm32g0c1::peripheral("FDCAN1").unwrap();
    assert_eq!(fdcan1.irqs.len(), 2);
    assert_eq!((fdcan1.irqs[0].number, fdcan1.irqs[1].number), (21, 22));
    let fdcan2 = Stm32g0c1::peripheral("FDCAN2").unwrap();
    assert_eq!((fdcan2.irqs[0].number, fdcan2.irqs[1].number), (21, 22));
    let tamp = Stm32g0c1::peripheral("TAMP").unwrap();
    assert_eq!(tamp.irqs[0].number, 2);
    for name in ["USART4", "USART5", "USART6"] {
        let u = Stm32g0c1::peripheral(name).unwrap();
        assert_eq!(u.irqs[0].number, 29, "{name} IRQ must be 29");
    }
    let rtc = Stm32g0c1::peripheral("RTC").unwrap();
    let tr = rtc.registers.iter().find(|r| r.name == "RTC_TR").unwrap();
    assert_eq!(tr.reset, 0, "RTC_TR reset must be 0");
}
