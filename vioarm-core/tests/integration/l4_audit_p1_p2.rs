//! Regression proofs for STM32L4 (`stm32l476`) P1 and P2 audit fixes (RM0351):
//! SPI v2 16-bit CR2.DS transfers, TIM15/16/17 shared IRQs + TIM1/TIM8 TRG_COM line 2,
//! DAC L4 DMA1/DMA2 CSELR routing, GPIO LCKR@0x1C lock sequence, USART ICR.TCCF,
//! SWPMI IER@0x14 IRQ gating, and OPAMP OPAMODE + COMP shared analog bus.

use vioarm_core::board::{stm32l476, BoardMemory};
use vioarm_core::device::stm32::spi::Spi;
use vioarm_core::device::svd::stm32l476::Stm32l476;
use vioarm_core::device::Peripheral;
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
fn l4_spi1_v2_16bit_cr2_ds_transfers_full_halfword() {
    let mut spi = Spi::spi1_for::<Stm32l476>();
    const BASE: u32 = 0x4001_3000;
    const CR1: u32 = BASE + 0x00;
    const CR2: u32 = BASE + 0x04;
    const SR: u32 = BASE + 0x08;
    const DR: u32 = BASE + 0x0C;

    // Set 16-bit frame size via CR2.DS[11:8] = 0xF (RM0351 §40.6.2).
    for (i, b) in (0x0F00u32).to_le_bytes().iter().enumerate() {
        spi.write(CR2 + i as u32, *b).unwrap();
    }
    // Enable master + SPE + SSM + SSI.
    let cr1_val: u32 = (1 << 9) | (1 << 8) | (1 << 6) | (1 << 2);
    for (i, b) in cr1_val.to_le_bytes().iter().enumerate() {
        spi.write(CR1 + i as u32, *b).unwrap();
    }
    spi.drive_inputs(0xBEEF);

    // Writing low byte alone must not start a 16-bit frame.
    spi.write(DR, 0xFE).unwrap();
    let sr_lo = u32::from(spi.read(SR).unwrap());
    assert_ne!(sr_lo & (1 << 1), 0, "TXE stays set after low byte only");

    // Writing high byte completes the 16-bit frame (0xCAFE).
    spi.write(DR + 1, 0xCA).unwrap();
    spi.tick(32);

    assert_eq!(
        spi.drain_output().as_slice(),
        &[0xCA, 0xFE],
        "SPI v2 DS=16 shifts both MSB and LSB on MOSI"
    );
    let rx_lo = u16::from(spi.read(DR).unwrap());
    let rx_hi = u16::from(spi.read(DR + 1).unwrap());
    assert_eq!(
        rx_lo | (rx_hi << 8),
        0xBEEF,
        "SPI v2 DS=16 latches full 16-bit MISO halfword in DR"
    );
}

#[test]
fn l4_tim15_16_17_shared_irqs_and_tim1_tim8_trg_com() {
    let mut mem = stm32l476();
    // RM0351 Table 46: TIM15 -> IRQ 24, TIM16 -> IRQ 25, TIM17 -> IRQ 26.
    for (base, irq) in [
        (0x4001_4000u32, 24u8), // TIM15
        (0x4001_4400, 25),      // TIM16
        (0x4001_4800, 26),      // TIM17
    ] {
        nvic_enable(&mut mem, irq);
        wr32(&mut mem, base + 0x0C, 1); // DIER.UIE
        wr32(&mut mem, base + 0x14, 1); // EGR.UG -> SR.UIF
        mem.tick_by(1);
        assert_eq!(
            mem.next_exception(false, false, 0, 0),
            Some(16 + irq),
            "timer at {base:#x} must assert shared IRQ {irq}"
        );
        wr32(&mut mem, base + 0x10, 0); // clear SR.UIF
        wr32(
            &mut mem,
            0xE000_E280 + 4 * u32::from(irq / 32),
            1 << (irq % 32),
        ); // ICPR
    }

    // RM0351 Table 46: TIM1_TRG_COM -> IRQ 26, TIM8_TRG_COM -> IRQ 45.
    for (base, irq) in [
        (0x4001_2C00u32, 26u8), // TIM1
        (0x4001_3400, 45),      // TIM8
    ] {
        nvic_enable(&mut mem, irq);
        wr32(&mut mem, base + 0x0C, 1 << 5); // DIER.COMIE
        wr32(&mut mem, base + 0x14, 1 << 5); // EGR.COMG -> SR.COMIF
        mem.tick_by(1);
        assert_eq!(
            mem.next_exception(false, false, 0, 0),
            Some(16 + irq),
            "advanced timer at {base:#x} must assert TRG_COM IRQ {irq}"
        );
        wr32(&mut mem, base + 0x10, 0); // clear SR
        wr32(
            &mut mem,
            0xE000_E280 + 4 * u32::from(irq / 32),
            1 << (irq % 32),
        ); // ICPR
    }
}

#[test]
fn l4_dac_dma1_cselr_transfers_sample() {
    let mut mem = stm32l476();
    const SRAM_SRC: u32 = 0x2000_0500;
    const DAC_CR: u32 = 0x4000_7400;
    const DAC_SWTRIGR: u32 = 0x4000_7404;
    const DAC_DHR12R1: u32 = 0x4000_7408;
    const DMA1_CCR3: u32 = 0x4002_0030;
    const DMA1_CNDTR3: u32 = 0x4002_0034;
    const DMA1_CPAR3: u32 = 0x4002_0038;
    const DMA1_CMAR3: u32 = 0x4002_003C;
    const DMA1_CSELR: u32 = 0x4002_00A8;

    wr32(&mut mem, SRAM_SRC, 0x0555);
    // RM0351 Table 41: DAC1_CH1 -> DMA1 Ch3, CSELR C3S = 6 (bits 11:8).
    wr32(&mut mem, DMA1_CSELR, 6 << 8);
    wr32(&mut mem, DMA1_CPAR3, DAC_DHR12R1);
    wr32(&mut mem, DMA1_CMAR3, SRAM_SRC);
    wr32(&mut mem, DMA1_CNDTR3, 1);
    // MSIZE=16-bit (1<<10), PSIZE=16-bit (1<<8), DIR=M2P (1<<4), EN (1<<0).
    wr32(&mut mem, DMA1_CCR3, (1 << 10) | (1 << 8) | (1 << 4) | 1);

    // Enable DAC1 CH1: EN1@0 | TEN1@2 | TSEL1=7 (SW trigger, bits 5:3) | DMAEN1@12.
    wr32(&mut mem, DAC_CR, 1 | (1 << 2) | (7 << 3) | (1 << 12));
    wr32(&mut mem, DAC_SWTRIGR, 1);
    for _ in 0..8 {
        mem.tick_by(1);
    }

    assert_eq!(
        rd32(&mut mem, DMA1_CNDTR3),
        0,
        "DMA1 Ch3 CSELR=6 must service DAC1_CH1 request"
    );
    assert_eq!(
        rd32(&mut mem, DAC_DHR12R1) & 0xFFF,
        0x0555,
        "DMA1 Ch3 wrote sample into DAC_DHR12R1"
    );
}

#[test]
fn l4_gpioa_lckr_sequence_freezes_moder_but_not_odr() {
    let mut mem = stm32l476();
    const GPIOA_MODER: u32 = 0x4800_0000;
    const GPIOA_ODR: u32 = 0x4800_0014;
    const GPIOA_LCKR: u32 = 0x4800_001C;

    // Set PA0 = output (0b01), PA1 = input (0b00).
    wr32(&mut mem, GPIOA_MODER, 0x0000_0001);

    // RM0351 §8.5.8 4-step lock sequence for PA0 (bit 0).
    wr32(&mut mem, GPIOA_LCKR, 0x0001_0001);
    wr32(&mut mem, GPIOA_LCKR, 0x0000_0001);
    wr32(&mut mem, GPIOA_LCKR, 0x0001_0001);
    let locked = rd32(&mut mem, GPIOA_LCKR);
    assert_eq!(locked & 0x0001_FFFF, 0x0001_0001, "LCKK activates on read");

    // Attempt to overwrite PA0 (bits 1:0 -> 0b11) and PA1 (bits 3:2 -> 0b01).
    wr32(&mut mem, GPIOA_MODER, 0x0000_0007);
    let moder = rd32(&mut mem, GPIOA_MODER);
    assert_eq!(moder & 0x3, 0x1, "locked PA0 MODER remains frozen");
    assert_eq!((moder >> 2) & 0x3, 0x1, "unlocked PA1 MODER still updates");

    // ODR is not locked by LCKR.
    wr32(&mut mem, GPIOA_ODR, 1);
    assert_eq!(rd32(&mut mem, GPIOA_ODR) & 1, 1, "ODR stays writable");
}

#[test]
fn l4_usart1_icr_tccf_clears_isr_tc_until_next_tx() {
    let mut mem = stm32l476();
    const USART1_CR1: u32 = 0x4001_3800;
    const USART1_ISR: u32 = 0x4001_381C;
    const USART1_ICR: u32 = 0x4001_3820;
    const USART1_TDR: u32 = 0x4001_3828;

    wr32(&mut mem, USART1_CR1, (1 << 3) | (1 << 0)); // TE | UE
    assert_ne!(
        rd32(&mut mem, USART1_ISR) & (1 << 6),
        0,
        "ISR.TC starts set when UE=1"
    );

    wr32(&mut mem, USART1_ICR, 1 << 6); // TCCF
    assert_eq!(
        rd32(&mut mem, USART1_ISR) & (1 << 6),
        0,
        "ICR.TCCF clears ISR.TC"
    );

    mem.write(USART1_TDR, b'A').unwrap();
    assert_ne!(
        rd32(&mut mem, USART1_ISR) & (1 << 6),
        0,
        "subsequent TX re-asserts ISR.TC"
    );
}

#[test]
fn l4_swpmi1_ier_gates_irq76() {
    let mut mem = stm32l476();
    const SWPMI_CR: u32 = 0x4000_8800;
    const SWPMI_ISR: u32 = 0x4000_880C;
    const SWPMI_ICR: u32 = 0x4000_8810;
    const SWPMI_IER: u32 = 0x4000_8814;

    nvic_enable(&mut mem, 76);

    // Activate SWPMI1 with IER=0: RXNE latches, but IRQ 76 must stay masked.
    wr32(&mut mem, SWPMI_CR, 1 << 5);
    mem.tick_by(1);
    assert_ne!(rd32(&mut mem, SWPMI_ISR) & (1 << 5), 0, "ISR.RXNE set");
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        None,
        "IRQ 76 must not fire while IER.RIE=0"
    );

    // Enable IER.RIE (bit 5) -> IRQ 76 now asserts.
    wr32(&mut mem, SWPMI_IER, 1 << 5);
    mem.tick_by(1);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 76),
        "IRQ 76 asserts when ISR.RXNE & IER.RIE"
    );

    // Clear RXNE via ICR -> IRQ 76 drops.
    wr32(&mut mem, SWPMI_ICR, 1 << 5);
    wr32(&mut mem, 0xE000_E280 + 4 * (76 / 32), 1 << (76 % 32)); // ICPR
    mem.tick_by(1);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        None,
        "IRQ 76 clears after ICR clears RXNE"
    );
}

#[test]
fn l4_opamp_opamode_and_comp_share_analog_bus() {
    let mut mem = stm32l476();
    const DAC_CR: u32 = 0x4000_7400;
    const DAC_DHR12R1: u32 = 0x4000_7408;
    const OPAMP1_CSR: u32 = 0x4000_7800;
    const COMP1_CSR: u32 = 0x4001_0200;

    // Drive ~1000 mV onto the shared analog bus via DAC CH1 (1241 / 4095 * 3300 ≈ 1000 mV).
    wr32(&mut mem, DAC_CR, 1); // EN1
    wr32(&mut mem, DAC_DHR12R1, 1241);

    // Enable COMP1 (EN@0) and OPAMP1 in Follower mode (OPAMODE=3@bits 3:2, OPAEN@0).
    wr32(&mut mem, COMP1_CSR, 1);
    wr32(&mut mem, OPAMP1_CSR, 1 | (3 << 2));
    mem.tick_by(1);
    assert_eq!(
        rd32(&mut mem, COMP1_CSR) & (1 << 30),
        0,
        "OPAMP1 follower keeps ~1000 mV below COMP1 1650 mV threshold"
    );

    // Switch OPAMP1 to PGA mode (OPAMODE=2@bits 3:2, PGA_GAIN=0 -> ×2 => ~2000 mV).
    wr32(&mut mem, OPAMP1_CSR, 1 | (2 << 2));
    mem.tick_by(1);
    assert_ne!(
        rd32(&mut mem, COMP1_CSR) & (1 << 30),
        0,
        "OPAMP1 PGA ×2 drives ~2000 mV above COMP1 threshold"
    );
}
