//! Regression proofs for STM32F1 (`stm32f103`) P1 and P2 audit fixes (RM0008):
//! UART4 -> DMA2 CH5/CH3 wiring; SPI 16-bit DFF mode; TIM2/TIM5 16-bit width;
//! TIM1 RCR repetition counter & 4-line IRQs; and GPIO LCKR lock FSM.

use vioarm_core::board::{stm32f103, BoardMemory};
use vioarm_core::device::stm32::spi::Spi;
use vioarm_core::device::stm32::timer::Timer;
use vioarm_core::device::{InterruptSource, Peripheral};
use vioarm_core::mem::{Bus, PeripheralBus};

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn f1_uart4_dma2_ch5_tx_transfer() {
    let mut mem = stm32f103();
    const SRAM_SRC: u32 = 0x2000_0300;
    const UART4_DR: u32 = 0x4000_4C04;
    const UART4_CR1: u32 = 0x4000_4C0C;
    const UART4_CR3: u32 = 0x4000_4C14;
    const DMA2_ISR: u32 = 0x4002_0400;
    const DMA2_CCR5: u32 = 0x4002_0458;
    const DMA2_CNDTR5: u32 = 0x4002_045C;
    const DMA2_CPAR5: u32 = 0x4002_0460;
    const DMA2_CMAR5: u32 = 0x4002_0464;

    for (i, b) in b"F1DM".iter().enumerate() {
        mem.write(SRAM_SRC + i as u32, *b).unwrap();
    }

    // Enable UART4 (UE@13 | TE@3) and DMAT@7 (routes to DMA2 Ch5 per RM0008 Table 79).
    wr32(&mut mem, UART4_CR1, (1 << 13) | (1 << 3));
    wr32(&mut mem, UART4_CR3, 1 << 7);

    // DMA2 Ch5: DIR=1 (M2P)@4 | MINC@7 | EN@0.
    wr32(&mut mem, DMA2_CPAR5, UART4_DR);
    wr32(&mut mem, DMA2_CMAR5, SRAM_SRC);
    wr32(&mut mem, DMA2_CNDTR5, 4);
    wr32(&mut mem, DMA2_CCR5, (1 << 7) | (1 << 4) | (1 << 0));

    for _ in 0..32 {
        mem.tick_by(1);
    }

    assert_eq!(
        rd32(&mut mem, DMA2_CNDTR5),
        0,
        "DMA2_CH5 drained all 4 bytes"
    );
    assert_ne!(
        rd32(&mut mem, DMA2_ISR) & (1 << 17),
        0,
        "DMA2_ISR.TCIF5 set after UART4 TX DMA"
    );
}

#[test]
fn f1_spi1_16bit_dff_frame() {
    let mut spi = Spi::spi1();
    const BASE: u32 = 0x4001_3000;
    const CR1: u32 = BASE;
    const SR: u32 = BASE + 0x08;
    const DR: u32 = BASE + 0x0C;

    let write_u32 = |dev: &mut Spi, addr: u32, val: u32| {
        for (i, b) in val.to_le_bytes().into_iter().enumerate() {
            dev.write(addr + i as u32, b).unwrap();
        }
    };
    let read_u32 = |dev: &mut Spi, addr: u32| -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = dev.read(addr + i as u32).unwrap();
        }
        u32::from_le_bytes(bytes)
    };

    // 16-bit mode (DFF@11 | SSM@9 | SSI@8 | SPE@6 | MSTR@2).
    write_u32(
        &mut spi,
        CR1,
        (1 << 11) | (1 << 9) | (1 << 8) | (1 << 6) | (1 << 2),
    );
    spi.drive_inputs(0xBEEF);
    write_u32(&mut spi, DR, 0xA55A);
    for _ in 0..64 {
        spi.tick(1);
    }
    assert_ne!(read_u32(&mut spi, SR) & 1, 0, "RXNE set in 16-bit DFF mode");
    assert_eq!(
        read_u32(&mut spi, DR),
        0xBEEF,
        "16-bit DFF mode returns full 16-bit RX word in DR"
    );
    assert_eq!(
        spi.drain_output().as_slice(),
        &[0xA5, 0x5A],
        "16-bit DFF mode shifts both bytes of 0xA55A onto MOSI"
    );
}

#[test]
fn f1_tim2_and_tim5_are_16bit() {
    let mut mem = stm32f103();
    for (name, base) in [("TIM2", 0x4000_0000u32), ("TIM5", 0x4000_0C00u32)] {
        let cr1 = base;
        let sr = base + 0x10;
        let cnt = base + 0x24;
        let arr = base + 0x2C;

        // Write 32-bit ARR and CNT=0xFFFF: on 16-bit F1 TIM2/TIM5, CNT wraps at 0xFFFF.
        wr32(&mut mem, arr, 0xFFFF_FFFF);
        wr32(&mut mem, cnt, 0xFFFF);
        wr32(&mut mem, sr, 0);
        wr32(&mut mem, cr1, 1); // CEN=1

        mem.tick_by(1);

        assert_eq!(
            rd32(&mut mem, cnt),
            0,
            "{name} CNT must wrap at 16 bits (0xFFFF -> 0)"
        );
        assert_ne!(
            rd32(&mut mem, sr) & 1,
            0,
            "{name} UIF must set on 16-bit wrap"
        );
    }
}

#[test]
fn f1_tim1_rcr_repetition_and_4line_irqs() {
    let tim1 = Timer::tim1();
    // RM0008 Table 61: TIM1 has 4 IRQ lines: BRK(24), UP(25), TRG_COM(26), CC(27).
    assert_eq!(tim1.lines(), 0b1111, "TIM1 exposes 4 IRQ lines");
    assert_eq!(tim1.exception_for_line(0), Some(16 + 24), "TIM1_BRK");
    assert_eq!(tim1.exception_for_line(1), Some(16 + 25), "TIM1_UP");
    assert_eq!(tim1.exception_for_line(2), Some(16 + 26), "TIM1_TRG_COM");
    assert_eq!(tim1.exception_for_line(3), Some(16 + 27), "TIM1_CC");

    let mut mem = stm32f103();
    const TIM1_CR1: u32 = 0x4001_2C00;
    const TIM1_SR: u32 = 0x4001_2C10;
    const TIM1_EGR: u32 = 0x4001_2C14;
    const TIM1_ARR: u32 = 0x4001_2C2C;
    const TIM1_RCR: u32 = 0x4001_2C30;

    // ARR=1 (wraps every 2 ticks), RCR=2 -> UIF fires only on the 3rd overflow (6 ticks).
    wr32(&mut mem, TIM1_ARR, 1);
    wr32(&mut mem, TIM1_RCR, 2);
    wr32(&mut mem, TIM1_EGR, 1); // UG reloads rep_cnt = RCR = 2
    wr32(&mut mem, TIM1_SR, 0);
    wr32(&mut mem, TIM1_CR1, 1); // CEN=1

    // First 2 overflows (4 ticks): rep_cnt decrements 2->1->0, UIF stays 0.
    for _ in 0..4 {
        mem.tick_by(1);
    }
    assert_eq!(
        rd32(&mut mem, TIM1_SR) & 1,
        0,
        "UIF suppressed while RCR repetition counter > 0"
    );

    // 3rd overflow (2 more ticks): rep_cnt == 0 -> UIF sets.
    mem.tick_by(1);
    mem.tick_by(1);
    assert_ne!(
        rd32(&mut mem, TIM1_SR) & 1,
        0,
        "UIF fires after RCR+1 overflows"
    );
}

#[test]
fn f1_gpio_lckr_lock_fsm_protects_crl_and_crh() {
    let mut mem = stm32f103();
    const GPIOA_CRL: u32 = 0x4001_0800;
    const GPIOA_LCKR: u32 = 0x4001_0818;
    const LCKK: u32 = 1 << 16;

    // Set pin 0 = 0x3 (50 MHz push-pull output), pin 1 = 0x4 (floating input).
    wr32(&mut mem, GPIOA_CRL, 0x4444_4443);
    assert_eq!(rd32(&mut mem, GPIOA_CRL) & 0xFF, 0x43);

    // Broken sequence (missing LCKK=0 step) must NOT lock.
    wr32(&mut mem, GPIOA_LCKR, LCKK | 0x1);
    wr32(&mut mem, GPIOA_LCKR, LCKK | 0x1);
    assert_eq!(
        rd32(&mut mem, GPIOA_LCKR) & LCKK,
        0,
        "broken seq does not lock"
    );

    // Valid RM0008 §9.2.8 sequence locking pin 0 only: 1 -> 0 -> 1 -> read.
    wr32(&mut mem, GPIOA_LCKR, LCKK | 0x1);
    wr32(&mut mem, GPIOA_LCKR, 0x1);
    wr32(&mut mem, GPIOA_LCKR, LCKK | 0x1);
    let _ = rd32(&mut mem, GPIOA_LCKR);
    assert_eq!(
        rd32(&mut mem, GPIOA_LCKR),
        LCKK | 0x1,
        "LCKK must read 1 after valid lock sequence"
    );

    // Attempt to overwrite both pin 0 and pin 1 in CRL:
    // pin 0 must remain 0x3 (locked), pin 1 must update to 0x2 (unlocked).
    wr32(&mut mem, GPIOA_CRL, 0x4444_4428);
    assert_eq!(
        rd32(&mut mem, GPIOA_CRL) & 0xFF,
        0x23,
        "locked pin 0 preserved while unlocked pin 1 updated"
    );

    // LCKR itself stays frozen once locked.
    wr32(&mut mem, GPIOA_LCKR, 0);
    assert_eq!(rd32(&mut mem, GPIOA_LCKR), LCKK | 0x1);
}
