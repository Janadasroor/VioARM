//! STM32L5 (`stm32l552` / `stm32l562`) P1 audit regression tests (RM0438).

use vioarm_core::board::stm32l562;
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
fn l5_tim3_4_6_7_are_16bit_while_tim2_and_tim5_are_32bit() {
    const TIM2: u32 = 0x4000_0000;
    const TIM3: u32 = 0x4000_0400;
    const TIM4: u32 = 0x4000_0800;
    const TIM5: u32 = 0x4000_0C00;
    const TIM6: u32 = 0x4000_1000;
    const TIM7: u32 = 0x4000_1400;
    const CR1: u32 = 0x00;
    const SR: u32 = 0x10;
    const CNT: u32 = 0x24;
    const ARR: u32 = 0x2C;

    let mut mem = stm32l562();

    // 16-bit timers (TIM3, TIM4, TIM6, TIM7): starting at 0xFFFE with ARR = 0x1_FFFF
    // wraps at 0xFFFF -> sets UIF and wraps CNT below 0x10.
    for (label, base) in [
        ("TIM3", TIM3),
        ("TIM4", TIM4),
        ("TIM6", TIM6),
        ("TIM7", TIM7),
    ] {
        w32(&mut mem, base + ARR, 0x0001_FFFF);
        w32(&mut mem, base + CNT, 0x0000_FFFE);
        w32(&mut mem, base + SR, 0);
        w32(&mut mem, base + CR1, 1); // CEN
        mem.tick_by(4);
        assert_ne!(
            r32(&mut mem, base + SR) & 1,
            0,
            "{label} must wrap at 16-bit 0xFFFF"
        );
        assert!(
            r32(&mut mem, base + CNT) < 0x10,
            "{label} CNT must stay 16-bit after wrap"
        );
    }

    // 32-bit timers (TIM2, TIM5): starting at 0xFFFE with ARR = 0x1_FFFF advances past 0x1_0000.
    for (label, base) in [("TIM2", TIM2), ("TIM5", TIM5)] {
        w32(&mut mem, base + ARR, 0x0001_FFFF);
        w32(&mut mem, base + CNT, 0x0000_FFFE);
        w32(&mut mem, base + SR, 0);
        w32(&mut mem, base + CR1, 1); // CEN
        mem.tick_by(4);
        assert_eq!(
            r32(&mut mem, base + SR) & 1,
            0,
            "{label} (32-bit) must not wrap at 0xFFFF"
        );
        assert!(
            r32(&mut mem, base + CNT) >= 0x0001_0000,
            "{label} CNT must exceed 16-bit range"
        );
    }
}

#[test]
fn l5_tim4_irq47_tim5_irq48_single_irq_and_lptim2_irq68() {
    const TIM4: u32 = 0x4000_0800;
    const TIM5: u32 = 0x4000_0C00;
    const LPTIM2: u32 = 0x4000_9400;
    const NVIC_ISER1: u32 = 0xE000_E104; // IRQs 32..63 (47=bit15, 48=bit16)
    const NVIC_ISER2: u32 = 0xE000_E108; // IRQs 64..95 (68=bit4)

    let mut mem = stm32l562();
    w32(&mut mem, NVIC_ISER1, (1 << (47 - 32)) | (1 << (48 - 32)));
    w32(&mut mem, NVIC_ISER2, 1 << (68 - 64));

    // 1. TIM5 update raises IRQ 48 (not IRQ 47).
    w32(&mut mem, TIM5 + 0x0C, 1); // DIER.UIE
    w32(&mut mem, TIM5 + 0x14, 1); // EGR.UG
    mem.tick_by(1);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 48),
        "TIM5 must pend IRQ 48"
    );
    mem.acknowledge_exception(16 + 48);
    w32(&mut mem, TIM5 + 0x10, 0); // clear TIM5 SR.UIF before ISR return
    mem.note_exception_return(16 + 48);

    // 2. TIM4 CC1 raises IRQ 47 (single-IRQ mode, not split to IRQ 48).
    w32(&mut mem, TIM4 + 0x0C, 1 << 1); // DIER.CC1IE
    w32(&mut mem, TIM4 + 0x14, 1 << 1); // EGR.CC1G
    mem.tick_by(1);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 47),
        "TIM4 CC1 must pend single IRQ 47"
    );
    mem.acknowledge_exception(16 + 47);
    w32(&mut mem, TIM4 + 0x10, 0); // clear TIM4 SR before ISR return
    mem.note_exception_return(16 + 47);

    // 3. LPTIM2 ARR match raises IRQ 68 (not LPTIM1 IRQ 67).
    w32(&mut mem, LPTIM2 + 0x08, 1 << 1); // IER.ARRMIE@1
    w32(&mut mem, LPTIM2 + 0x10, 1); // CR.ENABLE@0
    w32(&mut mem, LPTIM2 + 0x18, 2); // ARR = 2
    w32(&mut mem, LPTIM2 + 0x10, 1 | (1 << 2)); // ENABLE | CNTSTRT
    mem.tick_by(8);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 68),
        "LPTIM2 must pend IRQ 68 (not LPTIM1 IRQ 67)"
    );
}

#[test]
fn l5_octospi1_en_sets_sr_at_0x20_without_clobbering_dcr3_at_0x10() {
    const OCTOSPI1: u32 = 0x4402_1000;
    const CR: u32 = OCTOSPI1 + 0x00;
    const DCR3: u32 = OCTOSPI1 + 0x10;
    const SR: u32 = OCTOSPI1 + 0x20;

    let mut mem = stm32l562();

    // Write DCR3@0x10 with bit 0 clear, then enable OCTOSPI1.CR.EN@0.
    w32(&mut mem, DCR3, 0x0002_0000);
    w32(&mut mem, CR, 1);
    assert_eq!(
        r32(&mut mem, DCR3),
        0x0002_0000,
        "OCTOSPI1 DCR3@0x10 must not be clobbered by CR.EN"
    );
    assert_ne!(
        r32(&mut mem, SR) & 1,
        0,
        "OCTOSPI1 SR@0x20 bit 0 must set on CR.EN"
    );
}
