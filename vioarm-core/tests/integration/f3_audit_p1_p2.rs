//! Regression tests for STM32F3 P1 and P2 audit fixes (RM0316).

use vioarm_core::board::stm32f303xe;
use vioarm_core::device::analog::AnalogBusState;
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
fn f3_adc_advregen_no_deeppwd_cfgr_align_and_dmaen_bit0() {
    let mut mem = stm32f303xe();
    const ADC1: u32 = 0x5000_0000;
    const ADC1_ISR: u32 = ADC1 + 0x00;
    const ADC1_CR: u32 = ADC1 + 0x08;
    const ADC1_CFGR: u32 = ADC1 + 0x0C;
    const ADC1_DR: u32 = ADC1 + 0x40;
    const ADC1_JDR1: u32 = ADC1 + 0x80;

    // 1. RM0316 §15.3.2: F3 has 2-bit ADVREGEN[29:28], no DEEPPWD@29 reset latch.
    assert_eq!(
        rd32(&mut mem, ADC1_CR) & (1 << 29),
        0,
        "F3 ADC1_CR must reset with bit 29 = 0 (no DEEPPWD)"
    );
    // Standard F3 regulator enable sequence: 00 -> 01, then ADEN=1.
    wr32(&mut mem, ADC1_CR, 0);
    wr32(&mut mem, ADC1_CR, 1 << 28);
    assert_eq!(rd32(&mut mem, ADC1_CR) & (0x3 << 28), 1 << 28);
    wr32(&mut mem, ADC1_CR, (1 << 28) | 1); // ADEN=1
    assert_ne!(rd32(&mut mem, ADC1_ISR) & 1, 0, "ADEN=1 sets ISR.ADRDY");
    // Writing ADVREGEN=10 (bit 29) must not trigger G4/L4 DEEPPWD forced clear of ADEN.
    wr32(&mut mem, ADC1_CR, (2 << 28) | 1);
    assert_ne!(
        rd32(&mut mem, ADC1_CR) & 1,
        0,
        "ADVREGEN[29]=1 must not act as DEEPPWD clearing ADEN"
    );
    wr32(&mut mem, ADC1_CR, (1 << 28) | 1);

    // 2. CFGR.ALIGN@5 left-aligns regular and injected conversions on F3.
    let bus = mem.analog_handle();
    AnalogBusState::set_millivolts(&bus, 1650); // mid-scale (~2048)

    // Right-aligned first:
    wr32(&mut mem, ADC1_CFGR, 0);
    wr32(&mut mem, ADC1_CR, (1 << 28) | 1 | (1 << 2)); // ADSTART
    mem.tick_by(64);
    let raw = rd32(&mut mem, ADC1_DR);
    assert!(
        raw > 1900 && raw < 2200,
        "unexpected right-aligned code: {raw}"
    );

    // Left-aligned (CFGR.ALIGN@5 = 1):
    wr32(&mut mem, ADC1_CFGR, 1 << 5);
    wr32(&mut mem, ADC1_CR, (1 << 28) | 1 | (1 << 2)); // ADSTART
    mem.tick_by(64);
    assert_eq!(
        rd32(&mut mem, ADC1_DR),
        raw << 4,
        "CFGR.ALIGN@5 must left-align regular DR by 4 bits"
    );

    // Injected conversion (JADSTART@3) also respects CFGR.ALIGN@5:
    wr32(&mut mem, ADC1_CR, (1 << 28) | 1 | (1 << 3)); // JADSTART
    mem.tick_by(64);
    assert_eq!(
        rd32(&mut mem, ADC1_JDR1),
        raw << 4,
        "CFGR.ALIGN@5 must left-align injected JDR1 by 4 bits"
    );

    // 3. CFGR.DMAEN is bit 0 only; DMACFG@1 alone must NOT trigger DMA1_CH1.
    const DMA1: u32 = 0x4002_0000;
    const CH1_CCR: u32 = DMA1 + 0x08;
    const CH1_CNDTR: u32 = DMA1 + 0x0C;
    const CH1_CPAR: u32 = DMA1 + 0x10;
    const CH1_CMAR: u32 = DMA1 + 0x14;
    const DST: u32 = 0x2000_2000;

    wr32(&mut mem, DST, 0);
    wr32(&mut mem, CH1_CPAR, ADC1_DR);
    wr32(&mut mem, CH1_CMAR, DST);
    wr32(&mut mem, CH1_CNDTR, 1);
    // PSIZE=16-bit (1<<8), MSIZE=16-bit (1<<10), MINC (1<<7), EN (1<<0)
    wr32(&mut mem, CH1_CCR, (1 << 10) | (1 << 8) | (1 << 7) | 1);

    // Set DMACFG@1 only (DMAEN@0 = 0):
    wr32(&mut mem, ADC1_CFGR, 1 << 1);
    wr32(&mut mem, ADC1_CR, (1 << 28) | 1 | (1 << 2));
    mem.tick_by(64);
    assert_eq!(
        rd32(&mut mem, CH1_CNDTR),
        1,
        "CFGR.DMACFG@1 without DMAEN@0 must not trigger DMA"
    );

    // Now set DMAEN@0 = 1:
    wr32(&mut mem, ADC1_CFGR, 1 << 0);
    wr32(&mut mem, ADC1_CR, (1 << 28) | 1 | (1 << 2));
    mem.tick_by(64);
    assert_eq!(
        rd32(&mut mem, CH1_CNDTR),
        0,
        "CFGR.DMAEN@0 must trigger DMA1_CH1 transfer"
    );
    assert_eq!(rd32(&mut mem, DST) & 0xFFFF, raw);
}

#[test]
fn f3_adc3_4_dual_simultaneous_mode_populates_common_cdr() {
    let mut mem = stm32f303xe();
    const ADC3: u32 = 0x5000_0400;
    const ADC4: u32 = 0x5000_0500;
    const ADC34_CSR: u32 = 0x5000_0700;
    const ADC34_CCR: u32 = 0x5000_0708;
    const ADC34_CDR: u32 = 0x5000_070C;

    // Enable ADC3 (master) and ADC4 (slave).
    wr32(&mut mem, ADC3 + 0x08, (1 << 28) | 1);
    wr32(&mut mem, ADC4 + 0x08, (1 << 28) | 1);

    // Configure ADC3_4_CCR.DUAL = 6 (regular simultaneous mode).
    wr32(&mut mem, ADC34_CCR, 6);

    let bus = mem.analog_handle();
    AnalogBusState::set_millivolts(&bus, 1650);

    // Start master ADC3 only; slave ADC4 should auto-start and populate CDR[31:16].
    wr32(&mut mem, ADC3 + 0x08, (1 << 28) | 1 | (1 << 2));
    mem.tick_by(64);
    mem.tick_by(64);

    let cdr = rd32(&mut mem, ADC34_CDR);
    let mst = cdr & 0xFFFF;
    let slv = (cdr >> 16) & 0xFFFF;
    assert!(
        mst > 1900 && mst < 2200,
        "ADC3 master CDR low halfword: {mst}"
    );
    assert!(
        slv > 1900 && slv < 2200,
        "ADC4 slave CDR high halfword: {slv}"
    );

    let csr = rd32(&mut mem, ADC34_CSR);
    assert_ne!(csr & (1 << 2), 0, "ADC34_CSR.EOC_MST should be set");
    assert_ne!(csr & (1 << 18), 0, "ADC34_CSR.EOC_SLV should be set");
}

#[test]
fn f3_opamp_vm_sel_encoding_and_comp4_to_comp7_slots() {
    let mut mem = stm32f303xe();
    const OPAMP1_CR: u32 = 0x4001_0038;
    const COMP4_CSR: u32 = 0x4001_0028;
    const COMP7_CSR: u32 = 0x4001_0034;

    let bus = mem.analog_handle();
    AnalogBusState::set_millivolts(&bus, 600);

    // RM0316 §25.5.1: F3 VM_SEL[6:5] = 3 (0b11) is follower (gain = 1).
    wr32(&mut mem, OPAMP1_CR, 1 | (3 << 5));
    mem.tick_by(4);
    assert_eq!(
        AnalogBusState::millivolts(&bus),
        Some(600),
        "F3 OPAMP VM_SEL=3 must act as unity-gain follower"
    );

    // VM_SEL[6:5] = 2 (0b10) is PGA; PGA_GAIN[17:14] = 0 -> x2 (600mV -> 1200mV).
    wr32(&mut mem, OPAMP1_CR, 1 | (2 << 5) | (0 << 14));
    mem.tick_by(4);
    assert_eq!(
        AnalogBusState::millivolts(&bus),
        Some(1200),
        "F3 OPAMP VM_SEL=2 PGA_GAIN=0 must amplify x2"
    );

    // PGA_GAIN = 1 -> x4 (600mV -> 2400mV).
    wr32(&mut mem, OPAMP1_CR, 1 | (2 << 5) | (1 << 14));
    mem.tick_by(4);
    assert_eq!(
        AnalogBusState::millivolts(&bus),
        Some(2400),
        "F3 OPAMP VM_SEL=2 PGA_GAIN=1 must amplify x4"
    );

    // Disable OPAMP1 so we can drive the analog bus directly for COMP4..COMP7.
    wr32(&mut mem, OPAMP1_CR, 0);

    // COMP4 (0x4001_0028) and COMP7 (0x4001_0034): enable with bus high (2400mV > VDDA/2).
    wr32(&mut mem, COMP4_CSR, 1);
    wr32(&mut mem, COMP7_CSR, 1);
    mem.tick_by(4);
    assert_ne!(
        rd32(&mut mem, COMP4_CSR) & (1 << 30),
        0,
        "COMP4_CSR.COMP4OUT@30 must assert above threshold"
    );
    assert_ne!(
        rd32(&mut mem, COMP7_CSR) & (1 << 30),
        0,
        "COMP7_CSR.COMP7OUT@30 must assert above threshold"
    );

    // Drop bus below threshold (500mV < VDDA/2): both COMP4OUT and COMP7OUT clear.
    AnalogBusState::set_millivolts(&bus, 500);
    mem.tick_by(4);
    assert_eq!(rd32(&mut mem, COMP4_CSR) & (1 << 30), 0);
    assert_eq!(rd32(&mut mem, COMP7_CSR) & (1 << 30), 0);
}

#[test]
fn f3_usart_rqr_flush_and_tim1_tim8_tim20_16bit_rcr() {
    let mut mem = stm32f303xe();

    // 1. USART1 RQR@0x18: RXFRQ@3 clears ISR.RXNE@5, TXFRQ@4 keeps ISR.TXE@7 set.
    const USART1: u32 = 0x4001_3800;
    const USART1_CR1: u32 = USART1 + 0x00;
    const USART1_RQR: u32 = USART1 + 0x18;
    const USART1_ISR: u32 = USART1 + 0x1C;

    wr32(&mut mem, USART1_CR1, (1 << 3) | (1 << 2) | 1); // TE | RE | UE
    assert!(mem.drive_device("usart1", b"Z"));
    assert_ne!(
        rd32(&mut mem, USART1_ISR) & (1 << 5),
        0,
        "injected byte must latch ISR.RXNE@5"
    );
    wr32(&mut mem, USART1_RQR, 1 << 3); // RXFRQ
    assert_eq!(
        rd32(&mut mem, USART1_ISR) & (1 << 5),
        0,
        "RQR.RXFRQ@3 must flush RDR and clear ISR.RXNE@5"
    );
    assert_eq!(rd32(&mut mem, USART1_RQR), 0, "RQR is write-only (reads 0)");
    wr32(&mut mem, USART1_RQR, 1 << 4); // TXFRQ
    assert_ne!(rd32(&mut mem, USART1_ISR) & (1 << 7), 0);
    assert_eq!(rd32(&mut mem, USART1_RQR), 0);

    // 2. TIM1, TIM8, TIM20 have 16-bit RCR (RM0316 §20.4.13); TIM15 stays 8-bit.
    for base in [0x4001_2C00u32, 0x4001_3400, 0x4001_5000] {
        wr32(&mut mem, base + 0x30, 0x0104); // RCR = 260 (> 255)
        assert_eq!(
            rd32(&mut mem, base + 0x30),
            0x0104,
            "TIM@{base:#010x} RCR must retain 16-bit value"
        );
    }
    wr32(&mut mem, 0x4001_4000 + 0x30, 0x0104); // TIM15 RCR is 8-bit
    assert_eq!(rd32(&mut mem, 0x4001_4000 + 0x30), 0x04);

    // Verify TIM1 16-bit repetition counter actually counts 261 overflows before UIF.
    const TIM1: u32 = 0x4001_2C00;
    wr32(&mut mem, TIM1 + 0x28, 0); // PSC = 0
    wr32(&mut mem, TIM1 + 0x2C, 1); // ARR = 1 (overflow every 2 ticks)
    wr32(&mut mem, TIM1 + 0x30, 260); // RCR = 260 -> UIF on 261st overflow
    wr32(&mut mem, TIM1 + 0x14, 1); // EGR.UG reloads rep_cnt = 260
    wr32(&mut mem, TIM1 + 0x10, 0); // clear SR.UIF
    wr32(&mut mem, TIM1 + 0x00, 1); // CR1.CEN = 1

    // After 200 ticks (100 overflows), UIF must still be 0.
    mem.tick_by(200);
    assert_eq!(
        rd32(&mut mem, TIM1 + 0x10) & 1,
        0,
        "TIM1 UIF must not fire before 261 overflows"
    );

    // After another 330 ticks (total 265 overflows > 261), UIF must be set.
    mem.tick_by(330);
    assert_ne!(
        rd32(&mut mem, TIM1 + 0x10) & 1,
        0,
        "TIM1 UIF must fire after RCR+1 (261) overflows"
    );
}
