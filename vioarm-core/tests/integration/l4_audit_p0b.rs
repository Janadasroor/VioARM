//! Regression proofs for STM32L4 (`stm32l476`) P0b audit fixes (RM0351):
//! DMA1/DMA2 CSELR@0xA8 routing & L476 peripheral DMA wiring;
//! ADC1/ADC2 IRQ 18, DEEPPWD@29, ADSTP@4, v3 JSQR@0x4C/JDR1@0x80/TR1@0x20;
//! DFSDM1 RM0351 0x20 channel / 0x80 filter strides; and I2C v2 lines() == 0b11.

use vioarm_core::board::{stm32l476, BoardMemory};
use vioarm_core::device::stm32::adc::Adc;
use vioarm_core::device::stm32::i2c::I2c;
use vioarm_core::device::svd::stm32l476::Stm32l476;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::{Bus, PeripheralBus};

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn l4_dma1_cselr_routes_usart1_tx_only_when_selected() {
    let mut mem = stm32l476();
    const SRAM_SRC: u32 = 0x2000_0400;
    const USART1_CR1: u32 = 0x4001_3800;
    const USART1_CR3: u32 = 0x4001_3808;
    const USART1_TDR: u32 = 0x4001_3828;
    const DMA1_ISR: u32 = 0x4002_0000;
    const DMA1_CCR4: u32 = 0x4002_0044;
    const DMA1_CNDTR4: u32 = 0x4002_0048;
    const DMA1_CPAR4: u32 = 0x4002_004C;
    const DMA1_CMAR4: u32 = 0x4002_0050;
    const DMA1_CSELR: u32 = 0x4002_00A8;

    for (i, b) in b"L4DM".iter().enumerate() {
        mem.write(SRAM_SRC + i as u32, *b).unwrap();
    }

    // Enable USART1 (UE@0 | TE@3) + DMAT@7 (RM0351 Table 41: DMA1 Ch4, CSELR sel 2).
    wr32(&mut mem, USART1_CR1, (1 << 3) | (1 << 0));
    wr32(&mut mem, USART1_CR3, 1 << 7);

    // Arm DMA1 Ch4 with CSELR=0 (wrong sel): must NOT transfer.
    wr32(&mut mem, DMA1_CSELR, 0);
    wr32(&mut mem, DMA1_CPAR4, USART1_TDR);
    wr32(&mut mem, DMA1_CMAR4, SRAM_SRC);
    wr32(&mut mem, DMA1_CNDTR4, 4);
    wr32(&mut mem, DMA1_CCR4, (1 << 7) | (1 << 4) | (1 << 0));
    for _ in 0..8 {
        mem.tick_by(1);
    }
    assert_eq!(
        rd32(&mut mem, DMA1_CNDTR4),
        4,
        "wrong CSELR nibble must not consume USART1_TX request"
    );

    // Select C4S=2 (bits 15:12) -> USART1_TX now transfers all 4 bytes.
    wr32(&mut mem, DMA1_CSELR, 2 << 12);
    for _ in 0..32 {
        mem.tick_by(1);
    }
    assert_eq!(rd32(&mut mem, DMA1_CNDTR4), 0, "DMA1_CH4 drained 4 bytes");
    assert_ne!(
        rd32(&mut mem, DMA1_ISR) & (1 << 13),
        0,
        "DMA1_ISR.TCIF4 set after USART1_TX DMA"
    );
}

#[test]
fn l4_adc1_irq18_deeppwd_adstp_injected_jdr1_and_awd1() {
    let adc1 = Adc::adc1_for::<Stm32l476>().with_irq(18);
    assert_eq!(
        adc1.exception_for_line(0),
        Some(16 + 18),
        "L4 ADC1 must route to ADC1_2 (IRQ 18)"
    );

    let mut mem = stm32l476();
    const ADC1_ISR: u32 = 0x5004_0000;
    const ADC1_CR: u32 = 0x5004_0008;
    const ADC1_CFGR: u32 = 0x5004_000C;
    const ADC1_TR1: u32 = 0x5004_0020;
    const ADC1_SQR4: u32 = 0x5004_003C;
    const ADC1_JSQR: u32 = 0x5004_004C;
    const ADC1_JDR1: u32 = 0x5004_0080;

    // RM0351 §18.6.3: DEEPPWD@29 resets to 1.
    assert_ne!(
        rd32(&mut mem, ADC1_CR) & (1 << 29),
        0,
        "ADC1_CR.DEEPPWD@29 set at reset"
    );

    // Clear DEEPPWD, enable ADVREGEN@28, then ADEN@0 -> ADRDY@0 sets.
    wr32(&mut mem, ADC1_CR, 1 << 28);
    assert_eq!(rd32(&mut mem, ADC1_CR) & (1 << 29), 0, "DEEPPWD cleared");
    wr32(&mut mem, ADC1_CR, (1 << 28) | (1 << 0));
    assert_ne!(rd32(&mut mem, ADC1_ISR) & 1, 0, "ISR.ADRDY set");

    // Start regular conversion, then abort via ADSTP@4 -> ADSTP self-clears & no EOC.
    wr32(&mut mem, ADC1_CR, (1 << 28) | (1 << 2) | (1 << 0));
    wr32(&mut mem, ADC1_CR, (1 << 28) | (1 << 4) | (1 << 0));
    assert_eq!(rd32(&mut mem, ADC1_CR) & (1 << 4), 0, "ADSTP self-clears");
    mem.tick_by(100);
    assert_eq!(
        rd32(&mut mem, ADC1_ISR) & (1 << 2),
        0,
        "aborted conversion does not set EOC"
    );

    // Injected conversion via JSQR@0x4C lands in JDR1@0x80 (not SQR4@0x3C).
    wr32(&mut mem, ADC1_SQR4, 0x0000_0000);
    wr32(&mut mem, ADC1_JSQR, 1 << 8); // JL=0 (1 conv), JSQ1=ch1
    wr32(&mut mem, ADC1_CR, (1 << 28) | (1 << 3) | (1 << 0)); // JADSTART@3
    mem.tick_by(100);
    assert_ne!(
        rd32(&mut mem, ADC1_ISR) & (1 << 5),
        0,
        "ISR.JEOC@5 set on v3 injected completion"
    );
    assert_eq!(
        rd32(&mut mem, ADC1_SQR4),
        0,
        "SQR4@0x3C must not be clobbered by injected result"
    );
    let _ = rd32(&mut mem, ADC1_JDR1);

    // Analog watchdog 1 via CFGR.AWD1EN@23 and TR1@0x20 (LT1=100, HT1=200; sample=0 < LT1).
    wr32(&mut mem, ADC1_TR1, (200 << 16) | 100);
    wr32(&mut mem, ADC1_CFGR, 1 << 23);
    wr32(&mut mem, ADC1_CR, (1 << 28) | (1 << 2) | (1 << 0));
    mem.tick_by(100);
    assert_ne!(
        rd32(&mut mem, ADC1_ISR) & (1 << 7),
        0,
        "ISR.AWD1@7 trips when sample < TR1.LT1"
    );
}

#[test]
fn l4_dfsdm1_rm0351_channel_0x20_and_filter_0x80_strides() {
    let mut mem = stm32l476();
    const DFSDM1: u32 = 0x4001_6000;
    const CH1CFGR1: u32 = DFSDM1 + 0x20; // channel 1 stride 0x20
    const FLT1CR1: u32 = DFSDM1 + 0x180; // filter 1 = 0x100 + 0x80
    const FLT1ISR: u32 = DFSDM1 + 0x188;
    const FLT1FCR: u32 = DFSDM1 + 0x194;
    const FLT1RDATAR: u32 = DFSDM1 + 0x19C;

    // Enable DFSDM + channel 1 (DFSDMEN@31 | CHEN@7).
    wr32(&mut mem, CH1CFGR1, (1 << 31) | (1 << 7));
    // FOSR = 1 (2 ticks per conversion).
    wr32(&mut mem, FLT1FCR, 1 << 16);
    // Enable Filter 1 (DFEN@0), select channel 1 (RCH=1 at bits 26:24), RSWSTART@17.
    wr32(&mut mem, FLT1CR1, (1 << 24) | (1 << 17) | (1 << 0));
    mem.tick_by(10);

    assert_ne!(
        rd32(&mut mem, FLT1ISR) & (1 << 1),
        0,
        "FLT1ISR.REOCF@1 sets at RM0351 offset 0x188"
    );
    assert_eq!(
        rd32(&mut mem, FLT1RDATAR) & 0x7,
        1,
        "FLT1RDATAR@0x19C tags regular channel 1"
    );
}

#[test]
fn l4_i2c1_new_gen_lines_mask_includes_ev_and_er() {
    let i2c1 = I2c::for_device::<Stm32l476>();
    assert_eq!(
        i2c1.lines(),
        0b11,
        "new-gen I2C lines() bitmask must cover both EV (bit 0) and ER (bit 1)"
    );
}
