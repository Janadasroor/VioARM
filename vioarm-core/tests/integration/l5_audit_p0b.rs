//! STM32L5 (`stm32l552` / `stm32l562`) P0b audit regression tests (RM0438).

use vioarm_core::board::{stm32l552, stm32l562};
use vioarm_core::mem::bus::{Bus, PeripheralBus};

fn r32(m: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = m.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

fn drain(m: &mut vioarm_core::board::BoardMemory, name: &str) -> Vec<u8> {
    m.devices_mut()
        .iter_mut()
        .find(|d| d.name() == name)
        .unwrap_or_else(|| panic!("device {name} not mounted"))
        .drain_output()
}

fn r16(m: &mut impl Bus, addr: u32) -> u16 {
    u16::from_le_bytes([m.read(addr).unwrap(), m.read(addr + 1).unwrap()])
}

fn w16(m: &mut impl Bus, addr: u32, val: u16) {
    let b = val.to_le_bytes();
    m.write(addr, b[0]).unwrap();
    m.write(addr + 1, b[1]).unwrap();
}

fn w32(m: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        m.write(addr + i as u32, *b).unwrap();
    }
}

#[test]
fn l5_dma1_ch8_dma2_ch8_and_dmamux1_usart1_tx() {
    const DMA1: u32 = 0x4002_0000;
    const DMA2: u32 = 0x4002_0400;
    const DMAMUX1: u32 = 0x4002_0800;
    const USART1: u32 = 0x4001_3800;
    const SRAM: u32 = 0x2000_0000;
    const NVIC_ISER1: u32 = 0xE000_E104; // IRQs 32..63 (IRQ 36 = bit 4)

    let mut mem = stm32l562();

    // 1. DMA1 Channel 8 (offset 0x08 + 7*0x14 = 0x94) M2M copy + IRQ 36.
    w32(&mut mem, SRAM, 0xCAFE_1234);
    w32(&mut mem, SRAM + 0x10, 0);
    w32(&mut mem, NVIC_ISER1, 1 << (36 - 32));
    let ch8 = DMA1 + 0x08 + 7 * 0x14;
    w32(&mut mem, ch8 + 0x04, 1); // CNDTR8 = 1 word
    w32(&mut mem, ch8 + 0x08, SRAM); // CPAR8 = src
    w32(&mut mem, ch8 + 0x0C, SRAM + 0x10); // CMAR8 = dst
                                            // CCR8: EN@0 | TCIE@1 | PSIZE=2(32-bit)@8 | MSIZE=2(32-bit)@10 | MEM2MEM@14
    w32(
        &mut mem,
        ch8,
        1 | (1 << 1) | (2 << 8) | (2 << 10) | (1 << 14),
    );
    mem.tick_by(4);
    assert_eq!(r32(&mut mem, SRAM + 0x10), 0xCAFE_1234, "DMA1 CH8 M2M copy");
    assert_ne!(
        r32(&mut mem, DMA1) & (1 << (4 * 7 + 1)),
        0,
        "DMA1 ISR.TCIF8 must set"
    );
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 36),
        "DMA1_Channel8 IRQ 36"
    );

    // 2. DMA2 Channel 8 M2M copy.
    w32(&mut mem, SRAM + 0x20, 0xBEEF_5678);
    w32(&mut mem, SRAM + 0x30, 0);
    let d2_ch8 = DMA2 + 0x08 + 7 * 0x14;
    w32(&mut mem, d2_ch8 + 0x04, 1);
    w32(&mut mem, d2_ch8 + 0x08, SRAM + 0x20);
    w32(&mut mem, d2_ch8 + 0x0C, SRAM + 0x30);
    w32(&mut mem, d2_ch8, 1 | (2 << 8) | (2 << 10) | (1 << 14));
    mem.tick_by(4);
    assert_eq!(r32(&mut mem, SRAM + 0x30), 0xBEEF_5678, "DMA2 CH8 M2M copy");

    // 3. DMAMUX1 C0CR = 25 (USART1_TX) routes USART1 TX DMA to DMA1 CH1.
    w32(&mut mem, SRAM + 0x40, u32::from_le_bytes(*b"L5OK"));
    w32(&mut mem, DMAMUX1, 25); // C0CR.DMAREQ_ID = 25 (USART1_TX)
                                // Configure DMA1 CH1: mem -> USART1.TDR (0x28), 4 bytes, MINC@7, DIR@4, EN@0.
    let ch1 = DMA1 + 0x08;
    w32(&mut mem, ch1 + 0x04, 4);
    w32(&mut mem, ch1 + 0x08, USART1 + 0x28); // TDR
    w32(&mut mem, ch1 + 0x0C, SRAM + 0x40);
    w32(&mut mem, ch1, 1 | (1 << 4) | (1 << 7));
    // Enable USART1: CR3.DMAT@7, CR1.UE@0 | TE@3.
    w32(&mut mem, USART1 + 0x08, 1 << 7);
    w32(&mut mem, USART1 + 0x00, 1 | (1 << 3));
    for _ in 0..8 {
        mem.tick_by(16);
    }
    assert_eq!(
        drain(&mut mem, "usart1"),
        b"L5OK",
        "DMAMUX1 req 25 must route USART1_TX to DMA1 CH1"
    );
}

#[test]
fn l5_usb_fs_pma_1kb_and_fdcan1_message_ram() {
    const USB: u32 = 0x4000_D400;
    const USB_CNTR: u32 = USB + 0x40;
    const USB_ISTR: u32 = USB + 0x44;
    const USB_DADDR: u32 = USB + 0x4C;
    const USB_PMA: u32 = 0x4000_D800;
    const FDCAN1: u32 = 0x4000_A400;
    const FDCAN1_CCCR: u32 = FDCAN1 + 0x18;
    const FDCAN1_RAM: u32 = 0x4000_AC00;
    const NVIC_ISER2: u32 = 0xE000_E108; // IRQs 64..95 (IRQ 73 = bit 9)

    let mut mem = stm32l562();

    // 1 KB USB PMA RAM at 0x4000_D800..0x4000_DC00.
    w32(&mut mem, USB_PMA, 0x1122_3344);
    assert_eq!(r32(&mut mem, USB_PMA), 0x1122_3344);
    w32(&mut mem, USB_PMA + 0x3FC, 0x5566_7788);
    assert_eq!(r32(&mut mem, USB_PMA + 0x3FC), 0x5566_7788);

    // USB_FS active behavior: DADDR.EF@7 -> ISTR.CTR@15 + NVIC IRQ 73.
    w32(&mut mem, NVIC_ISER2, 1 << (73 - 64));
    w16(&mut mem, USB_CNTR, 1 << 15); // CTRM, clear FRES
    w16(&mut mem, USB_DADDR, 1 << 7); // EF
    mem.tick_by(2);
    assert_ne!(
        r16(&mut mem, USB_ISTR) & (1 << 15),
        0,
        "USB ISTR.CTR@15 must latch"
    );
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 73),
        "USB_FS IRQ 73 must pend"
    );

    // FDCAN1 Message RAM at 0x4000_AC00..0x4000_B000 + FdcanCut active behavior.
    w32(&mut mem, FDCAN1_RAM, 0xA5A5_5A5A);
    assert_eq!(r32(&mut mem, FDCAN1_RAM), 0xA5A5_5A5A);
    w32(&mut mem, FDCAN1_RAM + 0x3FC, 0xDEAD_BEEF);
    assert_eq!(r32(&mut mem, FDCAN1_RAM + 0x3FC), 0xDEAD_BEEF);
    // CCCR.INIT@0 resets to 1; clearing INIT leaves INIT mode on FdcanCut.
    assert_eq!(r32(&mut mem, FDCAN1_CCCR) & 1, 1);
    w32(&mut mem, FDCAN1_CCCR, 0);
    assert_eq!(r32(&mut mem, FDCAN1_CCCR) & 1, 0);
}

#[test]
fn l5_adc_common_adc1_irq37_dac_split_tsel_and_dfsdm1() {
    const ADC1: u32 = 0x4202_8000;
    const ADC_COMMON: u32 = 0x4202_8300;
    const DAC: u32 = 0x4000_7400;
    const DFSDM1: u32 = 0x4001_6000;
    const NVIC_ISER1: u32 = 0xE000_E104; // IRQ 37 = bit 5

    let mut mem = stm32l562();

    // 1. ADC1 + ADC_Common + IRQ 37 (ADC1_2).
    w32(&mut mem, NVIC_ISER1, 1 << (37 - 32));
    w32(&mut mem, ADC1 + 0x08, 1 << 28); // CR: clear DEEPPWD, set ADVREGEN
    w32(&mut mem, ADC1 + 0x04, 1 << 2); // IER.EOCIE@2
    w32(&mut mem, ADC1 + 0x08, (1 << 28) | 1); // ADEN@0
    mem.tick_by(2);
    w32(&mut mem, ADC1 + 0x08, (1 << 28) | 1 | (1 << 2)); // ADSTART@2
    mem.tick_by(100);
    assert_ne!(r32(&mut mem, ADC1 + 0x00) & (1 << 2), 0, "ADC1 ISR.EOC");
    assert_ne!(
        r32(&mut mem, ADC_COMMON) & (1 << 2),
        0,
        "ADC_Common.CSR must mirror ADC1 EOC"
    );
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 37),
        "ADC1 must pend NVIC IRQ 37"
    );

    // 2. DAC1 split TSEL10..TSEL13 ([5:2], 4-bit):
    // TSEL1 = 8 (bit 5 = TSEL13, non-SW trigger) must NOT trigger on SWTRGR.
    w32(&mut mem, DAC + 0x00, 1 | (1 << 1) | (8 << 2)); // EN1 | TEN1 | TSEL1=8
    w32(&mut mem, DAC + 0x08, 0x0ABC); // DHR12R1
    w32(&mut mem, DAC + 0x04, 1); // SWTRGR.SWTRIG1
    mem.tick_by(2);
    assert_eq!(
        r32(&mut mem, DAC + 0x2C),
        0,
        "TSEL1=8 (bit 5) must not fire on SWTRGR"
    );
    // TSEL1 = 0 (software trigger on L5) must latch DHR12R1 into DOR1 on SWTRGR.
    w32(&mut mem, DAC + 0x00, 1 | (1 << 1)); // EN1 | TEN1 | TSEL1=0
    w32(&mut mem, DAC + 0x04, 1); // SWTRGR.SWTRIG1
    mem.tick_by(2);
    assert_eq!(
        r32(&mut mem, DAC + 0x2C),
        0x0ABC,
        "TSEL1=0 SWTRGR must latch DOR1"
    );

    // 3. DFSDM1 mounted at 0x4001_6000: FLT0CR1@0x100 DFEN@0 + RSWSTART@17 -> FLT0ISR@0x108 REOCF@1.
    w32(&mut mem, DFSDM1 + 0x100, 1 | (1 << 17));
    mem.tick_by(4);
    assert_ne!(
        r32(&mut mem, DFSDM1 + 0x108) & (1 << 1),
        0,
        "DFSDM1 FLT0ISR.REOCF must set"
    );
}

#[test]
fn l562_aes_ecb_and_otfdec1_mounted_skipped_on_l552() {
    const AES: u32 = 0x420C_0000;
    const OTFDEC1: u32 = 0x420C_5000;

    let mut mem = stm32l562();

    // FIPS-197 Appendix B AES-128 ECB test vector.
    // Key: 2b7e1516 28aed2a6 abf71588 09cf4f3c
    w32(&mut mem, AES + 0x10, 0x2b7e_1516); // KEYR0
    w32(&mut mem, AES + 0x14, 0x28ae_d2a6); // KEYR1
    w32(&mut mem, AES + 0x18, 0xabf7_1588); // KEYR2
    w32(&mut mem, AES + 0x1C, 0x09cf_4f3c); // KEYR3
    w32(&mut mem, AES + 0x00, 1); // CR.EN = 1 (ECB encrypt, 128-bit)
                                  // Plaintext: 3243f6a8 885a308d 313198a2 e0370734
    for w in [0x3243_f6a8u32, 0x885a_308d, 0x3131_98a2, 0xe037_0734] {
        w32(&mut mem, AES + 0x08, w);
    }
    assert_ne!(r32(&mut mem, AES + 0x04) & 1, 0, "AES SR.CCF must set");
    let out = [
        r32(&mut mem, AES + 0x0C),
        r32(&mut mem, AES + 0x0C),
        r32(&mut mem, AES + 0x0C),
        r32(&mut mem, AES + 0x0C),
    ];
    assert_eq!(
        out,
        [0x3925_841d, 0x02dc_09fb, 0xdc11_8597, 0x196a_0b32],
        "AES-128 ECB ciphertext must match FIPS-197"
    );

    // OTFDEC1 mounted on L562: CR.ENC@0 writes cleanly without panicking.
    w32(&mut mem, OTFDEC1 + 0x00, 1);
    assert_eq!(r32(&mut mem, OTFDEC1 + 0x00) & 1, 1);

    // stm32l552 skips AES and OTFDEC1 (absent on L552 silicon).
    let mut l552 = stm32l552();
    assert!(
        !l552.devices_mut().iter().any(|d| d.name() == "aes"),
        "AES must not be mounted on stm32l552"
    );
    assert!(
        !l552.devices_mut().iter().any(|d| d.name() == "otfdec"),
        "OTFDEC1 must not be mounted on stm32l552"
    );
}
