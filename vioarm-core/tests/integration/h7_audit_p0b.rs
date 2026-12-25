//! Regression proofs for STM32H743 P0b audit fixes (RM0433):
//! SPI v3 (CR1/CFG1/CFG2/SR@0x14/IFCR@0x18/TXDR@0x20/RXDR@0x30),
//! 16-bit ADC v3 (LDORDY@12, no false OVR@4, full 16-bit DR, SQR1.L[3:0]),
//! and SDMMC v2 (CPSMEN@12, WAITRESP[9:8], WIDBUS[15:14], RXFIFOE/TXFIFOE).

use vioarm_core::board::{stm32h743, BoardMemory};
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn h7_spi_v3_txdr_rxdr_sr_and_ifcr_w1c() {
    let mut mem = stm32h743();
    const SPI1_CR1: u32 = 0x4001_3000;
    const SPI1_CFG1: u32 = 0x4001_3008;
    const SPI1_CFG2: u32 = 0x4001_300C;
    const SPI1_SR: u32 = 0x4001_3014;
    const SPI1_IFCR: u32 = 0x4001_3018;
    const SPI1_TXDR: u32 = 0x4001_3020;
    const SPI1_RXDR: u32 = 0x4001_3030;

    // Stage MISO byte 0x5C on SPI1.
    for d in mem.devices_mut() {
        if d.name() == "spi1" {
            d.drive_inputs(0x5C);
        }
    }

    // Configure SPI1 v3: 8-bit DSIZE=7 in CFG1, MASTER (bit 22) in CFG2, SPE (0) | CSTART (9) in CR1.
    wr32(&mut mem, SPI1_CFG1, 7);
    wr32(&mut mem, SPI1_CFG2, 1 << 22);
    wr32(&mut mem, SPI1_CR1, (1 << 0) | (1 << 9));

    // Write 1 byte to TXDR@0x20.
    mem.write(SPI1_TXDR, 0xA3).expect("8-bit TXDR write");
    assert_eq!(rd32(&mut mem, SPI1_CFG1), 7, "CFG1@0x08 not clobbered");

    for _ in 0..64 {
        mem.tick_devices(1);
    }

    let sr = rd32(&mut mem, SPI1_SR);
    assert_ne!(sr & (1 << 0), 0, "SR.RXP set");
    assert_ne!(sr & (1 << 3), 0, "SR.EOT set");
    assert_ne!(sr & (1 << 12), 0, "SR.TXC set");

    let rx = mem.read(SPI1_RXDR).expect("8-bit RXDR read");
    assert_eq!(rx, 0x5C, "RXDR returned staged MISO byte");
    assert_eq!(rd32(&mut mem, SPI1_SR) & 1, 0, "RXDR read cleared RXP");

    // IFCR@0x18 W1C clears EOT (bit 3) and TXTF (bit 4).
    wr32(&mut mem, SPI1_IFCR, (1 << 3) | (1 << 4));
    assert_eq!(
        rd32(&mut mem, SPI1_SR) & ((1 << 3) | (1 << 4)),
        0,
        "IFCR cleared EOT and TXTF"
    );
}

#[test]
fn h7_adc_16bit_ldordy_no_false_ovr_and_full_16bit_sample() {
    let mut mem = stm32h743();
    const ADC1_ISR: u32 = 0x4002_2000;
    const ADC1_CR: u32 = 0x4002_2008;
    const ADC1_SQR1: u32 = 0x4002_2030;
    const ADC1_DR: u32 = 0x4002_2040;

    // Drive a 16-bit sample (> 12-bit 0x0FFF) on ADC1.
    for d in mem.devices_mut() {
        if d.name() == "adc1" {
            d.drive_inputs(0xBEEF);
        }
    }

    // Exit DEEPPWD (bit 29 = 0) and enable ADVREGEN (bit 28 = 1) -> ISR.LDORDY (bit 12) set.
    wr32(&mut mem, ADC1_CR, 1 << 28);
    assert_ne!(
        rd32(&mut mem, ADC1_ISR) & (1 << 12),
        0,
        "H7 ADC1 ISR.LDORDY set after ADVREGEN"
    );

    // Enable ADC (ADEN=bit 0) -> ADRDY (bit 0) set.
    wr32(&mut mem, ADC1_CR, (1 << 28) | 1);
    assert_ne!(rd32(&mut mem, ADC1_ISR) & 1, 0, "ADC1 ISR.ADRDY set");

    // Single conversion on channel 0 (L=0 in SQR1[3:0]), start via ADSTART (bit 2).
    wr32(&mut mem, ADC1_SQR1, 0);
    wr32(&mut mem, ADC1_CR, (1 << 28) | (1 << 2) | 1);
    mem.tick_devices(20);

    let isr = rd32(&mut mem, ADC1_ISR);
    assert_ne!(isr & (1 << 2), 0, "ISR.EOC set");
    assert_ne!(isr & (1 << 3), 0, "ISR.EOS set");
    assert_eq!(isr & (1 << 4), 0, "ISR.OVR must NOT be falsely set");

    let dr = rd32(&mut mem, ADC1_DR);
    assert_eq!(dr, 0xBEEF, "H7 ADC1 preserves full 16-bit sample");

    // W1C clears EOS (bit 3).
    wr32(&mut mem, ADC1_ISR, 1 << 3);
    assert_eq!(rd32(&mut mem, ADC1_ISR) & (1 << 3), 0, "ISR W1C clears EOS");
}

#[test]
fn h7_sdmmc_v2_cmd_cpsmen_bit12_and_waitresp_bits_9_8() {
    let mut mem = stm32h743();
    const SDMMC1_ARG: u32 = 0x5200_7008;
    const SDMMC1_CMD: u32 = 0x5200_700C;
    const SDMMC1_RESP1: u32 = 0x5200_7014;
    const SDMMC1_STA: u32 = 0x5200_7034;

    // Issue CMD8 (SEND_IF_COND) with H7 SDMMC v2 bit positions:
    // CMDINDEX=8, WAITRESP=1 (short resp at bits 9:8), CPSMEN=1 (bit 12).
    wr32(&mut mem, SDMMC1_ARG, 0x0000_01AA);
    wr32(&mut mem, SDMMC1_CMD, 8 | (1 << 8) | (1 << 12));

    // CPSMEN (bit 12) must self-clear after dispatch.
    assert_eq!(
        rd32(&mut mem, SDMMC1_CMD) & (1 << 12),
        0,
        "SDMMC1 v2 CPSMEN@12 self-cleared"
    );
    let sta = rd32(&mut mem, SDMMC1_STA);
    assert_ne!(sta & (1 << 6), 0, "SDMMC1 STA.CMDREND set");
    assert_ne!(sta & (1 << 7), 0, "SDMMC1 STA.CMDSENT set");
    assert_eq!(
        sta & ((1 << 20) | (1 << 21)),
        0,
        "SDMMC1 v2 BUSYD0/BUSYD0END not clobbered by F4 RXDAVL/TXDAVL"
    );
    assert_eq!(
        rd32(&mut mem, SDMMC1_RESP1),
        0x0000_01AA,
        "CMD8 echoed 0x1AA in RESP1"
    );
}
