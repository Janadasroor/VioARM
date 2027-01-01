//! Integration tests for Renesas RA4M1 (`ra4m1` / `uno_r4` / `uno_r4_minima` /
//! `uno_r4_wifi`, Cortex-M4F @ 48 MHz).

#![allow(clippy::identity_op)]

use vioarm_core::board;
use vioarm_core::device::GpioPinMode;
use vioarm_core::machine::Machine;
use vioarm_core::mem::{Bus, PeripheralBus};

fn write32(mem: &mut impl Bus, addr: u32, val: u32) {
    mem.write_word(addr, val).unwrap();
}

fn read32(mem: &mut impl Bus, addr: u32) -> u32 {
    mem.read_word(addr).unwrap()
}

fn write16(mem: &mut impl Bus, addr: u32, val: u16) {
    mem.write_half(addr, val).unwrap();
}

fn read16(mem: &mut impl Bus, addr: u32) -> u16 {
    mem.read_half(addr).unwrap()
}

#[test]
fn ra4m1_boots_cortex_m4f_image_from_flash_0x0() {
    let mut m = Machine::for_mem("uno_r4_minima", board::uno_r4_minima());
    // Minimal vector table + Thumb-2: movs r0, #42; bkpt #0
    let mut image = [0u8; 0x80];
    image[0..4].copy_from_slice(&0x2000_8000u32.to_le_bytes()); // SP = top of 32 KiB SRAM
    image[4..8].copy_from_slice(&0x0000_0041u32.to_le_bytes()); // Reset_Handler (Thumb)
    image[0x40..0x42].copy_from_slice(&0x202Au16.to_le_bytes()); // movs r0, #42
    image[0x42..0x44].copy_from_slice(&0xBE00u16.to_le_bytes()); // bkpt #0
    for (i, b) in image.iter().enumerate() {
        m.core.mem().write(i as u32, *b).unwrap();
    }
    m.reset().unwrap();
    let _ = m.run(16);
    assert_eq!(m.core.regs.r[0], 42);
    // Data Flash (8 KiB @ 0x4010_0000) is accessible
    write32(m.core.mem(), 0x4010_0000, 0xCAFE_BABE);
    assert_eq!(read32(m.core.mem(), 0x4010_0000), 0xCAFE_BABE);
}

#[test]
fn ra4m1_system_clocks_and_mstp() {
    const SYS: u32 = 0x4001_E000;
    const MSTP: u32 = 0x4004_7000;
    let mut m = Machine::for_mem("ra4m1", board::ra4m1());
    assert_eq!(m.core.mem().cpu_hz(), 48_000_000);

    // Default HOCO running -> OSCSF.HOCOSF (bit 0) = 1
    assert_ne!(m.core.mem().read(SYS + 0x03C).unwrap() & 1, 0);
    // Writes to MOSCCR/MSTPCRB are ignored while PRCR is locked
    m.core.mem().write(SYS + 0x032, 0).unwrap();
    assert_eq!(m.core.mem().read(SYS + 0x03C).unwrap() & (1 << 3), 0);
    write32(m.core.mem(), MSTP, 0xFFFF_FFFE);
    assert_eq!(read32(m.core.mem(), MSTP), 0xFFFF_FFFF);

    // Unlock PRCR (PRC0=clock, PRC1=MSTP/OPCCR) with PRKEY=0xA5
    write16(m.core.mem(), SYS + 0x3FE, 0xA503);
    // Enable MOSC and PLL -> OSCSF reflects both
    m.core.mem().write(SYS + 0x032, 0).unwrap(); // MOSCCR.MOSTP = 0
    m.core.mem().write(SYS + 0x02A, 0).unwrap(); // PLLCR.PLLSTP = 0
    let oscsf = m.core.mem().read(SYS + 0x03C).unwrap();
    assert_ne!(oscsf & (1 << 3), 0); // MOSCSF
    assert_ne!(oscsf & (1 << 5), 0); // PLLSF

    // MSTP registers default 0xFFFF_FFFF and clear cleanly once PRC1=1
    assert_eq!(read32(m.core.mem(), MSTP), 0xFFFF_FFFF);
    write32(m.core.mem(), MSTP, 0xFFFF_FFFE);
    assert_eq!(read32(m.core.mem(), MSTP), 0xFFFF_FFFE);
}

#[test]
fn ra4m1_gpio_ports_pfs_and_cosim_mapping() {
    const PORT1: u32 = 0x4004_0020;
    const PFS: u32 = 0x4004_0800;
    const PMISC: u32 = 0x4004_0D00;
    let mut m = Machine::for_mem("uno_r4", board::uno_r4());

    // Configure P111 (Arduino UNO R4 D13 LED_BUILTIN) as output HIGH via PCNTR1
    write32(m.core.mem(), PORT1, (1u32 << (16 + 11)) | (1u32 << 11));
    assert_eq!(m.gpio_pin(1, 11), Some((GpioPinMode::OutputPushPull, true)));
    assert_ne!(read32(m.core.mem(), PORT1 + 0x04) & (1 << 11), 0); // PIDR

    // Clear P111 via PCNTR3.PORR (bit 16+11)
    write32(m.core.mem(), PORT1 + 0x08, 1u32 << (16 + 11));
    assert_eq!(
        m.gpio_pin(1, 11),
        Some((GpioPinMode::OutputPushPull, false))
    );

    // Set P111 via PCNTR3.POSR (bit 11)
    write32(m.core.mem(), PORT1 + 0x08, 1u32 << 11);
    assert_eq!(m.gpio_pin(1, 11), Some((GpioPinMode::OutputPushPull, true)));

    // External input on P100 (Port B bit 0)
    assert!(m.gpio_drive(1, 1 << 0));
    assert_ne!(read32(m.core.mem(), PORT1 + 0x04) & 1, 0);

    // PFS unlock sequence (PWPR: clear B0WI then set PFSWE) and write P107PFS
    m.core.mem().write(PMISC + 0x03, 0x00).unwrap();
    m.core.mem().write(PMISC + 0x03, 0x40).unwrap();
    let p107_pfs = PFS + 0x40 + 7 * 4;
    write32(m.core.mem(), p107_pfs, (0x03 << 24) | (1 << 16)); // PMR=1, PSEL=GPT
    assert_eq!(
        read32(m.core.mem(), p107_pfs) & 0x1F01_0000,
        (0x03 << 24) | (1 << 16)
    );
}

#[test]
fn ra4m1_sci_uart_tx_rx_agt_and_gpt_pwm() {
    const SCI2: u32 = 0x4007_0040;
    const AGT0: u32 = 0x4008_4000;
    const GPT0: u32 = 0x4007_8000;
    const PFS: u32 = 0x4004_0800;
    const PMISC: u32 = 0x4004_0D00;
    let mut m = Machine::for_mem("ra4m1", board::ra4m1());

    // 1. SCI2 UART TX & RX
    m.core.mem().write(SCI2 + 0x02, 0x30).unwrap(); // SCR: TE=1, RE=1
    for &b in b"UNO4" {
        m.core.mem().write(SCI2 + 0x03, b).unwrap();
    }
    let tx = m
        .core
        .mem()
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "usart3")
        .unwrap()
        .drain_output();
    assert_eq!(tx, b"UNO4");
    assert!(m.core.mem().drive_device("usart3", b"OK"));
    assert_ne!(m.core.mem().read(SCI2 + 0x04).unwrap() & (1 << 6), 0); // RDRF
    assert_eq!(m.core.mem().read(SCI2 + 0x05).unwrap(), b'O');
    assert_eq!(m.core.mem().read(SCI2 + 0x05).unwrap(), b'K');

    // 2. AGT0 16-bit down-counter underflow
    write16(m.core.mem(), AGT0 + 0x00, 100);
    m.core.mem().write(AGT0 + 0x08, 0x01).unwrap(); // TSTART
    m.core.mem().tick_by(120);
    assert_ne!(m.core.mem().read(AGT0 + 0x08).unwrap() & (1 << 5), 0); // TUNDF

    // 3. GPT320 PWM driving P107 (GTIOC0A, co-sim PB7)
    m.core.mem().write(PMISC + 0x03, 0x00).unwrap();
    m.core.mem().write(PMISC + 0x03, 0x40).unwrap();
    write32(m.core.mem(), PFS + 0x40 + 7 * 4, (0x03 << 24) | (1 << 16));
    write32(m.core.mem(), GPT0 + 0x64, 99); // GTPR = 99 (period 100)
    write32(m.core.mem(), GPT0 + 0x4C, 50); // GTCCRA = 50 (50% duty)
    write32(m.core.mem(), GPT0 + 0x34, 1 << 8); // GTIOR.OAE = 1
    write32(m.core.mem(), GPT0 + 0x2C, 1); // GTCR.CST = 1
    m.core.mem().tick_by(20); // cnt=20 < 50 -> HIGH
    assert_eq!(m.gpio_pin(1, 7), Some((GpioPinMode::OutputPushPull, true)));
    m.core.mem().tick_by(40); // cnt=60 >= 50 -> LOW
    assert_eq!(m.gpio_pin(1, 7), Some((GpioPinMode::OutputPushPull, false)));
}

#[test]
fn ra4m1_adc140_dac12_wdt_and_rtc() {
    const ADC: u32 = 0x4005_C000;
    const DAC: u32 = 0x4005_E000;
    const WDT: u32 = 0x4004_4200;
    const RTC: u32 = 0x4004_4000;
    let mut m = Machine::for_mem("uno_r4_wifi", board::uno_r4_wifi());

    // 1. ADC140 14-bit scan on AN000
    assert!(m.adc_inject_mv(0, 1650)); // half of 3300 mV -> ~8192 at 14-bit
    write16(m.core.mem(), ADC + 0x00E, 3 << 1); // ADCER.ADPRC = 14-bit
    write16(m.core.mem(), ADC + 0x004, 1 << 0); // ADANSA0 = AN000
    write16(m.core.mem(), ADC + 0x000, 1 << 15); // ADCSR.ADST = 1
    let sample14 = read16(m.core.mem(), ADC + 0x020);
    assert!((8000..=8400).contains(&sample14), "got {sample14}");

    // 2. DAC12 12-bit output on A0 -> Machine::dac_read_mv(0)
    write16(m.core.mem(), DAC + 0x00, 2048); // mid-scale
    m.core.mem().write(DAC + 0x04, 0x40).unwrap(); // DACR.DAOE0 = 1
    let mv = m.dac_read_mv(0).unwrap();
    assert!((1640..=1660).contains(&mv), "got {mv} mV");

    // 3. RTC BCD calendar tick
    m.core.mem().write(RTC + 0x02, 0x58).unwrap(); // 58s
    m.core.mem().write(RTC + 0x24, 0x01).unwrap(); // RCR2.START = 1
    m.core.mem().tick_by(48_000_000); // 1 second
    assert_eq!(m.core.mem().read(RTC + 0x02).unwrap(), 0x59);

    // 4. WDT two-step refresh and underflow
    write16(m.core.mem(), WDT + 0x02, 0x0010); // TOPS=0 (1024), CKS=1 (/4) -> 4096 cycles
    m.core.mem().write(WDT + 0x00, 0x00).unwrap();
    m.core.mem().write(WDT + 0x00, 0xFF).unwrap();
    m.core.mem().tick_by(5000);
    assert_ne!(read16(m.core.mem(), WDT + 0x04) & (1 << 14), 0); // UNDFF
}

#[test]
fn ra4m1_spi0_loopback_and_iic0_master_transactions() {
    const SPI0: u32 = 0x4007_2000;
    const IIC0: u32 = 0x4005_3000;
    const ICU: u32 = 0x4000_6000;
    let mut m = Machine::for_mem("ra4m1", board::ra4m1());

    // Map SPI0_RXI (0xAD) -> IELSR0 (IRQ 0), IIC0_TXI (0x36) -> IELSR1 (IRQ 1) per FSP bsp_elc.h
    write32(m.core.mem(), ICU + 0x300, 0xAD);
    write32(m.core.mem(), ICU + 0x304, 0x36);

    // 1. SPI0 normal loopback (SPLP2=bit1) + SPRIE + SPE + MSTR
    m.core.mem().write(SPI0 + 0x02, 0x02).unwrap(); // SPPCR.SPLP2
    m.core.mem().write(SPI0 + 0x00, 0xC8).unwrap(); // SPCR: SPRIE|SPE|MSTR
    m.core.mem().write(SPI0 + 0x04, 0x5A).unwrap(); // SPDR TX
    assert_ne!(m.core.mem().read(SPI0 + 0x03).unwrap() & 0x80, 0); // SPRF=1
    assert_eq!(m.core.mem().read(SPI0 + 0x04).unwrap(), 0x5A); // loopback match
    assert_ne!(read32(m.core.mem(), ICU + 0x300) & (1 << 16), 0); // IELSR0.IR latched

    // 2. IIC0 master write + read with host RX queue
    assert!(m.core.mem().drive_device("iic0", &[0x42, 0x99]));
    m.core.mem().write(IIC0 + 0x00, 0x80).unwrap(); // ICCR1.ICE = 1
    m.core.mem().write(IIC0 + 0x07, 0x80).unwrap(); // ICIER.TIE = 1
    m.core.mem().write(IIC0 + 0x01, 0x02).unwrap(); // ICCR2.ST (START)
    assert_ne!(m.core.mem().read(IIC0 + 0x09).unwrap() & 0x84, 0); // TDRE | START
    assert_ne!(read32(m.core.mem(), ICU + 0x304) & (1 << 16), 0); // IELSR1.IR latched

    // Master read from 7-bit address 0x48 (0x91 = read)
    m.core.mem().write(IIC0 + 0x12, 0x91).unwrap();
    assert_ne!(m.core.mem().read(IIC0 + 0x09).unwrap() & 0x20, 0); // RDRF=1
    assert_eq!(m.core.mem().read(IIC0 + 0x13).unwrap(), 0x42);
    assert_eq!(m.core.mem().read(IIC0 + 0x13).unwrap(), 0x99);
    m.core.mem().write(IIC0 + 0x01, 0x08).unwrap(); // ICCR2.SP (STOP)
    assert_ne!(m.core.mem().read(IIC0 + 0x09).unwrap() & 0x08, 0); // STOP=1
}

#[test]
fn ra4m1_icu_ielsr_nvic_irq_delivery_and_audit_regressions() {
    const SYS: u32 = 0x4001_E000;
    const PORT1: u32 = 0x4004_0020;
    const GPT0: u32 = 0x4007_8000;
    const AGT0: u32 = 0x4008_4000;
    const ICU: u32 = 0x4000_6000;
    const NVIC_ISER0: u32 = 0xE000_E100;
    let mut m = Machine::for_mem("uno_r4_minima", board::uno_r4_minima());

    // 1. P0 audit: SYSTEM.PRCR requires PRKEY == 0xA5
    write16(m.core.mem(), SYS + 0x3FE, 0x0001); // bad key -> ignored
    assert_eq!(read16(m.core.mem(), SYS + 0x3FE), 0x0000);
    write16(m.core.mem(), SYS + 0x3FE, 0xA501); // valid key -> PRC0=1
    assert_eq!(read16(m.core.mem(), SYS + 0x3FE), 0x0001);

    // 2. P1 audit: PORT1 PCNTR4 EOSR/EORR -> PCNTR2.EIDR
    write32(m.core.mem(), PORT1 + 0x0C, 1 << 3); // EOSR bit 3
    assert_ne!(read32(m.core.mem(), PORT1 + 0x04) & (1 << (16 + 3)), 0);
    write32(m.core.mem(), PORT1 + 0x0C, 1 << (16 + 3)); // EORR bit 3
    assert_eq!(read32(m.core.mem(), PORT1 + 0x04) & (1 << (16 + 3)), 0);

    // 3. P1 audit: GPT0 GTWP PRKEY=0xA5 + GTBER buffer transfer on overflow
    write32(m.core.mem(), GPT0 + 0x00, 0x0000_0001); // bad key -> WP stays 0
    assert_eq!(read32(m.core.mem(), GPT0 + 0x00), 0);
    write32(m.core.mem(), GPT0 + 0x00, 0x0000_A501); // valid key -> WP=1 (locked)
    assert_eq!(read32(m.core.mem(), GPT0 + 0x00), 1);
    write32(m.core.mem(), GPT0 + 0x64, 19); // blocked while WP=1
    assert_ne!(read32(m.core.mem(), GPT0 + 0x64), 19);
    write32(m.core.mem(), GPT0 + 0x00, 0x0000_A500); // unlock WP=0
    assert_eq!(read32(m.core.mem(), GPT0 + 0x00), 0);
    write32(m.core.mem(), GPT0 + 0x64, 19); // GTPR = 19
    write32(m.core.mem(), GPT0 + 0x68, 49); // GTPBR = 49
    write32(m.core.mem(), GPT0 + 0x54, 25); // GTCCRC = 25
    write32(m.core.mem(), GPT0 + 0x40, (1 << 20) | (1 << 16)); // GTBER: PR[21:20]=1, CCRA[17:16]=1, BD[1:0]=0
    write32(m.core.mem(), GPT0 + 0x2C, 1); // CST=1
    m.core.mem().tick_by(25); // overflow -> transfers GTPBR & GTCCRC
    assert_eq!(read32(m.core.mem(), GPT0 + 0x64), 49);
    assert_eq!(read32(m.core.mem(), GPT0 + 0x4C), 25);

    // 4. End-to-end ICU IELSR[2] (AGT0_INT = 0x1E -> NVIC IRQ 2) hardware ISR execution!
    let mut image = vec![0u8; 0x100];
    image[0..4].copy_from_slice(&0x2000_8000u32.to_le_bytes()); // SP
    image[4..8].copy_from_slice(&0x0000_0081u32.to_le_bytes()); // Reset_Handler
                                                                // Vector 16 + 2 = 18 -> offset 18 * 4 = 0x48 (IRQ 2 handler @ 0x91)
    image[0x48..0x4C].copy_from_slice(&0x0000_0091u32.to_le_bytes());
    // Reset_Handler @ 0x80: wfi; b .
    image[0x80..0x82].copy_from_slice(&0xBF30u16.to_le_bytes()); // wfi
    image[0x82..0x84].copy_from_slice(&0xE7FEu16.to_le_bytes()); // b .
                                                                 // IRQ2_Handler @ 0x90: movs r7, #99; bkpt #0
    image[0x90..0x92].copy_from_slice(&0x2763u16.to_le_bytes()); // movs r7, #99
    image[0x92..0x94].copy_from_slice(&0xBE00u16.to_le_bytes()); // bkpt #0
    for (i, b) in image.iter().enumerate() {
        m.core.mem().write(i as u32, *b).unwrap();
    }
    m.reset().unwrap();
    write32(m.core.mem(), ICU + 0x308, 0x1E); // IELSR2 = AGT0_INT (0x1E)
    write32(m.core.mem(), NVIC_ISER0, 1 << 2); // Enable NVIC IRQ 2
    write16(m.core.mem(), AGT0 + 0x00, 10); // Underflow after 11 cycles
    m.core.mem().write(AGT0 + 0x08, 0x01).unwrap(); // TSTART
    let _ = m.run(64);
    assert_eq!(
        m.core.regs.r[7], 99,
        "IRQ2 handler via ICU.IELSR2 did not execute"
    );
}

#[test]
fn ra4m1_dmac0_mem_to_mem_and_icu_irq() {
    const DMAC0: u32 = 0x4000_5000;
    const DMAST: u32 = 0x4000_5200;
    const ICU: u32 = 0x4000_6000;
    let mut m = Machine::for_mem("ra4m1", board::ra4m1());

    // Map DMAC0_INT (0x18) -> IELSR3
    write32(m.core.mem(), ICU + 0x30C, 0x18);

    let src = 0x2000_1000u32;
    let dst = 0x2000_1100u32;
    write32(m.core.mem(), src, 0x1122_3344);
    write32(m.core.mem(), src + 4, 0x5566_7788);

    m.core.mem().write(DMAST, 1).unwrap(); // Global DMA enable
    write32(m.core.mem(), DMAC0 + 0x00, src); // DMSAR
    write32(m.core.mem(), DMAC0 + 0x04, dst); // DMDAR
    write32(m.core.mem(), DMAC0 + 0x08, 2); // DMCRA = 2 transfers
    write16(m.core.mem(), DMAC0 + 0x10, 2 << 8); // DMTMD.SZ = 32-bit
    m.core.mem().write(DMAC0 + 0x13, 1 << 4).unwrap(); // DMINT.DTIE = 1
    write16(m.core.mem(), DMAC0 + 0x14, (2 << 14) | (2 << 6)); // SM=inc, DM=inc
    m.core.mem().write(DMAC0 + 0x1C, 1).unwrap(); // DMCNT.DTE = 1
    m.core.mem().write(DMAC0 + 0x1D, 1).unwrap(); // DMREQ.SWREQ = 1
    m.core.mem().tick_by(4);

    assert_eq!(read32(m.core.mem(), dst), 0x1122_3344);
    assert_eq!(read32(m.core.mem(), dst + 4), 0x5566_7788);
    assert_ne!(m.core.mem().read(DMAC0 + 0x1E).unwrap() & (1 << 4), 0); // DMSTS.DTIF
    assert_ne!(read32(m.core.mem(), ICU + 0x30C) & (1 << 16), 0); // IELSR3.IR latched
}

#[test]
fn ra4m1_dmac0_audit_repeat_mode() {
    const DMAC0: u32 = 0x4000_5000;
    const DMAST: u32 = 0x4000_5200;
    let mut m = Machine::for_mem("ra4m1", board::ra4m1());
    let src = 0x2000_1200u32;
    let dst = 0x2000_1300u32;
    write32(m.core.mem(), src, 0xAABB_CCDD);
    write32(m.core.mem(), src + 4, 0x1234_5678);
    m.core.mem().write(DMAST, 1).unwrap();
    write32(m.core.mem(), DMAC0 + 0x00, src);
    write32(m.core.mem(), DMAC0 + 0x04, dst);
    write32(m.core.mem(), DMAC0 + 0x08, 2); // block_len = 2
    write16(m.core.mem(), DMAC0 + 0x0C, 2); // repeat 2 times
                                            // DMTMD: MD=1 (Repeat), DTS=1 (reload src), SZ=2 (32-bit)
    write16(m.core.mem(), DMAC0 + 0x10, (1 << 14) | (1 << 12) | (2 << 8));
    write16(m.core.mem(), DMAC0 + 0x14, (2 << 14) | (2 << 6)); // inc both
    m.core.mem().write(DMAC0 + 0x1C, 1).unwrap();
    m.core.mem().write(DMAC0 + 0x1D, 1).unwrap();
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), dst), 0xAABB_CCDD);
    assert_eq!(read32(m.core.mem(), dst + 4), 0x1234_5678);
    assert_eq!(read32(m.core.mem(), dst + 8), 0xAABB_CCDD);
    assert_eq!(read32(m.core.mem(), dst + 12), 0x1234_5678);
    assert_eq!(read16(m.core.mem(), DMAC0 + 0x0C), 0);
}

#[test]
fn ra4m1_deep_audit_p0_p1_regressions() {
    const SYS: u32 = 0x4001_E000;
    const PORT1: u32 = 0x4004_0020;
    const PFS: u32 = 0x4004_0800;
    const PMISC: u32 = 0x4004_0D00;
    const SPI0: u32 = 0x4007_2000;
    const ADC: u32 = 0x4005_C000;
    const RTC: u32 = 0x4004_4000;
    let mut m = Machine::for_mem("uno_r4_minima", board::uno_r4_minima());

    // 1. P0: PORT1 16-bit SVD aliases (PODR=0x00, PDR=0x02, PIDR=0x06, PORR=0x08, POSR=0x0A)
    write16(m.core.mem(), PORT1 + 0x02, 1 << 5); // PDR bit 5 = output
    write16(m.core.mem(), PORT1 + 0x00, 1 << 5); // PODR bit 5 = 1
    assert_eq!(read16(m.core.mem(), PORT1 + 0x00), 1 << 5);
    assert_eq!(read16(m.core.mem(), PORT1 + 0x02), 1 << 5);
    assert_ne!(read16(m.core.mem(), PORT1 + 0x06) & (1 << 5), 0); // PIDR bit 5 = 1
    assert_eq!(m.gpio_pin(1, 5), Some((GpioPinMode::OutputPushPull, true)));
    write16(m.core.mem(), PORT1 + 0x08, 1 << 5); // PORR clears bit 5
    assert_eq!(m.gpio_pin(1, 5), Some((GpioPinMode::OutputPushPull, false)));
    write16(m.core.mem(), PORT1 + 0x0A, 1 << 5); // POSR sets bit 5
    assert_eq!(m.gpio_pin(1, 5), Some((GpioPinMode::OutputPushPull, true)));

    // 2. P1: PFS 16-bit PmnPFS_HA (+0x02) and 8-bit PmnPFS_BY (+0x03) aliases
    m.core.mem().write(PMISC + 0x03, 0x00).unwrap();
    m.core.mem().write(PMISC + 0x03, 0x40).unwrap();
    let p102 = PFS + 0x40 + 2 * 4;
    write16(m.core.mem(), p102 + 2, 0x0005); // P102PFS_HA: PDR=1, PODR=1
    assert_eq!(read16(m.core.mem(), p102 + 2) & 0x05, 0x05);
    assert_eq!(m.gpio_pin(1, 2), Some((GpioPinMode::OutputPushPull, true)));
    m.core.mem().write(p102 + 3, 0x04).unwrap(); // P102PFS_BY: PDR=1, PODR=0
    assert_eq!(m.gpio_pin(1, 2), Some((GpioPinMode::OutputPushPull, false)));

    // 3. P1: SYSTEM.RSTSR1 W0C and RSTSR2.CWSF W1S
    m.core.mem().write(SYS + 0x0C0, 0xFF).unwrap(); // cannot set bits via W0C
    assert_eq!(m.core.mem().read(SYS + 0x0C0).unwrap(), 0x00);
    m.core.mem().write(SYS + 0x411, 0x01).unwrap(); // W1S sets CWSF
    assert_eq!(m.core.mem().read(SYS + 0x411).unwrap(), 0x01);

    // 4. P1: SPI0 16-bit SPDR_HA write (SPLW=0) preserves upper byte in loopback
    m.core.mem().write(SPI0 + 0x02, 0x02).unwrap(); // SPPCR.SPLP2
    m.core.mem().write(SPI0 + 0x0B, 0x00).unwrap(); // SPDCR.SPLW = 0 (16-bit)
    m.core.mem().write(SPI0 + 0x00, 0x48).unwrap(); // SPE | MSTR
    write16(m.core.mem(), SPI0 + 0x04, 0xABCD);
    assert_eq!(read16(m.core.mem(), SPI0 + 0x04), 0xABCD);

    // 5. P1: ADC140 native 14-bit precision via adc_inject_mv
    write16(m.core.mem(), ADC + 0x00E, 0x0006); // ADCER.ADPRC = 3 (14-bit)
    write16(m.core.mem(), ADC + 0x004, 0x0001); // AN000
    assert!(m.adc_inject_mv(0, 1650)); // ~50% of 3300 mV -> ~8191
    write16(m.core.mem(), ADC + 0x000, 0x8000); // ADST
    let sample14 = read16(m.core.mem(), ADC + 0x020);
    assert!((8100..=8280).contains(&sample14), "got {sample14}");

    // 6. P1: RTC Feb 28 -> Mar 1 rollover (non-leap year 2026)
    m.core.mem().write(RTC + 0x24, 0x40).unwrap(); // RCR2: HR24=1, START=0
    m.core.mem().write(RTC + 0x0E, 0x26).unwrap(); // RYRCNT = 2026
    m.core.mem().write(RTC + 0x0C, 0x02).unwrap(); // RMONCNT = Feb
    m.core.mem().write(RTC + 0x0A, 0x28).unwrap(); // RDAYCNT = 28
    m.core.mem().write(RTC + 0x06, 0x23).unwrap(); // RHRCNT = 23
    m.core.mem().write(RTC + 0x04, 0x59).unwrap(); // RMINCNT = 59
    m.core.mem().write(RTC + 0x02, 0x59).unwrap(); // RSECCNT = 59
    m.core.mem().write(RTC + 0x24, 0x41).unwrap(); // START=1
    m.core.mem().tick_by(48_000_000); // 1 second
    assert_eq!(m.core.mem().read(RTC + 0x0C).unwrap(), 0x03); // March!
    assert_eq!(m.core.mem().read(RTC + 0x0A).unwrap(), 0x01); // Day 1!
}

#[test]
fn ra4m1_patch83_p0_p1_regressions() {
    const SYS: u32 = 0x4001_E000;
    const MSTP: u32 = 0x4004_7000;
    const RTC: u32 = 0x4004_4000;
    const WDT: u32 = 0x4004_4200;
    const DMAC0: u32 = 0x4000_5000;
    const DMA: u32 = 0x4000_5200;
    let mut m = Machine::for_mem("uno_r4_minima", board::uno_r4_minima());

    // 1. P0: SYSTEM::reset() and MSTP::reset() preserve shared PRCR coupling!
    write16(m.core.mem(), SYS + 0x3FE, 0xA503); // unlock PRC0|PRC1
    write32(m.core.mem(), MSTP, 0xFFFF_FFFE);
    assert_eq!(read32(m.core.mem(), MSTP), 0xFFFF_FFFE);
    m.core.mem().reset_devices();
    assert_eq!(read32(m.core.mem(), MSTP), 0xFFFF_FFFF);
    // Locked again after reset -> write must be ignored!
    write32(m.core.mem(), MSTP, 0xFFFF_FFFE);
    assert_eq!(read32(m.core.mem(), MSTP), 0xFFFF_FFFF);
    // Unlock again after reset -> write must succeed!
    write16(m.core.mem(), SYS + 0x3FE, 0xA502);
    write32(m.core.mem(), MSTP, 0xFFFF_FFFE);
    assert_eq!(read32(m.core.mem(), MSTP), 0xFFFF_FFFE);

    // 2. P0 + P1: RTC 12-hour AM/PM rollover (11:59 PM -> 12:00 AM + day++) & PM bit write mask
    m.core.mem().write(RTC + 0x24, 0x00).unwrap(); // RCR2: HR24=0 (12-hour), START=0
    m.core.mem().write(RTC + 0x0A, 0x05).unwrap(); // Day 5
    m.core.mem().write(RTC + 0x06, 0x51).unwrap(); // 11 PM (PM=0x40 | 0x11)
    assert_eq!(m.core.mem().read(RTC + 0x06).unwrap(), 0x51);
    m.core.mem().write(RTC + 0x04, 0x59).unwrap(); // 59 min
    m.core.mem().write(RTC + 0x02, 0x59).unwrap(); // 59 sec
    m.core.mem().write(RTC + 0x24, 0x01).unwrap(); // START=1
    m.core.mem().tick_by(48_000_000);
    assert_eq!(m.core.mem().read(RTC + 0x06).unwrap(), 0x12); // 12:00 AM (PM cleared!)
    assert_eq!(m.core.mem().read(RTC + 0x0A).unwrap(), 0x06); // Day incremented to 6!

    // 3. P1: WDT allows WDTCR -> WDTRCR -> refresh sequence before locking
    write16(m.core.mem(), WDT + 0x02, 0x3300); // WDTCR
    m.core.mem().write(WDT + 0x06, 0x00).unwrap(); // WDTRCR = 0 (must not be dropped!)
    assert_eq!(m.core.mem().read(WDT + 0x06).unwrap(), 0x00);

    // 4. P1: DMAC0 DMREQ.CLRS=1 preserves SWREQ & DMAMD offset addition (DMOFR)
    write32(m.core.mem(), 0x2000_4000, 0x1111_1111);
    write32(m.core.mem(), 0x2000_4008, 0x2222_2222);
    m.core.mem().write(DMA, 1).unwrap(); // DMAST.DMST=1
    write32(m.core.mem(), DMAC0 + 0x00, 0x2000_4000); // DMSAR
    write32(m.core.mem(), DMAC0 + 0x04, 0x2000_4100); // DMDAR
    write32(m.core.mem(), DMAC0 + 0x08, 2); // DMCRA = 2 words
    write16(m.core.mem(), DMAC0 + 0x10, 0x0200); // DMTMD: 32-bit, Normal
    write16(m.core.mem(), DMAC0 + 0x14, 0x4080); // DMAMD: SM=1 (offset), DM=2 (inc)
    write32(m.core.mem(), DMAC0 + 0x18, 8); // DMOFR = +8 bytes
    m.core.mem().write(DMAC0 + 0x1C, 1).unwrap(); // DMCNT.DTE=1
    m.core.mem().write(DMAC0 + 0x1D, 0x11).unwrap(); // DMREQ: CLRS=1 | SWREQ=1
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), 0x2000_4100), 0x1111_1111);
    assert_eq!(read32(m.core.mem(), 0x2000_4104), 0x2222_2222);
    assert_ne!(m.core.mem().read(DMAC0 + 0x1D).unwrap() & 1, 0); // SWREQ preserved because CLRS=1!
}

#[test]
fn ra4m1_wave3_gpt_gtior_polarity_and_ccmpb_icu() {
    let mut m = Machine::for_mem("uno_r4_minima", board::uno_r4_minima());

    // GPT0 base 0x4007_8000, GTIOC0A is P107 (port 1, pin 7).
    const GPT0: u32 = 0x4007_8000;
    const PFS_P107: u32 = 0x4004_0800 + 1 * 0x40 + 7 * 4;
    const ICU_IELSR0: u32 = 0x4000_6300;

    // Unlock PWPR (clear B0WI, set PFSWE) and route P107 to peripheral (PMR=1, PSEL=GPT).
    m.core.mem().write(0x4004_0D03, 0x00).unwrap();
    m.core.mem().write(0x4004_0D03, 0x40).unwrap();
    write32(m.core.mem(), PFS_P107, (0x03 << 24) | (1 << 16));
    // Route GPT0_CCMPB (ELC 0x58) to IELSR0.
    write32(m.core.mem(), ICU_IELSR0, 0x58);

    // Inverted PWM on GTIOC0A: OAE (bit 8) | GTIOA = 0x06 (Low until GTCCRA, High at/after).
    write32(m.core.mem(), GPT0 + 0x34, (1 << 8) | 0x06); // GTIOR
    write32(m.core.mem(), GPT0 + 0x64, 9); // GTPR = 9 (period = 10)
    write32(m.core.mem(), GPT0 + 0x4C, 5); // GTCCRA = 5
    write32(m.core.mem(), GPT0 + 0x50, 3); // GTCCRB = 3
    write32(m.core.mem(), GPT0 + 0x2C, 1); // GTCR.CST = 1

    m.core.mem().tick_by(2); // gtcnt = 2 (< 5) -> inverted output Low
    assert_eq!(m.gpio_pin(1, 7), Some((GpioPinMode::OutputPushPull, false)));
    m.core.mem().tick_by(4); // gtcnt = 6 (>= 5, passed GTCCRB=3) -> High + IELSR0 IR set
    assert_eq!(m.gpio_pin(1, 7), Some((GpioPinMode::OutputPushPull, true)));
    assert_ne!(
        read32(m.core.mem(), ICU_IELSR0) & (1 << 16),
        0,
        "GPT0_CCMPB must latch ICU IELSR0.IR"
    );
}
