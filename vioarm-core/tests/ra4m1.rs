//! Integration tests for Renesas RA4M1 (`ra4m1` / `uno_r4` / `uno_r4_minima` /
//! `uno_r4_wifi`, Cortex-M4F @ 48 MHz).

use vioarm_core::board;
use vioarm_core::device::GpioPinMode;
use vioarm_core::machine::Machine;
use vioarm_core::mem::{Bus, PeripheralBus};

fn write32(mem: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().into_iter().enumerate() {
        mem.write(addr + i as u32, b).unwrap();
    }
}

fn read32(mem: &mut impl Bus, addr: u32) -> u32 {
    let mut bytes = [0u8; 4];
    for (i, b) in bytes.iter_mut().enumerate() {
        *b = mem.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(bytes)
}

fn write16(mem: &mut impl Bus, addr: u32, val: u16) {
    for (i, b) in val.to_le_bytes().into_iter().enumerate() {
        mem.write(addr + i as u32, b).unwrap();
    }
}

fn read16(mem: &mut impl Bus, addr: u32) -> u16 {
    let lo = mem.read(addr).unwrap();
    let hi = mem.read(addr + 1).unwrap();
    u16::from_le_bytes([lo, hi])
}

#[test]
fn ra4m1_boots_cortex_m4f_image_from_flash_0x0() {
    let mut m = Machine::for_mem("uno_r4_minima", board::uno_r4_minima());
    // Minimal vector table + Thumb-2: movs r0, #42; bkpt #0
    let mut image = vec![0u8; 0x80];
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
    // Enable MOSC and PLL -> OSCSF reflects both
    m.core.mem().write(SYS + 0x032, 0).unwrap(); // MOSCCR.MOSTP = 0
    m.core.mem().write(SYS + 0x02A, 0).unwrap(); // PLLCR.PLLSTP = 0
    let oscsf = m.core.mem().read(SYS + 0x03C).unwrap();
    assert_ne!(oscsf & (1 << 3), 0); // MOSCSF
    assert_ne!(oscsf & (1 << 5), 0); // PLLSF

    // MSTP registers default 0xFFFF_FFFF and clear cleanly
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
    assert_eq!(m.gpio_pin(1, 11), Some((GpioPinMode::OutputPushPull, false)));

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
