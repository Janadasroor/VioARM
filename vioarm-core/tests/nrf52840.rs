//! Integration tests for Nordic nRF52840 (`nrf52840` / `nano33ble` / `feather_nrf52840` / `nrf52840_dk`).

use vioarm_core::board;
use vioarm_core::device::GpioPinMode;
use vioarm_core::loader::load_flat;
use vioarm_core::machine::Machine;
use vioarm_core::mem::bus::Bus;
use vioarm_core::mem::PeripheralBus;

const CLOCK_BASE: u32 = 0x4000_0000;
const UART0_BASE: u32 = 0x4000_2000;
const GPIOTE_BASE: u32 = 0x4000_6000;
const SAADC_BASE: u32 = 0x4000_7000;
const TIMER0_BASE: u32 = 0x4000_8000;
const RTC0_BASE: u32 = 0x4000_B000;
const RNG_BASE: u32 = 0x4000_D000;
const PWM0_BASE: u32 = 0x4001_C000;
const NVMC_BASE: u32 = 0x4001_E000;
const P0_BASE: u32 = 0x5000_0000;
const P1_BASE: u32 = 0x5000_0300;

fn write32(mem: &mut board::BoardMemory, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().into_iter().enumerate() {
        mem.write(addr + i as u32, b)
            .unwrap_or_else(|e| panic!("write32(0x{addr:08x}) failed: {e:?}"));
    }
}

fn read32(mem: &mut board::BoardMemory, addr: u32) -> u32 {
    let mut bytes = [0u8; 4];
    for (i, b) in bytes.iter_mut().enumerate() {
        *b = mem
            .read(addr + i as u32)
            .unwrap_or_else(|e| panic!("read32(0x{addr:08x}) failed: {e:?}"));
    }
    u32::from_le_bytes(bytes)
}

#[test]
fn nrf52840_clock_power_rng_and_nvmc() {
    let mut mem = board::nrf52840();
    assert_eq!(mem.cpu_hz(), 64_000_000);

    // Start HFXO -> EVENTS_HFCLKSTARTED & HFCLKSTAT (RUNNING | XTAL)
    write32(&mut mem, CLOCK_BASE + 0x000, 1);
    assert_eq!(read32(&mut mem, CLOCK_BASE + 0x100), 1);
    assert_eq!(read32(&mut mem, CLOCK_BASE + 0x40C), (1 << 16) | 1);

    // Start LFCLK with XTAL (SRC=1)
    write32(&mut mem, CLOCK_BASE + 0x518, 1);
    write32(&mut mem, CLOCK_BASE + 0x008, 1);
    assert_eq!(read32(&mut mem, CLOCK_BASE + 0x104), 1);
    assert_eq!(read32(&mut mem, CLOCK_BASE + 0x418), (1 << 16) | 1);

    // NVMC READY & READYNEXT == 1
    assert_eq!(read32(&mut mem, NVMC_BASE + 0x400), 1);
    assert_eq!(read32(&mut mem, NVMC_BASE + 0x408), 1);

    // RNG produces deterministic non-trivial bytes on TASKS_START
    write32(&mut mem, RNG_BASE + 0x000, 1);
    assert_eq!(read32(&mut mem, RNG_BASE + 0x100), 1);
    let b1 = read32(&mut mem, RNG_BASE + 0x508);
    write32(&mut mem, RNG_BASE + 0x100, 0);
    let b2 = read32(&mut mem, RNG_BASE + 0x508);
    assert_ne!(b1, b2);
}

#[test]
fn nrf52840_p0_p1_gpiote_and_cosim_ports_abc() {
    let mut m = Machine::for_mem("nano33ble", board::nano33ble());

    // P0.13 (Nano 33 BLE / DK LED = co-sim PA13) output high via DIRSET/OUTSET
    write32(m.core.mem(), P0_BASE + 0x518, 1 << 13);
    write32(m.core.mem(), P0_BASE + 0x508, 1 << 13);
    assert_eq!(m.gpio_pin(0, 13), Some((GpioPinMode::OutputPushPull, true)));

    // P1.15 (Feather LED = co-sim PC15) output high via P1 DIRSET/OUTSET
    write32(m.core.mem(), P1_BASE + 0x518, 1 << 15);
    write32(m.core.mem(), P1_BASE + 0x508, 1 << 15);
    assert_eq!(m.gpio_pin(2, 15), Some((GpioPinMode::OutputPushPull, true)));

    // P0.20 (co-sim PB4) input with pull-up + GPIOTE CH0 LoToHi event
    write32(m.core.mem(), P0_BASE + 0x700 + 20 * 4, 3 << 2); // INPUT connected, PullUp
    write32(m.core.mem(), GPIOTE_BASE + 0x510, 1 | (20 << 8) | (1 << 16)); // MODE=Event, P0.20, LoToHi
    assert_eq!(m.gpio_pin(1, 4), Some((GpioPinMode::InputPullUp, false)));

    assert!(m.gpio_drive(1, 1 << 4));
    assert_ne!(read32(m.core.mem(), P0_BASE + 0x510) & (1 << 20), 0);
    assert_eq!(read32(m.core.mem(), GPIOTE_BASE + 0x100), 1); // EVENTS_IN[0]
}

#[test]
fn nrf52840_uart0_legacy_and_uarte_easydma() {
    let mut mem = board::nrf52840_dk();

    // Legacy UART0 byte TX + RX
    write32(&mut mem, UART0_BASE + 0x500, 4);
    write32(&mut mem, UART0_BASE + 0x51C, u32::from(b'H'));
    write32(&mut mem, UART0_BASE + 0x51C, u32::from(b'i'));
    assert_eq!(read32(&mut mem, UART0_BASE + 0x11C), 1); // EVENTS_TXDRDY
    let u0 = mem
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "uart0")
        .expect("uart0 attached");
    assert_eq!(u0.drain_output(), b"Hi");

    // EasyDMA UARTE0 TX from SRAM
    let buf = 0x2000_0100u32;
    for (i, &b) in b"nRF52".iter().enumerate() {
        mem.write(buf + i as u32, b).unwrap();
    }
    write32(&mut mem, UART0_BASE + 0x500, 8); // UARTE enable
    write32(&mut mem, UART0_BASE + 0x544, buf);
    write32(&mut mem, UART0_BASE + 0x548, 5);
    write32(&mut mem, UART0_BASE + 0x008, 1); // TASKS_STARTTX
    mem.tick_by(8);
    assert_eq!(read32(&mut mem, UART0_BASE + 0x120), 1); // EVENTS_ENDTX
    assert_eq!(read32(&mut mem, UART0_BASE + 0x54C), 5); // TXD.AMOUNT
    let u0 = mem
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "uart0")
        .expect("uart0 attached");
    assert_eq!(u0.drain_output(), b"nRF52");
}

#[test]
fn nrf52840_timer0_shorts_and_rtc0() {
    let mut mem = board::nrf52840();

    // TIMER0: 32-bit, PRESCALER=4 (1 MHz = 64 cycles/us), CC[0]=100, SHORT COMPARE0_CLEAR
    write32(&mut mem, TIMER0_BASE + 0x508, 3); // BITMODE=32
    write32(&mut mem, TIMER0_BASE + 0x510, 4); // 1 MHz
    write32(&mut mem, TIMER0_BASE + 0x540, 100); // CC[0] = 100 us
    write32(&mut mem, TIMER0_BASE + 0x200, 1); // COMPARE0_CLEAR
    write32(&mut mem, TIMER0_BASE + 0x000, 1); // TASKS_START
    mem.tick_by(6_400); // 100 us @ 64 MHz
    assert_eq!(read32(&mut mem, TIMER0_BASE + 0x140), 1); // EVENTS_COMPARE[0]
    write32(&mut mem, TIMER0_BASE + 0x044, 1); // TASKS_CAPTURE[1]
    assert_eq!(read32(&mut mem, TIMER0_BASE + 0x544), 0); // cleared by SHORT

    // RTC0: PRESCALER=0 (32.768 kHz), CC[0]=2, start & tick 4000 cycles (~2 ticks)
    write32(&mut mem, RTC0_BASE + 0x540, 2);
    write32(&mut mem, RTC0_BASE + 0x000, 1);
    mem.tick_by(4_000);
    assert_eq!(read32(&mut mem, RTC0_BASE + 0x504), 2);
    assert_eq!(read32(&mut mem, RTC0_BASE + 0x140), 1); // EVENTS_COMPARE[0]
}

#[test]
fn nrf52840_saadc_and_pwm0_easydma() {
    let mut m = Machine::for_mem("feather_nrf52840", board::feather_nrf52840());

    // Inject 1650 mV (half of 3300 mV) into AIN0 -> 12-bit code ~2047
    assert!(m.adc_inject_mv(0, 1650));

    let adc_buf = 0x2000_0200u32;
    write32(m.core.mem(), SAADC_BASE + 0x500, 1); // ENABLE
    write32(m.core.mem(), SAADC_BASE + 0x5F0, 2); // 12-bit
    write32(m.core.mem(), SAADC_BASE + 0x510, 1); // CH[0].PSELP = AIN0
    write32(m.core.mem(), SAADC_BASE + 0x62C, adc_buf);
    write32(m.core.mem(), SAADC_BASE + 0x630, 1); // MAXCNT = 1
    write32(m.core.mem(), SAADC_BASE + 0x000, 1); // TASKS_START
    write32(m.core.mem(), SAADC_BASE + 0x004, 1); // TASKS_SAMPLE
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), SAADC_BASE + 0x104), 1); // EVENTS_END
    let sample = read32(m.core.mem(), adc_buf) & 0xFFFF;
    assert!((2040..=2055).contains(&sample), "expected ~2047, got {sample}");

    // PWM0 EasyDMA on P0.00 (PA0): TOP=100, Common SEQ0 compare=25 (falling polarity -> high for 0..25)
    let pwm_buf = 0x2000_0300u32;
    write32(m.core.mem(), pwm_buf, 25); // 25% duty, bit15=0
    write32(m.core.mem(), PWM0_BASE + 0x560, 0); // PSEL.OUT[0] = P0.00
    write32(m.core.mem(), PWM0_BASE + 0x508, 100); // COUNTERTOP
    write32(m.core.mem(), PWM0_BASE + 0x50C, 0); // PRESCALER = 16 MHz (4 CPU cycles/tick)
    write32(m.core.mem(), PWM0_BASE + 0x520, pwm_buf);
    write32(m.core.mem(), PWM0_BASE + 0x524, 1);
    write32(m.core.mem(), PWM0_BASE + 0x500, 1); // ENABLE
    write32(m.core.mem(), PWM0_BASE + 0x008, 1); // TASKS_SEQSTART[0]
    m.core.mem().tick_by(4); // DMA loads compare=25, counter=1 (< 25) -> PA0 high
    assert_eq!(m.gpio_pin(0, 0), Some((GpioPinMode::AlternatePushPull, true)));
    m.core.mem().tick_by(120); // +30 ticks -> counter=31 (>= 25) -> PA0 low
    assert_eq!(m.gpio_pin(0, 0), Some((GpioPinMode::AlternatePushPull, false)));
}

#[test]
fn nrf52840_boots_cortex_m4f_image_from_flash_0x0() {
    let mut img = vec![0u8; 0x20];
    img[0..4].copy_from_slice(&0x2004_0000u32.to_le_bytes());
    img[4..8].copy_from_slice(&0x0000_0011u32.to_le_bytes());
    img[0x10..0x12].copy_from_slice(&0x204Du16.to_le_bytes()); // MOVS R0, #77
    img[0x12..0x14].copy_from_slice(&0xBE00u16.to_le_bytes()); // BKPT #0
    let loaded = load_flat(0, &img);
    let mut m = Machine::for_name("nrf52840", &loaded).expect("nrf52840 boots");
    let _ = m.run(16);
    assert_eq!(m.core.regs.r[0], 77);
}
