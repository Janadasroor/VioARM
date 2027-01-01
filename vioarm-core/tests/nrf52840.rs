//! Integration tests for Nordic nRF52840 (`nrf52840` / `nano33ble` / `feather_nrf52840` / `nrf52840_dk`).

#![allow(clippy::identity_op)]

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

    // RTC0: PRESCALER=0 (32.768 kHz), CC[0]=2, EVTENSET COMPARE0, start & tick 4000 cycles (~2 ticks)
    write32(&mut mem, RTC0_BASE + 0x344, 1 << 16); // EVTENSET COMPARE0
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
    assert!(
        (2040..=2055).contains(&sample),
        "expected ~2047, got {sample}"
    );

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
    assert_eq!(
        m.gpio_pin(0, 0),
        Some((GpioPinMode::AlternatePushPull, true))
    );
    m.core.mem().tick_by(120); // +30 ticks -> counter=31 (>= 25) -> PA0 low
    assert_eq!(
        m.gpio_pin(0, 0),
        Some((GpioPinMode::AlternatePushPull, false))
    );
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

const FICR_BASE: u32 = 0x1000_0000;
const SPIM0_BASE: u32 = 0x4000_3000;
const WDT_BASE: u32 = 0x4001_0000;
const PPI_BASE: u32 = 0x4001_F000;

#[test]
fn nrf52840_spim0_and_twim0_easydma() {
    let mut mem = board::nrf52840();

    // 1. SPIM0 EasyDMA TX+RX (ENABLE = 7)
    let tx_buf = 0x2000_0400u32;
    let rx_buf = 0x2000_0420u32;
    for (i, &b) in b"SPI".iter().enumerate() {
        mem.write(tx_buf + i as u32, b).unwrap();
    }
    let spim0 = mem
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "spim0")
        .expect("spim0 attached");
    spim0.drive_inputs(0xAA);
    spim0.drive_inputs(0xBB);

    write32(&mut mem, SPIM0_BASE + 0x5C0, 0xFF); // ORC = 0xFF
    write32(&mut mem, SPIM0_BASE + 0x544, tx_buf);
    write32(&mut mem, SPIM0_BASE + 0x548, 3);
    write32(&mut mem, SPIM0_BASE + 0x534, rx_buf);
    write32(&mut mem, SPIM0_BASE + 0x538, 3);
    write32(&mut mem, SPIM0_BASE + 0x500, 7); // ENABLE = SPIM
    write32(&mut mem, SPIM0_BASE + 0x010, 1); // TASKS_START
    mem.tick_by(8);
    assert_eq!(read32(&mut mem, SPIM0_BASE + 0x118), 1); // EVENTS_END
    assert_eq!(mem.read(rx_buf).unwrap(), 0xAA);
    assert_eq!(mem.read(rx_buf + 1).unwrap(), 0xBB);
    assert_eq!(mem.read(rx_buf + 2).unwrap(), 0xFF); // ORC fallback
    let spim0 = mem
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "spim0")
        .expect("spim0 attached");
    assert_eq!(spim0.drain_output(), b"SPI");

    // 2. TWIM0 EasyDMA write+read via SHORTS (LASTTX_STARTRX | LASTRX_STOP)
    spim0.drive_inputs(0x42);
    write32(&mut mem, tx_buf, 0x0000_0099);
    write32(&mut mem, SPIM0_BASE + 0x588, 0x48); // ADDRESS
    write32(&mut mem, SPIM0_BASE + 0x544, tx_buf);
    write32(&mut mem, SPIM0_BASE + 0x548, 1);
    write32(&mut mem, SPIM0_BASE + 0x534, rx_buf);
    write32(&mut mem, SPIM0_BASE + 0x538, 1);
    write32(&mut mem, SPIM0_BASE + 0x200, (1 << 7) | (1 << 12)); // LASTTX_STARTRX | LASTRX_STOP
    write32(&mut mem, SPIM0_BASE + 0x500, 6); // ENABLE = TWIM
    write32(&mut mem, SPIM0_BASE + 0x008, 1); // TASKS_STARTTX
    mem.tick_by(8);
    assert_eq!(read32(&mut mem, SPIM0_BASE + 0x104), 1); // EVENTS_STOPPED
    assert_eq!(mem.read(rx_buf).unwrap(), 0x42);
}

#[test]
fn nrf52840_ppi_timer0_to_gpiote_wdt_and_ficr() {
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());

    // 1. FICR factory identity
    assert_eq!(read32(m.core.mem(), FICR_BASE + 0x100), 0x0005_2840);
    assert_eq!(read32(m.core.mem(), FICR_BASE + 0x10C), 256);
    assert_eq!(read32(m.core.mem(), FICR_BASE + 0x110), 1024);
    assert_eq!(read32(m.core.mem(), FICR_BASE + 0x010), 4096);

    // 2. PPI: wire TIMER0.EVENTS_COMPARE[0] -> GPIOTE.TASKS_SET[0] (P0.14)
    write32(m.core.mem(), GPIOTE_BASE + 0x510, 3 | (14 << 8)); // MODE=Task, P0.14, OUTINIT=0
    assert_eq!(
        m.gpio_pin(0, 14),
        Some((GpioPinMode::OutputPushPull, false))
    );
    write32(m.core.mem(), PPI_BASE + 0x510, TIMER0_BASE + 0x140); // CH0.EEP
    write32(m.core.mem(), PPI_BASE + 0x514, GPIOTE_BASE + 0x030); // CH0.TEP = TASKS_SET[0]
    write32(m.core.mem(), PPI_BASE + 0x504, 1); // CHENSET bit 0
    write32(m.core.mem(), TIMER0_BASE + 0x510, 4); // 1 MHz
    write32(m.core.mem(), TIMER0_BASE + 0x540, 10); // CC[0] = 10 us
    write32(m.core.mem(), TIMER0_BASE + 0x000, 1); // TASKS_START
    m.core.mem().tick_by(640); // 10 us -> TIMER0 EVENTS_COMPARE[0]=1, PPI samples EEP
    m.core.mem().tick_by(4); // PPI delivers TEP write -> GPIOTE sets P0.14 high!
    assert_eq!(m.gpio_pin(0, 14), Some((GpioPinMode::OutputPushPull, true)));

    // 3. WDT: CRV=2, RR0 reload prevents timeout, then let it time out
    write32(m.core.mem(), WDT_BASE + 0x504, 2); // CRV = 2 -> 3 LFCLK ticks
    write32(m.core.mem(), WDT_BASE + 0x000, 1); // TASKS_START
    assert_eq!(read32(m.core.mem(), WDT_BASE + 0x400), 1);
    m.core.mem().tick_by(4_000);
    assert_eq!(read32(m.core.mem(), WDT_BASE + 0x100), 0);
    write32(m.core.mem(), WDT_BASE + 0x600, 0x6E52_4635); // reload RR[0]
    m.core.mem().tick_by(4_000);
    assert_eq!(read32(m.core.mem(), WDT_BASE + 0x100), 0);
    m.core.mem().tick_by(4_000);
    assert_eq!(read32(m.core.mem(), WDT_BASE + 0x100), 1);
}

#[test]
fn nrf52840_datasheet_audit_regressions() {
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());

    // 1. CLOCK TASKS_CAL -> EVENTS_DONE
    write32(m.core.mem(), CLOCK_BASE + 0x010, 1);
    assert_eq!(read32(m.core.mem(), CLOCK_BASE + 0x10C), 1);

    // 2. P0 SENSE=High -> P0.LATCH + GPIOTE.EVENTS_PORT
    write32(m.core.mem(), P0_BASE + 0x700 + 5 * 4, 2 << 16);
    assert!(m.gpio_drive(0, 1 << 5));
    assert_ne!(read32(m.core.mem(), P0_BASE + 0x520) & (1 << 5), 0);
    assert_eq!(read32(m.core.mem(), GPIOTE_BASE + 0x17C), 1);
    write32(m.core.mem(), P0_BASE + 0x520, 1 << 5);
    assert_eq!(read32(m.core.mem(), P0_BASE + 0x520) & (1 << 5), 0);

    // 3. RTC EVTENSET / EVTENCLR
    write32(m.core.mem(), RTC0_BASE + 0x344, 1 << 16);
    assert_eq!(read32(m.core.mem(), RTC0_BASE + 0x340), 1 << 16);
    write32(m.core.mem(), RTC0_BASE + 0x348, 1 << 16);
    assert_eq!(read32(m.core.mem(), RTC0_BASE + 0x340), 0);

    // 4. PWM UpAndDown (MODE=1): TOP=10 -> full period = 20 ticks (80 CPU cycles)
    let pwm_buf = 0x2000_0600u32;
    write32(m.core.mem(), pwm_buf, 5);
    write32(m.core.mem(), PWM0_BASE + 0x560, 1);
    write32(m.core.mem(), PWM0_BASE + 0x504, 1); // MODE = UpAndDown
    write32(m.core.mem(), PWM0_BASE + 0x508, 10);
    write32(m.core.mem(), PWM0_BASE + 0x520, pwm_buf);
    write32(m.core.mem(), PWM0_BASE + 0x524, 1);
    write32(m.core.mem(), PWM0_BASE + 0x500, 1);
    write32(m.core.mem(), PWM0_BASE + 0x008, 1);
    m.core.mem().tick_by(48); // 12 ticks: not yet wrapped
    assert_eq!(read32(m.core.mem(), PWM0_BASE + 0x118), 0);
    m.core.mem().tick_by(32); // +8 ticks = 20 ticks -> wraps!
    assert_eq!(read32(m.core.mem(), PWM0_BASE + 0x118), 1);

    // 5. SAADC CH[0].LIMIT -> EVENTS_CH[0].LIMITH
    assert!(m.adc_inject_mv(0, 2640)); // ~3276 at 12-bit
    let adc_buf = 0x2000_0620u32;
    write32(m.core.mem(), SAADC_BASE + 0x500, 1);
    write32(m.core.mem(), SAADC_BASE + 0x5F0, 2);
    write32(m.core.mem(), SAADC_BASE + 0x510, 1);
    write32(m.core.mem(), SAADC_BASE + 0x51C, (3000 << 16) | 100);
    write32(m.core.mem(), SAADC_BASE + 0x62C, adc_buf);
    write32(m.core.mem(), SAADC_BASE + 0x630, 1);
    write32(m.core.mem(), SAADC_BASE + 0x000, 1);
    write32(m.core.mem(), SAADC_BASE + 0x004, 1);
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), SAADC_BASE + 0x118), 1);
}

#[test]
fn nrf52840_qspi_easydma_xip_erase_and_cinstr() {
    const QSPI_BASE: u32 = 0x4002_9000;
    const QSPI_XIP: u32 = 0x1200_0000;
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());

    // Enable and activate QSPI
    write32(m.core.mem(), QSPI_BASE + 0x500, 1); // ENABLE
    write32(m.core.mem(), QSPI_BASE + 0x000, 1); // TASKS_ACTIVATE
    assert_eq!(read32(m.core.mem(), QSPI_BASE + 0x100), 1); // EVENTS_READY
    assert_ne!(read32(m.core.mem(), QSPI_BASE + 0x604) & (1 << 3), 0); // STATUS.READY

    // Custom instructions: RDID (0x9F), WREN (0x06), RDSR (0x05)
    write32(m.core.mem(), QSPI_BASE + 0x100, 0);
    write32(m.core.mem(), QSPI_BASE + 0x634, (4 << 8) | 0x9F);
    assert_eq!(read32(m.core.mem(), QSPI_BASE + 0x100), 1);
    assert_eq!(read32(m.core.mem(), QSPI_BASE + 0x638), 0x0015_40C8);

    write32(m.core.mem(), QSPI_BASE + 0x634, (1 << 8) | 0x06); // WREN
    write32(m.core.mem(), QSPI_BASE + 0x634, (2 << 8) | 0x05); // RDSR
    assert_eq!(read32(m.core.mem(), QSPI_BASE + 0x638) & 0x02, 0x02);

    // EasyDMA write 8 bytes from SRAM to flash offset 0x2000
    let tx_buf = 0x2000_0700u32;
    let rx_buf = 0x2000_0740u32;
    write32(m.core.mem(), tx_buf, 0xDEAD_BEEF);
    write32(m.core.mem(), tx_buf + 4, 0xF0F0_CAFE);
    write32(m.core.mem(), QSPI_BASE + 0x510, 0x2000); // WRITE.DST
    write32(m.core.mem(), QSPI_BASE + 0x514, tx_buf); // WRITE.SRC
    write32(m.core.mem(), QSPI_BASE + 0x518, 8); // WRITE.CNT
    write32(m.core.mem(), QSPI_BASE + 0x008, 1); // TASKS_WRITESTART
    m.core.mem().tick_by(4);

    // Direct XIP read + XIPOFFSET read
    assert_eq!(read32(m.core.mem(), QSPI_XIP + 0x2000), 0xDEAD_BEEF);
    assert_eq!(read32(m.core.mem(), QSPI_XIP + 0x2004), 0xF0F0_CAFE);
    write32(m.core.mem(), QSPI_BASE + 0x540, 0x2000); // XIPOFFSET
    assert_eq!(read32(m.core.mem(), QSPI_XIP), 0xDEAD_BEEF);

    // EasyDMA read back into SRAM while XIPOFFSET != 0
    write32(m.core.mem(), QSPI_BASE + 0x504, 0x2000); // READ.SRC
    write32(m.core.mem(), QSPI_BASE + 0x508, rx_buf); // READ.DST
    write32(m.core.mem(), QSPI_BASE + 0x50C, 8); // READ.CNT
    write32(m.core.mem(), QSPI_BASE + 0x004, 1); // TASKS_READSTART
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), rx_buf), 0xDEAD_BEEF);
    assert_eq!(read32(m.core.mem(), rx_buf + 4), 0xF0F0_CAFE);

    // NOR AND-programming: writing 0xAAAA_FFFF over 0xF0F0_CAFE -> 0xA0A0_CAFE
    write32(m.core.mem(), tx_buf, 0xAAAA_FFFF);
    write32(m.core.mem(), QSPI_BASE + 0x510, 0x2004);
    write32(m.core.mem(), QSPI_BASE + 0x514, tx_buf);
    write32(m.core.mem(), QSPI_BASE + 0x518, 4);
    write32(m.core.mem(), QSPI_BASE + 0x008, 1);
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), QSPI_XIP + 4), 0xA0A0_CAFE);

    // 4 KiB sector erase restores 0xFFFF_FFFF
    write32(m.core.mem(), QSPI_BASE + 0x51C, 0x2000); // ERASE.PTR
    write32(m.core.mem(), QSPI_BASE + 0x520, 0); // ERASE.LEN = 4 KiB
    write32(m.core.mem(), QSPI_BASE + 0x00C, 1); // TASKS_ERASESTART
    assert_eq!(read32(m.core.mem(), QSPI_XIP), 0xFFFF_FFFF);
}

#[test]
fn nrf52840_comp_and_lpcomp_thresholds_and_edges() {
    const COMP_BASE: u32 = 0x4001_3000;
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());

    // 1. COMP single-ended mode: REFSEL=VDD (3300 mV), THDOWN=15 (~825 mV), THUP=47 (~2475 mV)
    assert!(m.adc_inject_mv(0, 500));
    write32(m.core.mem(), COMP_BASE + 0x504, 0); // PSEL = AIN0
    write32(m.core.mem(), COMP_BASE + 0x508, 4); // REFSEL = VDD
    write32(m.core.mem(), COMP_BASE + 0x530, (47 << 8) | 15); // TH
    write32(m.core.mem(), COMP_BASE + 0x534, 0); // MODE = SE
    write32(m.core.mem(), COMP_BASE + 0x200, 1); // SHORTS.READY_SAMPLE
    write32(m.core.mem(), COMP_BASE + 0x500, 2); // ENABLE = COMP (2)
    write32(m.core.mem(), COMP_BASE + 0x000, 1); // TASKS_START
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x100), 1); // EVENTS_READY
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x400), 0); // RESULT = Below

    // Inside hysteresis band (2000 mV): no UP edge yet
    assert!(m.adc_inject_mv(0, 2000));
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x108), 0);

    // Above THUP (2800 mV): UP + CROSS fire
    assert!(m.adc_inject_mv(0, 2800));
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x108), 1); // EVENTS_UP
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x10C), 1); // EVENTS_CROSS
    write32(m.core.mem(), COMP_BASE + 0x008, 1); // TASKS_SAMPLE
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x400), 1); // RESULT = Above

    // Drop into hysteresis band (1500 mV): no DOWN edge yet
    write32(m.core.mem(), COMP_BASE + 0x10C, 0);
    assert!(m.adc_inject_mv(0, 1500));
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x104), 0);

    // Drop below THDOWN (400 mV): DOWN + CROSS fire
    assert!(m.adc_inject_mv(0, 400));
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x104), 1); // EVENTS_DOWN
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x10C), 1); // EVENTS_CROSS
    write32(m.core.mem(), COMP_BASE + 0x008, 1);
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x400), 0);

    // 2. LPCOMP mode: ENABLE=1, PSEL=AIN1, REFSEL=3 (4/8 VDD = 1650 mV), HYST=1
    write32(m.core.mem(), COMP_BASE + 0x004, 1); // TASKS_STOP
    write32(m.core.mem(), COMP_BASE + 0x104, 0);
    write32(m.core.mem(), COMP_BASE + 0x108, 0);
    write32(m.core.mem(), COMP_BASE + 0x10C, 0);
    assert!(m.adc_inject_mv(1, 1000));
    write32(m.core.mem(), COMP_BASE + 0x504, 1); // PSEL = AIN1
    write32(m.core.mem(), COMP_BASE + 0x508, 3); // REFSEL = 4/8 VDD
    write32(m.core.mem(), COMP_BASE + 0x538, 1); // HYST = 50 mV
    write32(m.core.mem(), COMP_BASE + 0x500, 1); // ENABLE = LPCOMP (1)
    write32(m.core.mem(), COMP_BASE + 0x000, 1); // TASKS_START
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x400), 0);

    assert!(m.adc_inject_mv(1, 2200));
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x108), 1);
    write32(m.core.mem(), COMP_BASE + 0x008, 1);
    assert_eq!(read32(m.core.mem(), COMP_BASE + 0x400), 1);
}

#[test]
fn nrf52840_temp_sensor_and_calibration_resets() {
    const TEMP_BASE: u32 = 0x4000_C000;
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());

    // Exact SVD reset values for calibration coefficients
    assert_eq!(read32(m.core.mem(), TEMP_BASE + 0x520), 0x0326); // A0
    assert_eq!(read32(m.core.mem(), TEMP_BASE + 0x540), 0x3FEF); // B0
    assert_eq!(read32(m.core.mem(), TEMP_BASE + 0x560), 0x00E2); // T0
    assert_eq!(read32(m.core.mem(), TEMP_BASE + 0x570), 0x0050); // T4

    write32(m.core.mem(), TEMP_BASE + 0x304, 1); // INTENSET.DATARDY
    write32(m.core.mem(), TEMP_BASE + 0x000, 1); // TASKS_START
    assert_eq!(read32(m.core.mem(), TEMP_BASE + 0x100), 1); // EVENTS_DATARDY
    assert_eq!(read32(m.core.mem(), TEMP_BASE + 0x508), 100); // 25.00 C (100 * 0.25 C)
    write32(m.core.mem(), TEMP_BASE + 0x100, 0);
    write32(m.core.mem(), TEMP_BASE + 0x308, 1); // INTENCLR.DATARDY
    assert_eq!(read32(m.core.mem(), TEMP_BASE + 0x304), 0);
}

#[test]
fn nrf52840_usbd_enumeration_and_epout_easydma() {
    const USBD: u32 = 0x4002_7000;
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());

    // Enable USBD -> EVENTCAUSE.READY (bit 11) + EVENTS_USBEVENT
    write32(m.core.mem(), USBD + 0x500, 1);
    assert_ne!(read32(m.core.mem(), USBD + 0x400) & (1 << 11), 0);
    assert_eq!(read32(m.core.mem(), USBD + 0x158), 1);

    // Enable USBPULLUP -> EVENTS_USBRESET + EVENTS_EP0SETUP (GET_DESCRIPTOR)
    write32(m.core.mem(), USBD + 0x504, 1);
    assert_eq!(read32(m.core.mem(), USBD + 0x100), 1); // EVENTS_USBRESET
    assert_eq!(read32(m.core.mem(), USBD + 0x15C), 1); // EVENTS_EP0SETUP
    assert_eq!(read32(m.core.mem(), USBD + 0x480), 0x80); // BMREQUESTTYPE
    assert_eq!(read32(m.core.mem(), USBD + 0x484), 0x06); // BREQUEST (GET_DESCRIPTOR)

    // Host pushes 4 bytes to EPOUT1 -> EasyDMA delivers to SRAM
    assert!(m.core.mem().drive_device("usbd", b"USB!"));
    write32(m.core.mem(), USBD + 0x514, 0x03); // EPOUTEN: EP0 + EP1
    let dst = 0x2000_0800u32;
    write32(m.core.mem(), USBD + 0x714, dst); // EPOUT[1].PTR
    write32(m.core.mem(), USBD + 0x718, 4); // EPOUT[1].MAXCNT
    write32(m.core.mem(), USBD + 0x02C, 1); // TASKS_STARTEPOUT[1]
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), USBD + 0x134), 1); // EVENTS_ENDEPOUT[1]
    assert_eq!(read32(m.core.mem(), USBD + 0x71C), 4); // EPOUT[1].AMOUNT
    assert_eq!(read32(m.core.mem(), dst), u32::from_le_bytes(*b"USB!"));
}

#[test]
fn nrf52840_usbd_audit_framecntr_epstatus_and_shorts() {
    const USBD: u32 = 0x4002_7000;
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());
    write32(m.core.mem(), USBD + 0x500, 1); // ENABLE
    write32(m.core.mem(), USBD + 0x504, 1); // USBPULLUP
    write32(m.core.mem(), USBD + 0x200, 0x1F); // SHORTS
    assert_eq!(read32(m.core.mem(), USBD + 0x200), 0x1F);
    // Advance 3 ms (3 * 64_000 cycles) -> FRAMECNTR == 3
    m.core.mem().tick_by(192_000);
    assert_eq!(read32(m.core.mem(), USBD + 0x520), 3);
    assert_eq!(read32(m.core.mem(), USBD + 0x154), 1); // EVENTS_SOF
                                                       // EPIN0 completion sets EPSTATUS[0]
    write32(m.core.mem(), USBD + 0x608, 0);
    write32(m.core.mem(), USBD + 0x004, 1); // TASKS_STARTEPIN[0]
    assert_ne!(read32(m.core.mem(), USBD + 0x468) & 1, 0);
}

#[test]
fn nrf52840_deep_audit_p0_p1_regressions() {
    const SAADC: u32 = 0x4000_7000;
    const USBD: u32 = 0x4002_7000;
    const RNG: u32 = 0x4000_D000;
    const QSPI: u32 = 0x4002_9000;
    const PPI: u32 = 0x4001_F000;
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());

    // 1. P0: SAADC channel limit LIMITH raises NVIC IRQ 7 when INTEN bit 6 is set, and reset() clears it
    assert!(m.adc_inject_mv(0, 3000));
    write32(m.core.mem(), SAADC + 0x500, 1); // ENABLE
    write32(m.core.mem(), SAADC + 0x510, 1); // CH[0].PSELP = AIN0
    write32(m.core.mem(), SAADC + 0x51C, (100u32 << 16) | 0); // CH[0].LIMIT: HIGH=100, LOW=0
    write32(m.core.mem(), SAADC + 0x5F0, 2); // RESOLUTION = 12-bit
    write32(m.core.mem(), SAADC + 0x62C, 0x2000_2000); // RESULT.PTR
    write32(m.core.mem(), SAADC + 0x630, 1); // RESULT.MAXCNT = 1
    write32(m.core.mem(), SAADC + 0x304, 1 << 6); // INTENSET.CH0LIMITH (bit 6)
    write32(m.core.mem(), SAADC + 0x000, 1); // TASKS_START
    write32(m.core.mem(), SAADC + 0x004, 1); // TASKS_SAMPLE
    assert_eq!(read32(m.core.mem(), SAADC + 0x118), 1); // EVENTS_CH[0].LIMITH
    write32(m.core.mem(), 0xE000_E100, 1 << 7); // NVIC_ISER0: enable IRQ 7 (SAADC)
    m.core.mem().tick_by(1);
    let icsr = read32(m.core.mem(), 0xE000_ED04); // SCB.ICSR.VECTPENDING[17:12]
    assert_eq!((icsr >> 12) & 0x3F, 16 + 7);
    m.core.mem().reset_devices();
    assert_eq!(read32(m.core.mem(), SAADC + 0x118), 0); // cleared by reset()

    // 2. P0 + P1: USBD EPIN EasyDMA queues mailbox transfer & SIZE.EPOUT is RO
    write32(m.core.mem(), USBD + 0x500, 1); // ENABLE
    write32(m.core.mem(), USBD + 0x4A0, 0x55); // attempt write to RO SIZE.EPOUT[0]
    assert_eq!(read32(m.core.mem(), USBD + 0x4A0), 0);
    write32(m.core.mem(), 0x2000_3000, 0x4433_2211);
    write32(m.core.mem(), USBD + 0x510, 0x03); // EPINEN: EP0 + EP1
    write32(m.core.mem(), USBD + 0x614, 0x2000_3000); // EPIN[1].PTR
    write32(m.core.mem(), USBD + 0x618, 4); // EPIN[1].MAXCNT
    write32(m.core.mem(), USBD + 0x008, 1); // TASKS_STARTEPIN[1]
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), USBD + 0x61C), 4); // EPIN[1].AMOUNT
    assert_eq!(read32(m.core.mem(), USBD + 0x10C), 1); // EVENTS_ENDEPIN[1]

    // 3. P1: RNG.SHORTS VALRDY_STOP stops generator after first byte
    write32(m.core.mem(), RNG + 0x200, 1); // SHORTS.VALRDY_STOP
    write32(m.core.mem(), RNG + 0x000, 1); // TASKS_START
    assert_eq!(read32(m.core.mem(), RNG + 0x100), 1);
    write32(m.core.mem(), RNG + 0x100, 0); // clear VALRDY -> stays 0 because stopped!
    assert_eq!(read32(m.core.mem(), RNG + 0x100), 0);

    // 4. P1: QSPI READ.CNT masked to 18 bits (0x0003_FFFF)
    write32(m.core.mem(), QSPI + 0x50C, 0xFFFF_FFFF);
    assert_eq!(read32(m.core.mem(), QSPI + 0x50C), 0x0003_FFFF);

    // 5. P1: PPI internal CONST_ONE_OFF (0xFFC) returns 0 on arbitrary CPU reads
    assert_eq!(read32(m.core.mem(), PPI + 0xFFC), 0);
}

#[test]
fn nrf52840_patch83_p0_p1_regressions() {
    const USBD: u32 = 0x4002_7000;
    const QSPI: u32 = 0x4002_9000;
    const SAADC: u32 = 0x4000_7000;
    let mut m = Machine::for_mem("nrf52840", board::nrf52840());

    // 1. P0: USBD EPSTALL is WO, atomic via write32, and TASKS_EP0STALL stalls EP0 IN/OUT
    assert_eq!(read32(m.core.mem(), USBD + 0x50C), 0x0000_0100); // DTOGGLE reset = Data0
    write32(m.core.mem(), USBD + 0x518, 0x181); // stall EP1 IN
    assert_eq!(read32(m.core.mem(), USBD + 0x518), 0); // WO reads as 0
    assert_eq!(read32(m.core.mem(), USBD + 0x424), 1); // HALTED.EPIN[1] == 1
    write32(m.core.mem(), USBD + 0x054, 1); // TASKS_EP0STALL
    assert_eq!(read32(m.core.mem(), USBD + 0x420), 1); // HALTED.EPIN[0] == 1
    assert_eq!(read32(m.core.mem(), USBD + 0x444), 1); // HALTED.EPOUT[0] == 1

    // 2. P1: QSPI CINSTRCONF preserves 18-bit LFEN[16] & LFSTOP[17]
    write32(m.core.mem(), QSPI + 0x634, 0x0003_819F);
    assert_eq!(read32(m.core.mem(), QSPI + 0x634), 0x0003_819F);

    // 3. P1: SAADC TASKS_START ignored when ENABLE == 0
    write32(m.core.mem(), SAADC + 0x000, 1);
    assert_eq!(read32(m.core.mem(), SAADC + 0x100), 0); // EVENTS_STARTED stays 0

    // 4. P0: Intel HEX loader rejects truncated type 04/05 records cleanly without panic
    assert!(vioarm_core::loader::load_hex(b":00000004FC\n:00000001FF\n").is_err());
    assert!(vioarm_core::loader::load_hex(b":020000051234B3\n:00000001FF\n").is_err());
}

#[test]
fn nrf52840_wave3_rtc_evten_and_pwm_deferred_seqend() {
    let mut mem = board::nrf52840();

    // 1. RTC0 with EVTEN=0 & INTEN=0 must NOT raise EVENTS_COMPARE[0].
    write32(&mut mem, RTC0_BASE + 0x540, 2);
    write32(&mut mem, RTC0_BASE + 0x000, 1); // TASKS_START
    mem.tick_by(4_000);
    assert_eq!(read32(&mut mem, RTC0_BASE + 0x504), 2);
    assert_eq!(
        read32(&mut mem, RTC0_BASE + 0x140),
        0,
        "gated by EVTEN/INTEN"
    );

    // 2. PWM0 TASKS_SEQSTART[0] must NOT raise EVENTS_SEQEND[0] until period ends.
    let pwm_buf = 0x2000_0700u32;
    write32(&mut mem, pwm_buf, 5);
    write32(&mut mem, PWM0_BASE + 0x508, 10); // COUNTERTOP = 10
    write32(&mut mem, PWM0_BASE + 0x50C, 0); // PRESCALER = 16 MHz (4 cycles/tick)
    write32(&mut mem, PWM0_BASE + 0x520, pwm_buf);
    write32(&mut mem, PWM0_BASE + 0x524, 1);
    write32(&mut mem, PWM0_BASE + 0x500, 1); // ENABLE
    write32(&mut mem, PWM0_BASE + 0x008, 1); // TASKS_SEQSTART[0]
    assert_eq!(
        read32(&mut mem, PWM0_BASE + 0x110),
        0,
        "SEQEND0 not premature"
    );
    mem.tick_by(40); // 10 ticks -> full Up period
    assert_eq!(
        read32(&mut mem, PWM0_BASE + 0x110),
        1,
        "SEQEND0 at period end"
    );
}
