//! Integration tests for Raspberry Pi Pico (`rp2040` / `pico`) support.

#![allow(clippy::identity_op)]

use vioarm_core::board;
use vioarm_core::device::GpioPinMode;
use vioarm_core::loader::load_flat;
use vioarm_core::machine::Machine;
use vioarm_core::mem::bus::Bus;
use vioarm_core::mem::PeripheralBus;

// RP2040 peripheral base addresses
const RESETS_BASE: u32 = 0x4000_C000;
const CLOCKS_BASE: u32 = 0x4000_8000;
const IO_BANK0_BASE: u32 = 0x4001_4000;
const PADS_BANK0_BASE: u32 = 0x4001_C000;
const XOSC_BASE: u32 = 0x4002_4000;
const PLL_SYS_BASE: u32 = 0x4002_8000;
const UART0_BASE: u32 = 0x4003_4000;
const ADC_BASE: u32 = 0x4004_C000;
const PWM_BASE: u32 = 0x4005_0000;
const TIMER_BASE: u32 = 0x4005_4000;
const ROSC_BASE: u32 = 0x4006_0000;
const SIO_BASE: u32 = 0xD000_0000;

const ATOMIC_XOR: u32 = 0x1000;
const ATOMIC_SET: u32 = 0x2000;
const ATOMIC_CLR: u32 = 0x3000;

fn write32(mem: &mut board::BoardMemory, addr: u32, val: u32) {
    mem.write_word(addr, val)
        .unwrap_or_else(|e| panic!("write32(0x{addr:08x}) failed: {e:?}"));
}

fn read32(mem: &mut board::BoardMemory, addr: u32) -> u32 {
    mem.read_word(addr)
        .unwrap_or_else(|e| panic!("read32(0x{addr:08x}) failed: {e:?}"))
}

#[test]
fn rp2040_clocks_resets_xosc_pll_125mhz_and_atomic_aliases() {
    let mut mem = board::rp2040();

    // Boot clock starts at 12 MHz; ROSC is stable on reset.
    assert_eq!(mem.cpu_hz(), 12_000_000);
    assert_ne!(read32(&mut mem, ROSC_BASE + 0x18) & (1 << 31), 0);

    // RESETS starts with all peripherals held in reset; atomic CLR releases IO_BANK0 (bit 5) + PLL_SYS (bit 12).
    assert_eq!(read32(&mut mem, RESETS_BASE + 0x08), 0);
    write32(&mut mem, RESETS_BASE + ATOMIC_CLR, (1 << 5) | (1 << 12));
    assert_eq!(
        read32(&mut mem, RESETS_BASE + 0x08) & ((1 << 5) | (1 << 12)),
        (1 << 5) | (1 << 12)
    );
    // Atomic SET re-asserts bit 5, atomic XOR toggles bit 12.
    write32(&mut mem, RESETS_BASE + ATOMIC_SET, 1 << 5);
    assert_eq!(read32(&mut mem, RESETS_BASE + 0x08) & (1 << 5), 0);
    write32(&mut mem, RESETS_BASE + ATOMIC_XOR, 1 << 5);
    assert_ne!(read32(&mut mem, RESETS_BASE + 0x08) & (1 << 5), 0);

    // Enable XOSC (0xFAB in bits 23:12) -> STATUS.STABLE (bit 31) sets.
    assert_eq!(read32(&mut mem, XOSC_BASE + 0x04) & (1 << 31), 0);
    write32(&mut mem, XOSC_BASE, 0x00FA_B000);
    assert_ne!(read32(&mut mem, XOSC_BASE + 0x04) & (1 << 31), 0);

    // Configure PLL_SYS: 12 MHz * 125 / (6 * 2) = 125 MHz.
    write32(&mut mem, PLL_SYS_BASE + 0x00, 1); // REFDIV = 1
    write32(&mut mem, PLL_SYS_BASE + 0x08, 125); // FBDIV_INT = 125
    write32(&mut mem, PLL_SYS_BASE + 0x0C, (6 << 16) | (2 << 12)); // POSTDIV1=6, POSTDIV2=2
    write32(&mut mem, PLL_SYS_BASE + 0x04, 0); // Clear PD, VCOPD, POSTDIVPD
    assert_ne!(read32(&mut mem, PLL_SYS_BASE + 0x00) & (1 << 31), 0); // LOCK

    // Switch CLK_SYS to aux (SRC=1, AUXSRC=0 = PLL_SYS).
    write32(&mut mem, CLOCKS_BASE + 0x3C, 1);
    assert_eq!(read32(&mut mem, CLOCKS_BASE + 0x44), 1 << 1); // CLK_SYS_SELECTED
    assert_eq!(mem.cpu_hz(), 125_000_000);
}

#[test]
fn rp2040_sio_io_bank0_pads_divider_spinlocks_and_cosim_pins() {
    let mut m = Machine::for_mem("pico", board::pico());
    let mem = m.core.mem();

    // CPUID == 0
    assert_eq!(read32(mem, SIO_BASE), 0);

    // Hardware unsigned divider: 123456 / 789 = 156 rem 372
    write32(mem, SIO_BASE + 0x60, 123_456);
    write32(mem, SIO_BASE + 0x64, 789);
    assert_ne!(read32(mem, SIO_BASE + 0x78) & 1, 0); // READY
    assert_eq!(read32(mem, SIO_BASE + 0x74), 372);
    assert_eq!(read32(mem, SIO_BASE + 0x70), 156);

    // Hardware spinlock 3: first read locks & returns (1<<3), second read returns 0, write unlocks.
    assert_eq!(read32(mem, SIO_BASE + 0x100 + 3 * 4), 1 << 3);
    assert_eq!(read32(mem, SIO_BASE + 0x100 + 3 * 4), 0);
    write32(mem, SIO_BASE + 0x100 + 3 * 4, 0);
    assert_eq!(read32(mem, SIO_BASE + 0x100 + 3 * 4), 1 << 3);

    // Configure GP25 (Pico onboard LED = co-sim port B pin 9) as SIO output and set high.
    write32(mem, IO_BANK0_BASE + 25 * 8 + 4, 5); // FUNCSEL = SIO
    write32(mem, SIO_BASE + 0x24, 1 << 25); // GPIO_OE_SET
    write32(mem, SIO_BASE + 0x14, 1 << 25); // GPIO_OUT_SET
    assert_eq!(m.gpio_pin(1, 9), Some((GpioPinMode::OutputPushPull, true)));

    // Toggle via GPIO_OUT_XOR -> low.
    write32(m.core.mem(), SIO_BASE + 0x1C, 1 << 25);
    assert_eq!(m.gpio_pin(1, 9), Some((GpioPinMode::OutputPushPull, false)));

    // Configure GP2 as SIO input with pull-up, enable EDGE_HIGH IRQ on PROC0_INTE0.
    write32(m.core.mem(), IO_BANK0_BASE + 2 * 8 + 4, 5);
    write32(
        m.core.mem(),
        PADS_BANK0_BASE + 0x04 + 2 * 4,
        (1 << 6) | (1 << 3),
    ); // IE | PUE
    write32(m.core.mem(), IO_BANK0_BASE + 0x100, 1 << (2 * 4 + 3)); // GP2 EDGE_HIGH
    assert_eq!(m.gpio_pin(0, 2), Some((GpioPinMode::InputPullUp, false)));

    // Host drives GP2 high -> SIO.GPIO_IN reflects bit 2 and IO_BANK0 PROC0_INTS0 fires!
    assert!(m.gpio_drive(0, 1 << 2));
    assert_ne!(read32(m.core.mem(), SIO_BASE + 0x04) & (1 << 2), 0);
    assert_ne!(
        read32(m.core.mem(), IO_BANK0_BASE + 0x120) & (1 << (2 * 4 + 3)),
        0
    );
    // W1C clears EDGE_HIGH in INTR0.
    write32(m.core.mem(), IO_BANK0_BASE + 0x0F0, 1 << (2 * 4 + 3));
    assert_eq!(read32(m.core.mem(), IO_BANK0_BASE + 0x120), 0);
}

#[test]
fn rp2040_uart0_pl011_tx_rx_and_irq() {
    let mut mem = board::rp2040();

    // TXFE and RXFE set at reset.
    assert_eq!(read32(&mut mem, UART0_BASE + 0x18) & 0x90, 0x90);

    // Enable RXIM (bit 4) and write "Pico" to UARTDR.
    write32(&mut mem, UART0_BASE + 0x38, 1 << 4);
    for &b in b"Pico" {
        write32(&mut mem, UART0_BASE, u32::from(b));
    }
    let uart0 = mem
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "uart0")
        .expect("uart0 attached");
    assert_eq!(uart0.drain_output(), b"Pico");

    // Inject RX byte 'K' -> RXFE clears, UARTMIS bit 4 sets, read pops 'K'.
    uart0.drive_inputs(u32::from(b'K'));
    assert_eq!(read32(&mut mem, UART0_BASE + 0x18) & (1 << 4), 0);
    assert_ne!(read32(&mut mem, UART0_BASE + 0x40) & (1 << 4), 0);
    assert_eq!(read32(&mut mem, UART0_BASE) & 0xFF, u32::from(b'K'));
    assert_ne!(read32(&mut mem, UART0_BASE + 0x18) & (1 << 4), 0);
}

#[test]
fn rp2040_timer_64bit_and_alarm0() {
    let mut mem = board::rp2040();

    // Enable ALARM0 IRQ and arm at 100 us (at 12 MHz boot clock -> 1200 cycles).
    write32(&mut mem, TIMER_BASE + 0x38, 1); // INTE bit 0
    write32(&mut mem, TIMER_BASE + 0x10, 100); // ALARM0 = 100 us
    assert_eq!(read32(&mut mem, TIMER_BASE + 0x20), 1); // ARMED

    mem.tick_by(1_200);
    assert_eq!(read32(&mut mem, TIMER_BASE + 0x28), 100); // TIMERAWL == 100 us
    assert_eq!(read32(&mut mem, TIMER_BASE + 0x20), 0); // disarmed
    assert_eq!(read32(&mut mem, TIMER_BASE + 0x40), 1); // INTS bit 0 pending

    // W1C clears INTR bit 0.
    write32(&mut mem, TIMER_BASE + 0x34, 1);
    assert_eq!(read32(&mut mem, TIMER_BASE + 0x40), 0);
}

#[test]
fn rp2040_pwm_slice0_drives_gp0_and_wrap_irq() {
    let mut m = Machine::for_mem("rp2040", board::rp2040());

    // Route GP0 to PWM0A (FUNCSEL = 4).
    write32(m.core.mem(), IO_BANK0_BASE + 4, 4);
    // Slice 0: DIV = 1.0 (0x10), TOP = 99 (period 100), CC_A = 25 (25% duty), INTE bit 0, EN = 1.
    write32(m.core.mem(), PWM_BASE + 0x04, 0x10);
    write32(m.core.mem(), PWM_BASE + 0x10, 99);
    write32(m.core.mem(), PWM_BASE + 0x0C, 25);
    write32(m.core.mem(), PWM_BASE + 0xA8, 1);
    write32(m.core.mem(), PWM_BASE + 0x00, 1);

    // At CTR=0 (< 25), GP0 (PA0) is driven high!
    assert_eq!(
        m.gpio_pin(0, 0),
        Some((GpioPinMode::AlternatePushPull, true))
    );

    // Advance 30 cycles -> CTR=30 (>= 25), GP0 goes low.
    m.core.mem().tick_by(30);
    assert_eq!(
        m.gpio_pin(0, 0),
        Some((GpioPinMode::AlternatePushPull, false))
    );

    // Advance 70 more cycles -> wraps at 100 -> CTR=0, GP0 high, wrap INTS bit 0 set!
    m.core.mem().tick_by(70);
    assert_eq!(
        m.gpio_pin(0, 0),
        Some((GpioPinMode::AlternatePushPull, true))
    );
    assert_eq!(read32(m.core.mem(), PWM_BASE + 0xB0), 1);
}

#[test]
fn rp2040_adc_single_fifo_and_cosim_injection() {
    let mut m = Machine::for_mem("pico", board::pico());

    // Inject 1650 mV (half of 3300 mV) on ADC0 (GP26).
    assert!(m.adc_inject_mv(0, 1650));

    // Enable ADC + FIFO (THRESH=1) + INTE, trigger START_ONCE on AINSEL=0.
    write32(m.core.mem(), ADC_BASE + 0x08, (1 << 24) | 1); // FCS: THRESH=1, EN=1
    write32(m.core.mem(), ADC_BASE + 0x18, 1); // INTE=1
    write32(m.core.mem(), ADC_BASE + 0x00, (1 << 2) | 1); // START_ONCE | EN

    let result = read32(m.core.mem(), ADC_BASE + 0x04);
    assert!(
        (2040..=2055).contains(&result),
        "expected ~2047, got {result}"
    );
    assert_eq!(read32(m.core.mem(), ADC_BASE + 0x20), 1); // INTS=1 (level >= thresh)
    assert_eq!(read32(m.core.mem(), ADC_BASE + 0x0C), result); // FIFO pop
    assert_eq!(read32(m.core.mem(), ADC_BASE + 0x20), 0); // FIFO now empty
}

#[test]
fn rp2040_boots_cortex_m0plus_image_from_xip_flash_0x1000_0000() {
    // Minimal ARMv6-M (Cortex-M0+) image at 0x1000_0000:
    //   0x1000_0000: SP = 0x2004_2000
    //   0x1000_0004: Reset_Handler = 0x1000_0011 (Thumb)
    //   0x1000_0010: MOVS R0, #42 (0x202A); BKPT #0 (0xBE00)
    let mut img_bytes = vec![0u8; 0x20];
    img_bytes[0..4].copy_from_slice(&0x2004_2000u32.to_le_bytes());
    img_bytes[4..8].copy_from_slice(&0x1000_0011u32.to_le_bytes());
    img_bytes[0x10..0x12].copy_from_slice(&0x202Au16.to_le_bytes());
    img_bytes[0x12..0x14].copy_from_slice(&0xBE00u16.to_le_bytes());

    let loaded = load_flat(0x1000_0000, &img_bytes);
    let mut m = Machine::for_name("pico", &loaded).expect("pico boots from 0x1000_0000");
    let _ = m.run(16);
    assert_eq!(m.core.regs.r[0], 42);
}

const SPI0_BASE: u32 = 0x4003_C000;
const I2C0_BASE: u32 = 0x4004_4000;
const DMA_BASE: u32 = 0x5000_0000;

#[test]
fn rp2040_spi0_pl022_loopback_and_host_exchange() {
    let mut mem = board::rp2040();

    // 8-bit mode (DSS=7), enable SSE (bit 1) + LBM loopback (bit 0).
    write32(&mut mem, SPI0_BASE + 0x00, 0x07);
    write32(&mut mem, SPI0_BASE + 0x04, 0x03);
    write32(&mut mem, SPI0_BASE + 0x14, 1 << 2); // RXIM

    // Loopback TX 0xA5 -> immediately readable in SSPDR with RNE and RXMIS set.
    write32(&mut mem, SPI0_BASE + 0x08, 0xA5);
    assert_ne!(read32(&mut mem, SPI0_BASE + 0x0C) & (1 << 2), 0); // RNE
    assert_ne!(read32(&mut mem, SPI0_BASE + 0x1C) & (1 << 2), 0); // RXMIS
    assert_eq!(read32(&mut mem, SPI0_BASE + 0x08) & 0xFF, 0xA5);
    assert_eq!(read32(&mut mem, SPI0_BASE + 0x0C) & (1 << 2), 0); // RX empty

    // Disable loopback, switch to 16-bit mode (DSS=15), inject host MISO 0xCAFE.
    write32(&mut mem, SPI0_BASE + 0x00, 0x0F);
    write32(&mut mem, SPI0_BASE + 0x04, 0x02);
    let spi0 = mem
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "spi0")
        .expect("spi0 attached");
    assert_eq!(spi0.drain_output(), vec![0xA5]);
    spi0.drive_inputs(0xCAFE);

    write32(&mut mem, SPI0_BASE + 0x08, 0x1234);
    assert_eq!(read32(&mut mem, SPI0_BASE + 0x08) & 0xFFFF, 0xCAFE);
    let spi0 = mem
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "spi0")
        .expect("spi0 attached");
    assert_eq!(spi0.drain_output(), vec![0x34, 0x12]);
}

#[test]
fn rp2040_i2c0_dw_master_tx_rx_and_clr_intr() {
    let mut mem = board::rp2040();

    // Set target address 0x48 and enable I2C0.
    write32(&mut mem, I2C0_BASE + 0x04, 0x48);
    write32(&mut mem, I2C0_BASE + 0x6C, 1);
    assert_eq!(read32(&mut mem, I2C0_BASE + 0x9C), 1); // IC_ENABLE_STATUS

    // Master write 2 bytes with STOP on the second byte.
    write32(&mut mem, I2C0_BASE + 0x10, 0x01);
    write32(&mut mem, I2C0_BASE + 0x10, 0x55 | (1 << 9)); // STOP
    assert_ne!(read32(&mut mem, I2C0_BASE + 0x34) & (1 << 9), 0); // STOP_DET
    let _ = read32(&mut mem, I2C0_BASE + 0x60); // IC_CLR_STOP_DET
    assert_eq!(read32(&mut mem, I2C0_BASE + 0x34) & (1 << 9), 0);

    let i2c0 = mem
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "i2c0")
        .expect("i2c0 attached");
    assert_eq!(i2c0.drain_output(), vec![0x01, 0x55]);

    // Queue 2 slave response bytes and issue 2 master READ commands.
    i2c0.drive_inputs(0xDE);
    i2c0.drive_inputs(0xAD);
    write32(&mut mem, I2C0_BASE + 0x10, 1 << 8); // CMD=READ
    write32(&mut mem, I2C0_BASE + 0x10, (1 << 8) | (1 << 9)); // CMD=READ | STOP
    assert_eq!(read32(&mut mem, I2C0_BASE + 0x78), 2); // IC_RXFLR == 2
    assert_ne!(read32(&mut mem, I2C0_BASE + 0x70) & (1 << 3), 0); // RFNE
    assert_eq!(read32(&mut mem, I2C0_BASE + 0x10) & 0xFF, 0xDE);
    assert_eq!(read32(&mut mem, I2C0_BASE + 0x10) & 0xFF, 0xAD);
    assert_eq!(read32(&mut mem, I2C0_BASE + 0x78), 0);
}

#[test]
fn rp2040_dma_mem_copy_chaining_ring_and_dual_irqs() {
    let mut mem = board::rp2040();

    assert_eq!(read32(&mut mem, DMA_BASE + 0x448), 12); // N_CHANNELS == 12

    // Populate 4 x 32-bit words in SRAM at 0x2000_0100.
    let src = 0x2000_0100u32;
    let mid = 0x2000_0200u32;
    let dst = 0x2000_0300u32;
    for i in 0..4u32 {
        write32(&mut mem, src + i * 4, 0x1122_3300 + i);
    }

    // Enable DMA_IRQ_0 for CH0 (bit 0) and DMA_IRQ_1 for CH1 (bit 1).
    write32(&mut mem, DMA_BASE + 0x404, 1 << 0); // INTE0
    write32(&mut mem, DMA_BASE + 0x414, 1 << 1); // INTE1

    // Configure CH1 (not triggered yet): copy 4 words from `mid` -> `dst`, chain to self (1).
    let ch1 = DMA_BASE + 0x40;
    write32(&mut mem, ch1 + 0x00, mid);
    write32(&mut mem, ch1 + 0x04, dst);
    write32(&mut mem, ch1 + 0x08, 4);
    let ch1_ctrl = (1 << 0) | (2 << 2) | (1 << 4) | (1 << 5) | (1 << 11); // EN | 32-bit | INCR_R | INCR_W | CHAIN_TO=1
    write32(&mut mem, ch1 + 0x10, ch1_ctrl); // AL1_CTRL (no trigger)

    // Configure CH0: copy 4 words from `src` -> `mid`, CHAIN_TO = 1, trigger via CTRL_TRIG!
    write32(&mut mem, DMA_BASE + 0x00, src);
    write32(&mut mem, DMA_BASE + 0x04, mid);
    write32(&mut mem, DMA_BASE + 0x08, 4);
    let ch0_ctrl = (1 << 0) | (2 << 2) | (1 << 4) | (1 << 5) | (1 << 11); // EN | 32-bit | INCR_R | INCR_W | CHAIN_TO=1
    write32(&mut mem, DMA_BASE + 0x0C, ch0_ctrl); // CTRL_TRIG

    // Tick bus: CH0 copies src->mid and chains CH1, then next tick CH1 copies mid->dst.
    mem.tick_by(16);
    mem.tick_by(16);

    for i in 0..4u32 {
        assert_eq!(read32(&mut mem, mid + i * 4), 0x1122_3300 + i);
        assert_eq!(read32(&mut mem, dst + i * 4), 0x1122_3300 + i);
    }
    assert_eq!(read32(&mut mem, DMA_BASE + 0x40C), 1 << 0); // INTS0 (CH0)
    assert_eq!(read32(&mut mem, DMA_BASE + 0x41C), 1 << 1); // INTS1 (CH1)

    // W1C clears INTS0 and INTS1.
    write32(&mut mem, DMA_BASE + 0x40C, 1 << 0);
    write32(&mut mem, DMA_BASE + 0x41C, 1 << 1);
    assert_eq!(read32(&mut mem, DMA_BASE + 0x40C), 0);
    assert_eq!(read32(&mut mem, DMA_BASE + 0x41C), 0);
}

#[test]
fn rp2040_datasheet_audit_regressions() {
    let mut m = Machine::for_mem("rp2040", board::rp2040());

    // 1. CLOCKS: ENABLED0/1 mirror WAKE_EN0/1; CLK_REF_DIV divides CLK_SYS when SRC=0; PLL BYPASS.
    assert_eq!(read32(m.core.mem(), CLOCKS_BASE + 0xB0), 0xFFFF_FFFF);
    assert_eq!(read32(m.core.mem(), CLOCKS_BASE + 0xB4), 0x0000_7FFF);
    write32(m.core.mem(), CLOCKS_BASE + 0x34, 2 << 8); // CLK_REF_DIV INT=2 -> 6 MHz
    assert_eq!(m.core.mem().cpu_hz(), 6_000_000);
    write32(m.core.mem(), PLL_SYS_BASE + 0x00, (1 << 8) | 2); // BYPASS=1, REFDIV=2 -> 6 MHz
    write32(m.core.mem(), CLOCKS_BASE + 0x3C, 1); // CLK_SYS -> PLL_SYS
    assert_eq!(m.core.mem().cpu_hz(), 6_000_000);

    // 2. IO_BANK0: OUTOVER=force-high (3), OEOVER=enable (3), INOVER=invert (1).
    write32(
        m.core.mem(),
        IO_BANK0_BASE + 4 * 8 + 4,
        (1 << 16) | (3 << 12) | (3 << 8) | 5,
    );
    assert_eq!(m.gpio_pin(0, 4), Some((GpioPinMode::OutputPushPull, true)));
    // Pad is high, INOVER=invert -> SIO.GPIO_IN bit 4 reads 0!
    assert_eq!(read32(m.core.mem(), SIO_BASE + 0x04) & (1 << 4), 0);

    // 3. PWM PH_CORRECT mode: TOP=10 -> full period = 20 cycles (up 0..10, down 10..0).
    write32(m.core.mem(), PWM_BASE + 0x10, 10); // CH0_TOP = 10
    write32(m.core.mem(), PWM_BASE + 0x04, 0x10); // DIV = 1.0
    write32(m.core.mem(), PWM_BASE + 0x00, (1 << 1) | 1); // PH_CORRECT | EN
    m.core.mem().tick_by(12); // 0->10 (10 steps) + 2 steps down -> CTR == 8
    assert_eq!(read32(m.core.mem(), PWM_BASE + 0x08), 8);
    assert_eq!(read32(m.core.mem(), PWM_BASE + 0xA4) & 1, 0); // not wrapped yet
    m.core.mem().tick_by(8); // reaches 0 -> wraps & sets INTR bit 0
    assert_eq!(read32(m.core.mem(), PWM_BASE + 0x08), 0);
    assert_eq!(read32(m.core.mem(), PWM_BASE + 0xA4) & 1, 1);

    // 4. DMA DBG_TCR reload on re-trigger (ping-pong) + INTR1 alias.
    let src = 0x2000_0400u32;
    let dst = 0x2000_0500u32;
    write32(m.core.mem(), src, 0xABCD_1234);
    write32(m.core.mem(), DMA_BASE + 0x00, src);
    write32(m.core.mem(), DMA_BASE + 0x04, dst);
    write32(m.core.mem(), DMA_BASE + 0x08, 1);
    assert_eq!(read32(m.core.mem(), DMA_BASE + 0x804), 1); // CH0_DBG_TCR == 1
    let ctrl = (1 << 0) | (2 << 2); // EN | 32-bit, no increment
    write32(m.core.mem(), DMA_BASE + 0x0C, ctrl);
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), dst), 0xABCD_1234);
    // Update src and re-trigger WITHOUT rewriting TRANS_COUNT -> auto-reloads from DBG_TCR!
    write32(m.core.mem(), src, 0x5678_9ABC);
    write32(m.core.mem(), DMA_BASE + 0x410, 1); // clear via INTR1 alias
    assert_eq!(read32(m.core.mem(), DMA_BASE + 0x400) & 1, 0);
    write32(m.core.mem(), DMA_BASE + 0x430, 1); // MULTI_CHAN_TRIGGER CH0
    m.core.mem().tick_by(4);
    assert_eq!(read32(m.core.mem(), dst), 0x5678_9ABC);

    // 5. UART0 LBE loopback (UARTCR bit 7).
    write32(
        m.core.mem(),
        UART0_BASE + 0x30,
        (1 << 9) | (1 << 8) | (1 << 7) | 1,
    );
    write32(m.core.mem(), UART0_BASE + 0x00, u32::from(b'Z'));
    assert_eq!(
        read32(m.core.mem(), UART0_BASE + 0x00) & 0xFF,
        u32::from(b'Z')
    );

    // 6. I2C0 RESTART_DET (bit 12) + IC_CLR_RESTART_DET (0xA8).
    write32(m.core.mem(), I2C0_BASE + 0x6C, 1);
    write32(m.core.mem(), I2C0_BASE + 0x10, 0x42 | (1 << 10)); // RESTART
    assert_ne!(read32(m.core.mem(), I2C0_BASE + 0x34) & (1 << 12), 0);
    let _ = read32(m.core.mem(), I2C0_BASE + 0xA8);
    assert_eq!(read32(m.core.mem(), I2C0_BASE + 0x34) & (1 << 12), 0);

    // 7. ADC TS_EN gates temperature sensor channel 4.
    write32(m.core.mem(), ADC_BASE + 0x00, (4 << 12) | (1 << 2) | 1); // TS_EN=0
    assert_eq!(read32(m.core.mem(), ADC_BASE + 0x04), 0);
    write32(
        m.core.mem(),
        ADC_BASE + 0x00,
        (4 << 12) | (1 << 2) | (1 << 1) | 1,
    ); // TS_EN=1
    assert!(read32(m.core.mem(), ADC_BASE + 0x04) > 800);
}

const WATCHDOG_BASE: u32 = 0x4005_8000;
const RTC_BASE: u32 = 0x4005_C000;

#[test]
fn rp2040_watchdog_tick_countdown_force_reset_and_scratch() {
    let mut mem = board::rp2040();

    // TICK.ENABLE (bit 9) -> TICK.RUNNING (bit 10) mirrors it
    assert_ne!(read32(&mut mem, WATCHDOG_BASE + 0x2C) & (1 << 10), 0);

    // SCRATCH0 persists across watchdog reset
    write32(&mut mem, WATCHDOG_BASE + 0x0C, 0xB007_CAFE);
    // Load 200 ticks (100 us at RP2040-E1 2 ticks/us), enable watchdog
    write32(&mut mem, WATCHDOG_BASE + 0x04, 200);
    write32(&mut mem, WATCHDOG_BASE + 0x00, 1 << 30); // ENABLE

    // Tick 50 us (600 cycles @ 12 MHz) -> 100 ticks left
    mem.tick_by(600);
    assert_eq!(read32(&mut mem, WATCHDOG_BASE + 0x00) & 0x00FF_FFFF, 100);
    assert_eq!(read32(&mut mem, WATCHDOG_BASE + 0x08), 0);

    // Tick another 50 us -> reaches 0, sets REASON.TIMER (bit 0)
    mem.tick_by(600);
    assert_eq!(read32(&mut mem, WATCHDOG_BASE + 0x08), 1);

    // Reset peripherals -> SCRATCH0 survives!
    mem.reset_peripherals();
    assert_eq!(read32(&mut mem, WATCHDOG_BASE + 0x0C), 0xB007_CAFE);

    // Force trigger (CTRL bit 31) sets REASON.FORCE (bit 1)
    write32(&mut mem, WATCHDOG_BASE + 0x00, 1 << 31);
    assert_eq!(read32(&mut mem, WATCHDOG_BASE + 0x08), 2);
}

#[test]
fn rp2040_rtc_calendar_leap_year_and_alarm_irq() {
    let mut mem = board::rp2040();

    // Fast test divider: 10 cycles = 1 second
    write32(&mut mem, RTC_BASE + 0x00, 9);
    // Setup 2024-02-28 23:59:59 (leap year!)
    write32(&mut mem, RTC_BASE + 0x04, (2024 << 12) | (2 << 8) | 28);
    write32(
        &mut mem,
        RTC_BASE + 0x08,
        (3 << 24) | (23 << 16) | (59 << 8) | 59,
    );
    write32(&mut mem, RTC_BASE + 0x0C, (1 << 4) | 1); // LOAD | RTC_ENABLE
    assert_ne!(read32(&mut mem, RTC_BASE + 0x0C) & (1 << 1), 0); // RTC_ACTIVE

    // Arm alarm for 2024-02-29 00:00:00 (DAY=29, SEC=0)
    write32(&mut mem, RTC_BASE + 0x10, (1 << 28) | (1 << 24) | 29); // MATCH_ENA | DAY_ENA | 29
    write32(&mut mem, RTC_BASE + 0x14, (1 << 28) | 0); // SEC_ENA | 0
    write32(&mut mem, RTC_BASE + 0x24, 1); // INTE
    assert_eq!(read32(&mut mem, RTC_BASE + 0x2C), 0); // not matched yet

    // Advance 1 second -> rolls over to 2024-02-29 00:00:00 and fires RTC_IRQ!
    mem.tick_by(10);
    let r0 = read32(&mut mem, RTC_BASE + 0x1C);
    let r1 = read32(&mut mem, RTC_BASE + 0x18);
    assert_eq!(r0 & 0x3F, 0); // SEC == 0
    assert_eq!((r1 >> 8) & 0xF, 2); // MONTH == 2
    assert_eq!(r1 & 0x1F, 29); // DAY == 29 (leap year!)
    assert_eq!(read32(&mut mem, RTC_BASE + 0x2C), 1); // INTS == 1
}

#[test]
fn rp2040_sio_interp0_blend_and_interp1_clamp() {
    let mut mem = board::rp2040();

    // 1. INTERP0 basic shift+mask+base0 + POP_LANE0 updates ACCUM0 once per LDR
    write32(&mut mem, SIO_BASE + 0x80, 0); // ACCUM0 = 0
    write32(&mut mem, SIO_BASE + 0x88, 10); // BASE0 = 10
    write32(&mut mem, SIO_BASE + 0xAC, 31 << 10); // MASK_MSB=31, MASK_LSB=0, SHIFT=0
    assert_eq!(read32(&mut mem, SIO_BASE + 0x94), 10); // POP_LANE0 -> 10, ACCUM0 becomes 10
    assert_eq!(read32(&mut mem, SIO_BASE + 0x80), 10);
    assert_eq!(read32(&mut mem, SIO_BASE + 0x94), 20); // POP_LANE0 -> 20, ACCUM0 becomes 20

    // 2. INTERP0 BLEND mode (RP2040 Datasheet §2.3.1.6):
    //    alpha comes from lane 1 (ACCUM1), lane 0 outputs sm0 directly (no BASE0 add),
    //    and FULL = BASE2 + sm0.
    write32(&mut mem, SIO_BASE + 0x80, 42); // ACCUM0 = 42
    write32(&mut mem, SIO_BASE + 0x84, 128); // ACCUM1 = 128 (alpha = 50%)
    write32(&mut mem, SIO_BASE + 0x88, 100); // BASE0 = 100
    write32(&mut mem, SIO_BASE + 0x8C, 300); // BASE1 = 300
    write32(&mut mem, SIO_BASE + 0x90, 1000); // BASE2 = 1000
    write32(&mut mem, SIO_BASE + 0xAC, (1 << 21) | (7 << 10)); // CTRL_LANE0: BLEND=1, MASK_MSB=7
    write32(&mut mem, SIO_BASE + 0xB0, 7 << 10); // CTRL_LANE1: MASK_MSB=7
    assert_eq!(read32(&mut mem, SIO_BASE + 0xA0), 42); // PEEK_LANE0 == sm0 (no BASE0)
    assert_eq!(read32(&mut mem, SIO_BASE + 0xA4), 200); // PEEK_LANE1 == 200
    assert_eq!(read32(&mut mem, SIO_BASE + 0xA8), 1042); // PEEK_FULL == BASE2 + sm0

    // 3. INTERP1 CLAMP mode: clamp ACCUM0 to [10, 50]
    write32(&mut mem, SIO_BASE + 0xC8, 10); // BASE0 = 10
    write32(&mut mem, SIO_BASE + 0xCC, 50); // BASE1 = 50
    write32(&mut mem, SIO_BASE + 0xEC, (1 << 22) | (31 << 10)); // CLAMP=1, full 32-bit
    write32(&mut mem, SIO_BASE + 0xC0, 5);
    assert_eq!(read32(&mut mem, SIO_BASE + 0xE0), 10); // clamped up to 10
    write32(&mut mem, SIO_BASE + 0xC0, 99);
    assert_eq!(read32(&mut mem, SIO_BASE + 0xE0), 50); // clamped down to 50
    write32(&mut mem, SIO_BASE + 0xC0, 33);
    assert_eq!(read32(&mut mem, SIO_BASE + 0xE0), 33); // in range
}

#[test]
fn rp2040_pio0_state_machine_blink_and_fifo() {
    const PIO0: u32 = 0x5020_0000;
    const IO_BANK0: u32 = 0x4001_4000;
    let mut m = Machine::for_mem("rp2040", board::rp2040());

    // Route GP2 to PIO0 (FUNCSEL = 6)
    write32(m.core.mem(), IO_BANK0 + 2 * 8 + 4, 6);

    // Program PIO0 SM0:
    //   0: SET PINDIRS, 1  (0xE081)
    //   1: PULL BLOCK      (0x80A0)
    //   2: OUT PINS, 1     (0x6001)
    //   3: MOV ISR, X      (0xA0C1) -> or IN PINS, 1 (0x4001) + PUSH (0x8020)
    write32(m.core.mem(), PIO0 + 0x048, 0xE081); // slot 0: set pindirs, 1
    write32(m.core.mem(), PIO0 + 0x04C, 0x80A0); // slot 1: pull block
    write32(m.core.mem(), PIO0 + 0x050, 0x6001); // slot 2: out pins, 1
    write32(m.core.mem(), PIO0 + 0x054, 0x4001); // slot 3: in pins, 1
    write32(m.core.mem(), PIO0 + 0x058, 0x8020); // slot 4: push block

    // SM0 PINCTRL: SET_COUNT=1, SET_BASE=2, OUT_COUNT=1, OUT_BASE=2, IN_BASE=2
    let pinctrl = (1u32 << 26) | (1u32 << 20) | (2u32 << 15) | (2u32 << 5) | 2u32;
    write32(m.core.mem(), PIO0 + 0x0DC, pinctrl);
    // SM0 EXECCTRL: WRAP_TOP=4, WRAP_BOTTOM=1
    write32(m.core.mem(), PIO0 + 0x0CC, (4u32 << 12) | (1u32 << 7));
    // Push word 0x1 to TXF0 and enable SM0
    write32(m.core.mem(), PIO0 + 0x010, 0x0000_0001);
    write32(m.core.mem(), PIO0 + 0x000, 1); // CTRL.SM_ENABLE = bit 0
    m.core.mem().tick_by(10);

    // GP2 should now be driven HIGH by PIO0, and RXF0 should have captured bit 1!
    assert_eq!(m.gpio_pin(0, 2), Some((GpioPinMode::OutputPushPull, true)));
    assert_eq!(read32(m.core.mem(), PIO0 + 0x004) & (1 << 8), 0); // RXEMPTY[0] == 0
    let rx = read32(m.core.mem(), PIO0 + 0x020);
    assert_ne!(rx, 0);
}

#[test]
fn rp2040_pio0_audit_fdebug_and_exec_stalled() {
    const PIO0: u32 = 0x5020_0000;
    let mut m = Machine::for_mem("rp2040", board::rp2040());
    // Empty RXF0 pop sets FDEBUG.RXUNDER[8]
    let _ = read32(m.core.mem(), PIO0 + 0x020);
    assert_ne!(read32(m.core.mem(), PIO0 + 0x008) & (1 << 8), 0);
    // Clear via W1C
    write32(m.core.mem(), PIO0 + 0x008, 1 << 8);
    assert_eq!(read32(m.core.mem(), PIO0 + 0x008) & (1 << 8), 0);
    // Blocking PULL with empty TXF0 sets FDEBUG.TXSTALL[24] and SM0_EXECCTRL.EXEC_STALLED[31]
    write32(m.core.mem(), PIO0 + 0x048, 0x80A0); // pull block
    write32(m.core.mem(), PIO0 + 0x000, 1); // enable SM0
    m.core.mem().tick_by(4);
    assert_ne!(read32(m.core.mem(), PIO0 + 0x008) & (1 << 24), 0);
    assert_ne!(read32(m.core.mem(), PIO0 + 0x0CC) & (1u32 << 31), 0);
}

#[test]
fn rp2040_deep_audit_p0_p1_regressions() {
    const PIO0: u32 = 0x5020_0000;
    const IO_BANK0: u32 = 0x4001_4000;
    let mut m = Machine::for_mem("rp2040", board::rp2040());

    // 1. P0: PIO 16-bit STRH write to INSTR_MEM0 + IRQ WAIT unstall when externally cleared
    //    slot 0: IRQ WAIT 0 (0xC020)
    //    slot 1: SET X, 7   (0xE027)
    m.core.mem().write_half(PIO0 + 0x048, 0xC020).unwrap();
    m.core.mem().write_half(PIO0 + 0x04C, 0xE027).unwrap();
    write32(m.core.mem(), PIO0 + 0x000, 1); // enable SM0
    m.core.mem().tick_by(3);
    // SM0 should have set IRQ 0 and stalled at PC=0
    assert_ne!(read32(m.core.mem(), PIO0 + 0x030) & 1, 0);
    assert_ne!(read32(m.core.mem(), PIO0 + 0x0CC) & (1u32 << 31), 0);
    // Clear IRQ 0 externally -> SM0 must unstall and advance to PC >= 1!
    write32(m.core.mem(), PIO0 + 0x030, 1);
    m.core.mem().tick_by(2);
    assert_eq!(read32(m.core.mem(), PIO0 + 0x0CC) & (1u32 << 31), 0);
    assert_ne!(read32(m.core.mem(), PIO0 + 0x0D4), 0);

    // 2. P0: PIO side-set flushes pin update even on a stalled cycle (WAIT 1 GPIO 5 with side-set 1 on GP3)
    write32(m.core.mem(), IO_BANK0 + 3 * 8 + 4, 6); // GP3 -> PIO0
    write32(m.core.mem(), PIO0 + 0x000, 0); // stop SM0
                                            // SM1: PINCTRL SIDESET_COUNT=1 (bit 29), SIDESET_BASE=3 (bit 10), SET_COUNT=1, SET_BASE=3
    write32(
        m.core.mem(),
        PIO0 + 0x0F4,
        (1u32 << 29) | (1u32 << 26) | (3u32 << 10) | (3u32 << 5),
    );
    write32(m.core.mem(), PIO0 + 0x048 + 4 * 4, 0xE081); // slot 4: set pindirs, 1
                                                         // slot 5: WAIT 1 GPIO 5 with side-set bit 12=1 -> 0x2085 | 0x1000 = 0x3085
    write32(m.core.mem(), PIO0 + 0x048 + 5 * 4, 0x3085);
    write32(m.core.mem(), PIO0 + 0x0F0, 0x0004); // SM1_INSTR = JMP 4
    write32(m.core.mem(), PIO0 + 0x000, 1 << 1); // enable SM1
    m.core.mem().tick_by(3);
    assert_eq!(m.gpio_pin(0, 3), Some((GpioPinMode::OutputPushPull, true)));

    // 3. P1: PIO FJOIN_TX gives 8-entry TX FIFO
    write32(m.core.mem(), PIO0 + 0x000, 0);
    write32(m.core.mem(), PIO0 + 0x0D0, 1u32 << 30); // SM0 SHIFTCTRL.FJOIN_TX
    for i in 0..8u32 {
        write32(m.core.mem(), PIO0 + 0x010, i);
    }
    assert_eq!(read32(m.core.mem(), PIO0 + 0x00C) & 0xF, 8);
    assert_ne!(read32(m.core.mem(), PIO0 + 0x004) & (1 << 16), 0); // TXFULL

    // 4. P1: AtomicRegisterFile +0x3000 CLR alias on W1C TIMER.INTR clears only targeted alarm bit
    write32(m.core.mem(), TIMER_BASE + 0x10, 5); // ALARM0
    write32(m.core.mem(), TIMER_BASE + 0x14, 5); // ALARM1
    m.core.mem().tick_by(200);
    assert_eq!(read32(m.core.mem(), TIMER_BASE + 0x34) & 0x3, 0x3);
    write32(m.core.mem(), TIMER_BASE + ATOMIC_CLR + 0x34, 1); // clear ALARM0 via +0x3000
    assert_eq!(read32(m.core.mem(), TIMER_BASE + 0x34) & 0x3, 0x2); // ALARM1 still set!

    // 5. P1: INTERP0 ADD_RAW[18] returns in0 + BASE0 (bypasses shift/mask)
    write32(m.core.mem(), SIO_BASE + 0x80, 0x0100); // ACCUM0 = 256
    write32(m.core.mem(), SIO_BASE + 0x88, 10); // BASE0 = 10
    write32(
        m.core.mem(),
        SIO_BASE + 0xAC,
        (1 << 18) | (4 << 0) | (3 << 10),
    ); // ADD_RAW=1, SHIFT=4, MASK_MSB=3
    assert_eq!(read32(m.core.mem(), SIO_BASE + 0xA0), 266); // 256 + 10 (not shifted!)
}

#[test]
fn rp2040_wave3_interp_clocks_adc_fcs_clr() {
    let mut mem = board::rp2040();

    // 1. INTERP0 shift_mask: mask_msb < mask_lsb produces 0 (not 1-bit mask).
    let interp0 = SIO_BASE + 0x080;
    write32(&mut mem, interp0 + 0x00, 0xFFFF_FFFF); // ACCUM0
    write32(&mut mem, interp0 + 0x08, 0); // BASE0
                                          // MASK_LSB = 10, MASK_MSB = 5 (msb < lsb -> mask = 0)
    write32(&mut mem, interp0 + 0x2C, (10 << 5) | (5 << 10));
    assert_eq!(read32(&mut mem, interp0 + 0x20), 0, "PEEK_LANE0 must be 0");

    // 2. INTERP0 ACCUM0_ADD sign-extends 24-bit negative value (-1 = 0x00FF_FFFF).
    write32(&mut mem, interp0 + 0x00, 10);
    write32(&mut mem, interp0 + 0x34, 0x00FF_FFFF); // -1 in 24-bit two's complement
    assert_eq!(read32(&mut mem, interp0 + 0x00), 9);

    // 3. CLK_SYS_DIV fractional 1.5x (INT=1, FRAC=128) on 12 MHz boot clock -> 8 MHz.
    write32(&mut mem, CLOCKS_BASE + 0x40, (1 << 8) | 128);
    assert_eq!(mem.cpu_hz(), 8_000_000);

    // 4. ADC.FCS UNDER cleared via atomic CLR (+0x3000) without disturbing FCS.EN.
    write32(&mut mem, ADC_BASE + 0x08, 1); // FCS.EN = 1
    let _ = read32(&mut mem, ADC_BASE + 0x0C); // read empty FIFO -> sets UNDER (bit 10)
    assert_ne!(read32(&mut mem, ADC_BASE + 0x08) & (1 << 10), 0);
    write32(&mut mem, ADC_BASE + ATOMIC_CLR + 0x08, 1 << 10); // hw_clear_bits(FCS, UNDER)
    let fcs = read32(&mut mem, ADC_BASE + 0x08);
    assert_eq!(fcs & (1 << 10), 0, "UNDER cleared via atomic CLR");
    assert_ne!(fcs & 1, 0, "FCS.EN preserved");
}
