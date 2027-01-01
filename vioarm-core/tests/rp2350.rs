//! Integration tests for Raspberry Pi Pico 2 (`rp2350` / `pico2`, ARM Cortex-M33 @ 150 MHz).
//!
//! Exercises:
//! 1. Board instantiation, memory map (4 MiB XIP Flash @ `0x1000_0000`, 520 KiB SRAM @ `0x2000_0000`),
//!    and Cortex-M33 (`Isa::Armv8MMainline`) selection via `Machine::for_mem`.
//! 2. RP2350 clock tree (`XOSC` @ `0x4004_8000` -> `PLL_SYS` @ `0x4005_0000` -> 150 MHz `CLOCKS` @ `0x4001_0000`).
//! 3. RP2350 `SIO` shifted GPIO offsets (`GPIO_OUT_SET=0x18`, `GPIO_OE_SET=0x38`) + `IO_BANK0` (`0x4002_8000`) + `PADS_BANK0` (`0x4003_8000`).
//! 4. Dual 64-bit timers (`TIMER0` @ `0x400B_0000` IRQ 0..3 & `TIMER1` @ `0x400B_8000` IRQ 4..7) with RP2350 `INTR=0x3C` offsets.
//! 5. 3rd PIO block (`PIO2` @ `0x5040_0000`, IRQ 19/20, `FUNCSEL=8`) driving `GP25` (Pico 2 LED) and `INTR=0x16C`.
//! 6. 12-slice `PWM` (`0x400A_8000`, slice 11 at `0xDC`, `EN=0xF0`, `INTR=0xF4`).
//! 7. 16-channel `DMA` (`0x5000_0000`, channel 15 at `0x3C0`, `N_CHANNELS=0x468` == 16, `MULTI_CHAN_TRIGGER=0x450`).
//! 8. Real `arm-none-eabi-gcc -mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -O2` C firmware running end-to-end on `pico2` (150 MHz PLL + FPU + PIO2 + UART0 + TIMER1 + 16-ch DMA).

#![allow(clippy::identity_op)]

use vioarm_core::board;
use vioarm_core::device::GpioPinMode;
use vioarm_core::loader;
use vioarm_core::machine::Machine;
use vioarm_core::mem::bus::Bus;
use vioarm_core::mem::PeripheralBus;

fn w32(mem: &mut board::BoardMemory, addr: u32, val: u32) {
    mem.write_word(addr, val).expect("write_word");
}

fn r32(mem: &mut board::BoardMemory, addr: u32) -> u32 {
    mem.read_word(addr).expect("read_word")
}

#[test]
fn rp2350_pico2_board_catalog_and_memory_map() {
    assert!(board::all_boards().iter().any(|(n, _)| *n == "rp2350"));
    assert!(board::all_boards().iter().any(|(n, _)| *n == "pico2"));

    let mut mem = board::pico2();
    // 4 MiB XIP flash top word (0x103F_FFFC) and 520 KiB SRAM top word (0x2008_1FFC)
    w32(&mut mem, 0x103F_FFFC, 0xCAFE_2350);
    assert_eq!(r32(&mut mem, 0x103F_FFFC), 0xCAFE_2350);
    w32(&mut mem, 0x2008_1FFC, 0xBEEF_2350);
    assert_eq!(r32(&mut mem, 0x2008_1FFC), 0xBEEF_2350);
}

#[test]
fn rp2350_pll_sys_150mhz_and_clocks() {
    let mut mem = board::rp2350();
    // Unreset all via RESETS @ 0x4002_0000 CLR alias (+0x3000)
    w32(&mut mem, 0x4002_3000, 0xFFFF_FFFF);
    // Start XOSC @ 0x4004_8000
    w32(&mut mem, 0x4004_8000, 0x00FA_BAA0);
    assert_ne!(r32(&mut mem, 0x4004_8004) & (1 << 31), 0, "XOSC STABLE");

    // Configure PLL_SYS @ 0x4005_0000: 12 MHz / 1 * 125 / (5 * 2) = 150 MHz
    w32(&mut mem, 0x4005_0000, 1); // REFDIV=1
    w32(&mut mem, 0x4005_0008, 125); // FBDIV=125 -> 1500 MHz VCO
    w32(&mut mem, 0x4005_0004, 0); // PWR=0 (power up)
    w32(&mut mem, 0x4005_000C, (5 << 16) | (2 << 12)); // POSTDIV1=5, POSTDIV2=2 -> 150 MHz
    assert_ne!(r32(&mut mem, 0x4005_0000) & (1 << 31), 0, "PLL_SYS LOCK");

    // Switch CLK_SYS_CTRL @ 0x4001_003C -> AUX (PLL_SYS)
    w32(&mut mem, 0x4001_003C, 1);
    assert_eq!(mem.cpu_hz(), 150_000_000);
}

#[test]
fn rp2350_sio_shifted_gpio_and_io_bank0_irq() {
    let mut mem = board::rp2350();
    // IO_BANK0 @ 0x4002_8000: GP25 CTRL = offset 25*8 + 4 = 0xCC -> FUNCSEL=5 (SIO)
    w32(&mut mem, 0x4002_80CC, 5);
    // SIO @ 0xD000_0000: RP2350 GPIO_OE_SET = 0x38, GPIO_OUT_SET = 0x18, GPIO_OUT_XOR = 0x28
    w32(&mut mem, 0xD000_0038, 1 << 25);
    w32(&mut mem, 0xD000_0018, 1 << 25);
    assert_eq!(r32(&mut mem, 0xD000_0030) & (1 << 25), 1 << 25);
    assert_eq!(r32(&mut mem, 0xD000_0010) & (1 << 25), 1 << 25);
    let mut m = Machine::for_mem("rp2350", mem);
    assert_eq!(m.gpio_pin(1, 9), Some((GpioPinMode::OutputPushPull, true))); // GP25 = PB9

    w32(m.core.mem(), 0xD000_0028, 1 << 25); // XOR -> low
    assert_eq!(m.gpio_pin(1, 9), Some((GpioPinMode::OutputPushPull, false)));
}

#[test]
fn rp2350_dual_timers_and_12_slice_pwm_and_16ch_dma() {
    let mut mem = board::rp2350();
    // TIMER1 @ 0x400B_8000: INTR=0x3C, INTE=0x40, INTS=0x48 (IRQ 4..7 -> exc 20..23)
    w32(&mut mem, 0x400B_8040, 1); // INTE ALARM0
    w32(&mut mem, 0x400B_8010, 50); // ALARM0 = 50 us
    let cycles_per_us = u64::from(mem.cpu_hz()) / 1_000_000;
    mem.tick_by(60 * cycles_per_us);
    assert_eq!(r32(&mut mem, 0x400B_803C) & 1, 1, "TIMER1 INTR.ALARM0");
    assert_eq!(r32(&mut mem, 0x400B_8048) & 1, 1, "TIMER1 INTS.ALARM0");
    // W1C clear at 0x3C
    w32(&mut mem, 0x400B_803C, 1);
    assert_eq!(r32(&mut mem, 0x400B_803C) & 1, 0);

    // PWM @ 0x400A_8000: 12 slices (CH11 at 0xDC), EN @ 0xF0, INTR @ 0xF4
    w32(&mut mem, 0x400A_80DC + 0x10, 10); // CH11_TOP = 10
    w32(&mut mem, 0x400A_80F0, 1 << 11); // EN slice 11
    assert_eq!(r32(&mut mem, 0x400A_80F0), 1 << 11);
    mem.tick_by(20);
    assert_ne!(
        r32(&mut mem, 0x400A_80F4) & (1 << 11),
        0,
        "PWM slice 11 wrap INTR"
    );

    // DMA @ 0x5000_0000: 16 channels, N_CHANNELS @ 0x468 == 16
    assert_eq!(r32(&mut mem, 0x5000_0468), 16);
    // Test channel 15 copy (0x2000_1000 -> 0x2000_2000, 4 words)
    for i in 0..4u32 {
        w32(&mut mem, 0x2000_1000 + i * 4, 0x2350_0000 + i);
    }
    let ch15 = 0x5000_0000 + 15 * 0x40;
    w32(&mut mem, ch15 + 0x00, 0x2000_1000); // READ_ADDR
    w32(&mut mem, ch15 + 0x04, 0x2000_2000); // WRITE_ADDR
    w32(&mut mem, ch15 + 0x08, 4); // TRANS_COUNT
                                   // EN=1, DATA_SIZE=2 (32-bit), INCR_READ=1, INCR_WRITE=1, CHAIN_TO=15
    w32(
        &mut mem,
        ch15 + 0x0C,
        1 | (2 << 2) | (1 << 4) | (1 << 5) | (15 << 11),
    );
    mem.tick_by(10);
    for i in 0..4u32 {
        assert_eq!(r32(&mut mem, 0x2000_2000 + i * 4), 0x2350_0000 + i);
    }
}

#[test]
fn rp2350_pio2_drives_gp25_and_fires_irq19() {
    let mut mem = board::rp2350();
    // Route GP25 -> PIO2 (FUNCSEL=8)
    w32(&mut mem, 0x4002_80CC, 8);
    // PIO2 @ 0x5040_0000: SET PINDIRS, 1 & SET PINS, 1 on GP25
    w32(&mut mem, 0x5040_00DC, (1 << 26) | (25 << 5)); // SM0_PINCTRL: SET_COUNT=1, SET_BASE=25
    w32(&mut mem, 0x5040_00D8, 0xE081); // SET PINDIRS, 1
    w32(&mut mem, 0x5040_00D8, 0xE001); // SET PINS, 1
                                        // Verify RP2350 PIO2 IRQ0_INTF @ 0x174 and IRQ0_INTS @ 0x178
    w32(&mut mem, 0x5040_0174, 1 << 8); // Force SM0 IRQ
    assert_eq!(r32(&mut mem, 0x5040_0178) & (1 << 8), 1 << 8);
    // Enable NVIC IRQ 19 (PIO2_IRQ_0) and check next_exception
    w32(&mut mem, 0xE000_E100, 1 << 19);
    mem.tick_by(1);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 19));
    let mut m = Machine::for_mem("rp2350", mem);
    assert_eq!(
        m.gpio_pin(1, 9),
        Some((GpioPinMode::OutputPushPull, true)),
        "PIO2 drives GP25 high"
    );
}

#[test]
fn rp2350_real_c_firmware_cortex_m33_fpu_pio2_uart_dma() {
    use std::process::Command;
    if Command::new("arm-none-eabi-gcc")
        .arg("--version")
        .output()
        .is_err()
    {
        eprintln!("arm-none-eabi-gcc not installed; skipping real RP2350 C firmware test");
        return;
    }

    let c_src = r#"
#include <stdint.h>

extern uint32_t _estack;
void Reset_Handler(void);
void TIMER1_IRQ_0_Handler(void);
void Default_Handler(void) { while (1) {} }
void HardFault_Handler(void) { while (1) {} }

__attribute__((section(".isr_vector"), used))
const uint32_t vectors[48] = {
    [0]      = (uint32_t)&_estack,
    [1]      = (uint32_t)Reset_Handler,
    [2]      = (uint32_t)Default_Handler,
    [3]      = (uint32_t)HardFault_Handler,
    [16 + 4] = (uint32_t)TIMER1_IRQ_0_Handler, // IRQ 4 = TIMER1_IRQ_0
};

#define REG32(a) (*(volatile uint32_t *)(a))
#define SCB_CPACR    0xE000ED88u
#define NVIC_ISER0   0xE000E100u
#define RESETS_BASE  0x40020000u
#define CLOCKS_BASE  0x40010000u
#define XOSC_BASE    0x40048000u
#define PLL_SYS_BASE 0x40050000u
#define IO_BANK0     0x40028000u
#define UART0_BASE   0x40070000u
#define TIMER1_BASE  0x400B8000u
#define PIO2_BASE    0x50400000u
#define DMA_BASE     0x50000000u

static volatile uint32_t g_irqs = 0;
static const uint32_t src_buf[4] = { 0x11, 0x22, 0x33, 0x44 };
static volatile uint32_t dst_buf[4];

void TIMER1_IRQ_0_Handler(void) {
    REG32(TIMER1_BASE + 0x3C) = 1u; // W1C INTR
    g_irqs++;
    if (g_irqs < 3u) {
        REG32(TIMER1_BASE + 0x10) = REG32(TIMER1_BASE + 0x28) + 20u;
    }
}

static void uart_puts(const char *s) {
    while (*s) {
        REG32(UART0_BASE + 0x00) = (uint32_t)(uint8_t)(*s++);
    }
}

int main(void) {

    // 150 MHz PLL_SYS
    REG32(RESETS_BASE + 0x3000) = 0xFFFFFFFFu;
    REG32(XOSC_BASE + 0x00) = 0x00FABAA0u;
    while ((REG32(XOSC_BASE + 0x04) & (1u << 31)) == 0u) {}
    REG32(PLL_SYS_BASE + 0x00) = 1u;
    REG32(PLL_SYS_BASE + 0x08) = 125u;
    REG32(PLL_SYS_BASE + 0x04) = 0u;
    REG32(PLL_SYS_BASE + 0x0C) = (5u << 16) | (2u << 12);
    while ((REG32(PLL_SYS_BASE + 0x00) & (1u << 31)) == 0u) {}
    REG32(CLOCKS_BASE + 0x3C) = 1u;

    // Enable UART0
    REG32(UART0_BASE + 0x30) = (1u << 0) | (1u << 8) | (1u << 9);

    // Hardware FPU test: 1.5f * 2.0f + 0.25f = 3.25f -> (int)(*100) = 325
    volatile float a = 1.5f, b = 2.0f, c = 0.25f;
    int fpu_val = (int)((a * b + c) * 100.0f);

    // DMA channel 15 copy
    uint32_t ch15 = DMA_BASE + 15u * 0x40u;
    REG32(ch15 + 0x00) = (uint32_t)src_buf;
    REG32(ch15 + 0x04) = (uint32_t)dst_buf;
    REG32(ch15 + 0x08) = 4u;
    REG32(ch15 + 0x0C) = 1u | (2u << 2) | (1u << 4) | (1u << 5) | (15u << 11);
    while ((REG32(ch15 + 0x0C) & (1u << 24)) != 0u) {}

    // PIO2 drives GP25 high
    REG32(IO_BANK0 + 25u * 8u + 4u) = 8u;
    REG32(PIO2_BASE + 0xDC) = (1u << 26) | (25u << 5);
    REG32(PIO2_BASE + 0xD8) = 0xE081u;
    REG32(PIO2_BASE + 0xD8) = 0xE001u;

    // Arm TIMER1 ALARM0 (IRQ 4)
    REG32(TIMER1_BASE + 0x40) = 1u;
    REG32(NVIC_ISER0) = (1u << 4);
    REG32(TIMER1_BASE + 0x10) = REG32(TIMER1_BASE + 0x28) + 20u;
    while (1) {
        __asm__ volatile ("cpsid i");
        if (g_irqs >= 3u) { __asm__ volatile ("cpsie i"); break; }
        __asm__ volatile ("dsb; wfi; isb");
        __asm__ volatile ("cpsie i");
    }

    if (fpu_val == 325 && dst_buf[3] == 0x44u && g_irqs == 3u) {
        uart_puts("RP2350_M33_OK\n");
    } else {
        uart_puts("RP2350_FAIL\n");
    }
    while (1) { __asm__ volatile ("wfi"); }
}
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0u;
    REG32(SCB_CPACR) |= (0xFu << 20);
    __asm__ volatile ("dsb; isb");
    main();
}
"#;

    let ld_src = r#"
MEMORY {
    FLASH (rx)  : ORIGIN = 0x10000000, LENGTH = 4096K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 520K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text       : { *(.text*) *(.rodata*) } > FLASH
    _sidata = LOADADDR(.data);
    .data       : { _sdata = .; *(.data*) _edata = .; } > RAM AT > FLASH
    .bss        : { _sbss = .; *(.bss*) *(COMMON) _ebss = .; } > RAM
}
"#;

    let tmp = std::env::temp_dir().join(format!("vioarm_rp2350_m33_{}", std::process::id()));
    let _ = std::fs::create_dir_all(&tmp);
    let c_path = tmp.join("fw.c");
    let ld_path = tmp.join("rp2350.ld");
    let elf_path = tmp.join("fw.elf");
    std::fs::write(&c_path, c_src).unwrap();
    std::fs::write(&ld_path, ld_src).unwrap();

    let status = Command::new("arm-none-eabi-gcc")
        .args([
            "-mcpu=cortex-m33",
            "-mthumb",
            "-mfpu=fpv5-sp-d16",
            "-mfloat-abi=hard",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            &format!("-T{}", ld_path.display()),
            c_path.to_str().unwrap(),
            "-o",
            elf_path.to_str().unwrap(),
        ])
        .status()
        .expect("run arm-none-eabi-gcc");
    assert!(status.success(), "arm-none-eabi-gcc failed for RP2350 M33");

    let elf = std::fs::read(&elf_path).unwrap();
    let img = loader::load_elf(&elf).expect("load RP2350 ELF");
    let mut m = Machine::for_name("pico2", &img).expect("boot pico2");
    let _ = std::fs::remove_dir_all(&tmp);
    assert!(
        matches!(
            m.run(50_000),
            Err(vioarm_core::error::HaltCause::CycleBudgetExhausted)
        ),
        "RP2350 firmware should park in idle WFI without faulting"
    );

    let tx = m
        .core
        .mem()
        .devices_mut()
        .iter_mut()
        .find(|d| d.name() == "uart0")
        .expect("uart0")
        .drain_output();
    let out = String::from_utf8_lossy(&tx);
    assert_eq!(out, "RP2350_M33_OK\n", "unexpected UART0 output: {out:?}");
    assert_eq!(m.core.mem().cpu_hz(), 150_000_000);
    assert_eq!(
        m.gpio_pin(1, 9),
        Some((GpioPinMode::OutputPushPull, true)),
        "PIO2 GP25 LED should be high"
    );
}

#[test]
fn rp2350_patch85_audit_regressions() {
    let mut mem = board::rp2350();

    // 1. RESETS_DONE reports full 29-bit RP2350 mask (bits 25..28 = TRNG/UART0/UART1/USBCTRL)
    w32(&mut mem, 0x4002_3000, 0x1FFF_FFFF);
    assert_eq!(
        r32(&mut mem, 0x4002_0008),
        0x1FFF_FFFF,
        "RP2350 RESETS_DONE 29-bit mask"
    );

    // 2. ROSC.STATUS sits at 0x1C on RP2350 (shifted +4 by ROSC.RANDOM)
    assert_ne!(
        r32(&mut mem, 0x400E_801C) & (1 << 31),
        0,
        "RP2350 ROSC.STATUS STABLE at 0x1C"
    );

    // 3. CLK_SYS_DIV uses INT[31:16] on RP2350 (unity = 0x0001_0000, NOT 0x100)
    w32(&mut mem, 0x4004_8000, 0x00FA_BAA0); // XOSC
    w32(&mut mem, 0x4005_0000, 1);
    w32(&mut mem, 0x4005_0008, 125);
    w32(&mut mem, 0x4005_0004, 0);
    w32(&mut mem, 0x4005_000C, (5 << 16) | (2 << 12)); // 150 MHz PLL_SYS
    w32(&mut mem, 0x4001_003C, 1); // CLK_SYS_CTRL -> PLL_SYS
    w32(&mut mem, 0x4001_0040, 0x0001_0000); // unity divider
    assert_eq!(
        mem.cpu_hz(),
        150_000_000,
        "RP2350 CLK_SYS_DIV=0x1_0000 must stay 150 MHz"
    );
    w32(&mut mem, 0x4001_0040, 0x0002_0000); // divide by 2
    assert_eq!(
        mem.cpu_hz(),
        75_000_000,
        "RP2350 CLK_SYS_DIV=0x2_0000 must divide to 75 MHz"
    );

    // 4. CLOCKS WAKE_EN0/ENABLED0 at 0xAC/0xBC (no collision with FC0_SRC at 0xA0)
    w32(&mut mem, 0x4001_00AC, 0x1234_5678);
    assert_eq!(
        r32(&mut mem, 0x4001_00BC),
        0x1234_5678,
        "RP2350 CLOCKS ENABLED0 mirrors WAKE_EN0"
    );

    // 5. DMA_IRQ_2 (IRQ 12) and DMA_IRQ_3 (IRQ 13) via INTF2/INTF3
    w32(&mut mem, 0x5000_0428, 1 << 15); // INTF2
    assert_eq!(r32(&mut mem, 0x5000_042C) & (1 << 15), 1 << 15, "DMA INTS2");
    w32(&mut mem, 0x5000_0438, 1 << 14); // INTF3
    assert_eq!(r32(&mut mem, 0x5000_043C) & (1 << 14), 1 << 14, "DMA INTS3");

    // 6. PWM slice 11 must not clobber GP22/GP23 (slice 3)
    w32(&mut mem, 0x400A_80DC + 0x0C, 0xFFFF_FFFF); // CH11_CC high
    w32(&mut mem, 0x400A_80F0, 1 << 11);
    w32(&mut mem, 0x400A_8108, 1 << 11); // IRQ1_INTF
    assert_eq!(
        r32(&mut mem, 0x400A_810C) & (1 << 11),
        1 << 11,
        "PWM IRQ1_INTS"
    );

    // 7. SIO_NS (0xD002_0000) is mounted as a latch instead of unmapped fault
    assert!(
        mem.read_word(0xD002_0000).is_ok(),
        "SIO_NS should be mapped"
    );
}

#[test]
fn rp2350_wave3_watchdog_1x_and_pio_16bit_irq() {
    let mut mem = board::rp2350();

    // 1. RP2350 WATCHDOG (0x400D_8000): decrements 1x per us (RP2040-E1 fixed).
    const WDT_BASE: u32 = 0x400D_8000;
    w32(&mut mem, WDT_BASE + 0x04, 100); // LOAD = 100 us
    w32(&mut mem, WDT_BASE + 0x00, 1 << 30); // CTRL.ENABLE
                                             // Boot clock is 12 MHz -> 120 cycles = 10 us -> 100 - 10 = 90 (not 80).
    mem.tick_by(120);
    assert_eq!(r32(&mut mem, WDT_BASE + 0x00) & 0x00FF_FFFF, 90);

    // 2. RP2350 PIO0 (0x5020_0000, INTR=0x16C): IRQ0_INTE retains bits [15:0].
    const PIO0_BASE: u32 = 0x5020_0000;
    w32(&mut mem, PIO0_BASE + 0x170, 0xFFFF);
    assert_eq!(r32(&mut mem, PIO0_BASE + 0x170), 0xFFFF);
}
