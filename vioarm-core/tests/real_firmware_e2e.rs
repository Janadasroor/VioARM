//! End-to-end integration tests that compile real C firmware with
//! `arm-none-eabi-gcc -O2` (full vector tables, `.data`/`.bss` startup,
//! hardware FPU, NVIC/ICU `WFI` ISRs, DMA/EasyDMA/DMAC, PIO, timers, serial,
//! and analog) and execute them live on VioARM for RP2040, nRF52840, and RA4M1.

#![allow(clippy::identity_op)]

use std::fs;
use std::path::PathBuf;
use std::process::Command;
use vioarm_core::board;
use vioarm_core::loader::load_elf;
use vioarm_core::machine::Machine;

fn has_arm_gcc() -> bool {
    Command::new("arm-none-eabi-gcc")
        .arg("--version")
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}

fn compile_and_run(
    tag: &str,
    board_name: &str,
    mem: board::BoardMemory,
    uart_dev: &str,
    gcc_flags: &[&str],
    ld_script: &str,
    c_src: &str,
) -> String {
    let dir: PathBuf =
        std::env::temp_dir().join(format!("vioarm_e2e_{tag}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create temp dir");
    let ld_path = dir.join("link.ld");
    let c_path = dir.join("main.c");
    let elf_path = dir.join("fw.elf");
    fs::write(&ld_path, ld_script).expect("write ld");
    fs::write(&c_path, c_src).expect("write c");

    let mut cmd = Command::new("arm-none-eabi-gcc");
    cmd.args(gcc_flags)
        .args([
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            "-T",
        ])
        .arg(&ld_path)
        .arg(&c_path)
        .arg("-o")
        .arg(&elf_path);
    let out = cmd.output().expect("invoke arm-none-eabi-gcc");
    assert!(
        out.status.success(),
        "gcc failed for {tag}:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );

    let elf_bytes = fs::read(&elf_path).expect("read elf");
    let _ = fs::remove_dir_all(&dir);

    let image = load_elf(&elf_bytes).expect("load_elf");
    let mut m = Machine::for_mem(board_name, mem);
    m.load_image(&image);
    m.reset().expect("machine.reset");
    assert!(
        matches!(
            m.run(500_000),
            Err(vioarm_core::error::HaltCause::CycleBudgetExhausted)
        ),
        "firmware should reach idle loop without faulting"
    );
    let tx = m.drain_device(uart_dev);
    String::from_utf8_lossy(&tx).into_owned()
}

#[test]
fn real_c_firmware_rp2040_e2e() {
    if !has_arm_gcc() {
        return;
    }
    let ld = r#"
MEMORY {
  FLASH (rx)  : ORIGIN = 0x10000000, LENGTH = 2048K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 256K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > FLASH
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.data*) _edata = .; } > RAM AT > FLASH
  .bss  : { _sbss = .; *(.bss*) *(COMMON) _ebss = .; } > RAM
}
"#;
    let c_src = r#"
#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
void TIMER_IRQ_0_Handler(void);
void Default_Handler(void) { __asm__ volatile ("bkpt #1"); while (1) {} }

__attribute__((section(".vectors"), used))
const uint32_t vectors[48] = {
    [0]  = (uint32_t)&_estack,
    [1]  = (uint32_t)Reset_Handler,
    [2]  = (uint32_t)Default_Handler,
    [3]  = (uint32_t)Default_Handler,
    [16] = (uint32_t)TIMER_IRQ_0_Handler,
};

#define REG32(a) (*(volatile uint32_t *)(a))
#define REG16(a) (*(volatile uint16_t *)(a))

#define RESETS_BASE   0x4000C000u
#define CLOCKS_BASE   0x40008000u
#define XOSC_BASE     0x40024000u
#define PLL_SYS_BASE  0x40028000u
#define IO_BANK0_BASE 0x40014000u
#define UART0_BASE    0x40034000u
#define TIMER_BASE    0x40054000u
#define DMA_BASE      0x50000000u
#define PIO0_BASE     0x50200000u
#define SIO_BASE      0xD0000000u
#define NVIC_ISER     0xE000E100u

static volatile uint32_t g_timer_irqs = 0;
static volatile uint32_t g_init_sentinel = 0x12345678u;
static volatile uint32_t g_bss_sentinel;
static uint32_t dma_src[16];
static uint32_t dma_dst[16];

static void uart_putc(char c) { REG32(UART0_BASE + 0x00) = (uint32_t)(uint8_t)c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_hex(uint32_t v) {
    const char *h = "0123456789ABCDEF";
    for (int i = 28; i >= 0; i -= 4) uart_putc(h[(v >> i) & 0xF]);
}

void TIMER_IRQ_0_Handler(void) {
    REG32(TIMER_BASE + 0x3000 + 0x34) = 1u;
    g_timer_irqs++;
}

int main(void) {
    uint32_t fails = 0;
    if (g_init_sentinel != 0x12345678u || g_bss_sentinel != 0u) fails |= (1u << 0);

    REG32(RESETS_BASE + 0x3000 + 0x00) = 0x01FFFFFFu;
    while ((REG32(RESETS_BASE + 0x08) & 0x00400000u) == 0u) {}
    REG32(XOSC_BASE + 0x00) = 0x00FABAA0u;
    while ((REG32(XOSC_BASE + 0x04) & (1u << 31)) == 0u) {}
    REG32(PLL_SYS_BASE + 0x00) = 1u;
    REG32(PLL_SYS_BASE + 0x08) = 125u;
    REG32(PLL_SYS_BASE + 0x04) = 0u;
    REG32(PLL_SYS_BASE + 0x0C) = (6u << 16) | (2u << 12);
    while ((REG32(PLL_SYS_BASE + 0x00) & (1u << 31)) == 0u) {}
    REG32(CLOCKS_BASE + 0x3C) = 1u;

    REG32(UART0_BASE + 0x30) = (1u << 9) | (1u << 8) | (1u << 0);

    REG32(SIO_BASE + 0x60) = 1000u;
    REG32(SIO_BASE + 0x64) = 7u;
    if (REG32(SIO_BASE + 0x70) != 142u || REG32(SIO_BASE + 0x74) != 6u) fails |= (1u << 1);

    REG32(SIO_BASE + 0x80) = 42u;
    REG32(SIO_BASE + 0x84) = 128u;
    REG32(SIO_BASE + 0x88) = 100u;
    REG32(SIO_BASE + 0x8C) = 300u;
    REG32(SIO_BASE + 0xAC) = (1u << 21) | (7u << 10);
    REG32(SIO_BASE + 0xB0) = (7u << 10);
    if (REG32(SIO_BASE + 0xA4) != 200u) fails |= (1u << 2);

    for (uint32_t i = 0; i < 16; i++) { dma_src[i] = 0xA5000000u | i; dma_dst[i] = 0; }
    REG32(DMA_BASE + 0x00) = (uint32_t)dma_src;
    REG32(DMA_BASE + 0x04) = (uint32_t)dma_dst;
    REG32(DMA_BASE + 0x08) = 16u;
    REG32(DMA_BASE + 0x0C) = (1u << 0) | (2u << 2) | (1u << 4) | (1u << 5);
    for (volatile int d = 0; d < 32; d++) {}
    for (uint32_t i = 0; i < 16; i++) {
        if (dma_dst[i] != (0xA5000000u | i)) { fails |= (1u << 3); break; }
    }

    REG32(IO_BANK0_BASE + 2 * 8 + 4) = 6u;
    REG16(PIO0_BASE + 0x048) = 0xE081u;
    REG16(PIO0_BASE + 0x04C) = 0x80A0u;
    REG16(PIO0_BASE + 0x050) = 0x6001u;
    REG16(PIO0_BASE + 0x054) = 0x4001u;
    REG16(PIO0_BASE + 0x058) = 0x8020u;
    REG32(PIO0_BASE + 0x0DC) = (1u << 26) | (1u << 20) | (2u << 15) | (2u << 5) | 2u;
    REG32(PIO0_BASE + 0x0CC) = (4u << 12) | (1u << 7);
    REG32(PIO0_BASE + 0x010) = 1u;
    REG32(PIO0_BASE + 0x000) = 1u;
    for (volatile int d = 0; d < 32; d++) {}
    if ((REG32(PIO0_BASE + 0x004) & (1u << 8)) != 0u || REG32(PIO0_BASE + 0x020) == 0u) {
        fails |= (1u << 4);
    }

    REG32(TIMER_BASE + 0x38) = 1u;
    REG32(NVIC_ISER) = 1u;
    uint32_t now = REG32(TIMER_BASE + 0x28);
    REG32(TIMER_BASE + 0x10) = now + 10u;
    __asm__ volatile ("wfi");
    if (g_timer_irqs != 1u) fails |= (1u << 5);

    uart_puts("[RP2040] fails=0x");
    uart_hex(fails);
    uart_puts(fails == 0 ? " PASS\n" : " FAIL\n");
    while (1) { __asm__ volatile ("wfi"); }
    while (1) {}
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0;
    main();
}
"#;
    let out = compile_and_run(
        "rp2040",
        "rp2040",
        board::rp2040(),
        "uart0",
        &["-mcpu=cortex-m0plus", "-mthumb"],
        ld,
        c_src,
    );
    assert!(out.contains("[RP2040] fails=0x00000000 PASS"), "got: {out}");
}

#[test]
fn real_c_firmware_nrf52840_e2e() {
    if !has_arm_gcc() {
        return;
    }
    let ld = r#"
MEMORY {
  FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 1024K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 256K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > FLASH
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.data*) _edata = .; } > RAM AT > FLASH
  .bss  : { _sbss = .; *(.bss*) *(COMMON) _ebss = .; } > RAM
}
"#;
    let c_src = r#"
#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
void TIMER0_IRQHandler(void);
void Default_Handler(void) { __asm__ volatile ("bkpt #1"); while (1) {} }

__attribute__((section(".vectors"), used))
const uint32_t vectors[48] = {
    [0]  = (uint32_t)&_estack,
    [1]  = (uint32_t)Reset_Handler,
    [2]  = (uint32_t)Default_Handler,
    [3]  = (uint32_t)Default_Handler,
    [16 + 8] = (uint32_t)TIMER0_IRQHandler,
};

#define REG32(a) (*(volatile uint32_t *)(a))

#define CLOCK_BASE  0x40000000u
#define UARTE0_BASE 0x40002000u
#define SPIM0_BASE  0x40003000u
#define SAADC_BASE  0x40007000u
#define TIMER0_BASE 0x40008000u
#define RNG_BASE    0x4000D000u
#define USBD_BASE   0x40027000u
#define QSPI_BASE   0x40029000u
#define NVIC_ISER0  0xE000E100u
#define SCB_CPACR   0xE000ED88u

static volatile uint32_t g_timer0_irqs = 0;
static volatile uint32_t g_data_ok = 0xCAFEBABEu;
static int16_t saadc_buf[4];
static uint8_t spi_tx[4] = { 0x11, 0x22, 0x33, 0x44 };
static uint8_t spi_rx[4];
static char uart_msg[64];

void TIMER0_IRQHandler(void) {
    REG32(TIMER0_BASE + 0x140) = 0u;
    g_timer0_irqs++;
}

static void uarte_send(const char *s) {
    uint32_t n = 0;
    while (s[n] && n < 63) { uart_msg[n] = s[n]; n++; }
    REG32(UARTE0_BASE + 0x500) = 8u;
    REG32(UARTE0_BASE + 0x544) = (uint32_t)uart_msg;
    REG32(UARTE0_BASE + 0x548) = n;
    REG32(UARTE0_BASE + 0x120) = 0u;
    REG32(UARTE0_BASE + 0x008) = 1u;
    for (volatile int d = 0; d < 16; d++) {}
}

int main(void) {
    uint32_t fails = 0;
    REG32(SCB_CPACR) |= (0xFu << 20);
    __asm__ volatile ("dsb; isb");
    if (g_data_ok != 0xCAFEBABEu) fails |= (1u << 0);
    volatile float a = 3.5f, b = 4.0f;
    if ((int)(a * b + 0.5f) != 14) fails |= (1u << 1);

    REG32(CLOCK_BASE + 0x000) = 1u;
    if (REG32(CLOCK_BASE + 0x100) == 0u) fails |= (1u << 2);

    REG32(TIMER0_BASE + 0x508) = 3u;
    REG32(TIMER0_BASE + 0x510) = 4u;
    REG32(TIMER0_BASE + 0x540) = 20u;
    REG32(TIMER0_BASE + 0x200) = (1u << 8);
    REG32(TIMER0_BASE + 0x304) = (1u << 16);
    REG32(NVIC_ISER0) = (1u << 8);
    REG32(TIMER0_BASE + 0x000) = 1u;
    __asm__ volatile ("wfi");
    if (g_timer0_irqs != 1u) fails |= (1u << 3);

    REG32(SAADC_BASE + 0x500) = 1u;
    REG32(SAADC_BASE + 0x510) = 1u;
    REG32(SAADC_BASE + 0x5F0) = 2u;
    REG32(SAADC_BASE + 0x62C) = (uint32_t)saadc_buf;
    REG32(SAADC_BASE + 0x630) = 1u;
    REG32(SAADC_BASE + 0x000) = 1u;
    REG32(SAADC_BASE + 0x004) = 1u;
    for (volatile int d = 0; d < 16; d++) {}
    if (REG32(SAADC_BASE + 0x104) == 0u || REG32(SAADC_BASE + 0x634) != 1u) fails |= (1u << 4);

    REG32(SPIM0_BASE + 0x500) = 7u;
    REG32(SPIM0_BASE + 0x544) = (uint32_t)spi_tx;
    REG32(SPIM0_BASE + 0x548) = 4u;
    REG32(SPIM0_BASE + 0x534) = (uint32_t)spi_rx;
    REG32(SPIM0_BASE + 0x538) = 4u;
    REG32(SPIM0_BASE + 0x010) = 1u;
    for (volatile int d = 0; d < 16; d++) {}
    if (REG32(SPIM0_BASE + 0x118) == 0u || REG32(SPIM0_BASE + 0x54C) != 4u) fails |= (1u << 5);

    REG32(RNG_BASE + 0x200) = 1u;
    REG32(RNG_BASE + 0x000) = 1u;
    if (REG32(RNG_BASE + 0x100) != 1u) fails |= (1u << 6);
    REG32(RNG_BASE + 0x100) = 0u;
    if (REG32(RNG_BASE + 0x100) != 0u) fails |= (1u << 6);

    REG32(QSPI_BASE + 0x500) = 1u;
    REG32(QSPI_BASE + 0x000) = 1u;
    REG32(QSPI_BASE + 0x634) = 0x0000049Fu;
    if ((REG32(QSPI_BASE + 0x638) & 0xFFu) != 0xC8u) fails |= (1u << 7);

    REG32(USBD_BASE + 0x500) = 1u;
    REG32(USBD_BASE + 0x518) = 0x181u;
    if (REG32(USBD_BASE + 0x424) != 1u) fails |= (1u << 8);

    char out[40] = "[nRF52840] fails=0x0000 PASS\n";
    const char *h = "0123456789ABCDEF";
    out[19] = h[(fails >> 12) & 0xF];
    out[20] = h[(fails >> 8) & 0xF];
    out[21] = h[(fails >> 4) & 0xF];
    out[22] = h[fails & 0xF];
    if (fails != 0u) { out[24]='F'; out[25]='A'; out[26]='I'; out[27]='L'; }
    uarte_send(out);
    while (1) { __asm__ volatile ("wfi"); }
    while (1) {}
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0;
    main();
}
"#;
    let out = compile_and_run(
        "nrf52840",
        "nrf52840",
        board::nrf52840(),
        "uart0",
        &[
            "-mcpu=cortex-m4",
            "-mthumb",
            "-mfpu=fpv4-sp-d16",
            "-mfloat-abi=hard",
        ],
        ld,
        c_src,
    );
    assert!(out.contains("[nRF52840] fails=0x0000 PASS"), "got: {out}");
}

#[test]
fn real_c_firmware_ra4m1_e2e() {
    if !has_arm_gcc() {
        return;
    }
    let ld = r#"
MEMORY {
  FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 256K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > FLASH
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.data*) _edata = .; } > RAM AT > FLASH
  .bss  : { _sbss = .; *(.bss*) *(COMMON) _ebss = .; } > RAM
}
"#;
    let c_src = r#"
#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
void ICU_IRQ0_Handler(void);
void Default_Handler(void) { __asm__ volatile ("bkpt #1"); while (1) {} }

__attribute__((section(".vectors"), used))
const uint32_t vectors[48] = {
    [0]  = (uint32_t)&_estack,
    [1]  = (uint32_t)Reset_Handler,
    [2]  = (uint32_t)Default_Handler,
    [3]  = (uint32_t)Default_Handler,
    [16 + 0] = (uint32_t)ICU_IRQ0_Handler,
};

#define REG32(a) (*(volatile uint32_t *)(a))
#define REG16(a) (*(volatile uint16_t *)(a))
#define REG8(a)  (*(volatile uint8_t  *)(a))

#define DMAC0_BASE 0x40005000u
#define DMA_BASE   0x40005200u
#define ICU_BASE   0x40006000u
#define SYS_BASE   0x4001E000u
#define PORT1_BASE 0x40040020u
#define PFS_BASE   0x40040800u
#define PMISC_BASE 0x40040D00u
#define MSTP_BASE  0x40047000u
#define DAC_BASE   0x4005E000u
#define SCI2_BASE  0x40070040u
#define SPI0_BASE  0x40072000u
#define GPT0_BASE  0x40078000u
#define AGT0_BASE  0x40084000u
#define NVIC_ISER0 0xE000E100u

static volatile uint32_t g_agt_irqs = 0;
static volatile uint32_t g_data_ok = 0xDEADBEEFu;
static uint32_t dmac_src[8];
static uint32_t dmac_dst[8];

void ICU_IRQ0_Handler(void) {
    REG8(AGT0_BASE + 0x08) = REG8(AGT0_BASE + 0x08) & (uint8_t)~(1u << 5);
    REG32(ICU_BASE + 0x300) = REG32(ICU_BASE + 0x300) & ~(1u << 16);
    g_agt_irqs++;
}

static void sci2_putc(char c) { REG8(SCI2_BASE + 0x03) = (uint8_t)c; }
static void sci2_puts(const char *s) { while (*s) sci2_putc(*s++); }
static void sci2_hex(uint32_t v) {
    const char *h = "0123456789ABCDEF";
    for (int i = 12; i >= 0; i -= 4) sci2_putc(h[(v >> i) & 0xF]);
}

int main(void) {
    uint32_t fails = 0;
    if (g_data_ok != 0xDEADBEEFu) fails |= (1u << 0);

    REG16(SYS_BASE + 0x3FE) = 0xA503u;
    REG8(SYS_BASE + 0x032) = 0u;
    REG32(MSTP_BASE + 0x00) = 0u;
    if (REG32(MSTP_BASE + 0x00) != 0u) fails |= (1u << 1);

    REG8(SCI2_BASE + 0x02) = (1u << 5) | (1u << 4);

    REG16(PORT1_BASE + 0x02) = (1u << 11);
    REG16(PORT1_BASE + 0x0A) = (1u << 11);
    if ((REG16(PORT1_BASE + 0x06) & (1u << 11)) == 0u) fails |= (1u << 2);
    REG8(PMISC_BASE + 0x03) = 0x00u;
    REG8(PMISC_BASE + 0x03) = 0x40u;
    REG16(PFS_BASE + 0x40 + 2 * 4 + 2) = 0x0005u;
    if ((REG16(PFS_BASE + 0x40 + 2 * 4 + 2) & 0x05u) != 0x05u) fails |= (1u << 2);

    REG32(ICU_BASE + 0x300) = 0x1Eu;
    REG32(NVIC_ISER0) = 1u;
    REG16(AGT0_BASE + 0x00) = 50u;
    REG8(AGT0_BASE + 0x08) = 1u;
    __asm__ volatile ("wfi");
    if (g_agt_irqs != 1u) fails |= (1u << 3);

    REG32(GPT0_BASE + 0x00) = 0xA500u;
    REG32(GPT0_BASE + 0x64) = 15u;
    REG32(GPT0_BASE + 0x68) = 99u;
    REG32(GPT0_BASE + 0x54) = 42u;
    REG32(GPT0_BASE + 0x40) = (1u << 20) | (1u << 16);
    REG32(GPT0_BASE + 0x2C) = 1u;
    for (volatile int d = 0; d < 40; d++) {}
    if (REG32(GPT0_BASE + 0x64) != 99u || REG32(GPT0_BASE + 0x4C) != 42u) fails |= (1u << 4);

    for (uint32_t i = 0; i < 8; i++) { dmac_src[i] = 0x55000000u | i; dmac_dst[i] = 0; }
    REG8(DMA_BASE) = 1u;
    REG32(DMAC0_BASE + 0x00) = (uint32_t)dmac_src;
    REG32(DMAC0_BASE + 0x04) = (uint32_t)dmac_dst;
    REG32(DMAC0_BASE + 0x08) = 8u;
    REG16(DMAC0_BASE + 0x10) = 0x0200u;
    REG16(DMAC0_BASE + 0x14) = 0x8080u;
    REG8(DMAC0_BASE + 0x1C) = 1u;
    REG8(DMAC0_BASE + 0x1D) = 1u;
    for (volatile int d = 0; d < 16; d++) {}
    for (uint32_t i = 0; i < 8; i++) {
        if (dmac_dst[i] != (0x55000000u | i)) { fails |= (1u << 5); break; }
    }

    REG8(SPI0_BASE + 0x02) = 0x02u;
    REG8(SPI0_BASE + 0x0B) = 0x00u;
    REG8(SPI0_BASE + 0x00) = 0x48u;
    REG16(SPI0_BASE + 0x04) = 0xBEEFu;
    if (REG16(SPI0_BASE + 0x04) != 0xBEEFu) fails |= (1u << 6);

    REG16(DAC_BASE + 0x00) = 2048u;
    REG8(DAC_BASE + 0x04) = 0x40u;
    if (REG16(DAC_BASE + 0x00) != 2048u) fails |= (1u << 7);

    sci2_puts("[RA4M1] fails=0x");
    sci2_hex(fails);
    sci2_puts(fails == 0 ? " PASS\n" : " FAIL\n");
    while (1) { __asm__ volatile ("wfi"); }
    while (1) {}
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0;
    main();
}
"#;
    let out = compile_and_run(
        "ra4m1",
        "uno_r4_minima",
        board::uno_r4_minima(),
        "usart3",
        &[
            "-mcpu=cortex-m4",
            "-mthumb",
            "-mfpu=fpv4-sp-d16",
            "-mfloat-abi=hard",
        ],
        ld,
        c_src,
    );
    assert!(out.contains("[RA4M1] fails=0x0000 PASS"), "got: {out}");
}

#[test]
fn real_c_firmware_stm32f407_multiboot_vtor_e2e() {
    if !has_arm_gcc() {
        return;
    }
    let dir: PathBuf = std::env::temp_dir().join(format!(
        "vioarm_e2e_stm32f407_multiboot_{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create temp dir");

    let common_h = r#"
#pragma once
#include <stdint.h>

#define RCC_APB2ENR   (*(volatile uint32_t *)0x40023844U)
#define USART1_SR     (*(volatile uint32_t *)0x40011000U)
#define USART1_DR     (*(volatile uint32_t *)0x40011004U)
#define USART1_BRR    (*(volatile uint32_t *)0x40011008U)
#define USART1_CR1    (*(volatile uint32_t *)0x4001100CU)

#define SYST_CSR      (*(volatile uint32_t *)0xE000E010U)
#define SYST_RVR      (*(volatile uint32_t *)0xE000E014U)
#define SYST_CVR      (*(volatile uint32_t *)0xE000E018U)
#define NVIC_ICER     ((volatile uint32_t *)0xE000E180U)
#define NVIC_ICPR     ((volatile uint32_t *)0xE000E280U)
#define SCB_VTOR      (*(volatile uint32_t *)0xE000ED08U)

static inline void usart1_init(void) {
    RCC_APB2ENR |= (1U << 4);
    USART1_BRR   = 0x008BU;
    USART1_CR1   = (1U << 13) | (1U << 3);
}

static inline void usart1_puts(const char *s) {
    while (*s) {
        while ((USART1_SR & (1U << 7)) == 0U) { }
        USART1_DR = (uint32_t)(uint8_t)(*s++);
    }
}

static inline void jump_to_app(uint32_t app_addr) {
    uint32_t app_sp    = *(volatile uint32_t *)(app_addr + 0U);
    uint32_t app_reset = *(volatile uint32_t *)(app_addr + 4U);
    if (app_sp < 0x20000000U || app_sp > 0x20020000U) return;
    if ((app_reset & 1U) == 0U || app_reset == 0xFFFFFFFFU) return;

    __asm__ volatile ("cpsid i" ::: "memory");
    SYST_CSR = 0U;
    SYST_RVR = 0U;
    SYST_CVR = 0U;
    // Standard CMSIS 8-word NVIC clear loop (word 7 exercises NVIC RAZ/WI).
    for (uint32_t i = 0U; i < 8U; i++) {
        NVIC_ICER[i] = 0xFFFFFFFFU;
        NVIC_ICPR[i] = 0xFFFFFFFFU;
    }

    SCB_VTOR = app_addr;
    __asm__ volatile (
        "mov r0, #0\n"
        "msr control, r0\n"
        "dsb\n"
        "isb\n"
        "msr msp, %0\n"
        "bx  %1\n"
        :
        : "r"(app_sp), "r"(app_reset)
        : "r0", "memory"
    );
    __builtin_unreachable();
}
"#;
    fs::write(dir.join("common.h"), common_h).expect("write common.h");

    let make_ld = |origin: &str, sp_top: &str| {
        format!(
            "MEMORY {{\n  FLASH (rx) : ORIGIN = {origin}, LENGTH = 64K\n  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K\n}}\n_estack = {sp_top};\nSECTIONS {{\n  .isr_vector : {{ KEEP(*(.isr_vector)) }} > FLASH\n  .text : {{ *(.text*) *(.rodata*) }} > FLASH\n  .bss (NOLOAD) : {{ *(.bss*) *(COMMON) }} > RAM\n}}\n"
        )
    };

    let boot_c = r#"
#include "common.h"
extern uint32_t _estack;
void reset_handler(void);
void default_handler(void) { __asm__ volatile ("bkpt #99"); while (1) {} }
__attribute__((section(".isr_vector"), used))
const uint32_t vectors[16] = {
    (uint32_t)&_estack, (uint32_t)reset_handler,
    (uint32_t)default_handler, (uint32_t)default_handler,
    (uint32_t)default_handler, (uint32_t)default_handler,
    (uint32_t)default_handler, 0, 0, 0, 0,
    (uint32_t)default_handler, (uint32_t)default_handler, 0,
    (uint32_t)default_handler, (uint32_t)default_handler,
};
void reset_handler(void) {
    usart1_init();
    usart1_puts("[BOOT] 0x08000000\n");
    jump_to_app(0x08010000U);
    __asm__ volatile ("bkpt #1");
    while (1) {}
}
"#;

    let app_a_c = r#"
#include "common.h"
extern uint32_t _estack;
static volatile uint32_t svc_hit, tick_hit;
void reset_handler(void);
void default_handler(void) { __asm__ volatile ("bkpt #91"); while (1) {} }
void svc_handler(void) { svc_hit = 0xA1U; }
void systick_handler(void) { tick_hit = 0xA2U; SYST_CSR = 0U; }
__attribute__((section(".isr_vector"), used))
const uint32_t vectors[16] = {
    (uint32_t)&_estack, (uint32_t)reset_handler,
    (uint32_t)default_handler, (uint32_t)default_handler,
    (uint32_t)default_handler, (uint32_t)default_handler,
    (uint32_t)default_handler, 0, 0, 0, 0,
    (uint32_t)svc_handler, (uint32_t)default_handler, 0,
    (uint32_t)default_handler, (uint32_t)systick_handler,
};
void reset_handler(void) {
    svc_hit = 0U; tick_hit = 0U;
    __asm__ volatile ("cpsie i" ::: "memory");
    __asm__ volatile ("svc #1" ::: "memory");
    SYST_RVR = 100U; SYST_CVR = 0U; SYST_CSR = 7U;
    while (tick_hit == 0U) { }
    if (svc_hit == 0xA1U && tick_hit == 0xA2U) {
        usart1_puts("[APP A] VTOR+SVC+SYSTICK OK\n");
    }
    jump_to_app(0x08020000U);
    __asm__ volatile ("bkpt #2");
    while (1) {}
}
"#;

    let app_b_c = r#"
#include "common.h"
extern uint32_t _estack;
static volatile uint32_t svc_hit, tick_hit;
void reset_handler(void);
void default_handler(void) { __asm__ volatile ("bkpt #92"); while (1) {} }
void svc_handler(void) { svc_hit = 0xB1U; }
void systick_handler(void) { tick_hit = 0xB2U; SYST_CSR = 0U; }
__attribute__((section(".isr_vector"), used))
const uint32_t vectors[16] = {
    (uint32_t)&_estack, (uint32_t)reset_handler,
    (uint32_t)default_handler, (uint32_t)default_handler,
    (uint32_t)default_handler, (uint32_t)default_handler,
    (uint32_t)default_handler, 0, 0, 0, 0,
    (uint32_t)svc_handler, (uint32_t)default_handler, 0,
    (uint32_t)default_handler, (uint32_t)systick_handler,
};
void reset_handler(void) {
    svc_hit = 0U; tick_hit = 0U;
    __asm__ volatile ("cpsie i" ::: "memory");
    __asm__ volatile ("svc #2" ::: "memory");
    SYST_RVR = 100U; SYST_CVR = 0U; SYST_CSR = 7U;
    while (tick_hit == 0U) { }
    if (svc_hit == 0xB1U && tick_hit == 0xB2U) {
        usart1_puts("[APP B] VTOR+SVC+SYSTICK OK\n");
    }
    while (1) { __asm__ volatile ("wfi"); }
}
"#;

    let mut m = Machine::for_mem("stm32f407", board::stm32f407());
    for (name, origin, sp, src) in [
        ("boot", "0x08000000", "0x20008000", boot_c),
        ("app_a", "0x08010000", "0x20010000", app_a_c),
        ("app_b", "0x08020000", "0x20018000", app_b_c),
    ] {
        let ld_path = dir.join(format!("{name}.ld"));
        let c_path = dir.join(format!("{name}.c"));
        let elf_path = dir.join(format!("{name}.elf"));
        fs::write(&ld_path, make_ld(origin, sp)).expect("write ld");
        fs::write(&c_path, src).expect("write c");
        let out = Command::new("arm-none-eabi-gcc")
            .args([
                "-mcpu=cortex-m4",
                "-mthumb",
                "-O2",
                "-Wall",
                "-Wextra",
                "-ffreestanding",
                "-nostdlib",
                "-I",
            ])
            .arg(&dir)
            .arg("-T")
            .arg(&ld_path)
            .arg(&c_path)
            .arg("-o")
            .arg(&elf_path)
            .output()
            .expect("invoke arm-none-eabi-gcc");
        assert!(
            out.status.success(),
            "gcc failed for {name}:\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let elf = fs::read(&elf_path).expect("read elf");
        m.load_image(&load_elf(&elf).expect("load_elf"));
    }
    let _ = fs::remove_dir_all(&dir);

    m.reset().expect("machine.reset");
    assert!(
        matches!(
            m.run(100_000),
            Err(vioarm_core::error::HaltCause::CycleBudgetExhausted)
        ),
        "multiboot chain should reach App B WFI idle loop without faulting"
    );
    let tx = m.drain_device("usart1");
    let out = String::from_utf8_lossy(&tx);
    assert!(out.contains("[BOOT] 0x08000000"), "got: {out}");
    assert!(out.contains("[APP A] VTOR+SVC+SYSTICK OK"), "got: {out}");
    assert!(out.contains("[APP B] VTOR+SVC+SYSTICK OK"), "got: {out}");
    let sp = m.core.regs.sp;
    assert!(
        (0x2001_0000..=0x2001_8000).contains(&sp),
        "expected App B stack pointer, got {sp:#x}"
    );
}
