// RP2350 (Raspberry Pi Pico 2) Full-Silicon Dual-Rail Digital Power Supply & Telemetry Controller
// Exercises >90% of modeled RP2350 hardware simultaneously in live VioMATRIXC ngspice co-sim:
//   Core:   Cortex-M33 @ 150 MHz, FPv5 FPU (PID + RMS sqrt), NVIC, DWT CYCCNT, SysTick (1 kHz)
//   Clocks: RESETS (all 29 blocks), XOSC (12 MHz), PLL_SYS (150 MHz), PLL_USB (48 MHz), ROSC (entropy), CLOCKS
//   Analog: 2-channel closed-loop ADC (CH0 Rail 1, CH1 Rail 2, CH4 temp)
//   Power:  Hardware PWM0_A (GP0 -> Rail 1: 1.40V -> 2.25V) + PIO2 SM0 via DMA CH1 (GP1 -> Rail 2: 1.85V -> 1.15V)
//   PIO:    PIO0 SM0 (GP2 50% sync clk) + PIO1 SM0 (GP3 25% strobe) + PIO2 SM0 (GP1 32-step PWM)
//   Comms:  PL011 UART0 (telemetry), PL022 SPI0 (16-bit LBM loopback), DesignWare I2C0 (400 kHz master config)
//   System: DMA CH0 (mem-to-mem telemetry) + DMA CH1 (mem-to-PIO2), TIMER0 (timestamps), TIMER1 (4 kHz IRQ),
//           WATCHDOG (armed + kicked + SCRATCH0..3), IO_BANK0, PADS_BANK0, SIO (GP25 LED).

#include <stdint.h>
#include <stddef.h>

static inline volatile uint32_t &reg32(uint32_t addr) {
    return *reinterpret_cast<volatile uint32_t *>(addr);
}
static inline volatile uint16_t &reg16(uint32_t addr) {
    return *reinterpret_cast<volatile uint16_t *>(addr);
}

// Cortex-M33 Core & RP2350 Peripheral Base Addresses
static constexpr uint32_t SCB_CPACR     = 0xE000ED88u;
static constexpr uint32_t DEMCR         = 0xE000EDFCu;
static constexpr uint32_t DWT_CTRL      = 0xE0001000u;
static constexpr uint32_t DWT_CYCCNT    = 0xE0001004u;
static constexpr uint32_t SYST_CSR      = 0xE000E010u;
static constexpr uint32_t SYST_RVR      = 0xE000E014u;
static constexpr uint32_t SYST_CVR      = 0xE000E018u;
static constexpr uint32_t NVIC_ISER0    = 0xE000E100u;

static constexpr uint32_t CLOCKS_BASE   = 0x40010000u;
static constexpr uint32_t RESETS_BASE   = 0x40020000u;
static constexpr uint32_t IO_BANK0_BASE = 0x40028000u;
static constexpr uint32_t PADS_BASE     = 0x40038000u;
static constexpr uint32_t XOSC_BASE     = 0x40048000u;
static constexpr uint32_t PLL_SYS_BASE  = 0x40050000u;
static constexpr uint32_t PLL_USB_BASE  = 0x40058000u;
static constexpr uint32_t UART0_BASE    = 0x40070000u;
static constexpr uint32_t SPI0_BASE     = 0x40080000u;
static constexpr uint32_t I2C0_BASE     = 0x40090000u;
static constexpr uint32_t ADC_BASE      = 0x400A0000u;
static constexpr uint32_t PWM_BASE      = 0x400A8000u;
static constexpr uint32_t TIMER0_BASE   = 0x400B0000u;
static constexpr uint32_t TIMER1_BASE   = 0x400B8000u;
static constexpr uint32_t WATCHDOG_BASE = 0x400D8000u;
static constexpr uint32_t ROSC_BASE     = 0x400E8000u;
static constexpr uint32_t DMA_BASE      = 0x50000000u;
static constexpr uint32_t PIO0_BASE     = 0x50200000u;
static constexpr uint32_t PIO1_BASE     = 0x50300000u;
static constexpr uint32_t PIO2_BASE     = 0x50400000u;
static constexpr uint32_t SIO_BASE      = 0xD0000000u;

static volatile uint32_t g_ctrl_ticks = 0;
static volatile uint32_t g_systick_ms = 0;

extern "C" {
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
using InitFn = void (*)();
extern InitFn __init_array_start[], __init_array_end[];
void Reset_Handler(void);
void HardFault_Handler(void) { while (1) {} }
void Default_Handler(void) { while (1) {} }
void SysTick_Handler(void) { g_systick_ms = g_systick_ms + 1u; }
void TIMER1_IRQ_0_Handler(void) {
    reg32(TIMER1_BASE + 0x3000u + 0x3Cu) = 1u; // W1C INTR.ALARM_0
    uint32_t now = reg32(TIMER1_BASE + 0x28u);
    reg32(TIMER1_BASE + 0x10u) = now + 250u;   // 4 kHz (250 us)
    g_ctrl_ticks = g_ctrl_ticks + 1u;
}
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_vectors[48] = {
    reinterpret_cast<uint32_t>(&_estack),            // 0: SP
    reinterpret_cast<uint32_t>(Reset_Handler),       // 1: Reset
    reinterpret_cast<uint32_t>(Default_Handler),     // 2: NMI
    reinterpret_cast<uint32_t>(HardFault_Handler),   // 3: HardFault
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,                 // 4..14
    reinterpret_cast<uint32_t>(SysTick_Handler),     // 15: SysTick
    0, 0, 0, 0,                                      // IRQ 0..3
    reinterpret_cast<uint32_t>(TIMER1_IRQ_0_Handler),// IRQ 4 (index 20)
};

// Minimal UART0 logger
static void uart_putc(char c) {
    while ((reg32(UART0_BASE + 0x18u) & (1u << 5)) != 0u) {}
    reg32(UART0_BASE + 0x00u) = static_cast<uint32_t>(static_cast<uint8_t>(c));
}
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_put_u32(uint32_t v) {
    char b[12]; int n = 0;
    do { b[n++] = static_cast<char>('0' + (v % 10u)); v /= 10u; } while (v > 0u);
    while (n--) uart_putc(b[n]);
}
static void uart_put_hex(uint32_t v) {
    static const char kH[] = "0123456789abcdef";
    uart_puts("0x");
    for (int s = 28; s >= 0; s -= 4) uart_putc(kH[(v >> s) & 0xFu]);
}

// Hardware FPU square-root helper (`vsqrt.f32`)
static inline float fpu_sqrt(float x) {
    float r;
    __asm__ volatile ("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
}

struct TelemetryPacket {
    uint32_t magic;
    uint32_t tick;
    uint32_t timer0_us;
    uint32_t rail1_mv;
    uint32_t rail2_mv;
    uint32_t loop_cycles;
    uint32_t systick_ms;
    uint32_t checksum;
};

static volatile TelemetryPacket g_telem_src;
static volatile TelemetryPacket g_telem_dma_dst;
static uint32_t g_pio2_dma_word = 0x0000FFFFu;

// DMA CH0: 32-bit mem-to-mem telemetry snapshot copy
static void dma_ch0_copy_telemetry() {
    uint32_t ch = DMA_BASE + 0u * 0x40u;
    reg32(ch + 0x00u) = reinterpret_cast<uint32_t>(&g_telem_src);
    reg32(ch + 0x04u) = reinterpret_cast<uint32_t>(&g_telem_dma_dst);
    reg32(ch + 0x08u) = sizeof(TelemetryPacket) / 4u;
    __asm__ volatile ("dsb" ::: "memory");
    // DATA_SIZE=2 (32-bit), INCR_READ | INCR_WRITE | EN
    reg32(ch + 0x0Cu) = (0x3Fu << 15) | (1u << 5) | (1u << 4) | (2u << 2) | 1u;
    __asm__ volatile ("nop; nop; dsb" ::: "memory");
    while ((reg32(ch + 0x0Cu) & (1u << 24)) != 0u) {} // wait !BUSY
}

// DMA CH1: 32-bit single-word write from SRAM into PIO2 TXF0
static void dma_ch1_push_pio2(uint32_t pat) {
    g_pio2_dma_word = pat;
    uint32_t ch = DMA_BASE + 1u * 0x40u;
    reg32(ch + 0x00u) = reinterpret_cast<uint32_t>(&g_pio2_dma_word);
    reg32(ch + 0x04u) = PIO2_BASE + 0x010u; // PIO2 TXF0
    reg32(ch + 0x08u) = 1u;
    // DATA_SIZE=2 (32-bit), no incr, unpaced, EN
    reg32(ch + 0x0Cu) = (0x3Fu << 15) | (2u << 2) | 1u;
    while ((reg32(ch + 0x0Cu) & (1u << 24)) != 0u) {}
}

// SPI0 (PL022) 16-bit internal loopback self-test
static bool spi0_loopback_test() {
    reg32(SPI0_BASE + 0x00u) = 0x000Fu; // SSPCR0: 16-bit Motorola SPI
    reg32(SPI0_BASE + 0x10u) = 4u;      // SSPCPSR: prescaler = 4
    reg32(SPI0_BASE + 0x04u) = (1u << 1) | (1u << 0); // SSE | LBM (loopback)
    static const uint16_t kPat[4] = { 0xA55Au, 0x1337u, 0xCAFEu, 0xBEEFu };
    for (int i = 0; i < 4; ++i) {
        reg32(SPI0_BASE + 0x08u) = kPat[i];
        while ((reg32(SPI0_BASE + 0x0Cu) & (1u << 2)) == 0u) {} // SSPSR.RNE
        uint16_t rx = static_cast<uint16_t>(reg32(SPI0_BASE + 0x08u) & 0xFFFFu);
        if (rx != kPat[i]) return false;
    }
    return true;
}

// I2C0 (DesignWare) master fast-mode (400 kHz) configuration & readback check
static bool i2c0_init_verify() {
    reg32(I2C0_BASE + 0x6Cu) = 0u;      // IC_ENABLE = 0
    reg32(I2C0_BASE + 0x00u) = (1u << 6) | (1u << 5) | (2u << 1) | 1u; // SLAVE_DISABLE | RESTART | FAST | MASTER
    reg32(I2C0_BASE + 0x04u) = 0x48u;   // IC_TAR = 0x48 (TMP102/ADS1115 addr)
    reg32(I2C0_BASE + 0x1Cu) = 150u;    // IC_FS_SCL_HCNT
    reg32(I2C0_BASE + 0x20u) = 225u;    // IC_FS_SCL_LCNT
    reg32(I2C0_BASE + 0x6Cu) = 1u;      // IC_ENABLE = 1
    return (reg32(I2C0_BASE + 0x04u) & 0x7Fu) == 0x48u && (reg32(I2C0_BASE + 0x6Cu) & 1u) == 1u;
}

// Configure a PIO block SM0 to emit a repeating 32-bit pattern on a given GPIO pin
static void pio_init_pattern_sm0(uint32_t pio_base, uint32_t pin, uint32_t clkdiv_int, uint32_t init_pat) {
    // 0: PULL NOBLOCK (0x8080)
    // 1: MOV X, OSR   (0xA027)
    // 2: OUT PINS, 1  (0x6001)
    // 3: JMP !OSRE, 2 (0x00E2)
    reg16(pio_base + 0x048u) = 0x8080u;
    reg16(pio_base + 0x04Cu) = 0xA027u;
    reg16(pio_base + 0x050u) = 0x6001u;
    reg16(pio_base + 0x054u) = 0x00E2u;

    reg32(pio_base + 0x0DCu) = (1u << 26) | (1u << 20) | (pin << 5) | pin; // SET_COUNT=1, OUT_COUNT=1, bases=pin
    reg32(pio_base + 0x0D8u) = 0xE081u;                 // SET PINDIRS, 1
    reg32(pio_base + 0x0CCu) = (3u << 12);              // WRAP_TOP=3, WRAP_BOTTOM=0
    reg32(pio_base + 0x0C8u) = (clkdiv_int << 16);      // CLKDIV
    reg32(pio_base + 0x010u) = init_pat;                // TXF0 initial pattern
    reg32(pio_base + 0x000u) = 1u;                      // CTRL.SM0_ENABLE = 1
}

static float adc_read_mv(uint32_t ch) {
    reg32(ADC_BASE + 0x00u) = ((ch & 7u) << 12) | 1u;
    reg32(ADC_BASE + 0x00u) = ((ch & 7u) << 12) | (1u << 2) | 1u;
    while ((reg32(ADC_BASE + 0x00u) & (1u << 8)) == 0u) {}
    return static_cast<float>(reg32(ADC_BASE + 0x04u) & 0x0FFFu) * (3300.0f / 4095.0f);
}

int main() {
    // 1. RESETS: unreset all 29 RP2350 peripherals
    reg32(RESETS_BASE + 0x3000u + 0x00u) = 0x1FFFFFFFu;
    while ((reg32(RESETS_BASE + 0x08u) & 0x1FFFFFFFu) != 0x1FFFFFFFu) {}

    // 2. XOSC (12 MHz) + PLL_SYS (150 MHz) + PLL_USB (48 MHz) + CLOCKS
    reg32(XOSC_BASE + 0x00u) = 0x00FABAA0u;
    while ((reg32(XOSC_BASE + 0x04u) & (1u << 31)) == 0u) {}

    reg32(PLL_SYS_BASE + 0x00u) = 1u;
    reg32(PLL_SYS_BASE + 0x08u) = 125u; // 12 * 125 / (5 * 2) = 150 MHz
    reg32(PLL_SYS_BASE + 0x04u) = 0u;
    reg32(PLL_SYS_BASE + 0x0Cu) = (5u << 16) | (2u << 12);
    while ((reg32(PLL_SYS_BASE + 0x00u) & (1u << 31)) == 0u) {}

    reg32(PLL_USB_BASE + 0x00u) = 1u;
    reg32(PLL_USB_BASE + 0x08u) = 100u; // 12 * 100 / (5 * 5) = 48 MHz
    reg32(PLL_USB_BASE + 0x04u) = 0u;
    reg32(PLL_USB_BASE + 0x0Cu) = (5u << 16) | (5u << 12);
    while ((reg32(PLL_USB_BASE + 0x00u) & (1u << 31)) == 0u) {}

    reg32(CLOCKS_BASE + 0x40u) = 0x00010000u; // CLK_SYS_DIV = 1.0
    reg32(CLOCKS_BASE + 0x3Cu) = 1u;          // CLK_SYS -> PLL_SYS (150 MHz)

    // 3. ROSC hardware entropy seed
    uint32_t entropy = 0u;
    for (int i = 0; i < 16; ++i) {
        entropy = (entropy << 1) | (reg32(ROSC_BASE + 0x1Cu) & 1u);
    }

    // 4. DWT CYCCNT + SysTick (1 kHz @ 150 MHz)
    reg32(DEMCR) |= (1u << 24); // TRCENA
    reg32(DWT_CYCCNT) = 0u;
    reg32(DWT_CTRL) |= 1u;      // CYCCNTENA
    reg32(SYST_RVR) = 150000u - 1u;
    reg32(SYST_CVR) = 0u;
    reg32(SYST_CSR) = 7u;

    // 5. UART0 (PL011)
    reg32(UART0_BASE + 0x24u) = 81u;
    reg32(UART0_BASE + 0x28u) = 24u;
    reg32(UART0_BASE + 0x2Cu) = (3u << 5) | (1u << 4);
    reg32(UART0_BASE + 0x30u) = (1u << 9) | (1u << 8) | 1u;

    // 6. IO_BANK0 + PADS_BANK0 + SIO pin muxing
    // GP0 -> PWM0_A (4), GP1 -> PIO2 (8), GP2 -> PIO0 (6), GP3 -> PIO1 (7), GP25 -> SIO (5)
    reg32(IO_BANK0_BASE + 0u * 8u + 4u) = 4u;
    reg32(IO_BANK0_BASE + 1u * 8u + 4u) = 8u;
    reg32(IO_BANK0_BASE + 2u * 8u + 4u) = 6u;
    reg32(IO_BANK0_BASE + 3u * 8u + 4u) = 7u;
    reg32(IO_BANK0_BASE + 25u * 8u + 4u) = 5u;
    static constexpr uint32_t kPins[] = {0u, 1u, 2u, 3u, 25u};
    for (uint32_t pin : kPins) {
        reg32(PADS_BASE + 4u + pin * 4u) = (2u << 4) | (1u << 0); // 8mA drive + fast slew
    }
    reg32(SIO_BASE + 0x38u) = (1u << 25); // GP25 OE_SET
    reg32(SIO_BASE + 0x20u) = (1u << 25); // GP25 OFF

    // 7. Hardware PWM0_A (10 kHz on GP0 -> Rail 1)
    reg32(PWM_BASE + 0x04u) = (15u << 4); // 150 MHz / 15 = 10 MHz
    reg32(PWM_BASE + 0x10u) = 999u;       // TOP = 999 -> 10 kHz
    reg32(PWM_BASE + 0x0Cu) = 500u;       // 50% start
    reg32(PWM_BASE + 0x00u) = 1u;         // EN

    // 8. ALL THREE PIO BLOCKS RUNNING SIMULTANEOUSLY:
    //    PIO0 SM0 (GP2): 50% duty sync clock (0x0000FFFF @ 1 MHz)
    //    PIO1 SM0 (GP3): 25% duty fault/gate strobe (0x000000FF @ 1 MHz)
    //    PIO2 SM0 (GP1): 32-step hardware PWM for Rail 2 (updated via DMA CH1!)
    pio_init_pattern_sm0(PIO0_BASE, 2u, 150u, 0x0000FFFFu);
    pio_init_pattern_sm0(PIO1_BASE, 3u, 150u, 0x000000FFu);
    pio_init_pattern_sm0(PIO2_BASE, 1u, 150u, 0x0000FFFFu);

    // 9. ADC + SPI0 + I2C0 self-tests
    reg32(ADC_BASE + 0x00u) = 1u;
    bool spi_ok = spi0_loopback_test();
    bool i2c_ok = i2c0_init_verify();
    uint32_t temp_mv = static_cast<uint32_t>(adc_read_mv(4u));

    // 10. WATCHDOG armed (5 ms timeout, kicked every 250 us tick)
    reg32(WATCHDOG_BASE + 0x04u) = 10000u; // LOAD
    reg32(WATCHDOG_BASE + 0x00u) = (1u << 30); // ENABLE

    // 11. TIMER1 ALARM0 (IRQ 4 @ 4 kHz)
    reg32(TIMER1_BASE + 0x40u) = 1u;
    reg32(NVIC_ISER0) = (1u << 4);
    reg32(TIMER1_BASE + 0x10u) = reg32(TIMER1_BASE + 0x28u) + 250u;

    uart_puts("RP2350 FULL-SILICON BOOT OK | PLL_SYS=150MHz PLL_USB=48MHz SPI0=");
    uart_puts(spi_ok ? "PASS" : "FAIL");
    uart_puts(" I2C0=");
    uart_puts(i2c_ok ? "PASS" : "FAIL");
    uart_puts(" ROSC_SEED=");
    uart_put_hex(entropy);
    uart_puts(" TEMP_MV=");
    uart_put_u32(temp_mv);
    uart_puts("\n");

    // Dual-rail FPv5-FPU PID state
    float integ1 = 50.0f, prev_e1 = 0.0f; // Rail 1 (PWM0_A, 0..100%)
    float integ2 = 18.0f, prev_e2 = 0.0f; // Rail 2 (PIO2 + DMA CH1, 0..32 steps)
    uint32_t last_tick = 0u;
    uint32_t dma_ok_cnt = 0u;
    uint32_t max_cyc = 0u;
    float r1_sq_err = 0.0f;
    uint32_t r1_samples = 0u;

    while (1) {
        __asm__ volatile ("cpsid i");
        if (g_ctrl_ticks == last_tick) {
            __asm__ volatile ("dsb; wfi; isb");
        }
        __asm__ volatile ("cpsie i; isb");
        uint32_t t = g_ctrl_ticks;
        if (t == last_tick) continue;
        last_tick = t;

        uint32_t cyc0 = reg32(DWT_CYCCNT);

        // Kick WATCHDOG every 250 us tick (proves real-time liveness)
        reg32(WATCHDOG_BASE + 0x04u) = 10000u;

        // Read both live SPICE analog rails via RP2350 ADC CH0 & CH1
        float v1 = adc_read_mv(0u);
        float v2 = adc_read_mv(1u);

        // Dual opposite-direction setpoints at t = 10 ms (tick 40):
        //   Rail 1 (PWM0_A):        1400 mV -> 2250 mV
        //   Rail 2 (PIO2 + DMA1):   1850 mV -> 1150 mV
        float sp1 = (t < 40u) ? 1400.0f : 2250.0f;
        float sp2 = (t < 40u) ? 1850.0f : 1150.0f;

        // Rail 1 PID (Hardware PWM0_A)
        float e1 = sp1 - v1;
        integ1 += e1 * 0.022f;
        if (integ1 < 0.0f) integ1 = 0.0f;
        if (integ1 > 100.0f) integ1 = 100.0f;
        float u1 = integ1 + e1 * 0.045f + (e1 - prev_e1) * 0.004f;
        prev_e1 = e1;
        if (u1 < 0.0f) u1 = 0.0f;
        if (u1 > 100.0f) u1 = 100.0f;
        uint32_t cc1 = static_cast<uint32_t>(u1 * 10.0f + 0.5f);
        if (cc1 > 1000u) cc1 = 1000u;
        reg32(PWM_BASE + 0x0Cu) = cc1;

        // Rail 2 PI (PIO2 SM0 fed via Hardware DMA CH1!)
        float e2 = sp2 - v2;
        integ2 += e2 * 0.008f;
        if (integ2 < 0.0f) integ2 = 0.0f;
        if (integ2 > 32.0f) integ2 = 32.0f;
        float u2 = integ2 + e2 * 0.014f + (e2 - prev_e2) * 0.001f;
        prev_e2 = e2;
        if (u2 < 0.0f) u2 = 0.0f;
        if (u2 > 32.0f) u2 = 32.0f;
        uint32_t steps2 = static_cast<uint32_t>(u2 + 0.5f);
        if (steps2 > 32u) steps2 = 32u;
        uint32_t pat2 = (steps2 == 0u) ? 0u : (steps2 >= 32u ? 0xFFFFFFFFu : ((1u << steps2) - 1u));
        if ((reg32(PIO2_BASE + 0x004u) & (1u << 16)) == 0u) {
            dma_ch1_push_pio2(pat2);
        }

        // SIO GP25 LED tracks Rail 1 > 1.80 V
        if (v1 >= 1800.0f) reg32(SIO_BASE + 0x18u) = (1u << 25);
        else               reg32(SIO_BASE + 0x20u) = (1u << 25);

        // Track settled RMS error using FPv5 VSQRT
        if (t >= 60u) {
            r1_sq_err += e1 * e1;
            r1_samples++;
        }

        uint32_t loop_cyc = reg32(DWT_CYCCNT) - cyc0;
        if (loop_cyc > max_cyc) max_cyc = loop_cyc;

        // Every 20 ticks (5 ms): snapshot telemetry via DMA CH0 + WATCHDOG SCRATCH0..3 + UART0
        if ((t % 20u) == 0u) {
            uint32_t t0_us = reg32(TIMER0_BASE + 0x28u);
            g_telem_src.magic = 0x52503235u;
            g_telem_src.tick = t;
            g_telem_src.timer0_us = t0_us;
            g_telem_src.rail1_mv = static_cast<uint32_t>(v1 + 0.5f);
            g_telem_src.rail2_mv = static_cast<uint32_t>(v2 + 0.5f);
            g_telem_src.loop_cycles = loop_cyc;
            g_telem_src.systick_ms = g_systick_ms;
            g_telem_src.checksum = g_telem_src.magic ^ t ^ g_telem_src.rail1_mv ^ g_telem_src.rail2_mv;
            dma_ch0_copy_telemetry();
            if (g_telem_dma_dst.magic == 0x52503235u &&
                g_telem_dma_dst.checksum == g_telem_src.checksum) {
                dma_ok_cnt++;
            }
            // Persist live state in WATCHDOG SCRATCH0..3
            reg32(WATCHDOG_BASE + 0x0Cu) = g_telem_dma_dst.rail1_mv;
            reg32(WATCHDOG_BASE + 0x10u) = g_telem_dma_dst.rail2_mv;
            reg32(WATCHDOG_BASE + 0x14u) = dma_ok_cnt;
            reg32(WATCHDOG_BASE + 0x18u) = max_cyc;

            uint32_t rms_mv = (r1_samples > 0u)
                ? static_cast<uint32_t>(fpu_sqrt(r1_sq_err / static_cast<float>(r1_samples)) + 0.5f)
                : 0u;
            uart_puts("TELEM t=");
            uart_put_u32(t);
            uart_puts(" t0_us=");
            uart_put_u32(t0_us);
            uart_puts(" systick_ms=");
            uart_put_u32(g_systick_ms);
            uart_puts(" r1_mv=");
            uart_put_u32(g_telem_dma_dst.rail1_mv);
            uart_puts(" r2_mv=");
            uart_put_u32(g_telem_dma_dst.rail2_mv);
            uart_puts(" dma_ok=");
            uart_put_u32(dma_ok_cnt);
            uart_puts(" cyc=");
            uart_put_u32(loop_cyc);
            uart_puts(" rms_mv=");
            uart_put_u32(rms_mv);
            uart_puts("\n");
        }
    }
}

extern "C" void Reset_Handler(void) {
    reg32(SCB_CPACR) |= (0xFu << 20); // Enable Cortex-M33 FPv5 FPU
    __asm__ volatile ("dsb; isb");

    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0u;

    for (InitFn *fn = __init_array_start; fn < __init_array_end; ++fn) (*fn)();
    main();
    while (1) {}
}
