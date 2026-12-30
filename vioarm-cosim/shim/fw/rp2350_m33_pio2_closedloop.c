#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
void TIMER1_IRQ_0_Handler(void);
void HardFault_Handler(void) { while (1) {} }
void Default_Handler(void) { while (1) {} }

__attribute__((section(".isr_vector"), used))
const uint32_t vectors[48] = {
    [0]      = (uint32_t)&_estack,
    [1]      = (uint32_t)Reset_Handler,
    [2]      = (uint32_t)Default_Handler,
    [3]      = (uint32_t)HardFault_Handler,
    [16 + 4] = (uint32_t)TIMER1_IRQ_0_Handler, // IRQ 4 = TIMER1_IRQ_0
};

#define REG32(a) (*(volatile uint32_t *)(a))
#define REG16(a) (*(volatile uint16_t *)(a))

#define SCB_CPACR     0xE000ED88u
#define NVIC_ISER0    0xE000E100u
#define CLOCKS_BASE   0x40010000u
#define RESETS_BASE   0x40020000u
#define IO_BANK0_BASE 0x40028000u
#define XOSC_BASE     0x40048000u
#define PLL_SYS_BASE  0x40050000u
#define ADC_BASE      0x400A0000u
#define TIMER1_BASE   0x400B8000u
#define PIO2_BASE     0x50400000u
#define SIO_BASE      0xD0000000u

static volatile uint32_t g_ticks = 0;

void TIMER1_IRQ_0_Handler(void) {
    REG32(TIMER1_BASE + 0x3000 + 0x3C) = 1u; // W1C INTR.ALARM_0 (RP2350 offset 0x3C)
    uint32_t now = REG32(TIMER1_BASE + 0x28);
    REG32(TIMER1_BASE + 0x10) = now + 100u;  // 100 us control period (10 kHz)
    g_ticks++;
}

int main(void) {
    // Unreset all 29 RP2350 peripherals and poll RESETS_DONE
    REG32(RESETS_BASE + 0x3000 + 0x00) = 0x1FFFFFFFu;
    while ((REG32(RESETS_BASE + 0x08) & 0x1FFFFFFFu) != 0x1FFFFFFFu) {}

    // Start XOSC (12 MHz) -> PLL_SYS @ 150 MHz (12 * 125 / (5 * 2))
    REG32(XOSC_BASE + 0x00) = 0x00FABAA0u;
    while ((REG32(XOSC_BASE + 0x04) & (1u << 31)) == 0u) {}
    REG32(PLL_SYS_BASE + 0x00) = 1u;
    REG32(PLL_SYS_BASE + 0x08) = 125u;
    REG32(PLL_SYS_BASE + 0x04) = 0u;
    REG32(PLL_SYS_BASE + 0x0C) = (5u << 16) | (2u << 12);
    while ((REG32(PLL_SYS_BASE + 0x00) & (1u << 31)) == 0u) {}
    REG32(CLOCKS_BASE + 0x40) = 0x00010000u; // RP2350 CLK_SYS_DIV = 1.0 (INT[31:16])
    REG32(CLOCKS_BASE + 0x3C) = 1u;          // CLK_SYS_CTRL -> PLL_SYS

    // Route GP0 -> PIO2 (FUNCSEL=8), GP25 (Pico 2 LED) -> SIO (FUNCSEL=5)
    REG32(IO_BANK0_BASE + 0u * 8u + 4u) = 8u;
    REG32(IO_BANK0_BASE + 25u * 8u + 4u) = 5u;
    REG32(SIO_BASE + 0x38) = (1u << 25); // RP2350 GPIO_OE_SET = 0x38
    REG32(SIO_BASE + 0x20) = (1u << 25); // RP2350 GPIO_OUT_CLR = 0x20 (LED off)

    // PIO2 SM0 32-step hardware PWM program on GP0:
    //   0: PULL NOBLOCK (0x8080) -> OSR = TXF0 if non-empty else X
    //   1: MOV X, OSR   (0xA027) -> save pattern in X
    //   2: OUT PINS, 1  (0x6001) -> shift 1 bit onto GP0
    //   3: JMP !OSRE, 2 (0x00E2) -> loop across all 32 bits
    REG16(PIO2_BASE + 0x048) = 0x8080u;
    REG16(PIO2_BASE + 0x04C) = 0xA027u;
    REG16(PIO2_BASE + 0x050) = 0x6001u;
    REG16(PIO2_BASE + 0x054) = 0x00E2u;

    REG32(PIO2_BASE + 0x0DC) = (1u << 26) | (1u << 20); // SET_COUNT=1, OUT_COUNT=1, bases=0
    REG32(PIO2_BASE + 0x0D8) = 0xE081u;                 // SET PINDIRS, 1
    REG32(PIO2_BASE + 0x0CC) = (3u << 12);              // WRAP_TOP=3, WRAP_BOTTOM=0
    REG32(PIO2_BASE + 0x0C8) = (150u << 16);            // CLKDIV=150.0 (150 MHz / 150 = 1 MHz)
    REG32(PIO2_BASE + 0x010) = 0x0000FFFFu;             // 50% initial duty
    REG32(PIO2_BASE + 0x000) = 1u;                      // enable SM0

    // Enable ADC0
    REG32(ADC_BASE + 0x00) = 1u;

    // Arm TIMER1 ALARM0 (IRQ 4) @ 100 us
    REG32(TIMER1_BASE + 0x40) = 1u;         // INTE ALARM0 (RP2350 offset 0x40)
    REG32(NVIC_ISER0) = (1u << 4);          // NVIC IRQ 4 = TIMER1_IRQ_0
    REG32(TIMER1_BASE + 0x10) = REG32(TIMER1_BASE + 0x28) + 100u;

    float integ = 16.0f; // 0..32 duty steps
    uint32_t last_tick = 0;

    while (1) {
        __asm__ volatile ("cpsid i");
        if (g_ticks == last_tick) {
            __asm__ volatile ("dsb; wfi; isb");
        }
        __asm__ volatile ("cpsie i; isb");
        uint32_t t = g_ticks;
        if (t == last_tick) continue;
        last_tick = t;

        // Read closed-loop plant output v_out on ADC CH0 (12-bit: 0..4095 -> 0..3.3V)
        REG32(ADC_BASE + 0x00) = (1u << 2) | 1u; // START_ONCE | EN
        while ((REG32(ADC_BASE + 0x00) & (1u << 8)) == 0u) {}
        float v_meas = ((float)(REG32(ADC_BASE + 0x04) & 0x0FFFu)) * (3.3f / 4095.0f);

        // Cortex-M33 FPv5 hardware-FP PI loop: 1.55 V (t < 5 ms) -> 2.35 V (t >= 5 ms)
        float v_sp = (t < 50u) ? 1.55f : 2.35f;
        float err  = v_sp - v_meas;
        integ += err * 3.8f;
        if (integ < 0.0f) integ = 0.0f;
        if (integ > 32.0f) integ = 32.0f;
        float u_f = integ + err * 9.0f;
        if (u_f < 0.0f) u_f = 0.0f;
        if (u_f > 32.0f) u_f = 32.0f;

        uint32_t u = (uint32_t)(u_f + 0.5f);
        if (u > 32u) u = 32u;
        uint32_t pat = (u == 0u) ? 0u : (u >= 32u ? 0xFFFFFFFFu : ((1u << u) - 1u));
        if ((REG32(PIO2_BASE + 0x004) & (1u << 16)) == 0u) {
            REG32(PIO2_BASE + 0x010) = pat;
        }

        // Drive GP25 onboard LED high when regulated output exceeds 1.90 V
        if (v_meas >= 1.90f) {
            REG32(SIO_BASE + 0x18) = (1u << 25); // RP2350 GPIO_OUT_SET = 0x18
        } else {
            REG32(SIO_BASE + 0x20) = (1u << 25); // RP2350 GPIO_OUT_CLR = 0x20
        }
    }
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0u;
    REG32(SCB_CPACR) |= (0xFu << 20); // Enable Cortex-M33 FPU before entering main()
    __asm__ volatile ("dsb; isb");
    main();
}
