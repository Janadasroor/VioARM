
#include <stdint.h>

extern uint32_t _estack;
void Reset_Handler(void);
void TIMER0_IRQHandler(void);
void Default_Handler(void) { while (1) {} }

__attribute__((section(".isr_vector"), used))
const uint32_t vectors[48] = {
    [0]      = (uint32_t)&_estack,
    [1]      = (uint32_t)Reset_Handler,
    [2]      = (uint32_t)Default_Handler,
    [3]      = (uint32_t)Default_Handler,
    [16 + 8] = (uint32_t)TIMER0_IRQHandler, // IRQ 8 = TIMER0
};

#define REG32(a) (*(volatile uint32_t *)(a))

#define CLOCK_BASE  0x40000000u
#define SAADC_BASE  0x40007000u
#define TIMER0_BASE 0x40008000u
#define PWM0_BASE   0x4001C000u
#define NVIC_ISER0  0xE000E100u
#define SCB_CPACR   0xE000ED88u

static volatile uint32_t g_ticks = 0;
static volatile int16_t  g_adc_dma[2];
static volatile uint16_t g_pwm_seq[2];

void TIMER0_IRQHandler(void) {
    REG32(TIMER0_BASE + 0x140) = 0u; // EVENTS_COMPARE[0] = 0
    g_ticks++;
}

int main(void) {
    // Enable FPU
    REG32(SCB_CPACR) |= (0xFu << 20);
    __asm__ volatile ("dsb; isb");

    // Start HFCLK
    REG32(CLOCK_BASE + 0x000) = 1u;

    // Configure PWM0 CH0 on P0.13 (co-sim PA13), 16 MHz / 800 = 20 kHz
    g_pwm_seq[0] = 400u; // 50% initial
    REG32(PWM0_BASE + 0x560) = 13u;   // PSEL.OUT[0] = P0.13
    REG32(PWM0_BASE + 0x504) = 0u;    // MODE = Up
    REG32(PWM0_BASE + 0x508) = 800u;  // COUNTERTOP = 800
    REG32(PWM0_BASE + 0x50C) = 0u;    // PRESCALER = DIV_1 (16 MHz)
    REG32(PWM0_BASE + 0x510) = 0u;    // DECODER = Common
    REG32(PWM0_BASE + 0x520) = (uint32_t)g_pwm_seq;
    REG32(PWM0_BASE + 0x524) = 1u;
    REG32(PWM0_BASE + 0x500) = 1u;    // ENABLE
    REG32(PWM0_BASE + 0x008) = 1u;    // TASKS_SEQSTART[0]

    // Configure SAADC CH0 = AIN0, 12-bit EasyDMA
    REG32(SAADC_BASE + 0x500) = 1u;
    REG32(SAADC_BASE + 0x510) = 1u;   // PSELP = AIN0
    REG32(SAADC_BASE + 0x5F0) = 2u;   // 12-bit

    // Configure TIMER0 @ 100 us (10 kHz) with COMPARE0_CLEAR short + IRQ 8
    REG32(TIMER0_BASE + 0x508) = 3u;     // 32-bit
    REG32(TIMER0_BASE + 0x510) = 4u;     // 1 MHz
    REG32(TIMER0_BASE + 0x540) = 100u;   // 100 us
    REG32(TIMER0_BASE + 0x200) = 1u;     // COMPARE0_CLEAR
    REG32(TIMER0_BASE + 0x304) = (1u << 16);
    REG32(NVIC_ISER0) = (1u << 8);
    REG32(TIMER0_BASE + 0x000) = 1u;     // TASKS_START

    float integ = 400.0f;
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

        // Trigger SAADC EasyDMA single sample
        REG32(SAADC_BASE + 0x62C) = (uint32_t)g_adc_dma;
        REG32(SAADC_BASE + 0x630) = 1u;
        REG32(SAADC_BASE + 0x104) = 0u;
        REG32(SAADC_BASE + 0x000) = 1u; // TASKS_START
        REG32(SAADC_BASE + 0x004) = 1u; // TASKS_SAMPLE
        for (volatile int d = 0; d < 8; d++) {}

        float v_meas = ((float)g_adc_dma[0]) * (3.3f / 4095.0f);
        float v_sp   = (t < 50u) ? 1.50f : 2.20f;
        float err    = v_sp - v_meas;
        integ += err * 90.0f;
        if (integ < 0.0f) integ = 0.0f;
        if (integ > 800.0f) integ = 800.0f;
        float u = integ + err * 220.0f;
        if (u < 0.0f) u = 0.0f;
        if (u > 800.0f) u = 800.0f;

        g_pwm_seq[0] = (uint16_t)u;
        REG32(PWM0_BASE + 0x008) = 1u; // Reload PWM0 SEQ[0] via EasyDMA
    }
}

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0u;
    main();
}
