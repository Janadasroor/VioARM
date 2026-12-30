/* Bare-metal Cortex-M0+ Raspberry Pi Pico (RP2040) SPICE co-simulation firmware.
 *
 * Exercises:
 *   - RESETS atomic CLR (+0x3000) for IO_BANK0, PADS_BANK0, PLL_SYS, PWM, ADC
 *   - XOSC (12 MHz) -> PLL_SYS (125 MHz) -> CLOCKS CLK_SYS_CTRL
 *   - SIO GP25 (onboard LED, co-sim PB9) threshold indicator (> 1.65 V)
 *   - PWM Slice 0 CH A on GP0 (co-sim PA0): 20 kHz hardware PWM (TOP=6249 @ 125 MHz)
 *   - ADC CH0 (GP26, co-sim vioarm_adc0): 12-bit SAR polled from TIMER_IRQ_0 (100 us)
 *   - Closed-loop: GP0 PWM duty tracks vioarm_adc0 / 3.3 V; GP25 LED lights above 1.65 V
 */

#include <stdint.h>

extern uint32_t _estack;

/* RP2040 peripheral base addresses */
#define CLOCKS_BASE       0x40008000u
#define RESETS_BASE       0x4000C000u
#define IO_BANK0_BASE     0x40014000u
#define PADS_BANK0_BASE   0x4001C000u
#define XOSC_BASE         0x40024000u
#define PLL_SYS_BASE      0x40028000u
#define ADC_BASE          0x4004C000u
#define PWM_BASE          0x40050000u
#define TIMER_BASE        0x40054000u
#define SIO_BASE          0xD0000000u
#define NVIC_ISER         (*(volatile uint32_t *)0xE000E100u)

#define ATOMIC_CLR        0x3000u

#define REG32(addr)       (*(volatile uint32_t *)(addr))

/* RESETS */
#define RESETS_RESET_CLR  REG32(RESETS_BASE + ATOMIC_CLR + 0x00u)
#define RESETS_DONE       REG32(RESETS_BASE + 0x08u)

/* XOSC */
#define XOSC_CTRL         REG32(XOSC_BASE + 0x00u)
#define XOSC_STATUS       REG32(XOSC_BASE + 0x04u)

/* PLL_SYS */
#define PLL_SYS_CS        REG32(PLL_SYS_BASE + 0x00u)
#define PLL_SYS_PWR       REG32(PLL_SYS_BASE + 0x04u)
#define PLL_SYS_FBDIV     REG32(PLL_SYS_BASE + 0x08u)
#define PLL_SYS_PRIM      REG32(PLL_SYS_BASE + 0x0Cu)

/* CLOCKS */
#define CLK_SYS_CTRL      REG32(CLOCKS_BASE + 0x3Cu)
#define CLK_SYS_SELECTED  REG32(CLOCKS_BASE + 0x44u)

/* IO_BANK0 & PADS_BANK0 */
#define GPIO_CTRL(n)      REG32(IO_BANK0_BASE + (n) * 8u + 4u)
#define PAD_GPIO(n)       REG32(PADS_BANK0_BASE + 0x04u + (n) * 4u)

/* SIO */
#define SIO_GPIO_OUT_SET  REG32(SIO_BASE + 0x14u)
#define SIO_GPIO_OUT_CLR  REG32(SIO_BASE + 0x18u)
#define SIO_GPIO_OE_SET   REG32(SIO_BASE + 0x24u)

/* PWM Slice 0 */
#define PWM_CH0_CSR       REG32(PWM_BASE + 0x00u)
#define PWM_CH0_DIV       REG32(PWM_BASE + 0x04u)
#define PWM_CH0_CC        REG32(PWM_BASE + 0x0Cu)
#define PWM_CH0_TOP       REG32(PWM_BASE + 0x10u)

/* ADC */
#define ADC_CS            REG32(ADC_BASE + 0x00u)
#define ADC_RESULT        REG32(ADC_BASE + 0x04u)

/* TIMER */
#define TIMER_ALARM0      REG32(TIMER_BASE + 0x10u)
#define TIMER_RAWL        REG32(TIMER_BASE + 0x28u)
#define TIMER_INTR        REG32(TIMER_BASE + 0x34u)
#define TIMER_INTE        REG32(TIMER_BASE + 0x38u)

#define PWM_TOP_VAL       6249u /* 125 MHz / 6250 = 20 kHz */

void Reset_Handler(void);
void Default_Handler(void) { while (1) { __asm volatile("wfi"); } }

void Timer0_IRQHandler(void) {
    /* Acknowledge ALARM0 and re-arm 100 us later */
    TIMER_INTR = 1u;
    TIMER_ALARM0 = TIMER_RAWL + 100u;

    /* Trigger single ADC conversion on CH0 (GP26 / vioarm_adc0) */
    ADC_CS = (0u << 12) | (1u << 2) | 1u; /* AINSEL=0, START_ONCE, EN */
    while ((ADC_CS & (1u << 8)) == 0u) {}
    uint32_t sample = ADC_RESULT & 0x0FFFu;

    /* Map 12-bit ADC sample [0..4095] to PWM0_CC [0..6249] */
    uint32_t cc = (sample * (PWM_TOP_VAL + 1u)) >> 12;
    if (cc > PWM_TOP_VAL) {
        cc = PWM_TOP_VAL;
    }
    PWM_CH0_CC = cc;

    /* Drive Pico onboard LED GP25 (PB9) high when ADC0 > 1.65 V (code 2048) */
    if (sample >= 2048u) {
        SIO_GPIO_OUT_SET = (1u << 25);
    } else {
        SIO_GPIO_OUT_CLR = (1u << 25);
    }
}

__attribute__((section(".isr_vector"), used))
void (*const g_pfnVectors[])(void) = {
    (void (*)(void))(&_estack),
    Reset_Handler,
    Default_Handler, /* NMI */
    Default_Handler, /* HardFault */
    0, 0, 0, 0, 0, 0, 0,
    Default_Handler, /* SVCall */
    0, 0,
    Default_Handler, /* PendSV */
    Default_Handler, /* SysTick */
    Timer0_IRQHandler, /* IRQ 0: TIMER_IRQ_0 */
};

void Reset_Handler(void) {
    /* 1. Release IO_BANK0 (5), PADS_BANK0 (8), PLL_SYS (12), PWM (14), ADC (0) */
    uint32_t mask = (1u << 0) | (1u << 5) | (1u << 8) | (1u << 12) | (1u << 14);
    RESETS_RESET_CLR = mask;
    while ((RESETS_DONE & mask) != mask) {}

    /* 2. Enable 12 MHz XOSC */
    XOSC_CTRL = 0x00FAB000u;
    while ((XOSC_STATUS & (1u << 31)) == 0u) {}

    /* 3. Bring up PLL_SYS to 125 MHz: 12 MHz * 125 / (6 * 2) = 125 MHz */
    PLL_SYS_CS = 1u;
    PLL_SYS_FBDIV = 125u;
    PLL_SYS_PRIM = (6u << 16) | (2u << 12);
    PLL_SYS_PWR = 0u;
    while ((PLL_SYS_CS & (1u << 31)) == 0u) {}

    /* 4. Switch CLK_SYS to PLL_SYS */
    CLK_SYS_CTRL = 1u;
    while ((CLK_SYS_SELECTED & 2u) == 0u) {}

    /* 5. Configure GP0 -> PWM0A (FUNCSEL=4), GP25 -> SIO LED (FUNCSEL=5), GP26 -> ADC0 */
    GPIO_CTRL(0) = 4u;
    GPIO_CTRL(25) = 5u;
    SIO_GPIO_OE_SET = (1u << 25);
    SIO_GPIO_OUT_CLR = (1u << 25);
    GPIO_CTRL(26) = 31u; /* NULL */
    PAD_GPIO(26) = 0u;   /* IE=0, OD=0 -> Analog */

    /* 6. Enable ADC */
    ADC_CS = 1u;
    while ((ADC_CS & (1u << 8)) == 0u) {}

    /* 7. Configure PWM Slice 0: 20 kHz, initial 25% duty */
    PWM_CH0_DIV = 0x10u; /* 1.0 */
    PWM_CH0_TOP = PWM_TOP_VAL;
    PWM_CH0_CC = PWM_TOP_VAL / 4u;
    PWM_CH0_CSR = 1u; /* EN */

    /* 8. Arm TIMER ALARM0 every 100 us + enable NVIC IRQ 0 */
    TIMER_INTE = 1u;
    TIMER_ALARM0 = TIMER_RAWL + 50u;
    NVIC_ISER = 1u;
    __asm volatile("cpsie i");

    while (1) {
        __asm volatile("wfi");
    }
}
