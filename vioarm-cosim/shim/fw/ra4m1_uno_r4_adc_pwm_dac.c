/*
 * Bare-metal Renesas RA4M1 (Arduino UNO R4 Minima / WiFi) firmware for live
 * VioMATRIXC SPICE co-simulation:
 *   - 48 MHz HOCO system clock, SysTick 100 us hardware ISR + WFI
 *   - ADC140 14-bit scan on AN000 (vioarm_adc0)
 *   - GPT320 20 kHz hardware PWM on P107 / D6 (GTIOC0A -> co-sim PB7)
 *   - PORT1 P111 / D13 LED_BUILTIN (co-sim PB11) threshold indicator (> 1.65 V)
 *   - DAC12 12-bit analog output on A0 / P014 (vioarm_dac0) echoing AN000
 */

#include <stdint.h>

extern uint32_t _estack;

/* SysTick */
#define SYST_CSR   (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR   (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR   (*(volatile uint32_t *)0xE000E018u)

/* PORT1 (0x4004_0020) */
#define PORT1_PCNTR1 (*(volatile uint32_t *)0x40040020u)
#define PORT1_PCNTR3 (*(volatile uint32_t *)0x40040028u)

/* PFS / PMISC */
#define PMISC_PWPR   (*(volatile uint8_t  *)0x40040D03u)
#define PFS_P107     (*(volatile uint32_t *)0x4004085Cu) /* 0x40040800 + 0x40 + 7*4 */

/* GPT320 (0x4007_8000) */
#define GPT0_GTCR    (*(volatile uint32_t *)0x4007802Cu)
#define GPT0_GTIOR   (*(volatile uint32_t *)0x40078034u)
#define GPT0_GTCCRA  (*(volatile uint32_t *)0x4007804Cu)
#define GPT0_GTPR    (*(volatile uint32_t *)0x40078064u)

/* ADC140 (0x4005_C000) */
#define ADC_ADCSR    (*(volatile uint16_t *)0x4005C000u)
#define ADC_ADANSA0  (*(volatile uint16_t *)0x4005C004u)
#define ADC_ADCER    (*(volatile uint16_t *)0x4005C00Eu)
#define ADC_ADDR0    (*(volatile uint16_t *)0x4005C020u)

/* DAC12 (0x4005_E000) */
#define DAC_DADR0    (*(volatile uint16_t *)0x4005E000u)
#define DAC_DACR     (*(volatile uint8_t  *)0x4005E004u)

static void update_loop(void) {
    /* Trigger 14-bit single scan on AN000 */
    ADC_ADCSR = (1u << 15);
    while (ADC_ADCSR & (1u << 15)) {
    }
    uint32_t sample14 = ADC_ADDR0 & 0x3FFFu;

    /* 20 kHz PWM at 48 MHz: GTPR = 2399 (period = 2400) */
    uint32_t duty = (sample14 * 2400u) >> 14;
    if (duty > 2399u) {
        duty = 2399u;
    }
    GPT0_GTCCRA = duty;

    /* Mirror to 12-bit DAC12 (A0) */
    DAC_DADR0 = (uint16_t)(sample14 >> 2);

    /* Threshold indicator on P111 (Arduino UNO R4 D13 LED_BUILTIN) */
    if (sample14 > 8192u) {
        PORT1_PCNTR3 = (1u << 11);          /* POSR: set P111 HIGH */
    } else {
        PORT1_PCNTR3 = (1u << (16u + 11u)); /* PORR: clear P111 LOW */
    }
}

void SysTick_Handler(void) {
    update_loop();
}

void Reset_Handler(void) {
    /* Configure P111 (D13 LED) as output LOW */
    PORT1_PCNTR1 = (1u << 11);

    /* Unlock PFS and route P107 (D6) to GPT320 GTIOC0A */
    PMISC_PWPR = 0x00u;
    PMISC_PWPR = 0x40u;
    PFS_P107 = (0x03u << 24) | (1u << 16);

    /* Configure GPT320: 20 kHz @ 48 MHz (period = 2400) */
    GPT0_GTPR = 2399u;
    GPT0_GTCCRA = 600u;
    GPT0_GTIOR = (1u << 8); /* OAE = 1 */
    GPT0_GTCR = 1u;         /* CST = 1 */

    /* Configure ADC140: 14-bit right-aligned on AN000 */
    ADC_ADCER = (3u << 1);
    ADC_ADANSA0 = (1u << 0);

    /* Enable DAC12 channel 0 */
    DAC_DADR0 = 0u;
    DAC_DACR = 0x40u; /* DAOE0 = 1 */

    /* Initial update */
    update_loop();

    /* Configure SysTick for 100 us @ 48 MHz (4800 cycles) */
    SYST_RVR = 4799u;
    SYST_CVR = 0u;
    SYST_CSR = 0x07u; /* ENABLE | TICKINT | CLKSOURCE */

    for (;;) {
        __asm__ volatile("wfi");
    }
}

static void Default_Handler(void) {
    for (;;) {
        __asm__ volatile("wfi");
    }
}

__attribute__((section(".isr_vector")))
const uint32_t g_vectors[16] = {
    (uint32_t)&_estack,
    (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, /* NMI */
    (uint32_t)Default_Handler, /* HardFault */
    (uint32_t)Default_Handler, /* MemManage */
    (uint32_t)Default_Handler, /* BusFault */
    (uint32_t)Default_Handler, /* UsageFault */
    0, 0, 0, 0,
    (uint32_t)Default_Handler, /* SVCall */
    (uint32_t)Default_Handler, /* DebugMon */
    0,
    (uint32_t)Default_Handler, /* PendSV */
    (uint32_t)SysTick_Handler, /* SysTick */
};
