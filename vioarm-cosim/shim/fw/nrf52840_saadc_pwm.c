/* Bare-metal Cortex-M4F Nordic nRF52840 SPICE co-simulation firmware.
 *
 * Exercises:
 *   - CLOCK HFXO start (64 MHz)
 *   - TIMER0 100 us periodic IRQ (IRQ 8) with SHORTS COMPARE0_CLEAR + WFI
 *   - SAADC EasyDMA 12-bit sampling on AIN0 (vioarm_adc0) into SRAM
 *   - PWM0 EasyDMA 20 kHz hardware PWM on P0.00 (co-sim PA0, COUNTERTOP=800 @ 16 MHz)
 *   - LED outputs P0.13 (Nano 33 BLE / DK LED = PA13) and P1.15 (Feather LED = PC15)
 */

#include <stdint.h>

extern uint32_t _estack;

#define REG32(addr)        (*(volatile uint32_t *)(addr))

#define CLOCK_BASE         0x40000000u
#define SAADC_BASE         0x40007000u
#define TIMER0_BASE        0x40008000u
#define PWM0_BASE          0x4001C000u
#define P0_BASE            0x50000000u
#define P1_BASE            0x50000300u
#define NVIC_ISER0         REG32(0xE000E100u)

#define PWM_TOP_VAL        800u /* 16 MHz / 800 = 20 kHz */

static volatile int16_t saadc_buf[2];
static volatile uint16_t pwm_seq[2];

void Reset_Handler(void);
void Default_Handler(void) { while (1) { __asm volatile("wfi"); } }

void Timer0_IRQHandler(void) {
    /* Clear EVENTS_COMPARE[0] */
    REG32(TIMER0_BASE + 0x140u) = 0u;

    /* Trigger one SAADC EasyDMA sample on AIN0 -> saadc_buf[0] */
    REG32(SAADC_BASE + 0x104u) = 0u; /* EVENTS_END = 0 */
    REG32(SAADC_BASE + 0x62Cu) = (uint32_t)(uintptr_t)&saadc_buf[0];
    REG32(SAADC_BASE + 0x630u) = 1u;
    REG32(SAADC_BASE + 0x000u) = 1u; /* TASKS_START */
    REG32(SAADC_BASE + 0x004u) = 1u; /* TASKS_SAMPLE */

    /* Read previous/latest EasyDMA sample (non-negative 12-bit) */
    int16_t raw = saadc_buf[0];
    uint32_t sample = (raw > 0) ? (uint32_t)raw : 0u;
    if (sample > 4095u) {
        sample = 4095u;
    }

    /* Map 12-bit sample [0..4095] to PWM0 compare [0..800] and reload via EasyDMA */
    uint32_t cmp = (sample * PWM_TOP_VAL) >> 12;
    if (cmp > PWM_TOP_VAL) {
        cmp = PWM_TOP_VAL;
    }
    pwm_seq[0] = (uint16_t)cmp;
    REG32(PWM0_BASE + 0x520u) = (uint32_t)(uintptr_t)&pwm_seq[0];
    REG32(PWM0_BASE + 0x524u) = 1u;
    REG32(PWM0_BASE + 0x008u) = 1u; /* TASKS_SEQSTART[0] */

    /* Drive P0.13 (PA13) and P1.15 (PC15) LEDs high when AIN0 > 1.65 V (code 2048) */
    if (sample >= 2048u) {
        REG32(P0_BASE + 0x508u) = (1u << 13);
        REG32(P1_BASE + 0x508u) = (1u << 15);
    } else {
        REG32(P0_BASE + 0x50Cu) = (1u << 13);
        REG32(P1_BASE + 0x50Cu) = (1u << 15);
    }
}

__attribute__((section(".isr_vector"), used))
void (*const g_pfnVectors[])(void) = {
    (void (*)(void))(&_estack),
    Reset_Handler,
    Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
    0, 0, 0, 0,
    Default_Handler, Default_Handler, 0, Default_Handler, Default_Handler,
    /* External IRQs 0..8 */
    Default_Handler, /* 0: CLOCK_POWER */
    Default_Handler, /* 1: RADIO */
    Default_Handler, /* 2: UART0 */
    Default_Handler, /* 3: SPI0/TWI0 */
    Default_Handler, /* 4: SPI1/TWI1 */
    Default_Handler, /* 5: NFCT */
    Default_Handler, /* 6: GPIOTE */
    Default_Handler, /* 7: SAADC */
    Timer0_IRQHandler, /* 8: TIMER0 */
};

void Reset_Handler(void) {
    /* 1. Start 64 MHz HFXO */
    REG32(CLOCK_BASE + 0x000u) = 1u;
    while (REG32(CLOCK_BASE + 0x100u) == 0u) {}

    /* 2. Configure LEDs P0.13 (PA13) & P1.15 (PC15) as outputs, initially low */
    REG32(P0_BASE + 0x518u) = (1u << 13);
    REG32(P0_BASE + 0x50Cu) = (1u << 13);
    REG32(P1_BASE + 0x518u) = (1u << 15);
    REG32(P1_BASE + 0x50Cu) = (1u << 15);

    /* 3. Enable SAADC (12-bit, CH0 -> AIN0) */
    REG32(SAADC_BASE + 0x500u) = 1u;
    REG32(SAADC_BASE + 0x5F0u) = 2u; /* 12-bit */
    REG32(SAADC_BASE + 0x510u) = 1u; /* CH0.PSELP = AIN0 */

    /* 4. Configure PWM0 on P0.00 (PA0): 20 kHz, initial 25% duty */
    pwm_seq[0] = PWM_TOP_VAL / 4u;
    REG32(PWM0_BASE + 0x560u) = 0u; /* PSEL.OUT[0] = P0.00 */
    REG32(PWM0_BASE + 0x508u) = PWM_TOP_VAL;
    REG32(PWM0_BASE + 0x50Cu) = 0u; /* 16 MHz */
    REG32(PWM0_BASE + 0x510u) = 0u; /* Common mode */
    REG32(PWM0_BASE + 0x520u) = (uint32_t)(uintptr_t)&pwm_seq[0];
    REG32(PWM0_BASE + 0x524u) = 1u;
    REG32(PWM0_BASE + 0x500u) = 1u; /* ENABLE */
    REG32(PWM0_BASE + 0x008u) = 1u; /* TASKS_SEQSTART[0] */

    /* 5. Configure TIMER0: 32-bit, 1 MHz (PRESCALER=4), CC[0]=100 us, SHORT COMPARE0_CLEAR */
    REG32(TIMER0_BASE + 0x508u) = 3u;
    REG32(TIMER0_BASE + 0x510u) = 4u;
    REG32(TIMER0_BASE + 0x540u) = 100u;
    REG32(TIMER0_BASE + 0x200u) = 1u;        /* SHORTS: COMPARE0_CLEAR */
    REG32(TIMER0_BASE + 0x304u) = (1u << 16); /* INTENSET: COMPARE0 */
    NVIC_ISER0 = (1u << 8);                   /* Enable IRQ 8 (TIMER0) */
    REG32(TIMER0_BASE + 0x000u) = 1u;        /* TASKS_START */
    __asm volatile("cpsie i");

    while (1) {
        __asm volatile("wfi");
    }
}
