/* stm32f103_multich_dac_adc.c — CubeIDE-style 0x08000000 bare-metal C firmware
 *
 * Exercises:
 *   1. Booting from 0x08000000 Intel HEX (via 0x08000000 -> 0x00000000 boot alias)
 *   2. Standard CubeIDE startup copying initialized .data from 0x0800xxxx -> RAM
 *   3. Dual STM32 DAC outputs:
 *        DAC1 (vioarm_dac0) = 2979 / 4095 * 3.30 V = 2.4006 V
 *        DAC2 (vioarm_dac1) = 2048 / 4095 * 3.30 V = 1.6504 V
 *   4. Multi-channel isolated STM32 ADC1 sampling:
 *        CH0 (vioarm_adc0) <- 2:1 divider on DAC1 (~1.20 V -> code ~1489)
 *        CH1 (vioarm_adc1) <- 3:1 divider on DAC2 (~0.55 V -> code ~682)
 *        CH5 (vioarm_adc5) <- external 2.64 V ref (~2.64 V -> code ~3276)
 *   5. GPIOA pass/fail indicators:
 *        PA0 = CH0 in [1400, 1580]
 *        PA1 = CH1 in [620, 750]
 *        PA2 = CH5 in [3150, 3380]
 *        PA3 = PA0 && PA1 && PA2 (all 3 channels verified simultaneously)
 */

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* RCC */
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* GPIOA */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_ODR    REG32(0x4001080CUL)

/* DAC (0x40007400) */
#define DAC_CR       REG32(0x40007400UL)
#define DAC_DHR12R1  REG32(0x40007408UL)
#define DAC_DHR12R2  REG32(0x40007414UL)

/* ADC1 (0x40012400) */
#define ADC1_SR      REG32(0x40012400UL)
#define ADC1_CR2     REG32(0x40012408UL)
#define ADC1_SQR3    REG32(0x40012434UL)
#define ADC1_DR      REG32(0x4001244CUL)

/* Initialized .data globals (copied from 0x0800xxxx flash by Reset_Handler) */
static volatile uint32_t g_dac0_code = 2979U; /* ~2.40 V */
static volatile uint32_t g_dac1_code = 2048U; /* ~1.65 V */

extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

void Reset_Handler(void);
static void Default_Handler(void) { while (1) {} }

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16] = {
    (uint32_t)&_estack,
    (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    0, 0, 0, 0,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    0,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
};

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FU;
    /* Set ADON | SWSTART | EXTTRIG | EXTSEL=111 (SWSTART) */
    ADC1_CR2 = (1UL << 22) | (1UL << 0);
    while ((ADC1_SR & (1UL << 1)) == 0U) {
        /* wait EOC */
    }
    return ADC1_DR & 0x0FFFU;
}

static void main_app(void) {
    /* Enable GPIOA + ADC1 on APB2, DAC on APB1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 29);

    /* PA0..PA3 as push-pull 2 MHz output (MODE=10, CNF=00 -> 0x2 per nibble) */
    GPIOA_CRL = 0x00002222UL;
    GPIOA_ODR = 0U;

    /* Enable DAC CH1 (bit 0) and DAC CH2 (bit 16), load codes from .data */
    DAC_CR = (1UL << 0) | (1UL << 16);
    DAC_DHR12R1 = g_dac0_code;
    DAC_DHR12R2 = g_dac1_code;

    /* Power on ADC1 */
    ADC1_CR2 = (1UL << 0);

    for (;;) {
        uint32_t c0 = adc1_read_ch(0U);
        uint32_t c1 = adc1_read_ch(1U);
        uint32_t c5 = adc1_read_ch(5U);

        uint32_t ok0 = (c0 >= 1400U && c0 <= 1580U) ? 1U : 0U;
        uint32_t ok1 = (c1 >= 620U  && c1 <= 750U)  ? 1U : 0U;
        uint32_t ok5 = (c5 >= 3150U && c5 <= 3380U) ? 1U : 0U;
        uint32_t all = (ok0 & ok1 & ok5);

        GPIOA_ODR = (ok0 << 0) | (ok1 << 1) | (ok5 << 2) | (all << 3);
    }
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0U;
    }
    main_app();
    while (1) {}
}
