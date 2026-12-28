/* stm32f103_common.h — Minimal CubeIDE-style bare-metal CMSIS-like registers & startup
 * for STM32F103 (FLASH ORIGIN = 0x08000000, RAM ORIGIN = 0x20000000).
 */
#ifndef STM32F103_COMMON_H
#define STM32F103_COMMON_H

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* RCC */
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* GPIOA (0x40010800) & GPIOB (0x40010C00) */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_CRH    REG32(0x40010804UL)
#define GPIOA_IDR    REG32(0x40010808UL)
#define GPIOA_ODR    REG32(0x4001080CUL)
#define GPIOA_BSRR   REG32(0x40010810UL)

#define GPIOB_CRL    REG32(0x40010C00UL)
#define GPIOB_CRH    REG32(0x40010C04UL)
#define GPIOB_IDR    REG32(0x40010C08UL)
#define GPIOB_ODR    REG32(0x40010C0CUL)
#define GPIOB_BSRR   REG32(0x40010C10UL)

/* ADC1 (0x40012400) */
#define ADC1_SR      REG32(0x40012400UL)
#define ADC1_CR2     REG32(0x40012408UL)
#define ADC1_SQR3    REG32(0x40012434UL)
#define ADC1_DR      REG32(0x4001244CUL)

/* DAC (0x40007400) */
#define DAC_CR       REG32(0x40007400UL)
#define DAC_DHR12R1  REG32(0x40007408UL)
#define DAC_DHR12R2  REG32(0x40007414UL)

/* SysTick (0xE000E010) */
#define SYST_CSR     REG32(0xE000E010UL)
#define SYST_RVR     REG32(0xE000E014UL)
#define SYST_CVR     REG32(0xE000E018UL)

static inline void adc1_init(void) {
    RCC_APB2ENR |= (1UL << 9);
    ADC1_CR2 = (1UL << 0); /* ADON */
}

static inline uint32_t adc1_read(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | (1UL << 0); /* SWSTART | ADON */
    while ((ADC1_SR & (1UL << 1)) == 0U) {
        /* wait EOC */
    }
    return ADC1_DR & 0x0FFFU;
}

static inline void dac_init_dual(void) {
    RCC_APB1ENR |= (1UL << 29);
    DAC_CR = (1UL << 0) | (1UL << 16); /* EN1 | EN2 */
}

static inline void delay_loops(uint32_t n) {
    for (volatile uint32_t i = 0; i < n; i++) {
        __asm__ volatile("nop");
    }
}

extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

void app_main(void);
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
    app_main();
    while (1) {}
}

#endif
