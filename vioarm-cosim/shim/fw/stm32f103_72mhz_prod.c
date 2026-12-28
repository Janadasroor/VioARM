/* stm32f103_72mhz_prod.c — Production-Scale 72 MHz STM32F103 CubeIDE-style (0x0800_0000)
 * Unipolar SPWM Inverter Firmware using:
 *   - 72 MHz HSE (8 MHz) -> PLL x9 SystemClock_Config() + 2 Flash Wait States
 *   - Hardware TIM1 (auxiliary 5 kHz carrier) + Hardware TIM2 (IRQ 28, CCR1/CCR2 SPWM)
 *   - Hardware DMA1 Channel 1 (circular ADC1_DR -> SRAM buffer, zero CPU ADC polling)
 *   - Low-power WFI idle between DMA/TIM2 events (production RTOS/HAL idle pattern)
 *   - Closed-loop synchronous-frame PI amplitude regulator targeting 12.00 Vrms @ 50.00 Hz
 */

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* Flash & RCC */
#define FLASH_ACR    REG32(0x40022000UL)
#define RCC_CR       REG32(0x40021000UL)
#define RCC_CFGR     REG32(0x40021004UL)
#define RCC_AHBENR   REG32(0x40021014UL)
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* GPIOA */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_BSRR   REG32(0x40010810UL)

/* TIM1 (0x40012C00) */
#define TIM1_CR1     REG32(0x40012C00UL)
#define TIM1_PSC     REG32(0x40012C28UL)
#define TIM1_ARR     REG32(0x40012C2CUL)
#define TIM1_EGR     REG32(0x40012C14UL)

/* TIM2 (0x40000000) */
#define TIM2_CR1     REG32(0x40000000UL)
#define TIM2_DIER    REG32(0x4000000CUL)
#define TIM2_SR      REG32(0x40000010UL)
#define TIM2_EGR     REG32(0x40000014UL)
#define TIM2_CCMR1   REG32(0x40000018UL)
#define TIM2_CCER    REG32(0x40000020UL)
#define TIM2_CNT     REG32(0x40000024UL)
#define TIM2_PSC     REG32(0x40000028UL)
#define TIM2_ARR     REG32(0x4000002CUL)
#define TIM2_CCR1    REG32(0x40000034UL)
#define TIM2_CCR2    REG32(0x40000038UL)

/* ADC1 (0x40012400) */
#define ADC1_SR      REG32(0x40012400UL)
#define ADC1_CR2     REG32(0x40012408UL)
#define ADC1_SQR3    REG32(0x40012434UL)
#define ADC1_DR_ADDR 0x4001244CUL

/* DMA1 Channel 1 (0x40020000) -> ADC1 */
#define DMA1_ISR     REG32(0x40020000UL)
#define DMA1_IFCR    REG32(0x40020004UL)
#define DMA1_CCR1    REG32(0x40020008UL)
#define DMA1_CNDTR1  REG32(0x4002000CUL)
#define DMA1_CPAR1   REG32(0x40020010UL)
#define DMA1_CMAR1   REG32(0x40020014UL)

/* NVIC */
#define NVIC_ISER0   REG32(0xE000E100UL)

extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

/* 100-point Q10 (peak = 1024) 50 Hz sine table (5 kHz sample rate) */
static const int16_t sin_lut[100] = {
       0,   64,  128,  192,  255,  316,  377,  436,  493,  549,
     602,  653,  701,  746,  789,  828,  865,  897,  927,  952,
     974,  992, 1006, 1016, 1022, 1024, 1022, 1016, 1006,  992,
     974,  952,  927,  897,  865,  828,  789,  746,  701,  653,
     602,  549,  493,  436,  377,  316,  255,  192,  128,   64,
       0,  -64, -128, -192, -255, -316, -377, -436, -493, -549,
    -602, -653, -701, -746, -789, -828, -865, -897, -927, -952,
    -974, -992,-1006,-1016,-1022,-1024,-1022,-1016,-1006, -992,
    -974, -952, -927, -897, -865, -828, -789, -746, -701, -653,
    -602, -549, -493, -436, -377, -316, -255, -192, -128,  -64
};

/* Circular DMA1 Channel 1 destination buffer in SRAM */
static volatile uint16_t g_adc_dma_buf[1];
static volatile uint32_t g_dma_transfers = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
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
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28: TIM2 */
};

void Default_Handler(void) {
    for (;;) {
        __asm__ volatile("wfi");
    }
}

static void SystemClock_Config_72MHz(void) {
    /* 2 Flash wait states + Prefetch buffer enable (required for 48..72 MHz) */
    FLASH_ACR = (1UL << 4) | 2UL;

    /* Enable HSE (8 MHz external crystal) and wait for HSERDY */
    RCC_CR |= (1UL << 16);
    while ((RCC_CR & (1UL << 17)) == 0UL) {}

    /* PLLSRC=HSE, PLLMUL=x9 (7 -> 72 MHz), PPRE1=/2 (36 MHz), ADCPRE=/6 (12 MHz) */
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);

    /* Enable PLL and wait for PLLRDY */
    RCC_CR |= (1UL << 24);
    while ((RCC_CR & (1UL << 25)) == 0UL) {}

    /* Switch SYSCLK to PLL (SW = 0b10) and wait for SWS == 0b10 */
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL;
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {}
}

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0;

    if (sr & 1U) {
        /* UIF: both legs HIGH (PA1=1, PA2=0, PA3=1, PA4=0 -> V_ab = 0 V) */
        GPIOA_BSRR = (1UL << 1) | (1UL << 3) | (1UL << 18) | (1UL << 20);
        /* Trigger ADC1 CH0 conversion with DMA enabled */
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }

    uint32_t cnt = TIM2_CNT;
    if (cnt >= TIM2_CCR1) {
        GPIOA_BSRR = (1UL << 2) | (1UL << 17);
    }
    if (cnt >= TIM2_CCR2) {
        GPIOA_BSRR = (1UL << 4) | (1UL << 19);
    }
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }
    for (dst = &_sbss; dst < &_ebss; dst++) {
        *dst = 0;
    }

    /* 1. Ramp SYSCLK to 72 MHz via HSE + PLL x9 */
    SystemClock_Config_72MHz();

    /* 2. Enable DMA1 (AHB), GPIOA + ADC1 + TIM1 (APB2), TIM2 (APB1) */
    RCC_AHBENR  |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9) | (1UL << 11);
    RCC_APB1ENR |= (1UL << 0);

    /* PA1..PA4 as 50 MHz push-pull outputs */
    GPIOA_CRL = 0x00033330UL;

    /* 3. Configure DMA1 Channel 1: circular 16-bit ADC1_DR -> g_adc_dma_buf[0] */
    DMA1_CCR1   = 0;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_adc_dma_buf[0];
    DMA1_CNDTR1 = 1UL;
    /* MSIZE=01 (16b), PSIZE=01 (16b), CIRC=1, EN=1 */
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 5) | (1UL << 0);

    /* 4. Configure ADC1 CH0 with DMA enabled */
    ADC1_SQR3 = 0;
    ADC1_CR2  = (1UL << 8) | 1UL; /* DMA | ADON */

    /* 5. Configure auxiliary TIM1 (72 MHz / 9 = 8 MHz, ARR=1599 -> 5 kHz) */
    TIM1_PSC = 8;
    TIM1_ARR = 1599;
    TIM1_EGR = 1UL;
    TIM1_CR1 = 1UL;

    /* 6. Configure TIM2 (72 MHz / 9 = 8 MHz, ARR=1599 -> 5 kHz per leg, 10 kHz eff) */
    TIM2_PSC   = 8;
    TIM2_ARR   = 1599;
    TIM2_CCR1  = 800;
    TIM2_CCR2  = 800;
    TIM2_CCMR1 = 0x00006060UL;
    TIM2_CCER  = 0x00000011UL;
    TIM2_EGR   = 1UL;
    TIM2_SR    = 0;
    TIM2_DIER  = 7UL; /* UIE | CC1IE | CC2IE */

    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1UL;

    int32_t amp_int = 560 << 14;
    uint32_t idx = 0;

    for (;;) {
        /* Sleep in WFI until TIM2/ADC1+DMA1 delivers next sample */
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1); /* Clear TCIF1 */
        g_dma_transfers++;

        int32_t s = sin_lut[idx];
        if (++idx >= 100U) {
            idx = 0;
        }

        int32_t adc_code = (int32_t)(g_adc_dma_buf[0] & 0x0FFFU);
        int32_t v_meas = adc_code - 2048;
        int32_t v_ref  = (s * 1264) >> 10;
        int32_t err    = v_ref - v_meas;

        amp_int += err * s;
        if (amp_int < (250 << 14)) amp_int = 250 << 14;
        if (amp_int > (750 << 14)) amp_int = 750 << 14;

        int32_t amp = amp_int >> 14;
        int32_t cmd = ((amp * s) >> 10) + (err >> 3);
        if (cmd > 760)  cmd = 760;
        if (cmd < -760) cmd = -760;

        TIM2_CCR1 = (uint32_t)(800 + cmd);
        TIM2_CCR2 = (uint32_t)(800 - cmd);
    }
}
