/* Bare-metal C STM32F103 firmware: Closed-Loop 50 Hz Unipolar SPWM H-Bridge Inverter
 *
 * Peripherals used (real STM32F103 silicon addresses, RM0008):
 *   - RCC   @ 0x4002_1000 : enables GPIOA, TIM2, ADC1 clocks
 *   - GPIOA @ 0x4001_0800 : PA1/PA2 (Leg A hi/lo), PA3/PA4 (Leg B hi/lo)
 *   - TIM2  @ 0x4000_0000 : 5 kHz per-leg unipolar SPWM (10 kHz eff differential), IRQ 28
 *   - ADC1  @ 0x4001_2400 : CH0 samples level-shifted differential output voltage @ 5 kHz
 *
 * Build:
 *   arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -O2 -ffreestanding -nostdlib \
 *     -Wall -Wextra -T stm32f103.ld stm32f103_inverter.c -o stm32f103_inverter.elf
 */

#include <stdint.h>

/* ---- STM32F103 Register Maps (RM0008) ---- */
#define REG32(addr) (*(volatile uint32_t *)(addr))

#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_BSRR   REG32(0x40010810UL)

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

#define ADC1_SR      REG32(0x40012400UL)
#define ADC1_CR2     REG32(0x40012408UL)
#define ADC1_SQR3    REG32(0x40012434UL)
#define ADC1_DR      REG32(0x4001244CUL)

#define NVIC_ISER0   REG32(0xE000E100UL)

/* 100-entry 50 Hz sine LUT (5 kHz / 50 Hz = 100 samples/cycle, Q10: +/-1024). */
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
    -602, -549, -493, -436, -377, -316, -255, -192, -128,  -64,
};

void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;

/* Cortex-M3 Vector Table (16 core exceptions + 29 IRQs through TIM2 = IRQ 28). */
__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack,          /*  0: Initial SP */
    (uint32_t)Reset_Handler,     /*  1: Reset */
    (uint32_t)Default_Handler,   /*  2: NMI */
    (uint32_t)Default_Handler,   /*  3: HardFault */
    (uint32_t)Default_Handler,   /*  4: MemManage */
    (uint32_t)Default_Handler,   /*  5: BusFault */
    (uint32_t)Default_Handler,   /*  6: UsageFault */
    0, 0, 0, 0,                  /*  7..10: Reserved */
    (uint32_t)Default_Handler,   /* 11: SVCall */
    (uint32_t)Default_Handler,   /* 12: DebugMon */
    0,                           /* 13: Reserved */
    (uint32_t)Default_Handler,   /* 14: PendSV */
    (uint32_t)Default_Handler,   /* 15: SysTick */
    /* External IRQs 0..27 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,   /* IRQ 28 (Vector 44): TIM2 */
};

void Default_Handler(void) {
    for (;;) {
        __asm__ volatile("wfi");
    }
}

/* Race-free unipolar SPWM gate update on TIM2 Update & Compare 1/2 interrupts. */
void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0;

    if (sr & 1U) {
        /* UIF: set both legs HIGH (PA1=1, PA2=0, PA3=1, PA4=0 -> V_ab = 0 V) */
        GPIOA_BSRR = (1UL << 1) | (1UL << 3) | (1UL << 18) | (1UL << 20);
        /* Trigger ADC1 CH0 conversion synchronized to PWM period start */
        ADC1_CR2 = (1UL << 22) | 1UL;
        return;
    }

    /* Compare event: inspect CNT vs CCR1/CCR2 directly so CCR1 ~= CCR2 never drops an edge. */
    uint32_t cnt = TIM2_CNT;
    if (cnt >= TIM2_CCR1) {
        /* Leg A LOW (PA1=0, PA2=1) */
        GPIOA_BSRR = (1UL << 2) | (1UL << 17);
    }
    if (cnt >= TIM2_CCR2) {
        /* Leg B LOW (PA3=0, PA4=1) */
        GPIOA_BSRR = (1UL << 4) | (1UL << 19);
    }
}

void Reset_Handler(void) {
    /* Copy .data and zero .bss */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }
    for (dst = &_sbss; dst < &_ebss; dst++) {
        *dst = 0;
    }

    /* Enable GPIOA, ADC1, and TIM2 clocks */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);

    /* Configure PA1..PA4 as 50 MHz push-pull outputs */
    GPIOA_CRL = 0x00033330UL;

    /* Configure ADC1 CH0 */
    ADC1_SQR3 = 0;
    ADC1_CR2  = 1UL; /* ADON */

    /* Configure TIM2: PSC=0 (8 MHz), ARR=1599 (5 kHz per leg -> 10 kHz eff unipolar) */
    TIM2_PSC   = 0;
    TIM2_ARR   = 1599;
    TIM2_CCR1  = 800;
    TIM2_CCR2  = 800;
    TIM2_CCMR1 = 0x00006060UL; /* OC1M=PWM1, OC2M=PWM1 */
    TIM2_CCER  = 0x00000011UL; /* CC1E, CC2E */
    TIM2_EGR   = 1UL;          /* UG */
    TIM2_SR    = 0;
    TIM2_DIER  = 7UL;          /* UIE | CC1IE | CC2IE */

    /* Enable TIM2 IRQ 28 in NVIC and start timer */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1UL;          /* CEN */

    /* Synchronous-frame PI amplitude regulator + gentle instantaneous P damping */
    int32_t amp_int = 560 << 14;
    uint32_t idx = 0;

    for (;;) {
        while ((ADC1_SR & 2UL) == 0UL) {
            /* Wait for EOC */
        }

        int32_t s = sin_lut[idx];
        if (++idx >= 100U) {
            idx = 0;
        }

        /* Target: 12.00 Vrms = 16.97 Vpeak -> ~1280 ADC counts around 2048 midscale */
        int32_t adc_ref = 2048 + ((s * 1280) >> 10);
        int32_t adc_val = (int32_t)ADC1_DR;
        int32_t err     = adc_ref - adc_val;

        /* Unbiased synchronous amplitude integration */
        amp_int += (err * s) >> 2;
        if (amp_int < (80 << 14))  amp_int = (80 << 14);
        if (amp_int > (720 << 14)) amp_int = (720 << 14);

        int32_t mod_amp = amp_int >> 14;
        int32_t mod = ((mod_amp * s) >> 10) + (err >> 5);
        if (mod < -720) mod = -720;
        if (mod >  720) mod =  720;

        TIM2_CCR1 = (uint32_t)(800 + mod);
        TIM2_CCR2 = (uint32_t)(800 - mod);
    }
}
