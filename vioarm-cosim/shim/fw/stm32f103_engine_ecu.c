/* stm32f103_engine_ecu.c — Real 72 MHz STM32F103 Automotive Ignition & Sequential Fuel Injection ECU
 * Linked at CubeIDE standard FLASH ORIGIN = 0x0800_0000 (.hex).
 *
 * Hardware Peripherals Exercised:
 *   - RCC HSE (8 MHz) -> PLL x9 = 72 MHz SYSCLK + 2 Flash Wait States
 *   - EXTI0 (IRQ 6) mapped to PB0 via AFIO_EXTICR1: 6-1 missing-tooth CKP wheel decoder
 *   - TIM2 (IRQ 28) @ 50 kHz (20 us tick): ignition dwell + peak-and-hold injector PWM scheduler
 *   - DMA1 Channel 1 (circular 16-sample ADC1_DR -> SRAM buffer) alternating CH0 (MAP) & CH1 (TPS)
 *   - Main loop sleeps in WFI waiting for DMA1 TCIF1
 *
 * Pinout:
 *   PA0 (IN)  : Conditioned CKP missing-tooth wheel signal (from 12V wheel + 2N2222 -> EXTI0)
 *   PB0 (OUT) : IGN_CH1  (Cylinder 1 ignition coil VDMOS gate)
 *   PB1 (OUT) : IGN_CH2  (Cylinder 2 sequential ignition coil indicator / bank B)
 *   PB2 (OUT) : INJ_DRV  (Peak-and-hold fuel injector VDMOS gate)
 *   PB3 (OUT) : CKP_SYNC (HIGH once missing-tooth sync gap is locked)
 *   PB4 (OUT) : HIGH_LD  (HIGH when DMA-captured MAP/TPS indicates high load / WOT)
 *   PB5 (OUT) : WFI_HB   (Toggles on each completed DMA1 WFI wakeup frame)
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

/* AFIO & EXTI */
#define AFIO_EXTICR1 REG32(0x40010008UL)
#define EXTI_IMR     REG32(0x40010400UL)
#define EXTI_RTSR    REG32(0x40010408UL)
#define EXTI_PR      REG32(0x40010414UL)

/* GPIOA & GPIOB */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOB_CRL    REG32(0x40010C00UL)
#define GPIOB_ODR    REG32(0x40010C0CUL)
#define GPIOB_BSRR   REG32(0x40010C10UL)

/* TIM2 (0x40000000) */
#define TIM2_CR1     REG32(0x40000000UL)
#define TIM2_DIER    REG32(0x4000000CUL)
#define TIM2_SR      REG32(0x40000010UL)
#define TIM2_EGR     REG32(0x40000014UL)
#define TIM2_PSC     REG32(0x40000028UL)
#define TIM2_ARR     REG32(0x4000002CUL)

/* ADC1 (0x40012400) */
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
void EXTI0_IRQHandler(void);
void TIM2_IRQHandler(void);

#define CAP_LEN 8U
static volatile uint16_t g_adc_buf[CAP_LEN];

static volatile uint32_t g_tick_count   = 0U;
static volatile uint32_t g_last_tooth   = 0U;
static volatile uint32_t g_tooth_period = 10U;  /* nominal 200 us = 10 x 20 us ticks */
static volatile uint32_t g_tooth_seen   = 0U;
static volatile uint32_t g_tooth_idx    = 0U;
static volatile uint32_t g_synced       = 0U;
static volatile uint32_t g_high_load    = 0U;
static volatile uint32_t g_hb_state     = 0U;

/* Actuator countdown timers in 20 us TIM2 ticks */
static volatile uint32_t g_ign1_ticks   = 0U;
static volatile uint32_t g_ign2_ticks   = 0U;
static volatile uint32_t g_inj_elapsed  = 0U;
static volatile uint32_t g_inj_total    = 0U;
static volatile uint32_t g_inj_active   = 0U;
static volatile uint32_t g_inj_cmd_len  = 22U;  /* 440 us default (idle) */
static volatile uint32_t g_adc_ch       = 0U;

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
    (uint32_t)Default_Handler,   /* IRQ 0  */
    (uint32_t)Default_Handler,   /* IRQ 1  */
    (uint32_t)Default_Handler,   /* IRQ 2  */
    (uint32_t)Default_Handler,   /* IRQ 3  */
    (uint32_t)Default_Handler,   /* IRQ 4  */
    (uint32_t)Default_Handler,   /* IRQ 5  */
    (uint32_t)EXTI0_IRQHandler,  /* IRQ 6: EXTI0 CKP missing-tooth wheel */
    (uint32_t)Default_Handler,   /* IRQ 7  */
    (uint32_t)Default_Handler,   /* IRQ 8  */
    (uint32_t)Default_Handler,   /* IRQ 9  */
    (uint32_t)Default_Handler,   /* IRQ 10 */
    (uint32_t)Default_Handler,   /* IRQ 11 */
    (uint32_t)Default_Handler,   /* IRQ 12 */
    (uint32_t)Default_Handler,   /* IRQ 13 */
    (uint32_t)Default_Handler,   /* IRQ 14 */
    (uint32_t)Default_Handler,   /* IRQ 15 */
    (uint32_t)Default_Handler,   /* IRQ 16 */
    (uint32_t)Default_Handler,   /* IRQ 17 */
    (uint32_t)Default_Handler,   /* IRQ 18 */
    (uint32_t)Default_Handler,   /* IRQ 19 */
    (uint32_t)Default_Handler,   /* IRQ 20 */
    (uint32_t)Default_Handler,   /* IRQ 21 */
    (uint32_t)Default_Handler,   /* IRQ 22 */
    (uint32_t)Default_Handler,   /* IRQ 23 */
    (uint32_t)Default_Handler,   /* IRQ 24 */
    (uint32_t)Default_Handler,   /* IRQ 25 */
    (uint32_t)Default_Handler,   /* IRQ 26 */
    (uint32_t)Default_Handler,   /* IRQ 27 */
    (uint32_t)TIM2_IRQHandler,   /* IRQ 28: TIM2 dwell & injector scheduler */
};

void Default_Handler(void) {
    for (;;) {
        __asm__ volatile("wfi");
    }
}

static void SystemClock_Config_72MHz(void) {
    FLASH_ACR = (1UL << 4) | 2UL; /* PRFTBE + 2 wait states */
    RCC_CR |= (1UL << 16);        /* HSEON */
    while ((RCC_CR & (1UL << 17)) == 0UL) {}
    /* PLLSRC=HSE, PLLMUL=x9 (72 MHz), ADCPRE=/6, PPRE1=/2 */
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);        /* PLLON */
    while ((RCC_CR & (1UL << 25)) == 0UL) {}
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL; /* SW = PLL */
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {}
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* Clear pending bit (W1C) */

    uint32_t now = g_tick_count;
    if (g_tooth_seen == 0U) {
        g_tooth_seen = 1U;
        g_last_tooth = now;
        return;
    }

    uint32_t dt = now - g_last_tooth;
    g_last_tooth = now;

    /* Missing-tooth gap detection: gap >= 1.5x nominal tooth period */
    if (dt >= ((g_tooth_period * 3U) / 2U) && dt >= 12U) {
        g_synced    = 1U;
        g_tooth_idx = 0U;

        /* Trigger Cylinder 1 ignition dwell (340 us = 17 ticks) & peak-and-hold injection */
        g_ign1_ticks  = 17U;
        g_inj_active  = 1U;
        g_inj_elapsed = 0U;
        g_inj_total   = g_inj_cmd_len;
        GPIOB_BSRR = (1UL << 0) | (1UL << 2) | (1UL << 3);
    } else {
        /* Update tracked tooth period with light IIR filter */
        if (dt >= 4U && dt <= 25U) {
            g_tooth_period = (g_tooth_period * 3U + dt) / 4U;
        }
        g_tooth_idx++;
        if (g_synced && g_tooth_idx == 2U) {
            /* Sequential Bank B / Cylinder 2 ignition dwell (340 us = 17 ticks) */
            g_ign2_ticks = 17U;
            GPIOB_BSRR = (1UL << 1);
        }
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick_count++;

    /* Cylinder 1 ignition dwell countdown -> release fires 40 V Zener spark clamp */
    if (g_ign1_ticks > 0U) {
        g_ign1_ticks--;
        if (g_ign1_ticks == 0U) {
            GPIOB_BSRR = (1UL << 16); /* PB0 LOW */
        }
    }

    /* Cylinder 2 sequential ignition dwell countdown */
    if (g_ign2_ticks > 0U) {
        g_ign2_ticks--;
        if (g_ign2_ticks == 0U) {
            GPIOB_BSRR = (1UL << 17); /* PB1 LOW */
        }
    }

    /* Peak-and-hold fuel injector scheduler on PB2:
     *   - Peak phase (0 .. 10 ticks = 220 us): continuous HIGH for rapid solenoid pull-in
     *   - Hold phase (11 .. g_inj_total): 50% PWM chop (25 kHz) to reduce hold current
     */
    if (g_inj_active) {
        g_inj_elapsed++;
        if (g_inj_elapsed >= g_inj_total) {
            g_inj_active = 0U;
            GPIOB_BSRR = (1UL << 18); /* PB2 LOW -> 36 V Zener flyback clamp */
        } else if (g_inj_elapsed < 11U) {
            GPIOB_BSRR = (1UL << 2);  /* Peak: solid HIGH */
        } else {
            /* Hold: 50% duty chop */
            GPIOB_BSRR = ((g_inj_elapsed & 1U) == 0U) ? (1UL << 2) : (1UL << 18);
        }
    }

    /* Alternate ADC1 conversion between CH0 (MAP) and CH1 (TPS) via DMA1_CH1 */
    ADC1_SQR3 = g_adc_ch;
    g_adc_ch ^= 1U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;

    SystemClock_Config_72MHz();

    /* Enable DMA1 (AHB), AFIO + GPIOA + GPIOB + ADC1 (APB2), TIM2 (APB1) */
    RCC_AHBENR  |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);

    /* PA0 = floating input (CKP -> EXTI0); PB0..PB5 = 50 MHz push-pull outputs */
    GPIOA_CRL = 0x00000004UL;
    GPIOB_CRL = 0x00333333UL;
    GPIOB_ODR = 0U;

    /* Map EXTI0 -> PA0 via AFIO_EXTICR1 */
    AFIO_EXTICR1 = 0x00000000UL;
    EXTI_RTSR    = 1UL; /* Rising-edge trigger on CKP pulse */
    EXTI_IMR     = 1UL; /* Unmask EXTI0 */

    /* Configure DMA1 Channel 1: circular 16-bit ADC1_DR -> g_adc_buf[CAP_LEN] */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_adc_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    /* Enable ADC1 with DMA */
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* Configure TIM2 @ 50 kHz (20 us tick): 72 MHz / 9 = 8 MHz, ARR = 159 */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 6) | (1UL << 28); /* EXTI0 + TIM2 */
    TIM2_CR1   = 1U;

    for (;;) {
        /* Sleep in WFI until DMA1 Channel 1 completes an 8-sample MAP/TPS frame */
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        /* Average interleaved MAP (even) and TPS (odd) readings */
        uint32_t map_sum = 0U;
        uint32_t tps_sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i += 2U) {
            map_sum += g_adc_buf[i] & 0x0FFFU;
            tps_sum += g_adc_buf[i + 1U] & 0x0FFFU;
        }
        uint32_t map_avg = map_sum / (CAP_LEN / 2U);
        uint32_t tps_avg = tps_sum / (CAP_LEN / 2U);

        /* Load-based fuel enrichment: idle = 22 ticks (440 us), WOT = 34 ticks (680 us) */
        if (map_avg > 2200U || tps_avg > 2400U) {
            g_high_load   = 1U;
            g_inj_cmd_len = 34U;
            GPIOB_BSRR    = (1UL << 4);
        } else {
            g_high_load   = 0U;
            g_inj_cmd_len = 22U;
            GPIOB_BSRR    = (1UL << 20);
        }

        /* Toggle WFI heartbeat (PB5) */
        g_hb_state ^= 1U;
        GPIOB_BSRR = g_hb_state ? (1UL << 5) : (1UL << 21);
    }
}
