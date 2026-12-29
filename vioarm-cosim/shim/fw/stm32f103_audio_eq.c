/* stm32f103_audio_eq.c — Real 72 MHz STM32F103 Digital Audio Equalizer & Soft-Knee Limiter
 * Linked at CubeIDE standard FLASH ORIGIN = 0x0800_0000 (.hex).
 *
 * Hardware Peripherals Exercised:
 *   - RCC HSE (8 MHz) -> PLL x9 = 72 MHz SYSCLK + 2 Flash Wait States
 *   - Hardware TIM2 (IRQ 28) @ 50 kSa/s sample clock triggering ADC1
 *   - Hardware DMA1 Channel 1 (circular ADC1_DR -> SRAM capture buffer)
 *   - Real Q14 fixed-point Direct Form I biquad peaking EQ (f0 = 2 kHz, Q = 1.0, +3.0 dB)
 *   - Real soft-knee dynamic range limiter (envelope follower + smooth gain reduction)
 *   - Hardware DAC1 (vioarm_dac0) outputting processed 12-bit audio centered at 1.65 V (2048)
 *   - Status LEDs:
 *       PA0 = SIG_ACTIVE (high when input audio exceeds noise gate)
 *       PA1 = LIMIT_LED  (high when soft-knee limiter is actively reducing gain)
 *       PA2 = CLIP_LED   (high when input overdrive exceeds hard-clip warning threshold)
 *   - Main loop sleeps in WFI between DMA1_CH1 transfer-complete events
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
#define GPIOA_ODR    REG32(0x4001080CUL)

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

/* DAC (0x40007400) */
#define DAC_CR       REG32(0x40007400UL)
#define DAC_DHR12R1  REG32(0x40007408UL)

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

#define CAP_LEN 1U
static volatile uint16_t g_adc_buf[CAP_LEN];
static volatile uint32_t g_tick_count = 0U;

/* Q14 fixed-point biquad peaking EQ coefficients:
 *   fs = 50 kHz, f0 = 2.0 kHz, Q = 1.0, gain = +3.0 dB
 *   |H(0)| = 1.000 (0.00 dB), |H(2 kHz)| = 1.412 (+3.00 dB)
 */
#define BIQ_B0  ( 17024)
#define BIQ_B1  (-28732)
#define BIQ_B2  ( 12640)
#define BIQ_A1  (-28732)
#define BIQ_A2  ( 13280)

/* Limiter thresholds in signed 12-bit LSB relative to 2048 mid-rail (3.3 V / 4096) */
#define NOISE_GATE_LSB   120   /* ~0.10 Vpk */
#define KNEE_LO_LSB      750   /* ~0.60 Vpk: soft-knee compression begins */
#define KNEE_HI_LSB     1550   /* ~1.25 Vpk: overdrive clip LED threshold */
#define LIMIT_CEIL_LSB  1100   /* ~0.89 Vpk: asymptotic soft-knee output ceiling */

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
    (uint32_t)TIM2_IRQHandler, /* IRQ 28: TIM2 50 kSa/s audio sample clock */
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

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick_count++;
    /* Trigger ADC1 CH0 conversion -> DMA1_CH1 transfers directly to g_adc_buf[] */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

static inline int32_t soft_knee_limit(int32_t y) {
    int32_t sign = (y < 0) ? -1 : 1;
    int32_t mag  = (y < 0) ? -y : y;
    if (mag <= KNEE_LO_LSB) {
        return y;
    }
    /* Smooth 4:1 compression above soft knee, asymptotic ceiling near LIMIT_CEIL_LSB */
    int32_t excess = mag - KNEE_LO_LSB;
    int32_t comp   = KNEE_LO_LSB + (excess >> 2);
    if (comp > LIMIT_CEIL_LSB) {
        comp = LIMIT_CEIL_LSB;
    }
    return (sign < 0) ? -comp : comp;
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;

    SystemClock_Config_72MHz();

    /* Enable DMA1 (AHB), GPIOA + ADC1 (APB2), TIM2 + DAC (APB1) */
    RCC_AHBENR  |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);

    /* PA0..PA2 = 50 MHz push-pull outputs (SIG_ACTIVE, LIMIT_LED, CLIP_LED) */
    GPIOA_CRL = 0x00000333UL;
    GPIOA_ODR = 0U;

    /* Enable DAC1 centered at 1.65 V mid-rail (code 2048) */
    DAC_CR      = (1UL << 0);
    DAC_DHR12R1 = 2048U;

    /* Configure DMA1 Channel 1: circular 16-bit ADC1_DR -> g_adc_buf[CAP_LEN], MINC=1 */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_adc_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    /* Enable ADC1 CH0 with DMA */
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* Configure TIM2 @ 50 kSa/s (matches proj7_stm32_oscilloscope.py calibration) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 79U;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    /* Biquad Direct Form I state */
    int32_t x1 = 0, x2 = 0;
    int32_t y1 = 0, y2 = 0;

    /* Fast-attack / slow-release peak envelope & LED hold counters */
    int32_t  env         = 0;
    uint32_t limit_hold  = 0U;
    uint32_t clip_hold   = 0U;

    for (;;) {
        /* Sleep in WFI until DMA1_CH1 transfer-complete (TCIF1 = bit 1) */
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        int32_t x0 = (int32_t)(g_adc_buf[0] & 0x0FFFU) - 2048;

        /* 1. Real Q14 fixed-point biquad peaking EQ (+3.0 dB @ 2 kHz, fs = 50 kHz) */
        int64_t acc = (int64_t)BIQ_B0 * (int64_t)x0
                    + (int64_t)BIQ_B1 * (int64_t)x1
                    + (int64_t)BIQ_B2 * (int64_t)x2
                    - (int64_t)BIQ_A1 * (int64_t)y1
                    - (int64_t)BIQ_A2 * (int64_t)y2;
        int32_t y_eq = (int32_t)(acc >> 14);

        x2 = x1;
        x1 = x0;
        y2 = y1;
        y1 = y_eq;

        /* 2. Peak envelope follower (fast attack, gentle release) */
        int32_t mag_in = (x0 < 0) ? -x0 : x0;
        int32_t mag_eq = (y_eq < 0) ? -y_eq : y_eq;
        if (mag_eq > env) {
            env = mag_eq;
        } else {
            env -= (env >> 6);
        }

        /* 3. Soft-knee dynamic range limiter */
        int32_t y_lim = soft_knee_limit(y_eq);
        if (mag_eq > KNEE_LO_LSB) {
            limit_hold = 20U;
        } else if (limit_hold > 0U) {
            limit_hold--;
        }
        if (mag_eq > KNEE_HI_LSB || mag_in > KNEE_HI_LSB) {
            clip_hold = 20U;
        } else if (clip_hold > 0U) {
            clip_hold--;
        }

        /* Clamp strictly to 12-bit DAC range [0, 4095] */
        int32_t dac_code = 2048 + y_lim;
        if (dac_code < 0)    dac_code = 0;
        if (dac_code > 4095) dac_code = 4095;
        DAC_DHR12R1 = (uint32_t)dac_code;

        /* 4. Drive status LEDs on PA0..PA2 */
        uint32_t sig_led   = (env > NOISE_GATE_LSB) ? 1U : 0U;
        uint32_t limit_led = (limit_hold > 0U)      ? 1U : 0U;
        uint32_t clip_led  = (clip_hold > 0U)       ? 1U : 0U;
        GPIOA_ODR = (sig_led << 0) | (limit_led << 1) | (clip_led << 2);
    }
}
