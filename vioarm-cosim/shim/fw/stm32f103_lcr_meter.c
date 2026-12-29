/* stm32f103_lcr_meter.c — 72 MHz STM32F103 Precision LCR / Impedance Meter Firmware
 * Linked at CubeIDE standard FLASH ORIGIN = 0x0800_0000 (.hex).
 *
 * Hardware Peripherals Exercised:
 *   - RCC HSE (8 MHz) -> PLL x9 = 72 MHz SYSCLK + 2 Flash Wait States
 *   - Hardware TIM2 (IRQ 28) @ 100 kSa/s sample clock (PSC=8, ARR=79)
 *   - Hardware DAC1 (vioarm_dac0): 16-sample DDS sine wave excitation
 *       V_exc(t) = 1.65 V + 1.00 Vpk * sin(2*pi*n/16)  ->  f_exc = 6.25 kHz @ 100 kSa/s
 *   - Hardware DMA1 Channel 1 (circular 16-sample ADC1_DR -> SRAM capture buffer)
 *   - Synchronous I/Q (in-phase / quadrature) demodulation in WFI main loop
 *   - Hardware DAC2 (vioarm_dac1): Phase angle telemetry output
 *       V_dac2 = 1.65 V + (phase_deg / 90.0) * 1.15 V
 *       (0.50 V = -90 deg capacitive, 1.65 V = 0 deg resistive, 2.80 V = +90 deg inductive)
 *   - GPIOA Classification Flags:
 *       PA0 = FLAG_RES   (Resistive DUT:  |phase| < 25 deg)
 *       PA1 = FLAG_CAP   (Capacitive DUT: phase <= -25 deg)
 *       PA2 = FLAG_IND   (Inductive DUT:  phase >= +25 deg)
 *       PA3 = SYNC_FRAME (toggles every completed 16-sample I/Q frame)
 *       PA4 = MAG_HIGH   (1 when demodulated amplitude exceeds threshold)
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
#define DAC_DHR12R2  REG32(0x40007414UL)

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

#define CAP_LEN 16U

/* 16-sample Q10 sine table: round(1024 * sin(2*pi*n/16)) */
static const int16_t k_sin_q10[CAP_LEN] = {
       0,   392,   724,   946,  1024,   946,   724,   392,
       0,  -392,  -724,  -946, -1024,  -946,  -724,  -392
};

/* 16-sample 12-bit DAC1 excitation LUT: 2048 + round(1240 * sin(2*pi*n/16)) (~1.65 +/- 1.00 V) */
static const uint16_t k_dac_lut[CAP_LEN] = {
    2048U, 2523U, 2925U, 3194U, 3288U, 3194U, 2925U, 2523U,
    2048U, 1573U, 1171U,  902U,  808U,  902U, 1171U, 1573U
};

static volatile uint16_t g_cap_buf[CAP_LEN];
static volatile uint32_t g_phase_idx = 0U;
static volatile uint32_t g_frame_idx = 0U;
static volatile uint32_t g_sync_state = 0U;

/* Calibration offset (in samples, mod 16) to compensate 1-sample DAC->ADC->DMA pipeline + LPF delay.
 * Adjusted to align pure resistive DUT (Phase 1) near 0 deg on I/Q output. */
#ifndef PHASE_CAL_SAMPLES
#define PHASE_CAL_SAMPLES 2U
#endif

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
    (uint32_t)TIM2_IRQHandler, /* IRQ 28: TIM2 50 kSa/s DDS + ADC trigger */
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

static uint32_t isqrt_u32(uint32_t x) {
    uint32_t res = 0U;
    uint32_t bit = 1UL << 30;
    while (bit > x) bit >>= 2;
    while (bit != 0U) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

/* Fast integer atan2(y, x) returning degrees in [-180, +180]. */
static int32_t iatan2_deg(int32_t y, int32_t x) {
    int32_t ax = (x < 0) ? -x : x;
    int32_t ay = (y < 0) ? -y : y;
    int32_t mn = (ax < ay) ? ax : ay;
    int32_t mx = (ax > ay) ? ax : ay;
    if (mx == 0) return 0;

    /* atan(r) ~= 45*r + 16*r*(1-r) in Q10 (max error < 0.3 deg) */
    int32_t r = (mn * 1024) / mx;
    int32_t ang = (45 * r + ((16 * r * (1024 - r)) >> 10)) >> 10;

    if (ay > ax) ang = 90 - ang;
    if (x < 0)   ang = 180 - ang;
    if (y < 0)   ang = -ang;
    return ang;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;

    uint32_t idx = g_phase_idx;
    /* Update DAC1 (vioarm_dac0) with next sine sample */
    DAC_DHR12R1 = k_dac_lut[idx];

    /* Trigger ADC1 CH0 conversion -> hardware DMA1_CH1 transfers directly to g_cap_buf[] */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;

    /* Snapshot starting phase index when buffer wraps (used for synchronous I/Q lock) */
    g_phase_idx = (idx + 1U) & (CAP_LEN - 1U);
    if (g_phase_idx == 0U) {
        g_frame_idx = 0U;
    }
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

    /* PA0..PA4 = 50 MHz push-pull outputs */
    GPIOA_CRL = 0x00033333UL;
    GPIOA_ODR = 0U;

    /* Enable DAC CH1 (excitation sine) and DAC CH2 (phase telemetry), mid-rail init */
    DAC_CR = (1UL << 0) | (1UL << 16);
    DAC_DHR12R1 = 2048U;
    DAC_DHR12R2 = 2048U;

    /* Configure DMA1 Channel 1: circular 16-bit ADC1_DR -> g_cap_buf[CAP_LEN], MINC=1 */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_cap_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    /* Enable ADC1 CH0 with DMA */
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* Configure TIM2 @ 50 kSa/s (matches VioARM STM32F103 APB1 timer setup) */
    TIM2_PSC  = 8U;
    TIM2_ARR  = 79U;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1U;

    for (;;) {
        /* Sleep in WFI until DMA1 completes a full 16-sample sine cycle (TCIF1 = bit 1) */
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        /* Compute DC average for offset removal */
        int32_t dc_sum = 0;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            dc_sum += (int32_t)(g_cap_buf[i] & 0x0FFFU);
        }
        int32_t dc_avg = dc_sum / (int32_t)CAP_LEN;

        /* Synchronous I/Q demodulation:
         *   I = sum(ac[i] * sin[i - cal])  -> proportional to |H| * cos(phi)
         *   Q = sum(ac[i] * cos[i - cal])  -> proportional to |H| * sin(phi)
         */
        int32_t i_acc = 0;
        int32_t q_acc = 0;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            int32_t ac = (int32_t)(g_cap_buf[i] & 0x0FFFU) - dc_avg;
            uint32_t k = (i - PHASE_CAL_SAMPLES) & (CAP_LEN - 1U);
            int32_t s = k_sin_q10[k];
            int32_t c = k_sin_q10[(k + 4U) & (CAP_LEN - 1U)];
            i_acc += ac * s;
            q_acc += ac * c;
        }

        /* Normalize by N/2 * 1024 = 8 * 1024 = 8192 to get peak amplitude in ADC codes */
        int32_t i_pk = i_acc / 8192;
        int32_t q_pk = q_acc / 8192;

        uint32_t mag_sq = (uint32_t)(i_pk * i_pk + q_pk * q_pk);
        uint32_t mag_code = isqrt_u32(mag_sq);
        int32_t phase_deg = iatan2_deg(q_pk, i_pk);

        /* Clamp phase telemetry to [-90, +90] deg for DAC2 mapping */
        int32_t p_clamp = phase_deg;
        if (p_clamp > 90)  p_clamp = 90;
        if (p_clamp < -90) p_clamp = -90;

        /* Map phase [-90..+90 deg] -> DAC2 [621..3475] (~0.50 V .. 1.65 V .. 2.80 V) */
        int32_t dac2_code = 2048 + (p_clamp * 1427) / 90;
        if (dac2_code < 0)    dac2_code = 0;
        if (dac2_code > 4095) dac2_code = 4095;
        DAC_DHR12R2 = (uint32_t)dac2_code;

        /* Classify DUT impedance type from demodulated phase angle */
        uint32_t f_res = 0U;
        uint32_t f_cap = 0U;
        uint32_t f_ind = 0U;
        if (phase_deg <= -25) {
            f_cap = 1U;
        } else if (phase_deg >= 25) {
            f_ind = 1U;
        } else {
            f_res = 1U;
        }
        uint32_t mag_hi = (mag_code >= 350U) ? 1U : 0U;
        g_sync_state ^= 1U;

        GPIOA_ODR = (f_res << 0)
                  | (f_cap << 1)
                  | (f_ind << 2)
                  | (g_sync_state << 3)
                  | (mag_hi << 4);
    }
}
