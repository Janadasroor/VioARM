/* stm32f103_buck_boost.c — Real 72 MHz STM32F103 Digital Synchronous Buck-Boost SMPS Firmware
 * Linked at CubeIDE standard FLASH ORIGIN = 0x0800_0000 (.hex).
 *
 * Hardware Peripherals Exercised:
 *   - RCC HSE (8 MHz) -> PLL x9 = 72 MHz SYSCLK + 2 Flash Wait States
 *   - Hardware TIM2 (IRQ 28) @ 50.0 kHz PWM carrier (PSC=8, ARR=159 -> 8 MHz / 160)
 *       * True CCR1/CCR2 edge interrupts (UIE | CC1IE | CC2IE)
 *   - Hardware DMA1 Channel 1 (circular 4-sample ADC1_DR -> SRAM capture buffer, zero CPU polling)
 *   - Low-power WFI idle between DMA1 transfer-complete events
 *   - Hardware DAC1 (vioarm_dac0) outputting mode/reference telemetry:
 *       * Buck mode  (MODE=0): 1.20 V (code 1489 = 12.0 V / 10 ref)
 *       * Boost mode (MODE=1): 2.40 V (code 2979 = Boost telemetry indicator)
 *   - GPIO Mapping:
 *       PA0 = GATE_BUCK  (50 kHz PWM in Buck mode, held HIGH in Boost mode)
 *       PA1 = GATE_BOOST (held LOW in Buck mode, 50 kHz PWM in Boost mode)
 *       PA2 = MODE       (0 = Buck mode, 1 = Boost mode)
 *       PA3 = PG         (Power-Good: 1 when V_out within +/-8% of 12.0 V)
 *       PB0 = MODE_COMP  (external Vin comparator: 0 = Vin >= 12 V Buck, 1 = Vin < 12 V Boost)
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

/* GPIOA & GPIOB */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_ODR    REG32(0x4001080CUL)
#define GPIOA_BSRR   REG32(0x40010810UL)
#define GPIOB_CRL    REG32(0x40010C00UL)
#define GPIOB_IDR    REG32(0x40010C08UL)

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

#define CAP_LEN        4U
#define PWM_ARR        159U   /* 72 MHz / 9 / 160 = 50.0 kHz */
#define PWM_PERIOD     160U

/* 6:1 divider on 12.00 V -> 2.000 V -> 2000/3300 * 4095 = 2482 counts */
#define VOUT_REF_CODE  2482
#define PG_LO_CODE     2283   /* 11.04 V (-8%) */
#define PG_HI_CODE     2681   /* 12.96 V (+8%) */

/* DAC1 telemetry codes */
#define DAC_BUCK_CODE  1489U  /* 1.20 V (12.0 V / 10 ref telemetry) */
#define DAC_BOOST_CODE 2979U  /* 2.40 V (Boost mode telemetry) */

/* Buck/Boost duty limits (out of 160 counts) */
#define BUCK_D_MIN     16
#define BUCK_D_MAX     152
#define BUCK_D_INIT    112    /* ~70% for 18 V -> 12 V */

#define BOOST_D_MIN    8
#define BOOST_D_MAX    120
#define BOOST_D_INIT   74     /* ~46% for 7 V -> 12 V */

static volatile uint16_t g_vout_buf[CAP_LEN];
static volatile uint32_t g_mode = 0U; /* 0 = Buck, 1 = Boost */
static volatile uint32_t g_pg   = 0U; /* 1 = Power Good */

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
    (uint32_t)TIM2_IRQHandler, /* IRQ 28: TIM2 50 kHz SMPS PWM */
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
    /* PLLSRC=HSE, PLLMUL=x9 (72 MHz), ADCPRE=/6 (12 MHz), PPRE1=/2 (36 MHz) */
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);        /* PLLON */
    while ((RCC_CR & (1UL << 25)) == 0UL) {}
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL; /* SW = PLL */
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {}
}

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;

    uint32_t status_set = (g_mode ? (1UL << 2) : 0UL) | (g_pg ? (1UL << 3) : 0UL);
    uint32_t status_clr = (g_mode ? 0UL : (1UL << 18)) | (g_pg ? 0UL : (1UL << 19));

    if (sr & 1U) {
        /* UIF: start of 50 kHz PWM period */
        uint32_t ccr1 = TIM2_CCR1;
        uint32_t ccr2 = TIM2_CCR2;
        uint32_t pa0_set = (ccr1 > 0U) ? (1UL << 0) : (1UL << 16);
        uint32_t pa1_set = (ccr2 > 0U) ? (1UL << 1) : (1UL << 17);
        GPIOA_BSRR = pa0_set | pa1_set | status_set | status_clr;

        /* Trigger ADC1 CH0 conversion -> hardware DMA1_CH1 transfers directly to g_vout_buf[] */
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }

    uint32_t cnt = TIM2_CNT;
    uint32_t bsrr = status_set | status_clr;
    if (cnt >= TIM2_CCR1 && TIM2_CCR1 < PWM_PERIOD) {
        bsrr |= (1UL << 16); /* Reset PA0 (Buck switch OFF) */
    }
    if (cnt >= TIM2_CCR2 && TIM2_CCR2 < PWM_PERIOD) {
        bsrr |= (1UL << 17); /* Reset PA1 (Boost switch OFF) */
    }
    GPIOA_BSRR = bsrr;
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;

    SystemClock_Config_72MHz();

    /* Enable DMA1 (AHB), GPIOA + GPIOB + ADC1 (APB2), TIM2 + DAC (APB1) */
    RCC_AHBENR  |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);

    /* PA0..PA3 = 50 MHz push-pull outputs; PB0 = floating input (Vin mode comparator) */
    GPIOA_CRL = 0x00003333UL;
    GPIOB_CRL = 0x00000004UL;
    GPIOA_ODR = 0U;

    /* Enable DAC1 telemetry output (initial: Buck mode = 1.20 V) */
    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = DAC_BUCK_CODE;

    /* Configure DMA1 Channel 1: circular 16-bit ADC1_DR -> g_vout_buf[CAP_LEN], MINC=1 */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_vout_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    /* MSIZE=01 (16b), PSIZE=01 (16b), MINC=1 (bit 7), CIRC=1 (bit 5), EN=1 (bit 0) */
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    /* Enable ADC1 CH0 with DMA */
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* Configure TIM2 @ 50.0 kHz PWM: 72 MHz / 9 = 8 MHz, ARR = 159 */
    TIM2_PSC   = 8U;
    TIM2_ARR   = PWM_ARR;
    TIM2_CCR1  = BUCK_D_INIT;
    TIM2_CCR2  = 0U;
    TIM2_CCMR1 = 0x00006060UL;
    TIM2_CCER  = 0x00000011UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 7UL; /* UIE | CC1IE | CC2IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    /* Closed-loop PI controller state (Q10 fixed-point integrator) */
    int32_t i_acc = (BUCK_D_INIT << 10);
    uint32_t prev_mode = 0U;

    for (;;) {
        /* Sleep in WFI until DMA1 full-buffer transfer complete (TCIF1 = bit 1) */
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        /* Average the 4-sample DMA capture buffer (80 us window @ 50 kSa/s) */
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += (uint32_t)(g_vout_buf[i] & 0x0FFFU);
        }
        int32_t vavg = (int32_t)(sum / CAP_LEN);

        /* Power-Good check: +/-8% around 12.00 V */
        g_pg = (vavg >= PG_LO_CODE && vavg <= PG_HI_CODE) ? 1U : 0U;

        /* Automatic Buck / Boost mode selection from hardware Vin comparator on PB0 */
        uint32_t mode = (GPIOB_IDR & 1UL) ? 1U : 0U;
        g_mode = mode;

        if (mode != prev_mode) {
            prev_mode = mode;
            if (mode == 0U) {
                /* Transition Boost -> Buck */
                i_acc = (BUCK_D_INIT << 10);
                DAC_DHR12R1 = DAC_BUCK_CODE;
            } else {
                /* Transition Buck -> Boost */
                i_acc = (BOOST_D_INIT << 10);
                DAC_DHR12R1 = DAC_BOOST_CODE;
            }
        }

        int32_t err = VOUT_REF_CODE - vavg;

        if (mode == 0U) {
            /* Buck Mode: PA0 = PWM, PA1 = LOW */
            i_acc += err * 3;
            if (i_acc < (BUCK_D_MIN << 10)) i_acc = (BUCK_D_MIN << 10);
            if (i_acc > (BUCK_D_MAX << 10)) i_acc = (BUCK_D_MAX << 10);

            int32_t duty = (i_acc >> 10) + (err >> 6);
            if (duty < BUCK_D_MIN) duty = BUCK_D_MIN;
            if (duty > BUCK_D_MAX) duty = BUCK_D_MAX;

            TIM2_CCR1 = (uint32_t)duty;
            TIM2_CCR2 = 0U;
        } else {
            /* Boost Mode: PA0 = HIGH (100%), PA1 = PWM (conservative gains for RHPZ margin) */
            i_acc += err * 2;
            if (i_acc < (BOOST_D_MIN << 10)) i_acc = (BOOST_D_MIN << 10);
            if (i_acc > (BOOST_D_MAX << 10)) i_acc = (BOOST_D_MAX << 10);

            int32_t duty = (i_acc >> 10) + (err >> 7);
            if (duty < BOOST_D_MIN) duty = BOOST_D_MIN;
            if (duty > BOOST_D_MAX) duty = BOOST_D_MAX;

            TIM2_CCR1 = PWM_PERIOD;
            TIM2_CCR2 = (uint32_t)duty;
        }
    }
}
