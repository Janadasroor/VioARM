/* stm32f103_oscilloscope.c — Real 72 MHz STM32F103 Hardware Digital Oscilloscope Firmware
 * Linked at CubeIDE standard FLASH ORIGIN = 0x0800_0000 (.hex).
 *
 * Hardware Peripherals Exercised:
 *   - RCC HSE (8 MHz) -> PLL x9 = 72 MHz SYSCLK + 2 Flash Wait States
 *   - Hardware TIM2 (IRQ 28) @ 50 kSa/s sample clock triggering ADC1
 *   - Hardware DMA1 Channel 1 (circular 64-sample ADC1_DR -> SRAM capture buffer)
 *   - Hardware DAC1 (vioarm_dac0) setting 1.80 V analog hardware trigger comparator reference
 *   - Auto-Range Analog Front-End (AFE) Control:
 *       PA0 = AC_COUP_EN  (switches in 100 nF AC coupling cap when |DC offset| is large)
 *       PA1 = ATTEN_10X   (switches in 10:1 resistive input attenuator on high-voltage signals)
 *       PA2 = PGA_G0      (2-bit programmable gain: 00=1x, 01=2x, 10=4x, 11=8x)
 *       PA3 = PGA_G1
 *       PA4 = CAL_OUT     (probe-compensation calibration square wave)
 *       PA5 = TRIG_LED    (latched/pulsed when hardware comparator PB0 fires)
 *       PA6 = CLIP_OVP    (over-voltage / ADC rail-clip alarm)
 *       PB0 = TRIG_IN     (input from external analog hardware trigger comparator)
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

#define CAP_LEN 16U
static volatile uint16_t g_cap_buf[CAP_LEN];
static volatile uint32_t g_tick_count = 0U;
static volatile uint32_t g_cal_state  = 0U;
static volatile uint32_t g_trig_seen  = 0U;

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
    (uint32_t)TIM2_IRQHandler, /* IRQ 28: TIM2 50 kSa/s sample clock */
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

    /* Toggle 2.5 kHz probe-compensation calibration square wave on PA4 (every 10 samples) */
    if ((g_tick_count % 20U) == 0U) {
        g_cal_state ^= 1U;
        GPIOA_BSRR = g_cal_state ? (1UL << 4) : (1UL << 20);
    }

    /* Sample hardware analog trigger comparator output on PB0 */
    if ((GPIOB_IDR & 1UL) != 0UL) {
        g_trig_seen = 1U;
    }

    /* Trigger ADC1 CH0 conversion -> hardware DMA1_CH1 transfers directly to g_cap_buf[] */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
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

    /* PA0..PA6 = 50 MHz push-pull outputs; PB0 = floating input (comparator trigger) */
    GPIOA_CRL = 0x03333333UL;
    GPIOB_CRL = 0x00000004UL;
    GPIOA_ODR = 0U;

    /* Set hardware trigger comparator threshold via DAC1 = 1.85 V (code 2296) once at boot */
    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = 2296U;

    /* Configure DMA1 Channel 1: circular 16-bit ADC1_DR -> g_cap_buf[CAP_LEN], MINC=1 */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_cap_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    /* MSIZE=01 (16b), PSIZE=01 (16b), MINC=1 (bit 7), CIRC=1 (bit 5), EN=1 (bit 0) */
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    /* Enable ADC1 CH0 with DMA */
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* Configure TIM2 @ 50 kSa/s: 72 MHz / 9 = 8 MHz, ARR = 159 -> 50.0 kHz */
    TIM2_PSC  = 8U;
    TIM2_ARR  = 79U;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1U;

    /* Auto-ranging AFE state */
    uint32_t ac_coup  = 0U; /* PA0 */
    uint32_t atten10  = 0U; /* PA1 */
    uint32_t pga_gain = 0U; /* PA3:PA2 -> 0=1x, 1=2x, 2=4x */
    uint32_t clip_ovp = 0U; /* PA6 */
    uint32_t trig_led = 0U; /* PA5 */

    for (;;) {
        /* Wait for DMA1 full-buffer transfer complete (TCIF1 = bit 1) in WFI */
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        /* Analyze the 16-sample DMA capture buffer (320 us window @ 50 kSa/s) */
        uint32_t vmin = 4095U;
        uint32_t vmax = 0U;
        uint32_t sum  = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            uint32_t v = g_cap_buf[i] & 0x0FFFU;
            if (v < vmin) vmin = v;
            if (v > vmax) vmax = v;
            sum += v;
        }
        uint32_t vavg = sum / CAP_LEN;
        uint32_t vpp  = vmax - vmin;

        /* 1. Automatic AC Coupling: engage if DC offset shifts signal > 0.65 V from 1.65 V mid-rail */
        int32_t dc_err = (int32_t)vavg - 2048;
        if (!ac_coup && (dc_err > 800 || dc_err < -800)) {
            ac_coup = 1U;
        }

        /* 2. Automatic PGA + 10:1 Attenuator Ranging + Over-Voltage Clip Detection */
        uint32_t near_rail = (vmax > 3750U || vmin < 350U) ? 1U : 0U;
        if (near_rail) {
            if (pga_gain > 0U) {
                pga_gain--;
                clip_ovp = 0U;
            } else if (!atten10) {
                atten10 = 1U;
                clip_ovp = 0U;
            } else {
                /* Still clipping even at 1x PGA + 10:1 attenuation -> OVP fault! */
                clip_ovp = 1U;
            }
        } else {
            clip_ovp = 0U;
            if (vpp < 1400U) {
                if (atten10 && vpp < 220U) {
                    atten10 = 0U;
                } else if (!atten10 && pga_gain < 2U) {
                    pga_gain++;
                }
            }
        }

        /* 3. Update Hardware Trigger Indicator */
        trig_led = g_trig_seen;
        g_trig_seen = 0U;

        /* Drive AFE relays, PGA gain bits, calibration output, and status LEDs */
        GPIOA_ODR = (ac_coup << 0)
                  | (atten10 << 1)
                  | ((pga_gain & 1U) << 2)
                  | (((pga_gain >> 1) & 1U) << 3)
                  | (g_cal_state << 4)
                  | (trig_led << 5)
                  | (clip_ovp << 6);
    }
}
