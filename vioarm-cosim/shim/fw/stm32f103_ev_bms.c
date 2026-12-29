/* stm32f103_ev_bms.c — 72 MHz STM32F103 EV 4-Cell Active-Balancing BMS Firmware
 * Linked at CubeIDE standard FLASH ORIGIN = 0x0800_0000 (.hex).
 *
 * Hardware Peripherals Exercised:
 *   - RCC HSE (8 MHz) -> PLL x9 = 72 MHz SYSCLK + 2 Flash Wait States
 *   - Hardware TIM2 (IRQ 28) @ 20 kHz (50 us) periodic BMS cell/bus scan
 *   - Hardware EXTI0 (IRQ 6, PA0) rising-edge hardware short-circuit comparator trip
 *   - Hardware ADC1 CH0..CH4 polling inside TIM2 scan (4 cell taps + scaled Vbus)
 *   - Hardware DAC1 (vioarm_dac0) live SoC telemetry output (0..3.3 V <-> 0..100% SoC)
 *   - Low-power WFI idle loop
 *
 * GPIOA Pinout:
 *   PA0 = SC_COMP_IN  (input, EXTI0 rising-edge short-circuit comparator trip)
 *   PA1 = PRE_EN      (output, precharge VSWITCH enable)
 *   PA2 = MAIN_EN     (output, main IRFZ44N contactor gate-driver enable)
 *   PA3 = BLEED1      (output, Cell 1 IRLZ44N bleed FET gate)
 *   PA4 = BLEED2      (output, Cell 2 IRLZ44N bleed FET gate)
 *   PA5 = BLEED3      (output, Cell 3 IRLZ44N bleed FET gate)
 *   PA6 = BLEED4      (output, Cell 4 IRLZ44N bleed FET gate)
 *   PA7 = FAULT_LED   (output, latched short-circuit fault indicator)
 *
 * Analog Channels (VioARM viospice_jit):
 *   ADC1 CH0 (vioarm_adc0) = V_cell1 / 2.0
 *   ADC1 CH1 (vioarm_adc1) = V_cell2 / 2.0
 *   ADC1 CH2 (vioarm_adc2) = V_cell3 / 2.0
 *   ADC1 CH3 (vioarm_adc3) = V_cell4 / 2.0
 *   ADC1 CH4 (vioarm_adc4) = V_bus   / 6.0
 *   DAC1     (vioarm_dac0) = Pack SoC telemetry (0..3.3 V)
 */

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* Flash & RCC */
#define FLASH_ACR    REG32(0x40022000UL)
#define RCC_CR       REG32(0x40021000UL)
#define RCC_CFGR     REG32(0x40021004UL)
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* GPIOA (0x40010800) */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_ODR    REG32(0x4001080CUL)

/* EXTI (0x40010400) */
#define EXTI_IMR     REG32(0x40010400UL)
#define EXTI_RTSR    REG32(0x40010408UL)
#define EXTI_PR      REG32(0x40010414UL)

/* TIM2 (0x40000000) */
#define TIM2_CR1     REG32(0x40000000UL)
#define TIM2_DIER    REG32(0x4000000CUL)
#define TIM2_SR      REG32(0x40000010UL)
#define TIM2_EGR     REG32(0x40000014UL)
#define TIM2_PSC     REG32(0x40000028UL)
#define TIM2_ARR     REG32(0x4000002CUL)

/* ADC1 (0x40012400) */
#define ADC1_SR      REG32(0x40012400UL)
#define ADC1_CR2     REG32(0x40012408UL)
#define ADC1_SQR3    REG32(0x40012434UL)
#define ADC1_DR      REG32(0x4001244CUL)

/* DAC (0x40007400) */
#define DAC_CR       REG32(0x40007400UL)
#define DAC_DHR12R1  REG32(0x40007408UL)

/* NVIC */
#define NVIC_IPR_BASE  ((volatile uint8_t *)0xE000E400UL)
#define NVIC_ISER0   REG32(0xE000E100UL)

/* Pin bit masks on GPIOA */
#define PIN_PRE_EN    (1UL << 1)
#define PIN_MAIN_EN   (1UL << 2)
#define PIN_BLEED1    (1UL << 3)
#define PIN_BLEED2    (1UL << 4)
#define PIN_BLEED3    (1UL << 5)
#define PIN_BLEED4    (1UL << 6)
#define PIN_FAULT_LED (1UL << 7)

/* BMS states */
#define BMS_PRECHARGE 0U
#define BMS_RUN       1U
#define BMS_FAULT     2U

/* Cell imbalance bleed threshold: 100 mV at 1:2 divider -> 0.05 V -> ~62 LSB */
#define BLEED_DELTA_COUNTS 62U
/* Li-Ion SoC linear mapping on 1:2 divider: 3.0 V -> 1.50 V (1861), 4.2 V -> 2.10 V (2606) */
#define SOC_VMIN_COUNTS 1861U
#define SOC_SPAN_COUNTS 745U

extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

void Reset_Handler(void);
void Default_Handler(void);
void EXTI0_IRQHandler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_bms_state = BMS_PRECHARGE;
static volatile uint32_t g_scan_count = 0U;
static volatile uint32_t g_fault_latched = 0U;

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
    /* External IRQs 0..28 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)EXTI0_IRQHandler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28: TIM2 periodic BMS scan */
};

void Default_Handler(void) {
    for (;;) {
        __asm__ volatile("wfi");
    }
}

static void SystemClock_Config_72MHz(void) {
    FLASH_ACR = (1UL << 4) | 2UL; /* PRFTBE + 2 wait states */
    RCC_CR |= (1UL << 16);        /* HSEON (8 MHz) */
    while ((RCC_CR & (1UL << 17)) == 0UL) {}
    /* PLLSRC=HSE, PLLMUL=x9 (72 MHz), ADCPRE=/6 (12 MHz), PPRE1=/2 (36 MHz) */
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);        /* PLLON */
    while ((RCC_CR & (1UL << 25)) == 0UL) {}
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL; /* SW = PLL */
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {}
}

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FU;
    ADC1_CR2  = (1UL << 22) | 1UL; /* SWSTART | ADON */
    while ((ADC1_SR & (1UL << 1)) == 0UL) {} /* EOC */
    return ADC1_DR & 0x0FFFU;
}

/* Highest-priority hardware short-circuit protection trip (EXTI0, IRQ 6) */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C pending flag */
    g_fault_latched = 1U;
    g_bms_state = BMS_FAULT;
    /* Immediately open precharge, main contactor, and all bleed FETs; assert FAULT_LED */
    GPIOA_ODR = PIN_FAULT_LED;
}

/* Periodic BMS monitoring & balancing scan (TIM2, IRQ 28 @ 20 kHz / 50 us) */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_scan_count++;

    if (g_fault_latched) {
        GPIOA_ODR = PIN_FAULT_LED;
        return;
    }

    /* Sample 4 cell voltages (1:2 divider) and DC bus voltage (1:6 divider) */
    uint32_t c[4];
    c[0] = adc1_read_ch(0U);
    c[1] = adc1_read_ch(1U);
    c[2] = adc1_read_ch(2U);
    c[3] = adc1_read_ch(3U);
    uint32_t vbus_div6 = adc1_read_ch(4U);

    /* Pack sum (in 1:2 divider counts) -> convert to 1:6 equivalent by dividing by 3 */
    uint32_t vpack_sum = c[0] + c[1] + c[2] + c[3];
    uint32_t vpack_div6 = vpack_sum / 3U;
    uint32_t vcell_avg = vpack_sum >> 2;

    /* Update DAC1 SoC telemetry (0..4095 <-> 0..100% SoC on 3.0..4.2 V/cell) */
    uint32_t soc_code = 0U;
    if (vcell_avg > SOC_VMIN_COUNTS) {
        uint32_t diff = vcell_avg - SOC_VMIN_COUNTS;
        if (diff >= SOC_SPAN_COUNTS) {
            soc_code = 4095U;
        } else {
            soc_code = (diff * 4095U) / SOC_SPAN_COUNTS;
        }
    }
    DAC_DHR12R1 = soc_code;

    if (g_bms_state == BMS_PRECHARGE) {
        /* Close main contactor once Vbus >= 90% of Vpack and >= 3 scans (150 us) elapsed */
        uint32_t target_div6 = (vpack_div6 * 9U) / 10U;
        if (g_scan_count >= 3U && vpack_div6 > 1000U && vbus_div6 >= target_div6) {
            g_bms_state = BMS_RUN;
            __asm__ volatile("cpsid i" ::: "memory");
            if (!g_fault_latched) GPIOA_ODR = PIN_MAIN_EN;
            __asm__ volatile("cpsie i" ::: "memory");
        } else {
            __asm__ volatile("cpsid i" ::: "memory");
            if (!g_fault_latched) GPIOA_ODR = PIN_PRE_EN;
            __asm__ volatile("cpsie i" ::: "memory");
        }
        return;
    }

    if (g_bms_state == BMS_RUN) {
        /* Find minimum cell voltage for passive/active balancing */
        uint32_t v_min = c[0];
        for (uint32_t i = 1U; i < 4U; i++) {
            if (c[i] < v_min) v_min = c[i];
        }

        uint32_t out = PIN_MAIN_EN;
        for (uint32_t i = 0U; i < 4U; i++) {
            if (c[i] > (v_min + BLEED_DELTA_COUNTS)) {
                out |= (1UL << (3U + i)); /* BLEED1..4 = PA3..PA6 */
            }
        }
        __asm__ volatile("cpsid i" ::: "memory");
        if (!g_fault_latched) {
            GPIOA_ODR = out;
        }
        __asm__ volatile("cpsie i" ::: "memory");
    }
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;

    SystemClock_Config_72MHz();

    /* Enable GPIOA + AFIO + ADC1 on APB2, TIM2 + DAC on APB1 */
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);

    /* PA0 = floating input (EXTI0 SC trip); PA1..PA7 = 50 MHz push-pull outputs */
    GPIOA_CRL = 0x33333334UL;
    /* Begin in precharge immediately on boot */
    GPIOA_ODR = PIN_PRE_EN;

    /* Enable DAC1 (CH1) for live SoC telemetry */
    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = 2048U;

    /* Power on ADC1 */
    ADC1_CR2 = 1UL;

    /* Configure EXTI0 rising-edge hardware short-circuit trip (IRQ 6) */
    EXTI_RTSR = 1UL;
    EXTI_PR   = 1UL;
    EXTI_IMR  = 1UL;

    /* Configure TIM2 @ 20 kHz (50 us scan period): 72 MHz / 72 = 1 MHz, ARR = 49 */
    TIM2_PSC  = 71U;
    TIM2_ARR  = 49U;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U; /* UIE */

    /* Enable EXTI0 (IRQ 6) and TIM2 (IRQ 28) in NVIC */
    NVIC_IPR_BASE[6] = 0x00U;  /* EXTI0 highest priority */
    NVIC_IPR_BASE[28] = 0x40U; /* TIM2 lower priority */
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1   = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
