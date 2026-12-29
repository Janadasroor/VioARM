/* stm32f103_3ph_bldc.c — Real 72 MHz STM32F103 3-Phase SVPWM BLDC Inverter Firmware
 * Linked at CubeIDE standard FLASH ORIGIN = 0x0800_0000 (.hex).
 *
 * Hardware Peripherals Exercised:
 *   - RCC HSE (8 MHz) -> PLL x9 = 72 MHz SYSCLK + 2 Flash Wait States
 *   - GPIOA (PA0 input, PA1..PA7 outputs):
 *       PA0 = OCP_IN (hardware shunt comparator overcurrent trip -> EXTI0 IRQ 6)
 *       PA1 = AH (Phase A high-side), PA2 = AL (Phase A low-side)
 *       PA3 = BH (Phase B high-side), PA4 = BL (Phase B low-side)
 *       PA5 = CH (Phase C high-side), PA6 = CL (Phase C low-side)
 *       PA7 = FAULT_LED (latched high on EXTI0 overcurrent trip)
 *   - EXTI0 (IRQ 6, vector 22): Rising-edge hardware overcurrent shutdown
 *   - TIM2 (IRQ 28, vector 44): Event-driven 3-phase SVPWM
 *     with firmware dead-time blanking (zero shoot-through guarantee)
 *   - Purely interrupt-driven main loop using WFI
 */

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* Flash & RCC */
#define FLASH_ACR    REG32(0x40022000UL)
#define RCC_CR       REG32(0x40021000UL)
#define RCC_CFGR     REG32(0x40021004UL)
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* AFIO & EXTI */
#define AFIO_EXTICR1 REG32(0x40010008UL)
#define EXTI_IMR     REG32(0x40010400UL)
#define EXTI_RTSR    REG32(0x40010408UL)
#define EXTI_FTSR    REG32(0x4001040CUL)
#define EXTI_PR      REG32(0x40010414UL)

/* GPIOA */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_ODR    REG32(0x4001080CUL)
#define GPIOA_BSRR   REG32(0x40010810UL)

/* TIM2 (0x40000000) */
#define TIM2_CR1     REG32(0x40000000UL)
#define TIM2_DIER    REG32(0x4000000CUL)
#define TIM2_SR      REG32(0x40000010UL)
#define TIM2_EGR     REG32(0x40000014UL)
#define TIM2_CNT     REG32(0x40000024UL)
#define TIM2_PSC     REG32(0x40000028UL)
#define TIM2_ARR     REG32(0x4000002CUL)

/* NVIC */
#define NVIC_ISER0   REG32(0xE000E100UL)
#define NVIC_IPR_B(n) (*(volatile uint8_t *)(0xE000E400UL + (n)))

/* Complementary gate bitmasks on GPIOA (PA0 reserved for EXTI0 OCP_IN) */
#define AH_BIT    (1UL << 1)
#define AL_BIT    (1UL << 2)
#define BH_BIT    (1UL << 3)
#define BL_BIT    (1UL << 4)
#define CH_BIT    (1UL << 5)
#define CL_BIT    (1UL << 6)
#define FAULT_BIT (1UL << 7)

#define PWM_PERIOD_US 100U   /* 10.0 kHz SVPWM carrier */
#define DEADTIME_US     2U   /* 2 us dead-time blanking per transition */
#define NUM_SECTORS    12U   /* 12 carriers / electrical cycle -> 833.33 Hz */

/* 12-entry 3rd-harmonic-injected SVPWM duty table (us out of 100 us, m=0.90).
 * Exact 120-deg balance: Phase B = +4 mod 12, Phase C = +8 mod 12.
 * Formula: round(50 + 40 * (sin(th) + sin(3*th)/6) / 0.866025)
 */
static const uint8_t svpwm_duty_us[NUM_SECTORS] = {
    50U, 81U, 90U, 88U, 90U, 81U,
    50U, 19U, 10U, 12U, 10U, 19U,
};

extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

void Reset_Handler(void);
void Default_Handler(void);
void EXTI0_IRQHandler(void);
void TIM2_IRQHandler(void);

typedef struct {
    uint8_t time_us;
    uint8_t phase_mask; /* bit0=A, bit1=B, bit2=C */
} PwmEvent;

/* State shared with ISRs */
static volatile uint32_t g_fault_latched = 0U;
static volatile uint32_t g_sector        = 0U;
static volatile uint32_t g_cur_phase_hi  = 0U; /* bit0=AH, bit1=BH, bit2=CH */
static volatile uint32_t g_ev_idx        = 0U;
static volatile uint32_t g_ev_count      = 0U;
static volatile uint32_t g_in_deadtime   = 0U;
static volatile uint32_t g_pending_hi    = 0U;
static volatile uint32_t g_cur_time_us   = 0U;
static PwmEvent g_events[4];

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
    /* External IRQs 0..28 */
    (uint32_t)Default_Handler,   /* IRQ 0: WWDG */
    (uint32_t)Default_Handler,   /* IRQ 1: PVD */
    (uint32_t)Default_Handler,   /* IRQ 2: TAMPER */
    (uint32_t)Default_Handler,   /* IRQ 3: RTC */
    (uint32_t)Default_Handler,   /* IRQ 4: FLASH */
    (uint32_t)Default_Handler,   /* IRQ 5: RCC */
    (uint32_t)EXTI0_IRQHandler,  /* IRQ 6: EXTI0 hardware overcurrent trip */
    (uint32_t)Default_Handler,   /* IRQ 7 */
    (uint32_t)Default_Handler,   /* IRQ 8 */
    (uint32_t)Default_Handler,   /* IRQ 9 */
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
    (uint32_t)TIM2_IRQHandler,   /* IRQ 28: TIM2 SVPWM scheduler */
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

/* Convert 3-bit high-side mask (bit0=A, bit1=B, bit2=C) to complementary GPIOA ODR.
 * When a bit is in `blank_mask`, BOTH high-side and low-side of that leg are 0 (dead-time).
 */
static inline void safe_write_gates(uint32_t odr) {
    __asm__ volatile("cpsid i" ::: "memory");
    if (g_fault_latched == 0U) {
        GPIOA_ODR = odr;
    }
    __asm__ volatile("cpsie i" ::: "memory");
}

static uint32_t encode_gates(uint32_t hi_mask, uint32_t blank_mask) {
    uint32_t odr = 0U;
    if ((blank_mask & 1U) == 0U) {
        odr |= (hi_mask & 1U) ? AH_BIT : AL_BIT;
    }
    if ((blank_mask & 2U) == 0U) {
        odr |= (hi_mask & 2U) ? BH_BIT : BL_BIT;
    }
    if ((blank_mask & 4U) == 0U) {
        odr |= (hi_mask & 4U) ? CH_BIT : CL_BIT;
    }
    return odr;
}

static void schedule_next_us(uint32_t dt_us) {
    if (dt_us < 1U) {
        dt_us = 1U;
    }
    TIM2_ARR = dt_us - 1U;
    TIM2_CNT = 0U;
}

/* Build sorted falling-edge events for the next 100 us SVPWM carrier period. */
static void load_next_carrier(void) {
    uint32_t s = g_sector;
    uint8_t da = svpwm_duty_us[s];
    uint8_t db = svpwm_duty_us[(s + 4U) % NUM_SECTORS];
    uint8_t dc = svpwm_duty_us[(s + 8U) % NUM_SECTORS];

    g_sector = (s + 1U) % NUM_SECTORS;

    /* Simple insertion sort of 3 phase turn-off times */
    uint8_t times[3] = { da, db, dc };
    uint8_t bits[3]  = { 1U, 2U, 4U };
    for (uint32_t i = 1U; i < 3U; i++) {
        uint8_t kt = times[i];
        uint8_t kb = bits[i];
        int32_t j = (int32_t)i - 1;
        while (j >= 0 && times[j] > kt) {
            times[j + 1] = times[j];
            bits[j + 1]  = bits[j];
            j--;
        }
        times[j + 1] = kt;
        bits[j + 1]  = kb;
    }

    /* Merge equal compare times into a single event */
    uint32_t cnt = 0U;
    for (uint32_t i = 0U; i < 3U; i++) {
        if (cnt > 0U && g_events[cnt - 1U].time_us == times[i]) {
            g_events[cnt - 1U].phase_mask |= bits[i];
        } else {
            g_events[cnt].time_us = times[i];
            g_events[cnt].phase_mask = bits[i];
            cnt++;
        }
    }

    g_ev_count = cnt;
    g_ev_idx = 0U;
    g_cur_time_us = 0U;
}

/* Transition to `next_hi` with 2 us dead-time blanking on any leg that flips. */
static void transition_with_deadtime(uint32_t next_hi, uint32_t next_event_time_us) {
    uint32_t changing = g_cur_phase_hi ^ next_hi;
    if (changing != 0U) {
        /* Step 1: Turn OFF outgoing switches immediately; keep incoming OFF */
        safe_write_gates(encode_gates(g_cur_phase_hi, changing));
        g_pending_hi = next_hi;
        g_in_deadtime = 1U;
        schedule_next_us(DEADTIME_US);
    } else {
        /* No leg changed; advance directly to next event */
        safe_write_gates(encode_gates(next_hi, 0U));
        g_cur_phase_hi = next_hi;
        uint32_t delta = (next_event_time_us > g_cur_time_us)
                       ? (next_event_time_us - g_cur_time_us)
                       : 1U;
        g_cur_time_us = next_event_time_us;
        schedule_next_us(delta);
    }
}

void EXTI0_IRQHandler(void) {
    /* Highest priority hardware overcurrent shutdown: kill all 6 FETs immediately */
    GPIOA_BSRR = FAULT_BIT | ((AH_BIT | AL_BIT | BH_BIT | BL_BIT | CH_BIT | CL_BIT) << 16);
    g_fault_latched = 1U;
    TIM2_CR1 = 0U;
    TIM2_DIER = 0U;
    TIM2_SR = 0U;
    EXTI_PR = 1UL; /* Write-1-to-clear pending bit */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_fault_latched != 0U) {
        GPIOA_ODR = FAULT_BIT;
        return;
    }

    if (g_in_deadtime != 0U) {
        /* Step 2: Dead-time expired -> turn ON incoming complementary switches */
        g_in_deadtime = 0U;
        g_cur_phase_hi = g_pending_hi;
        safe_write_gates(encode_gates(g_cur_phase_hi, 0U));

        uint32_t target_t = (g_ev_idx < g_ev_count)
                          ? g_events[g_ev_idx].time_us
                          : PWM_PERIOD_US;
        uint32_t elapsed = g_cur_time_us + DEADTIME_US;
        uint32_t rem = (target_t > elapsed) ? (target_t - elapsed) : 1U;
        g_cur_time_us = elapsed;
        schedule_next_us(rem);
        return;
    }

    if (g_ev_idx < g_ev_count) {
        /* Compare-match event: switch matching phase(s) from HIGH to LOW */
        PwmEvent ev = g_events[g_ev_idx++];
        g_cur_time_us = ev.time_us;
        uint32_t next_hi = g_cur_phase_hi & ~(uint32_t)ev.phase_mask;
        uint32_t next_t = (g_ev_idx < g_ev_count)
                        ? g_events[g_ev_idx].time_us
                        : PWM_PERIOD_US;
        transition_with_deadtime(next_hi, next_t);
    } else {
        /* End of 100 us PWM period: reload next SVPWM vector and drive all 3 legs HIGH */
        load_next_carrier();
        uint32_t next_t = (g_ev_count > 0U) ? g_events[0].time_us : PWM_PERIOD_US;
        transition_with_deadtime(0x07U, next_t);
    }
}

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }
    for (dst = &_sbss; dst < &_ebss; dst++) {
        *dst = 0U;
    }

    SystemClock_Config_72MHz();

    /* Enable AFIO + GPIOA (APB2) and TIM2 (APB1) */
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2);
    RCC_APB1ENR |= (1UL << 0);

    /* PA0 = floating input (EXTI0 OCP_IN); PA1..PA7 = 50 MHz push-pull outputs */
    GPIOA_CRL = 0x33333334UL;
    GPIOA_ODR = 0U;

    /* Map EXTI0 line to PA0 (AFIO_EXTICR1[3:0] = 0b0000) on rising edge */
    AFIO_EXTICR1 &= ~0x0FUL;
    EXTI_IMR  = 1UL;
    EXTI_RTSR = 1UL;
    EXTI_FTSR = 0UL;
    EXTI_PR   = 1UL;

    /* Set NVIC priorities: EXTI0 (IRQ 6) = highest (0x00), TIM2 (IRQ 28) = lower (0x40) */
    NVIC_IPR_B(6U)  = 0x00U;
    NVIC_IPR_B(28U) = 0x40U;

    /* Prepare first SVPWM carrier period (starts all legs HIGH after initial dead-time) */
    g_fault_latched = 0U;
    g_sector = 0U;
    g_cur_phase_hi = 0U;
    g_in_deadtime = 0U;
    load_next_carrier();

    /* Configure TIM2 @ 1 MHz (72 MHz / 72 = 1 us/tick) */
    TIM2_PSC  = 71U;
    TIM2_ARR  = DEADTIME_US - 1U;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U;

    /* Enable EXTI0 (IRQ 6) and TIM2 (IRQ 28) in NVIC */
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1 = 1U;

    /* Kick off first carrier immediately with dead-time blanking -> all 3 legs HIGH */
    g_ev_idx = 0U;
    g_cur_time_us = 0U;
    g_pending_hi = 0x07U;
    g_in_deadtime = 1U;

    /* Purely interrupt-driven idle loop */
    for (;;) {
        __asm__ volatile("wfi");
    }
}
