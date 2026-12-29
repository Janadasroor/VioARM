#!/usr/bin/env python3
"""Suite 2 (Examples 018-034): Motors, H-Bridges, Solenoids & Actuators.

17 CubeIDE 0x0800_0000 bare-metal STM32F103 firmware examples co-simulated
with VioMATRIXC SPICE models using common_harness.py.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from common_harness import (
    ExampleResult,
    avg_in,
    build_and_run,
    ptp_in,
    run_suite,
    val_at,
)

SUITE_NAME = "suite_02_motor_actuators"


def _rising_edges(t: np.ndarray, y: np.ndarray, t0: float, t1: float, thr: float = 1.65) -> int:
    mask = (t >= t0) & (t <= t1)
    ys = y[mask]
    if len(ys) < 2:
        return 0
    return int(np.sum((ys[:-1] < thr) & (ys[1:] >= thr)))


# Shared verified SPICE device models (VioMATRIXC)
_SPICE_IRFZ44N = (
    ".model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22 "
    "Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)"
)
_SPICE_DFW = ".model D_FW D(Is=1e-6 Rs=0.05 N=1.05 BV=40 Cjo=200p)"
_SPICE_2N2222 = ".model Q2N2222 NPN(Is=1e-14 Bf=200 Vaf=100 Ikf=0.3 Rc=1 Rb=10)"

def _stm32_head(exti0: bool = False, tim2: bool = False) -> str:
    exti0_decl = "void EXTI0_IRQHandler(void);\n" if exti0 else ""
    tim2_decl = "void TIM2_IRQHandler(void);\n" if tim2 else ""
    exti0_vec = "EXTI0_IRQHandler" if exti0 else "Default_Handler"
    tim2_vec = "TIM2_IRQHandler" if tim2 else "Default_Handler"
    return f"""\
#include <stdint.h>

#define REG32(addr)  (*(volatile uint32_t *)(addr))

/* Flash & RCC */
#define FLASH_ACR    REG32(0x40022000UL)
#define RCC_CR       REG32(0x40021000UL)
#define RCC_CFGR     REG32(0x40021004UL)
#define RCC_AHBENR   REG32(0x40021014UL)
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* GPIOA & GPIOB */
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

/* EXTI (0x40010400) */
#define EXTI_IMR     REG32(0x40010400UL)
#define EXTI_RTSR    REG32(0x40010408UL)
#define EXTI_FTSR    REG32(0x4001040CUL)
#define EXTI_PR      REG32(0x40010414UL)

/* TIM2 (0x40000000) */
#define TIM2_CR1     REG32(0x40000000UL)
#define TIM2_DIER    REG32(0x4000000CUL)
#define TIM2_SR      REG32(0x40000010UL)
#define TIM2_EGR     REG32(0x40000014UL)
#define TIM2_PSC     REG32(0x40000028UL)
#define TIM2_ARR     REG32(0x4000002CUL)
#define TIM2_CCR1    REG32(0x40000034UL)

/* ADC1 (0x40012400) */
#define ADC1_SR      REG32(0x40012400UL)
#define ADC1_CR2     REG32(0x40012408UL)
#define ADC1_SQR3    REG32(0x40012434UL)
#define ADC1_DR      REG32(0x4001244CUL)
#define ADC1_DR_ADDR 0x4001244CUL

/* DAC (0x40007400) */
#define DAC_CR       REG32(0x40007400UL)
#define DAC_DHR12R1  REG32(0x40007408UL)

/* DMA1 Channel 1 (0x40020000) */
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
void app_main(void);
static void Default_Handler(void) {{ for (;;) {{ __asm__ volatile("wfi"); }} }}
{exti0_decl}{tim2_decl}
__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {{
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
    /* IRQ 0..5 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    /* IRQ 6: EXTI0 */
    (uint32_t){exti0_vec},
    /* IRQ 7..27 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    /* IRQ 28: TIM2 */
    (uint32_t){tim2_vec},
}};

static inline void sysclk_72mhz_init(void) {{
    FLASH_ACR = (1UL << 4) | 2UL; /* PRFTBE + 2 wait states */
    RCC_CR |= (1UL << 16);        /* HSEON */
    while ((RCC_CR & (1UL << 17)) == 0UL) {{}}
    /* PLLSRC=HSE, PLLMUL=x9 (72 MHz), ADCPRE=/6, PPRE1=/2 */
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);        /* PLLON */
    while ((RCC_CR & (1UL << 25)) == 0UL) {{}}
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL; /* SW = PLL */
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {{}}
}}

static inline void tim2_init_irq(uint32_t psc, uint32_t arr) {{
    RCC_APB1ENR |= (1UL << 0);
    TIM2_PSC = psc;
    TIM2_ARR = arr;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;
}}

static inline uint32_t adc1_dma_sample(volatile uint16_t *dst) {{
    DMA1_CCR1 = 0U;
    DMA1_IFCR = (1UL << 1);
    DMA1_CPAR1 = ADC1_DR_ADDR;
    DMA1_CMAR1 = (uint32_t)dst;
    DMA1_CNDTR1 = 1U;
    DMA1_CCR1 = (1UL << 10) | (1UL << 8) | (1UL << 0); /* 16b mem/periph, EN */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;         /* SWSTART | DMA | ADON */
    while ((DMA1_ISR & (1UL << 1)) == 0UL) {{}}
    DMA1_IFCR = (1UL << 1);
    return (uint32_t)(*dst) & 0x0FFFU;
}}

void Reset_Handler(void) {{
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {{
        *dst++ = *src++;
    }}
    for (dst = &_sbss; dst < &_ebss; dst++) {{
        *dst = 0U;
    }}
    sysclk_72mhz_init();
    app_main();
    for (;;) {{ __asm__ volatile("wfi"); }}
}}
"""



# ---------------------------------------------------------------------------
# 018: Bidirectional H-bridge DC motor FWD/REV/Brake + dead-time + DMA1 OC trip
# ---------------------------------------------------------------------------
def ex018() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint16_t g_isense_dma = 0U;
static volatile uint32_t g_fault = 0U;
static volatile uint32_t g_dir_state = 0U; /* 0=STOP, 1=FWD, 2=REV */
static volatile uint32_t g_dt_cnt = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t isense = adc1_dma_sample(&g_isense_dma);
    if (isense > 2730U) { /* > 2.20 V overcurrent trip */
        g_fault = 1U;
    }

    uint32_t idr = GPIOA_IDR;
    uint32_t fwd = (idr >> 0) & 1U;
    uint32_t rev = (idr >> 1) & 1U;
    uint32_t want = 0U;
    if (!g_fault && !(fwd && rev)) {
        if (fwd) want = 1U;
        else if (rev) want = 2U;
    }

    if (want != g_dir_state) {
        if (g_dir_state != 0U) {
            /* Hardware dead-time blanking: force both legs OFF before reversal */
            GPIOB_ODR = 0U;
            g_dir_state = 0U;
            g_dt_cnt = 2U;
        } else if (g_dt_cnt > 0U) {
            GPIOB_ODR = 0U;
            g_dt_cnt--;
        } else {
            g_dir_state = want;
            GPIOB_ODR = (want == 1U) ? (1UL << 0) : ((want == 2U) ? (1UL << 1) : 0U);
        }
    } else {
        GPIOB_ODR = (g_dir_state == 1U) ? (1UL << 0) : ((g_dir_state == 2U) ? (1UL << 1) : 0U);
    }
    GPIOA_ODR = (g_fault << 2);
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 9); /* GPIOA + GPIOB + ADC1 */
    GPIOA_CRL = 0x00000344UL; /* PA0, PA1 input; PA2 output */
    GPIOB_CRL = 0x00000033UL; /* PB0, PB1 output */
    GPIOA_ODR = 0U;
    GPIOB_ODR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL; /* DMA | ADON */

    /* TIM2 @ 100 kHz tick (72 MHz / 9 / 80) -> 10 us period */
    tim2_init_irq(8U, 79U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex018: Bidirectional H-Bridge DC Motor FWD/REV/Brake + Dead-Time + DMA1 OC Trip
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model sw_hs VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)

Vfwd v_fwd 0 PWL(0 0  49u 0  50u 3.3  300u 3.3  301u 0  749u 0  750u 3.3  1m 3.3)
Vrev v_rev 0 PWL(0 0  399u 0 400u 3.3 650u 3.3  651u 0  1m 0)
a_in [v_fwd v_rev] [d_fwd d_rev] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1;PA2"] delay=1n)
a_mcu [d_fwd d_rev] [d_in1 d_in2 d_flt] null mcu
a_out [d_in1 d_in2 d_flt] [v_in1 v_in2 v_flt] d2a
R1 v_in1 0 100k
R2 v_in2 0 100k
R3 v_flt 0 100k

* 12 V H-bridge: complementary high-side switches + low-side IRFZ44N VDMOS + D_FW diodes + Rsense
V12 v_12 0 DC 12
S_ha v_12 v_a v_in1 0 sw_hs
S_hb v_12 v_b v_in2 0 sw_hs
B_ga v_ga 0 V=12.0 * (V(v_in2) / 3.3)
B_gb v_gb 0 V=12.0 * (V(v_in1) / 3.3)
Rga v_ga g_a 10
Rgb v_gb g_b 10
M_la v_a g_a v_sh v_sh IRFZ44N
M_lb v_b g_b v_sh v_sh IRFZ44N
Da_fw v_a v_12 D_FW
Db_fw v_b v_12 D_FW
Rsh v_sh 0 0.25

* Inductive R-L motor armature
Rmot v_a v_m1 6
Lmot v_m1 v_b 400u

* Real shunt current-sense feedback + stall overcurrent fault injection at 820 us
Vis_stall v_stall 0 PWL(0 0  819u 0  820u 2.6  1m 2.6)
B_is v_isense 0 V=min(3.3, V(v_sh)*2.0 + V(v_stall))
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_isense] v_is_m jit_adc0
Rm0 v_is_m 0 1Meg

B_vmot v_mot 0 V=V(v_a) - V(v_b)

.options method=gear reltol=3e-3
.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mot) v(v_isense) v(v_flt) v(v_in1) v(v_in2)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mot, _v_is, v_flt, v_in1, v_in2 = ys
        fwd_v = val_at(t, v_mot, 200e-6)
        rev_v = val_at(t, v_mot, 550e-6)
        post_v = val_at(t, v_mot, 980e-6)
        flt_hi = val_at(t, v_flt, 980e-6)
        overlap = float(np.max(v_in1 * v_in2))
        ok = (
            (fwd_v > 10.0) and (rev_v < -10.0)
            and (abs(post_v) < 0.8) and (flt_hi > 3.0)
            and (overlap < 1.5)
        )
        return ok, f"FWD={fwd_v:+.1f}V REV={rev_v:+.1f}V Brake={post_v:.1f}V FLT={flt_hi:.1f}V ovlp={overlap:.2f}"

    return build_and_run(
        18, SUITE_NAME, "hbridge_fwd_rev_brake",
        "H-bridge FWD/REV/Brake + DT + DMA1 OC",
        c_code, netlist, 5, verify,
    )


# ---------------------------------------------------------------------------
# 019: Soft-start DC motor hardware TIM2 PWM ramp + IRFZ44N VDMOS + D_FW
# ---------------------------------------------------------------------------
def ex019() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint32_t g_step = 0U;
static volatile uint32_t g_duty = 2U; /* out of 16 ticks per PWM period */

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_step & 15U;
    GPIOA_BSRR = (s < g_duty) ? (1UL << 0) : (1UL << 16);
    g_step++;
    if (s == 15U && g_duty < 15U) {
        g_duty += 2U;
        if (g_duty > 15U) g_duty = 15U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 50 MHz push-pull output */
    GPIOA_ODR = 0U;

    /* TIM2 @ 100 kHz tick (72 MHz / 9 / 80) -> 6.25 kHz 16-step PWM */
    tim2_init_irq(8U, 79U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex019: Soft-Start DC Motor TIM2 PWM Ramp + IRFZ44N VDMOS + D_FW
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu
a_out [d_pwm] [v_pwm] d2a
Rp v_pwm 0 100k

* RC average filter of PWM gate
Rf v_pwm v_avg 10k
Cf v_avg 0 10n

* 12 V gate driver -> IRFZ44N low-side VDMOS -> 12 V RL motor + D_FW flyback + Rsense
B_gd v_gd 0 V=12.0 * (V(v_pwm) / 3.3)
Rg v_gd v_gate 10
V12 v_12 0 DC 12
Lmot v_12 v_mn 500u
Rmot v_mn v_md 10
Dfly v_md v_12 D_FW
M1 v_md v_gate v_sh v_sh IRFZ44N
Rsh v_sh 0 0.25

.options method=gear reltol=3e-3
.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pwm) v(v_avg) v(v_md) v(v_sh)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_pwm, v_avg, v_md, v_sh = ys
        early = avg_in(t, v_avg, 50e-6, 250e-6)
        mid = avg_in(t, v_avg, 450e-6, 650e-6)
        late = avg_in(t, v_avg, 900e-6, 1150e-6)
        max_md = float(np.max(v_md))
        ipeak = float(np.max(v_sh) / 0.25)
        ok = (
            (mid > early + 0.1) and (late > mid + 0.1)
            and (late - early > 1.0) and (max_md < 14.5) and (ipeak > 0.3)
        )
        return ok, f"early={early:.2f}V mid={mid:.2f}V late={late:.2f}V clamp={max_md:.1f}V Ipk={ipeak:.2f}A"

    return build_and_run(
        19, SUITE_NAME, "soft_start_pwm",
        "Soft-start TIM2 PWM + IRFZ44N + D_FW",
        c_code, netlist, 4, verify,
    )


# ---------------------------------------------------------------------------
# 020: Closed-loop DC motor back-EMF speed governor (TIM2 + DMA1 + IRFZ44N)
# ---------------------------------------------------------------------------
def ex020() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint16_t g_bemf_dma = 0U;
static volatile uint32_t g_step = 0U;
static volatile uint32_t g_duty = 8U; /* out of 16 */

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_step & 15U;
    GPIOA_BSRR = (s < g_duty) ? (1UL << 0) : (1UL << 16);
    if (s == 0U) {
        int32_t bemf = (int32_t)adc1_dma_sample(&g_bemf_dma);
        int32_t err = 2048 - bemf; /* ~1.65 V target back-EMF */
        int32_t duty = 8 + (err >> 7);
        if (duty < 2) duty = 2;
        if (duty > 15) duty = 15;
        g_duty = (uint32_t)duty;
    }
    g_step++;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;  /* PA0 PWM output */
    GPIOA_ODR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL; /* DMA | ADON */

    /* TIM2 @ 100 kHz tick -> 6.25 kHz PWM + DMA1 back-EMF regulation */
    tim2_init_irq(8U, 79U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex020: Closed-Loop DC Motor Back-EMF Speed Governor (TIM2 + DMA1 + IRFZ44N)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu
a_out [d_pwm] [v_pwm] d2a
Rp v_pwm 0 100k

* Real IRFZ44N low-side VDMOS + RL motor + D_FW flyback
B_gd v_gd 0 V=12.0 * (V(v_pwm) / 3.3)
Rg v_gd v_gate 10
V12 v_12 0 DC 12
Lmot v_12 v_mn 400u
Rmot v_mn v_md 10
Dfly v_md v_12 D_FW
M1 v_md v_gate 0 0 IRFZ44N

* Motor electrical/mechanical RC plant producing speed/BEMF voltage
Rm v_pwm v_spd 10k
Cm v_spd 0 10n

* Load disturbance dips observed back-EMF at 500..900us
Vload v_load 0 PWL(0 0  499u 0  500u 1.2  900u 1.2  901u 0  1.2m 0)
B_bemf v_bemf 0 V=max(0, V(v_spd) - V(v_load))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bemf] v_bemf_m jit_adc0
Rm0 v_bemf_m 0 1Meg

.options method=gear reltol=3e-3
.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pwm) v(v_spd) v(v_bemf) v(v_md)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_pwm, v_spd, v_bemf, v_md = ys
        base_spd = avg_in(t, v_spd, 200e-6, 450e-6)
        load_spd = avg_in(t, v_spd, 600e-6, 850e-6)
        bemf_base = avg_in(t, v_bemf, 200e-6, 450e-6)
        max_md = float(np.max(v_md))
        ok = (load_spd > base_spd + 0.3) and (1.1 < bemf_base < 2.2) and (max_md < 14.5)
        return ok, f"baseSpd={base_spd:.2f}V loadSpd={load_spd:.2f}V bemfBase={bemf_base:.2f}V clamp={max_md:.1f}V"

    return build_and_run(
        20, SUITE_NAME, "bemf_governor",
        "Back-EMF governor (TIM2+DMA1+IRFZ44N)",
        c_code, netlist, 4, verify,
    )


# ---------------------------------------------------------------------------
# 021: Unipolar stepper motor 4-phase full-step sequencer (TIM2 + IRFZ44N + D_FW)
# ---------------------------------------------------------------------------
def ex021() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static const uint8_t FULL_STEP[4] = {0x03U, 0x06U, 0x0CU, 0x09U};
static volatile uint32_t g_idx = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    GPIOB_ODR = FULL_STEP[g_idx & 3U];
    g_idx++;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3); /* GPIOB */
    GPIOB_CRL = 0x00003333UL;  /* PB0..PB3 50 MHz push-pull output */
    GPIOB_ODR = 0U;

    /* TIM2 @ 25 kHz tick (72 MHz / 9 / 320) -> 40 us full-step interval */
    tim2_init_irq(8U, 319U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex021: Unipolar Stepper 4-Phase Full-Step Sequencer (TIM2 + IRFZ44N + D_FW)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a
R0 v0 0 100k
R1 v1 0 100k
R2 v2 0 100k
R3 v3 0 100k

V12 v_12 0 DC 12

B_ga g_a0 0 V=12.0 * (V(v0) / 3.3)
Rga g_a0 g_a 10
La v_12 na 200u
Ra na da 10
Da da v_12 D_FW
Ma da g_a 0 0 IRFZ44N

B_gb g_b0 0 V=12.0 * (V(v1) / 3.3)
Rgb g_b0 g_b 10
Lb v_12 nb 200u
Rb nb db 10
Db db v_12 D_FW
Mb db g_b 0 0 IRFZ44N

B_gc g_c0 0 V=12.0 * (V(v2) / 3.3)
Rgc g_c0 g_c 10
Lc v_12 nc 200u
Rc nc dc 10
Dc dc v_12 D_FW
Mc dc g_c 0 0 IRFZ44N

B_gd g_d0 0 V=12.0 * (V(v3) / 3.3)
Rgd g_d0 g_d 10
Ld v_12 nd 200u
Rd nd dd 10
Dd dd v_12 D_FW
Md dd g_d 0 0 IRFZ44N

.options method=gear reltol=3e-3
.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v0) v(v1) v(v2) v(v3) v(da)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v0, v1, v2, v3, v_da = ys
        phases = [v0, v1, v2, v3]
        ptps = [ptp_in(t, y, 0.0, 1.2e-3) for y in phases]
        avgs = [avg_in(t, y, 0.0, 1.2e-3) for y in phases]
        max_da = float(np.max(v_da))
        ok = all(p > 2.5 for p in ptps) and all(1.0 < a < 2.3 for a in avgs) and (max_da < 14.5)
        return ok, " ".join(f"P{i}={avgs[i]:.2f}V" for i in range(4)) + f" clamp={max_da:.1f}V"

    return build_and_run(
        21, SUITE_NAME, "stepper_full_step",
        "Stepper full-step (TIM2+IRFZ44N+D_FW)",
        c_code, netlist, 5, verify,
    )


# ---------------------------------------------------------------------------
# 022: Unipolar stepper motor 8-step half-step sequencer (TIM2 + IRFZ44N + D_FW)
# ---------------------------------------------------------------------------
def ex022() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static const uint8_t HALF_STEP[8] = {
    0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x0CU, 0x08U, 0x09U
};
static volatile uint32_t g_idx = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    GPIOB_ODR = HALF_STEP[g_idx & 7U];
    g_idx++;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3); /* GPIOB */
    GPIOB_CRL = 0x00003333UL;  /* PB0..PB3 50 MHz push-pull output */
    GPIOB_ODR = 0U;

    /* TIM2 @ 50 kHz tick (72 MHz / 9 / 160) -> 20 us half-step interval */
    tim2_init_irq(8U, 159U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex022: Unipolar Stepper 8-Step Half-Step Sequencer (TIM2 + IRFZ44N + D_FW)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a
R0 v0 0 100k
R1 v1 0 100k
R2 v2 0 100k
R3 v3 0 100k

V12 v_12 0 DC 12

B_ga g_a0 0 V=12.0 * (V(v0) / 3.3)
Rga g_a0 g_a 10
La v_12 na 200u
Ra na da 10
Da da v_12 D_FW
Ma da g_a 0 0 IRFZ44N

B_gb g_b0 0 V=12.0 * (V(v1) / 3.3)
Rgb g_b0 g_b 10
Lb v_12 nb 200u
Rb nb db 10
Db db v_12 D_FW
Mb db g_b 0 0 IRFZ44N

B_gc g_c0 0 V=12.0 * (V(v2) / 3.3)
Rgc g_c0 g_c 10
Lc v_12 nc 200u
Rc nc dc 10
Dc dc v_12 D_FW
Mc dc g_c 0 0 IRFZ44N

B_gd g_d0 0 V=12.0 * (V(v3) / 3.3)
Rgd g_d0 g_d 10
Ld v_12 nd 200u
Rd nd dd 10
Dd dd v_12 D_FW
Md dd g_d 0 0 IRFZ44N

.options method=gear reltol=3e-3
.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v0) v(v1) v(v2) v(v3) v(da)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v0, v1, v2, v3, v_da = ys
        phases = [v0, v1, v2, v3]
        ptps = [ptp_in(t, y, 0.0, 1.2e-3) for y in phases]
        avgs = [avg_in(t, y, 0.0, 1.2e-3) for y in phases]
        max_da = float(np.max(v_da))
        # 3/8 * 3.3V = 1.24V expected average per phase
        ok = all(p > 2.5 for p in ptps) and all(0.7 < a < 1.9 for a in avgs) and (max_da < 14.5)
        return ok, " ".join(f"P{i}={avgs[i]:.2f}V" for i in range(4)) + f" clamp={max_da:.1f}V"

    return build_and_run(
        22, SUITE_NAME, "stepper_half_step",
        "Stepper half-step (TIM2+IRFZ44N+D_FW)",
        c_code, netlist, 5, verify,
    )


# ---------------------------------------------------------------------------
# 023: 3-phase BLDC 6-step trapezoidal commutation (TIM2 + dead-time + back-EMF)
# ---------------------------------------------------------------------------
def ex023() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

/* PB0=AH, PB1=AL, PB2=BH, PB3=BL, PB4=CH, PB5=CL */
static const uint8_t BLDC_6STEP[6] = {
    0x09U, /* AH + BL */
    0x21U, /* AH + CL */
    0x24U, /* BH + CL */
    0x06U, /* BH + AL */
    0x12U, /* CH + AL */
    0x18U, /* CH + BL */
};

static volatile uint32_t g_step = 0U;
static volatile uint32_t g_sub = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* 1-tick all-OFF dead-time blanking before every sector transition */
    if (g_sub == 0U) {
        GPIOB_ODR = 0U;
    } else {
        GPIOB_ODR = BLDC_6STEP[g_step];
    }
    g_sub++;
    if (g_sub >= 5U) {
        g_sub = 0U;
        g_step = (g_step + 1U) % 6U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3); /* GPIOB */
    GPIOB_CRL = 0x00333333UL;  /* PB0..PB5 50 MHz push-pull output */
    GPIOB_ODR = 0U;

    /* TIM2 @ 50 kHz tick (72 MHz / 9 / 160) -> 20 us tick, 20 us dead-time */
    tim2_init_irq(8U, 159U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex023: 3-Phase BLDC 6-Step Commutation (TIM2 + Dead-Time + Star Back-EMF)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3;PB4;PB5"] delay=1n)
a_mcu null [dah dal dbh dbl dch dcl] null mcu
a_out [dah dal dbh dbl dch dcl] [vah val vbh vbl vch vcl] d2a
Rah vah 0 100k
Ral val 0 100k
Rbh vbh 0 100k
Rbl vbl 0 100k
Rch vch 0 100k
Rcl vcl 0 100k

* 3-phase bridge driving star-connected R-L + sinusoidal back-EMF windings
B_u v_u 0 V=6.0 + 6.0*(V(vah)/3.3) - 6.0*(V(val)/3.3)
B_v v_v 0 V=6.0 + 6.0*(V(vbh)/3.3) - 6.0*(V(vbl)/3.3)
B_w v_w 0 V=6.0 + 6.0*(V(vch)/3.3) - 6.0*(V(vcl)/3.3)
Ve_u nstar eu SIN(0 1.5 1667 0 0 0)
Ve_v nstar ev SIN(0 1.5 1667 0 0 120)
Ve_w nstar ew SIN(0 1.5 1667 0 0 240)
Ru v_u nu 10
Lu nu eu 200u
Rv v_v nv 10
Lv nv ev 200u
Rw v_w nw 10
Lw nw ew 200u
Rsh nstar 0 10

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(vah) v(val) v(vbh) v(vbl) v(vch) v(vcl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        ptps = [ptp_in(t, y, 0.0, 1.2e-3) for y in ys]
        vah, val, vbh, vbl, vch, vcl = ys
        shoot_a = float(np.max(vah * val))
        shoot_b = float(np.max(vbh * vbl))
        shoot_c = float(np.max(vch * vcl))
        max_shoot = max(shoot_a, shoot_b, shoot_c)
        no_shoot = max_shoot < 1.5
        ok = all(p > 2.5 for p in ptps) and no_shoot
        return ok, f"all6Toggle={all(p > 2.5 for p in ptps)} maxShoot={max_shoot:.2f}"

    return build_and_run(
        23, SUITE_NAME, "bldc_6step",
        "BLDC 6-step (TIM2 + DT + back-EMF)",
        c_code, netlist, 6, verify,
    )


# ---------------------------------------------------------------------------
# 024: 3-phase sine SPWM inverter bridge (72 MHz TIM2 carrier ISR)
# ---------------------------------------------------------------------------
def ex024() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static const uint8_t SINE16[16] = {
    8U, 11U, 13U, 14U, 15U, 14U, 13U, 11U,
    8U,  5U,  3U,  2U,  1U,  2U,  3U,  5U
};

static volatile uint32_t g_sub = 0U;
static volatile uint32_t g_idx = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_sub;
    uint32_t da = SINE16[g_idx & 15U];
    uint32_t db = SINE16[(g_idx + 5U) & 15U];
    uint32_t dc = SINE16[(g_idx + 11U) & 15U];
    uint32_t odr = 0U;
    if (s < da) odr |= (1UL << 0);
    if (s < db) odr |= (1UL << 1);
    if (s < dc) odr |= (1UL << 2);
    GPIOA_ODR = odr;
    g_sub++;
    if (g_sub >= 16U) {
        g_sub = 0U;
        g_idx++;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000333UL;  /* PA0..PA2 50 MHz push-pull output */
    GPIOA_ODR = 0U;

    /* TIM2 @ 200 kHz tick (72 MHz / 9 / 40) -> 12.5 kHz SPWM carrier */
    tim2_init_irq(8U, 39U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex024: 3-Phase Sine SPWM Inverter Bridge (TIM2 Carrier ISR)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [da db dc] null mcu
a_out [da db dc] [va vb vc] d2a

Rfa va v_fa 4.7k
Cfa v_fa 0 4.7n
Rfb vb v_fb 4.7k
Cfb v_fb 0 4.7n
Rfc vc v_fc 4.7k
Cfc v_fc 0 4.7n

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_fa) v(v_fb) v(v_fc)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        ptps = [ptp_in(t, y, 200e-6, 1.2e-3) for y in ys]
        ok = all(p > 0.8 for p in ptps) and (max(ptps) - min(ptps) < 0.8)
        return ok, f"ptpA={ptps[0]:.2f}V ptpB={ptps[1]:.2f}V ptpC={ptps[2]:.2f}V"

    return build_and_run(
        24, SUITE_NAME, "spwm_3phase",
        "3-phase SPWM (TIM2 carrier ISR)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 025: Potentiometer-controlled proportional RC servo (TIM2 + DMA1 + IRFZ44N)
# ---------------------------------------------------------------------------
def ex025() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint16_t g_pot_dma = 0U;
static volatile uint32_t g_step = 0U;
static volatile uint32_t g_duty = 3U; /* out of 16 ticks per PWM period */

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_step & 15U;
    if (s == 0U) {
        uint32_t pot = adc1_dma_sample(&g_pot_dma);
        g_duty = 1U + ((pot * 14U) >> 12);
    }
    GPIOA_BSRR = (s < g_duty) ? (1UL << 0) : (1UL << 16);
    g_step++;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;  /* PA0 50 MHz push-pull PWM output */
    GPIOA_ODR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL; /* DMA | ADON */

    /* TIM2 @ 200 kHz tick (72 MHz / 9 / 40) -> 12.5 kHz 16-step servo PWM */
    tim2_init_irq(8U, 39U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex025: Potentiometer Proportional RC Servo (TIM2 + DMA1 + IRFZ44N + D_FW)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu
a_out [d_pwm] [v_pwm] d2a
Rp v_pwm 0 100k

Vpot v_pot 0 PWL(0 0.3  150u 0.3  850u 3.0  1m 3.0)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pot] v_pot_m jit_adc0
Rm0 v_pot_m 0 1Meg

Rint v_pwm v_pos 10k
Cint v_pos 0 4.7n

* 12 V servo actuator driver: IRFZ44N low-side VDMOS + R-L coil + D_FW clamp
B_gd v_gd 0 V=12.0 * (V(v_pwm) / 3.3)
Rg v_gd v_gate 10
V12 v_12 0 DC 12
Lsrv v_12 ns 300u
Rsrv ns v_md 10
Dfly v_md v_12 D_FW
M1 v_md v_gate 0 0 IRFZ44N

.options method=gear reltol=3e-3
.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pot) v(v_pos) v(v_md)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_pot, v_pos, v_md = ys
        low = avg_in(t, v_pos, 80e-6, 200e-6)
        high = avg_in(t, v_pos, 820e-6, 980e-6)
        max_md = float(np.max(v_md))
        ok = (low < 0.9) and (high > 2.2) and (high - low > 1.3) and (max_md < 14.5)
        return ok, f"low={low:.2f}V high={high:.2f}V clamp={max_md:.1f}V"

    return build_and_run(
        25, SUITE_NAME, "rc_servo_pot",
        "RC servo (TIM2+DMA1+IRFZ44N+D_FW)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 026: Dual-axis pan/tilt proportional servo (TIM2 + DMA1 + 2x IRFZ44N)
# ---------------------------------------------------------------------------
def ex026() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint16_t g_pan_dma = 0U;
static volatile uint16_t g_tilt_dma = 0U;
static volatile uint32_t g_step = 0U;
static volatile uint32_t g_dpan = 3U;
static volatile uint32_t g_dtilt = 12U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_step & 15U;
    if (s == 0U) {
        ADC1_SQR3 = 0U;
        uint32_t pan = adc1_dma_sample(&g_pan_dma);
        ADC1_SQR3 = 1U;
        uint32_t tilt = adc1_dma_sample(&g_tilt_dma);
        g_dpan = 1U + ((pan * 14U) >> 12);
        g_dtilt = 1U + ((tilt * 14U) >> 12);
    }
    uint32_t odr = 0U;
    if (s < g_dpan) odr |= (1UL << 0);
    if (s < g_dtilt) odr |= (1UL << 1);
    GPIOA_ODR = odr;
    g_step++;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000033UL;  /* PA0, PA1 50 MHz push-pull output */
    GPIOA_ODR = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL; /* DMA | ADON */

    /* TIM2 @ 200 kHz tick (72 MHz / 9 / 40) -> 12.5 kHz dual-axis PWM */
    tim2_init_irq(8U, 39U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex026: Dual-Axis Pan/Tilt Servo Controller (TIM2 + DMA1 + 2x IRFZ44N + D_FW)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pan d_tilt] null mcu
a_out [d_pan d_tilt] [v_pan_pwm v_tilt_pwm] d2a
Rpp v_pan_pwm 0 100k
Rtp v_tilt_pwm 0 100k

Vpan v_pan_cmd 0 PWL(0 0.4  150u 0.4  850u 2.9  1m 2.9)
Vtilt v_tilt_cmd 0 PWL(0 2.9  150u 2.9  850u 0.4  1m 0.4)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_pan_cmd] v_pm jit_adc0
a_adc1 [v_tilt_cmd] v_tm jit_adc1
Rm0 v_pm 0 1Meg
Rm1 v_tm 0 1Meg

Rp1 v_pan_pwm v_pan 10k
Cp1 v_pan 0 3.3n
Rt1 v_tilt_pwm v_tilt 10k
Ct1 v_tilt 0 3.3n

* 12 V pan/tilt actuator coils driven by IRFZ44N VDMOS + D_FW clamps
V12 v_12 0 DC 12
B_gp g_p0 0 V=12.0 * (V(v_pan_pwm) / 3.3)
Rgp g_p0 g_p 10
Lp v_12 np 300u
Rp np dp 10
Dp_fw dp v_12 D_FW
Mp dp g_p 0 0 IRFZ44N

B_gt g_t0 0 V=12.0 * (V(v_tilt_pwm) / 3.3)
Rgt g_t0 g_t 10
Lt v_12 nt 300u
Rt nt dt 10
Dt_fw dt v_12 D_FW
Mt dt g_t 0 0 IRFZ44N

.options method=gear reltol=3e-3
.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pan) v(v_tilt) v(dp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pan, v_tilt, v_dp = ys
        p0 = avg_in(t, v_pan, 150e-6, 300e-6)
        p1 = avg_in(t, v_pan, 820e-6, 980e-6)
        t0 = avg_in(t, v_tilt, 150e-6, 300e-6)
        t1 = avg_in(t, v_tilt, 820e-6, 980e-6)
        max_dp = float(np.max(v_dp))
        ok = (p1 > p0 + 1.0) and (t0 > t1 + 1.0) and (max_dp < 14.5)
        return ok, f"Pan {p0:.2f}->{p1:.2f}V Tilt {t0:.2f}->{t1:.2f}V clamp={max_dp:.1f}V"

    return build_and_run(
        26, SUITE_NAME, "dual_pan_tilt",
        "Pan/tilt (TIM2+DMA1+IRFZ44N+D_FW)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 027: Solenoid peak-and-hold driver (TIM2 PWM + IRFZ44N VDMOS + D_FW + Rsense)
# ---------------------------------------------------------------------------
def ex027() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t t = g_tick++;
    if (t < 40U) {
        /* Pull-in phase: 100% ON for 400 us */
        GPIOA_BSRR = (1UL << 0);
    } else {
        /* Hold phase: 37.5% PWM (6 / 16 ticks) */
        uint32_t s = (t - 40U) & 15U;
        GPIOA_BSRR = (s < 6U) ? (1UL << 0) : (1UL << 16);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 solenoid driver */
    GPIOA_ODR = 0U;

    /* TIM2 @ 100 kHz tick (72 MHz / 9 / 80) -> 10 us period */
    tim2_init_irq(8U, 79U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex027: Solenoid Peak-and-Hold Driver (TIM2 + IRFZ44N + D_FW + Rsense)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sol] null mcu
a_out [d_sol] [v_sol] d2a
Rg v_sol 0 100k

Rf v_sol v_avg 10k
Cf v_avg 0 5n

B_gd v_gd 0 V=12.0 * (V(v_sol) / 3.3)
Rgate v_gd v_gate 10
V12 v_12 0 DC 12
Lsol v_12 ns 500u
Rsol ns nd 10
Dfly nd v_12 D_FW
M1 nd v_gate v_sh v_sh IRFZ44N
Rsh v_sh 0 0.25

.options method=gear reltol=3e-3
.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sol) v(v_avg) v(nd) v(v_sh)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_sol, v_avg, v_nd, v_sh = ys
        peak = avg_in(t, v_avg, 250e-6, 480e-6)
        hold = avg_in(t, v_avg, 650e-6, 950e-6)
        i_peak = avg_in(t, v_sh, 250e-6, 480e-6) / 0.25
        i_hold = avg_in(t, v_sh, 700e-6, 950e-6) / 0.25
        max_nd = float(np.max(v_nd))
        ok = (
            (peak > 2.8) and (0.9 < hold < 1.9)
            and (i_peak > i_hold + 0.25) and (max_nd < 14.5)
        )
        return ok, f"peak={peak:.2f}V hold={hold:.2f}V Ipk={i_peak:.2f}A Ihd={i_hold:.2f}A clamp={max_nd:.1f}V"

    return build_and_run(
        27, SUITE_NAME, "solenoid_peak_hold",
        "Solenoid peak-hold (TIM2+IRFZ44N+D_FW)",
        c_code, netlist, 4, verify,
    )


# ---------------------------------------------------------------------------
# 028: Relay coil driver (2N2222 NPN BJT + D_FW clamp + TIM2 debounce)
# ---------------------------------------------------------------------------
def ex028() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint32_t g_stable = 0U;
static volatile uint32_t g_cnt = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t btn = GPIOA_IDR & 1U;
    if (btn != g_stable) {
        g_cnt++;
        /* 4 consecutive 10 us samples (40 us) required to debounce glitches */
        if (g_cnt >= 4U) {
            g_stable = btn;
            g_cnt = 0U;
        }
    } else {
        g_cnt = 0U;
    }
    GPIOA_BSRR = g_stable ? (1UL << 1) : (1UL << 17);
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000034UL;  /* PA0 input, PA1 relay NPN driver */
    GPIOA_ODR = 0U;

    /* TIM2 @ 100 kHz tick (72 MHz / 9 / 80) -> 10 us debounce sample */
    tim2_init_irq(8U, 79U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex028: Relay Coil Driver (2N2222 NPN BJT + D_FW Flyback Clamp + TIM2 Debounce)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_2N2222}
{_SPICE_DFW}

* Glitch pulses (15 us) before steady press at 300us, then release at 750us
Vbtn v_btn 0 PWL(0 0  49u 0  50u 3.3  65u 0  119u 0  120u 3.3  135u 0  299u 0  300u 3.3  750u 3.3  751u 0  1m 0)
a_in [v_btn] [d_btn] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_btn] [d_rly] null mcu
a_out [d_rly] [v_rly] d2a
Rg v_rly 0 100k

* Real 2N2222 NPN BJT low-side driver (Rb=1k base current limit) + 12V relay coil + D_FW clamp
Rb v_rly v_base 1k
Q1 nd v_base 0 Q2N2222
V12 v_12 0 DC 12
Lrly v_12 nr 1m
Rrly nr nd 40
Dfly nd v_12 D_FW

.options method=gear reltol=3e-3
.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_btn) v(v_rly) v(nd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_btn, v_rly, v_nd = ys
        glitch_off = val_at(t, v_rly, 160e-6)
        on_val = val_at(t, v_rly, 550e-6)
        off_val = val_at(t, v_rly, 950e-6)
        nd_on = val_at(t, v_nd, 550e-6)
        max_nd = float(np.max(v_nd))
        ok = (
            (glitch_off < 0.2) and (on_val > 3.0) and (off_val < 0.2)
            and (nd_on < 1.5) and (12.0 < max_nd < 14.0)
        )
        return ok, f"glitch={glitch_off:.1f}V on={on_val:.1f}V off={off_val:.1f}V Vce={nd_on:.2f}V clamp={max_nd:.2f}V"

    return build_and_run(
        28, SUITE_NAME, "relay_flyback_debounce",
        "Relay (2N2222 BJT+D_FW+TIM2 debounce)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 029: Linear voice-coil actuator current controller (TIM2 + DMA1 + DAC0)
# ---------------------------------------------------------------------------
def ex029() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint16_t g_is_dma = 0U;
static volatile uint32_t g_step = 0U;
static volatile uint32_t g_last_dac = 0xFFFFFFFFUL;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t isense = adc1_dma_sample(&g_is_dma);
    uint32_t target = 600U + (((g_step >> 1) & 0x0FU) * 200U); /* ramp ~0.5..2.9 V */
    int32_t err = (int32_t)target - (int32_t)isense;
    int32_t cmd = (int32_t)target + (err >> 2);
    if (cmd < 0) cmd = 0;
    if (cmd > 4095) cmd = 4095;
    uint32_t ucmd = (uint32_t)cmd;
    if (ucmd != g_last_dac) {
        DAC_DHR12R1 = ucmd;
        g_last_dac = ucmd;
    }
    GPIOA_BSRR = (isense > 1200U) ? (1UL << 0) : (1UL << 16);
    g_step++;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 in-lock indicator */
    GPIOA_ODR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;
    DAC_CR    = (1UL << 0);

    /* TIM2 @ 50 kHz tick (72 MHz / 9 / 160) -> 20 us current loop */
    tim2_init_irq(8U, 159U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex029: Linear Voice-Coil Actuator Current Controller (TIM2 + DMA1 + DAC0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu
a_out [d_ok] [v_ok] d2a
Rok v_ok 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* Voice-coil RL actuator driven by buffered DAC0 command + Rsense shunt
E_drv v_drv 0 VALUE={{V(v_dac0)}}
Lvc v_drv n1 200u
Rvc n1 v_is 8
Rsense v_is 0 1

* Amplified current-sense feedback -> vioarm_adc0
B_is v_is_amp 0 V=min(3.3, V(v_is)*9.0)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is_amp] v_ism jit_adc0
Rm0 v_ism 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_is_amp) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_dac0, v_is, _v_ok = ys
        p2p_d = ptp_in(t, v_dac0, 0.0, 1.2e-3)
        p2p_i = ptp_in(t, v_is, 0.0, 1.2e-3)
        ok = (p2p_d > 1.2) and (p2p_i > 1.0)
        return ok, f"dac0_p2p={p2p_d:.2f}V isense_p2p={p2p_i:.2f}V"

    return build_and_run(
        29, SUITE_NAME, "voice_coil_dac",
        "Voice-coil current ctrl (TIM2+DMA1+DAC0)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 030: Piezo buzzer 2-tone alarm modulator (TIM2 + 2N2222 BJT + D_FW)
# ---------------------------------------------------------------------------
def ex030() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint32_t g_tick = 0U;
static volatile uint32_t g_div = 0U;
static volatile uint32_t g_out = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t t = g_tick++;
    uint32_t half_period = (t < 50U) ? 2U : 5U; /* 25 kHz then 10 kHz */
    g_div++;
    if (g_div >= half_period) {
        g_div = 0U;
        g_out ^= 1U;
        GPIOA_BSRR = g_out ? (1UL << 0) : (1UL << 16);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 50 MHz piezo driver output */
    GPIOA_ODR = 0U;

    /* TIM2 @ 100 kHz tick (72 MHz / 9 / 80) -> 10 us tone divider */
    tim2_init_irq(8U, 79U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex030: Piezo Buzzer 2-Tone Alarm Modulator (TIM2 + 2N2222 BJT + D_FW)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
{_SPICE_2N2222}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_bz] null mcu
a_out [d_bz] [v_bz] d2a
Rg v_bz 0 100k

Rpiezo v_bz v_pz 1k
Cpiezo v_pz 0 10n

* 2N2222 NPN BJT driver for inductive piezo sounder + D_FW flyback clamp
Rb v_bz v_base 1k
Q1 nd v_base 0 Q2N2222
V12 v_12 0 DC 12
Lbz v_12 nb 500u
Rbz nb nd 40
Dfly nd v_12 D_FW

.options method=gear reltol=3e-3
.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bz) v(v_pz) v(nd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bz, v_pz, v_nd = ys
        e1 = _rising_edges(t, v_bz, 50e-6, 400e-6)
        e2 = _rising_edges(t, v_bz, 650e-6, 1000e-6)
        p1 = ptp_in(t, v_pz, 50e-6, 400e-6)
        p2 = ptp_in(t, v_pz, 650e-6, 1000e-6)
        max_nd = float(np.max(v_nd))
        ok = (e1 > e2 + 2) and (e2 >= 2) and (p1 > 0.5) and (p2 > 1.0) and (max_nd < 14.5)
        return ok, f"tone1Edges={e1} tone2Edges={e2} pz1={p1:.2f}V pz2={p2:.2f}V clamp={max_nd:.1f}V"

    return build_and_run(
        30, SUITE_NAME, "piezo_2tone",
        "Piezo 2-tone (TIM2+2N2222+D_FW)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 031: Haptic ERM vibration motor ramp-up/down (TIM2 + 2N2222 BJT + D_FW)
# ---------------------------------------------------------------------------
def ex031() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint32_t g_step = 0U;
static volatile uint32_t g_duty = 2U; /* out of 16 ticks per PWM period */
static volatile int32_t g_dir = 3;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_step & 15U;
    GPIOA_BSRR = (s < g_duty) ? (1UL << 0) : (1UL << 16);
    g_step++;
    if (s == 15U) {
        int32_t nd = (int32_t)g_duty + g_dir;
        if (nd >= 14) { nd = 14; g_dir = -3; }
        if (nd <= 2)  { nd = 2;  g_dir = 3; }
        g_duty = (uint32_t)nd;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 50 MHz ERM PWM output */
    GPIOA_ODR = 0U;

    /* TIM2 @ 200 kHz tick (72 MHz / 9 / 40) -> 12.5 kHz 16-step ERM PWM */
    tim2_init_irq(8U, 39U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex031: Haptic ERM Vibration Motor Envelope (TIM2 + 2N2222 BJT + D_FW)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_2N2222}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_erm] null mcu
a_out [d_erm] [v_erm] d2a
Rg v_erm 0 100k

Rf v_erm v_env 10k
Cf v_env 0 5n

* 3.3 V ERM motor coil driven by 2N2222 NPN BJT + D_FW flyback clamp
Rb v_erm v_base 1k
Q1 nd v_base 0 Q2N2222
V3 v_3 0 DC 3.3
Lerm v_3 ne 100u
Rerm ne nd 15
Dfly nd v_3 D_FW

.options method=gear reltol=3e-3
.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_erm) v(v_env) v(nd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_erm, v_env, v_nd = ys
        early = avg_in(t, v_env, 50e-6, 200e-6)
        peak = float(np.max(v_env[(t >= 200e-6) & (t <= 1.0e-3)]))
        trough = float(np.min(v_env[(t >= 200e-6) & (t <= 1.2e-3)]))
        max_nd = float(np.max(v_nd))
        ok = (peak > early + 0.5) and (peak - trough > 1.2) and (max_nd < 5.5)
        return ok, f"early={early:.2f}V peak={peak:.2f}V trough={trough:.2f}V clamp={max_nd:.1f}V"

    return build_and_run(
        31, SUITE_NAME, "haptic_erm_envelope",
        "Haptic ERM (TIM2+2N2222+D_FW)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 032: Electronic throttle body dual TPS monitor (TIM2 + DMA1 + IRFZ44N)
# ---------------------------------------------------------------------------
def ex032() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint16_t g_tps1_dma = 0U;
static volatile uint16_t g_tps2_dma = 0U;
static volatile uint32_t g_fault = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_SQR3 = 0U;
    uint32_t tps1 = adc1_dma_sample(&g_tps1_dma);
    ADC1_SQR3 = 1U;
    uint32_t tps2 = adc1_dma_sample(&g_tps2_dma);
    int32_t sum_err = (int32_t)(tps1 + tps2) - 4095;
    if (sum_err < 0) sum_err = -sum_err;
    if (sum_err > 500) {
        g_fault = 1U;
    }
    GPIOA_ODR = g_fault ? (1UL << 1) : (1UL << 0);
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000033UL;  /* PA0 OK_EN, PA1 TPS_FAULT */
    GPIOA_ODR = (1UL << 0);
    ADC1_CR2  = (1UL << 8) | 1UL; /* DMA | ADON */

    /* TIM2 @ 100 kHz tick (72 MHz / 9 / 80) -> 10 us dual-TPS check */
    tim2_init_irq(8U, 79U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex032: ETB Dual Redundant TPS Monitor (TIM2 + DMA1 + IRFZ44N + D_FW)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ok d_flt] null mcu
a_out [d_ok d_flt] [v_ok v_flt] d2a
R1 v_ok 0 100k
R2 v_flt 0 100k

* TPS1 sweeps 0.5V -> 2.5V; TPS2 complements until fault at 600us
Vtps1 v_t1 0 PWL(0 0.5  500u 2.5  1m 2.5)
Vtps2 v_t2 0 PWL(0 2.8  500u 0.8  599u 0.8  600u 2.2  1m 2.2)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_t1] v_t1m jit_adc0
a_adc1 [v_t2] v_t2m jit_adc1
Rm0 v_t1m 0 1Meg
Rm1 v_t2m 0 1Meg

* ETB coil enable cutoff via IRFZ44N low-side VDMOS + D_FW flyback clamp
B_gd v_gd 0 V=12.0 * (V(v_ok) / 3.3)
Rgate v_gd v_gate 10
V12 v_12 0 DC 12
Letb v_12 ne 300u
Retb ne nd 10
Dfly nd v_12 D_FW
M1 nd v_gate 0 0 IRFZ44N

.options method=gear reltol=3e-3
.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_t1) v(v_t2) v(v_ok) v(v_flt) v(nd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v1, _v2, v_ok, v_flt, v_nd = ys
        ok_pre = val_at(t, v_ok, 300e-6)
        flt_pre = val_at(t, v_flt, 300e-6)
        ok_post = val_at(t, v_ok, 800e-6)
        flt_post = val_at(t, v_flt, 800e-6)
        nd_pre = val_at(t, v_nd, 300e-6)
        nd_post = val_at(t, v_nd, 800e-6)
        max_nd = float(np.max(v_nd))
        ok = (
            (ok_pre > 3.0) and (flt_pre < 0.2) and (nd_pre < 1.0)
            and (ok_post < 0.2) and (flt_post > 3.0) and (nd_post > 10.0)
            and (max_nd < 14.5)
        )
        return ok, f"pre(OK={ok_pre:.1f},FLT={flt_pre:.1f}) post(OK={ok_post:.1f},FLT={flt_post:.1f}) Vd={nd_pre:.1f}->{nd_post:.1f}V"

    return build_and_run(
        32, SUITE_NAME, "etb_dual_tps",
        "ETB TPS (TIM2+DMA1+IRFZ44N+D_FW)",
        c_code, netlist, 5, verify,
    )


# ---------------------------------------------------------------------------
# 033: Stall-detect power window lift controller (EXTI0 IRQ 6 auto-reverse)
# ---------------------------------------------------------------------------
def ex033() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """\

static volatile uint32_t g_reversing = 0U; /* 0=normal, 1=dead-time, 2=reversing */

void EXTI0_IRQHandler(void) {
    EXTI_PR = (1UL << 0); /* W1C */
    /* Hardware stall/overcurrent comparator tripped -> instant all-OFF dead-time */
    g_reversing = 1U;
    GPIOB_ODR = 0U;         /* break-before-make blanking */
    GPIOA_ODR = (1UL << 2); /* STALL_IND latched */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_reversing == 1U) {
        g_reversing = 2U;
        GPIOB_ODR = (1UL << 1); /* auto-reverse DOWN after 20 us dead-time */
    } else if (g_reversing == 0U) {
        uint32_t up = (GPIOA_IDR >> 1) & 1U;
        if (up) {
            GPIOB_ODR = (1UL << 0); /* lift UP */
            GPIOA_ODR = 0U;
        } else {
            GPIOB_ODR = 0U;
            GPIOA_ODR = 0U;
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    /* PA0=EXTI0 stall comparator in, PA1=UP_CMD in, PA2=STALL_IND out */
    GPIOA_CRL = 0x00000344UL;
    GPIOB_CRL = 0x00000033UL; /* PB0=UP_DRV, PB1=DN_DRV */
    GPIOA_ODR = 0U;
    GPIOB_ODR = 0U;

    /* EXTI0: rising-edge trigger on PA0, unmasked, NVIC IRQ 6 enabled */
    EXTI_RTSR = (1UL << 0);
    EXTI_IMR  = (1UL << 0);
    NVIC_ISER0 = (1UL << 6);

    /* TIM2 @ 50 kHz tick (72 MHz / 9 / 160) -> deterministic command polling */
    tim2_init_irq(8U, 159U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex033: Stall-Detect Power Window Lift Controller (EXTI0 IRQ 6 Auto-Reverse)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

* Analog shunt current sense + comparator -> EXTI0 (PA0); UP_CMD -> PA1
Vis v_isense 0 PWL(0 0.6  449u 0.6  450u 2.7  600u 2.7  601u 0.6  1m 0.6)
B_cmp v_cmp 0 V=V(v_isense) > 2.2 ? 3.3 : 0.0
Vup v_up_cmd 0 PWL(0 0  49u 0  50u 3.3  1m 3.3)
a_in [v_cmp v_up_cmd] [d_cmp d_up_cmd] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1;PA2"] delay=1n)
a_mcu [d_cmp d_up_cmd] [d_up d_dn d_st] null mcu
a_out [d_up d_dn d_st] [v_up v_dn v_st] d2a
R1 v_up 0 100k
R2 v_dn 0 100k
R3 v_st 0 100k

E_va v_a 0 VALUE={{12.0 * (V(v_up) / 3.3)}}
E_vb v_b 0 VALUE={{12.0 * (V(v_dn) / 3.3)}}
Rmot v_a n1 8
Lmot n1 v_b 300u
B_vmot v_mot 0 V=V(v_a) - V(v_b)

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mot) v(v_st) v(v_up) v(v_dn)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mot, v_st, v_up, v_dn = ys
        up_v = val_at(t, v_mot, 250e-6)
        st_pre = val_at(t, v_st, 250e-6)
        rev_v = val_at(t, v_mot, 750e-6)
        st_post = val_at(t, v_st, 750e-6)
        overlap = float(np.max(v_up * v_dn))
        ok = (
            (up_v > 10.0) and (st_pre < 0.2)
            and (rev_v < -10.0) and (st_post > 3.0)
            and (overlap < 1.5)
        )
        return ok, f"UP={up_v:+.1f}V STpre={st_pre:.1f}V REV={rev_v:+.1f}V STpost={st_post:.1f}V ovlp={overlap:.2f}"

    return build_and_run(
        33, SUITE_NAME, "window_stall_autorev",
        "Power window stall (EXTI0 auto-rev)",
        c_code, netlist, 4, verify,
    )


# ---------------------------------------------------------------------------
# 034: Regenerative braking bus-boost monitor (TIM2 + DMA1 + IRFZ44N dump)
# ---------------------------------------------------------------------------
def ex034() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """\

static volatile uint16_t g_vbus_dma = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t vbus = adc1_dma_sample(&g_vbus_dma);
    uint32_t odr = 0U;
    if (vbus > 2360U) { /* > 1.9 V scaled -> regen boost active */
        odr |= (1UL << 0);
    }
    if (vbus > 3226U) { /* > 2.6 V scaled -> over-voltage clamp MOSFET */
        odr |= (1UL << 1);
    }
    GPIOA_ODR = odr;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000033UL;  /* PA0 REGEN_EN, PA1 DUMP_CLAMP */
    GPIOA_ODR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kHz tick (72 MHz / 9 / 80) -> 10 us bus monitor */
    tim2_init_irq(8U, 79U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex034: Regenerative Braking Bus-Boost Monitor (TIM2 + DMA1 + IRFZ44N Dump)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
{_SPICE_IRFZ44N}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_reg d_dmp] null mcu
a_out [d_reg d_dmp] [v_reg v_dmp] d2a
R1 v_reg 0 100k
R2 v_dmp 0 100k

* Scaled DC bus voltage: 1.2V normal -> 2.2V regen -> 2.9V overvolt -> 1.2V normal
Vbus v_bus_s 0 PWL(0 1.2  250u 1.2  400u 2.2  600u 2.2  720u 2.9  850u 2.9  950u 1.2  1m 1.2)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bus_s] v_bm jit_adc0
Rm0 v_bm 0 1Meg

* Dump brake resistor switched by real IRFZ44N VDMOS on 24V DC bus
B_gd v_gd 0 V=12.0 * (V(v_dmp) / 3.3)
Rgate v_gd v_gate 10
V24 v_24 0 DC 24
Rbrk v_24 nb 10
M1 nb v_gate 0 0 IRFZ44N

.options method=gear reltol=3e-3
.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bus_s) v(v_reg) v(v_dmp) v(nb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vb, v_reg, v_dmp, v_nb = ys
        r_norm = val_at(t, v_reg, 150e-6)
        d_norm = val_at(t, v_dmp, 150e-6)
        r_reg = val_at(t, v_reg, 500e-6)
        d_reg = val_at(t, v_dmp, 500e-6)
        r_ov = val_at(t, v_reg, 780e-6)
        d_ov = val_at(t, v_dmp, 780e-6)
        nb_ov = val_at(t, v_nb, 780e-6)
        nb_norm = val_at(t, v_nb, 150e-6)
        ok = (
            (r_norm < 0.2) and (d_norm < 0.2) and (nb_norm > 22.0)
            and (r_reg > 3.0) and (d_reg < 0.2)
            and (r_ov > 3.0) and (d_ov > 3.0) and (nb_ov < 2.0)
        )
        return ok, f"Norm({r_norm:.1f},{d_norm:.1f}) Regen({r_reg:.1f},{d_reg:.1f}) OV({r_ov:.1f},{d_ov:.1f}) Vd={nb_ov:.2f}V"

    return build_and_run(
        34, SUITE_NAME, "regen_bus_boost",
        "Regen bus monitor (TIM2+DMA1+IRFZ44N)",
        c_code, netlist, 4, verify,
    )


ALL_RUNNERS = [
    ex018, ex019, ex020, ex021, ex022, ex023, ex024, ex025, ex026,
    ex027, ex028, ex029, ex030, ex031, ex032, ex033, ex034,
]

if __name__ == "__main__":
    results = run_suite(SUITE_NAME, ALL_RUNNERS)
    raise SystemExit(0 if all(r.passed for r in results) else 1)
