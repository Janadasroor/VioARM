#!/usr/bin/env python3
"""Suite 5 (Examples 069-084): LED Drivers, Lighting & HMI.

All 16 examples compile bare-metal C with `-Wall -Wextra` to CubeIDE 0x0800_0000
Intel HEX files and co-simulate against real VioMATRIXC SPICE circuits.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_05_lighting_led_hmi"


# Shared verified SPICE device models (VioMATRIXC)
_SPICE_IRFZ44N = (
    ".model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22 "
    "Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)"
)
_SPICE_SCHOTTKY = ".model D_sch D(Is=1e-5 N=1.05 Rs=0.05 Cjo=200p BV=40)"
_SPICE_2N2222 = ".model Q2N2222 NPN(Is=1e-14 Bf=200 Vaf=100 Ikf=0.3 Rc=1 Rb=10)"

def _stm32_head(exti0: bool = False, tim2: bool = False) -> str:
    exti0_decl = "void EXTI0_IRQHandler(void);" if exti0 else ""
    tim2_decl = "void TIM2_IRQHandler(void);" if tim2 else ""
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
#define TIM2_CCMR1   REG32(0x40000018UL)
#define TIM2_CCER    REG32(0x40000020UL)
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
{exti0_decl}
{tim2_decl}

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
    TIM2_PSC  = psc;
    TIM2_ARR  = arr;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1U;
}}

static inline void dma1_ch1_adc_init(volatile uint16_t *buf, uint32_t len) {{
    RCC_AHBENR  |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 9);
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)buf;
    DMA1_CNDTR1 = len;
    /* MSIZE=16b, PSIZE=16b, MINC=1, CIRC=1, EN=1 */
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);
    ADC1_SQR3   = 0U;
    ADC1_CR2    = (1UL << 8) | 1UL; /* DMA | ADON */
}}

void Reset_Handler(void) {{
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
    sysclk_72mhz_init();
    app_main();
    for (;;) {{ __asm__ volatile("wfi"); }}
}}
"""


# ---------------------------------------------------------------------------
# 069: Constant-current buck LED driver (72 MHz, TIM2 IRQ 28 PWM, DMA1_CH1, IRFZ44N VDMOS)
# ---------------------------------------------------------------------------
def ex069_cc_led_driver() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_phase = 0U;
static volatile uint32_t g_duty  = 24U; /* out of 32 */
static volatile int32_t  g_integ = 24 << 8;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t p = g_phase;
    GPIOA_BSRR = (p < g_duty) ? (1UL << 0) : (1UL << 16);
    if (p == 0U || p == 16U) {
        /* Trigger ADC1 CH0 -> DMA1_CH1 fills g_adc_buf[] twice per PWM period */
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
    g_phase = (p + 1U) & 31U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = 50 MHz PP buck PWM */
    DAC_CR = (1UL << 0);
    /* Target I_led = 350 mA across 1.0 Ohm shunt x 5x amp = 1.75 V (code 2172) */
    const int32_t sp = 2172;
    DAC_DHR12R1 = (uint32_t)sp;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    /* TIM2: 72 MHz / 9 = 8 MHz, ARR = 19 -> 400 kHz tick / 32 = 12.5 kHz PWM */
    tim2_init_irq(8U, 19U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        int32_t meas = (int32_t)(g_adc_buf[0] + g_adc_buf[1]) >> 1;
        int32_t err = sp - meas;
        g_integ += (err >> 2);
        if (g_integ < (2 << 8))  g_integ = (2 << 8);
        if (g_integ > (30 << 8)) g_integ = (30 << 8);
        int32_t d = (err >> 7) + (g_integ >> 8);
        if (d < 2)  d = 2;
        if (d > 30) d = 30;
        g_duty = (uint32_t)d;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex069: Constant-Current Buck LED Driver (IRFZ44N VDMOS + 3-LED String + Line Step)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

{_SPICE_IRFZ44N}
{_SPICE_SCHOTTKY}
.model d_led D(Is=5e-26 N=2.0 Rs=0.1 Cjo=50p)

.options method=gear reltol=3e-3

* High-side 12 V gate driver referenced to switch node v_sw
B_drv g_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
R_g g_drv g_sw 10

* Supply voltage step: 12 V -> 16 V at t = 2.0 ms
V_in v_in 0 PWL(0 12  1.98m 12  2.02m 16  4.2m 16)

* Buck power stage: IRFZ44N VDMOS + Schottky + L=220 uH + C=10 uF
M_sw v_in g_sw v_sw v_sw IRFZ44N
D_fw 0 v_sw D_sch
R_dcr v_sw v_l 0.15
L_bk v_l v_out 220u
R_esr v_out v_c 0.05
C_bk v_c 0 10u

* 3-diode white LED string (~9 V) + 1.0 Ohm shunt sense resistor
D_led1 v_out v_l1 d_led
D_led2 v_l1 v_l2 d_led
D_led3 v_l2 v_sh d_led
R_sh v_sh 0 1.0

* 5x current-sense amplifier -> vioarm_adc0 (350 mA -> 1.75 V)
B_isns v_isns 0 V = max(0, min(3.3, V(v_sh) * 5.0))
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_isns] v_ish_m jit_adc0
Rm0 v_ish_m 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

.tran 2u 4.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_sh) v(v_sp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_in, v_sh, v_sp = ys
        i_pre = avg_in(t, v_sh, 1.3e-3, 1.95e-3)  # R_sh = 1.0 Ohm -> V(v_sh) == I_led (A)
        i_post = avg_in(t, v_sh, 3.3e-3, 4.15e-3)
        vin_pre = avg_in(t, v_in, 1.3e-3, 1.95e-3)
        vin_post = avg_in(t, v_in, 3.3e-3, 4.15e-3)
        sp_v = val_at(t, v_sp, 1.5e-3)
        i_tgt = sp_v / 5.0
        reg_err = abs(i_post - i_pre) / max(i_pre, 1e-6)
        ok = (
            (vin_post > vin_pre + 3.0)
            and (0.20 <= i_pre <= 0.50)
            and (0.20 <= i_post <= 0.50)
            and (reg_err < 0.25)
        )
        return ok, (
            f"Vin={vin_pre:.1f}->{vin_post:.1f}V, "
            f"Ipre={i_pre*1e3:.0f}mA, Ipost={i_post*1e3:.0f}mA "
            f"(tgt={i_tgt*1e3:.0f}mA, d={reg_err*100:.1f}%)"
        )

    return build_and_run(
        69, SUITE, "cc_led_driver", "069. CC Buck LED (TIM2+DMA+IRFZ44N)", c_code, netlist, 3, verify
    )


# ---------------------------------------------------------------------------
# 070: RGB LED color mixer (TIM2 IRQ 28 PWM + 3x 2N2222 NPN low-side drivers)
# ---------------------------------------------------------------------------
def ex070_rgb_mixer() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint32_t g_phase = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_phase;
    uint32_t out = 0U;
    if (s < 6U)  out |= (1UL << 0); /* R: 18.8% */
    if (s < 16U) out |= (1UL << 1); /* G: 50.0% */
    if (s < 27U) out |= (1UL << 2); /* B: 84.4% */
    GPIOA_ODR = out;
    g_phase = (s + 1U) & 31U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000333UL;  /* PA0=R, PA1=G, PA2=B (50 MHz PP) */
    tim2_init_irq(8U, 19U);    /* Hardware TIM2 IRQ 28 PWM */
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex070: RGB LED 3-Channel Hardware PWM + 3x 2N2222 NPN Low-Side Drivers
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_r d_g d_b] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_r d_g d_b] [v_pr v_pg v_pb] d2a

{_SPICE_2N2222}
.model d_red D(Is=1e-14 N=1.8)
.model d_grn D(Is=1e-16 N=2.0)
.model d_blu D(Is=1e-18 N=2.2)

Vled v_led_sup 0 DC 5.0

* Red channel: 2N2222 low-side switch + 100 Ohm current limit + shunt
Rb_r v_pr b_r 1k
Q_r c_r b_r e_r Q2N2222
Re_r e_r 0 10
Dr_led v_led_sup a_r d_red
Rc_r a_r c_r 100

* Green channel
Rb_g v_pg b_g 1k
Q_g c_g b_g e_g Q2N2222
Re_g e_g 0 10
Dg_led v_led_sup a_g d_grn
Rc_g a_g c_g 100

* Blue channel
Rb_b v_pb b_b 1k
Q_b c_b b_b e_b Q2N2222
Re_b e_b 0 10
Db_led v_led_sup a_b d_blu
Rc_b a_b c_b 100

* Linear RC-averaged PWM duty monitors
Rrm v_pr v_rm 2k
Crm v_rm 0 10n
Rgm v_pg v_gm 2k
Cgm v_gm 0 10n
Rbm v_pb v_bm 2k
Cbm v_bm 0 10n

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rm) v(v_gm) v(v_bm) v(e_b)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_r, v_g, v_b, e_b = ys
        r = avg_in(t, v_r, 400e-6, 1.15e-3)
        g = avg_in(t, v_g, 400e-6, 1.15e-3)
        b = avg_in(t, v_b, 400e-6, 1.15e-3)
        ib_ma = avg_in(t, e_b, 400e-6, 1.15e-3) / 10.0 * 1e3
        ok = (r > 0.25) and (g > r + 0.6) and (b > g + 0.6) and (b < 3.2) and (ib_ma > 5.0)
        return ok, f"R={r:.2f}V, G={g:.2f}V, B={b:.2f}V, I_B={ib_ma:.1f}mA"

    return build_and_run(
        70, SUITE, "rgb_mixer", "070. RGB 3-Ch PWM (TIM2+3x 2N2222)", c_code, netlist, 4, verify
    )


# ---------------------------------------------------------------------------
# 071: Breathing status LED driver (TIM2 IRQ 28 ramp + 2N2222 NPN + 2-LED string)
# ---------------------------------------------------------------------------
def ex071_breathing_led() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint32_t g_phase = 0U;
static volatile int32_t  g_duty  = 0;
static volatile int32_t  g_dir   = 4;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_phase;
    GPIOA_BSRR = ((int32_t)s < g_duty) ? (1UL << 0) : (1UL << 16);
    if (s == 31U) {
        g_duty += g_dir;
        if (g_duty >= 32) {
            g_duty = 32;
            g_dir = -4;
        } else if (g_duty <= 0) {
            g_duty = 0;
            g_dir = 4;
        }
    }
    g_phase = (s + 1U) & 31U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = PWM */
    tim2_init_irq(8U, 19U);    /* Hardware TIM2 IRQ 28 */
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex071: Breathing Status LED Driver (TIM2 IRQ 28 + 2N2222 NPN + 2-LED String)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

{_SPICE_2N2222}
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)

Vsup v_sup 0 DC 5.0
Rb v_pwm b_q 1k
Q_led c_q b_q e_sh Q2N2222
R_sh e_sh 0 10
D_led1 v_sup m_l d_led
D_led2 m_l c_q d_led

Rfm v_pwm v_avgm 1.5k
Cfm v_avgm 0 10n

.tran 2u 1.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_avgm) v(e_sh)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_avg, e_sh = ys
        mask = t >= 100e-6
        lo = float(np.min(v_avg[mask]))
        hi = float(np.max(v_avg[mask]))
        span = hi - lo
        i_ptp_ma = ptp_in(t, e_sh, 100e-6, 1.75e-3) / 10.0 * 1e3
        ok = (span > 1.8) and (lo < 0.7) and (hi > 2.3) and (i_ptp_ma > 20.0)
        return ok, f"Vavg min={lo:.2f}V max={hi:.2f}V span={span:.2f}V, Iled_ptp={i_ptp_ma:.0f}mA"

    return build_and_run(
        71, SUITE, "breathing_led", "071. Breathing LED (TIM2+2N2222)", c_code, netlist, 2, verify
    )


# ---------------------------------------------------------------------------
# 072: High-power COB LED thermal derating (TIM2 + DMA1_CH1 + IRFZ44N VDMOS)
# ---------------------------------------------------------------------------
def ex072_cob_thermal_derating() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_ntc_buf[2];
static volatile uint32_t g_phase  = 0U;
static volatile uint32_t g_duty   = 29U;
static volatile uint32_t g_derate = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_phase;
    uint32_t pwm = (s < g_duty) ? 1U : 0U;
    GPIOA_ODR = pwm | (g_derate << 1);
    if (s == 0U || s == 16U) {
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
    g_phase = (s + 1U) & 31U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = PWM, PA1 = DERATE_FLAG */
    dma1_ch1_adc_init(g_ntc_buf, 2U);
    tim2_init_irq(8U, 19U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t t_adc = (uint32_t)(g_ntc_buf[0] + g_ntc_buf[1]) >> 1;
        if (t_adc < 1490U) {
            g_duty = 29U;   /* Cool (<1.2V): ~90% */
            g_derate = 0U;
        } else if (t_adc < 2480U) {
            g_duty = 16U;   /* Warm (1.2..2.0V): 50% */
            g_derate = 1U;
        } else {
            g_duty = 6U;    /* Hot (>2.0V): ~19% */
            g_derate = 1U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex072: High-Power COB LED Thermal Derating (TIM2 + DMA1_CH1 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_der] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_der] [v_pwm v_der] d2a
Rder v_der 0 100k

{_SPICE_IRFZ44N}
.model d_cob D(Is=5e-26 N=2.0 Rs=0.2)

* 12 V low-side gate driver for IRFZ44N VDMOS
B_gdrv g_drv 0 V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg g_drv g_mos 10

* 12 V rail -> 3-LED COB series string -> IRFZ44N -> 1.0 Ohm shunt
Vsup v_sup 0 DC 12.0
Rcob v_sup a_c1 5.0
D_c1 a_c1 a_c2 d_cob
D_c2 a_c2 a_c3 d_cob
D_c3 a_c3 d_mos d_cob
M_cob d_mos g_mos s_mos s_mos IRFZ44N
R_sh s_mos 0 1.0

Rfm v_pwm v_avgm 1k
Cfm v_avgm 0 10n

* Swept NTC temp voltage: Cool (0.6V) -> Warm (1.6V) -> Hot (2.8V)
Vtemp v_temp 0 PWL(0 0.6  450u 0.6  500u 1.6  950u 1.6  1.0m 2.8  1.8m 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_tm jit_adc0
Rm0 v_tm 0 1Meg

.tran 2u 1.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_avgm) v(s_mos) v(v_der)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_avg, s_mos, v_der = ys
        cool = avg_in(t, v_avg, 180e-6, 420e-6)
        warm = avg_in(t, v_avg, 700e-6, 950e-6)
        hot = avg_in(t, v_avg, 1.40e-3, 1.78e-3)
        i_cool = avg_in(t, s_mos, 180e-6, 420e-6) * 1e3
        i_warm = avg_in(t, s_mos, 700e-6, 950e-6) * 1e3
        i_hot = avg_in(t, s_mos, 1.40e-3, 1.78e-3) * 1e3
        d_cool = val_at(t, v_der, 250e-6)
        d_hot = val_at(t, v_der, 1.3e-3)
        ok = (
            (cool > 2.4)
            and (warm < cool - 0.6)
            and (hot < warm - 0.5)
            and (i_cool > i_warm)
            and (i_warm > i_hot)
            and (d_cool < 0.3)
            and (d_hot > 3.0)
        )
        return ok, (
            f"Cool={cool:.2f}V({i_cool:.0f}mA), Warm={warm:.2f}V({i_warm:.0f}mA), "
            f"Hot={hot:.2f}V({i_hot:.0f}mA), Derate={d_cool:.1f}->{d_hot:.1f}V"
        )

    return build_and_run(
        72, SUITE, "cob_thermal_derating", "072. COB Thermal (TIM2+DMA+IRFZ44N)", c_code, netlist, 3, verify
    )


# ---------------------------------------------------------------------------
# 073: 4-button resistor-ladder ADC keypad decoder (TIM2 + DMA1_CH1 + RC + LEDs)
# ---------------------------------------------------------------------------
def ex073_adc_keypad() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00003333UL;  /* PA0..PA3 decoded key LEDs (50 MHz PP) */
    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 19U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t v = (uint32_t)(g_adc_buf[0] + g_adc_buf[1]) >> 1;
        uint32_t out = 0U;
        if (v >= 434U && v < 1180U)       out = (1UL << 0); /* K1 ~0.6V */
        else if (v >= 1180U && v < 2048U) out = (1UL << 1); /* K2 ~1.3V */
        else if (v >= 2048U && v < 2917U) out = (1UL << 2); /* K3 ~2.0V */
        else if (v >= 2917U)              out = (1UL << 3); /* K4 ~2.8V */
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex073: 4-Button Resistor-Ladder ADC Keypad Decoder (TIM2 + DMA1_CH1 + RC + LEDs)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_k1 d_k2 d_k3 d_k4] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_k1 d_k2 d_k3 d_k4] [v_k1 v_k2 v_k3 v_k4] d2a
Rk1 v_k1 0 100k
Rk2 v_k2 0 100k
Rk3 v_k3 0 100k
Rk4 v_k4 0 100k

* 4 decoded key indicator LEDs
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)
Rl1 v_k1 a_l1 330
Dl1 a_l1 0 d_led
Rl2 v_k2 a_l2 330
Dl2 a_l2 0 d_led
Rl3 v_k3 a_l3 330
Dl3 a_l3 0 d_led
Rl4 v_k4 a_l4 330
Dl4 a_l4 0 d_led

* Resistor-ladder node voltages for None, K1, K2, K3, K4 + RC debounce filter
Vpad v_pad 0 PWL(0 0.0  180u 0.0  185u 0.6  360u 0.6  365u 1.3  540u 1.3  545u 2.0  720u 2.0  725u 2.8  1.0m 2.8)
Rser v_pad v_adc 1k
Cpad v_adc 0 500p
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_adc] v_adc_m jit_adc0
Rm0 v_adc_m 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_k1) v(v_k2) v(v_k3) v(v_k4)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        s0 = [val_at(t, y, 100e-6) > 2.5 for y in ys]
        s1 = [val_at(t, y, 280e-6) > 2.5 for y in ys]
        s2 = [val_at(t, y, 460e-6) > 2.5 for y in ys]
        s3 = [val_at(t, y, 640e-6) > 2.5 for y in ys]
        s4 = [val_at(t, y, 860e-6) > 2.5 for y in ys]
        ok = (
            s0 == [False, False, False, False]
            and s1 == [True, False, False, False]
            and s2 == [False, True, False, False]
            and s3 == [False, False, True, False]
            and s4 == [False, False, False, True]
        )
        return ok, f"None={int(any(s0))}, K1={int(s1[0])}, K2={int(s2[1])}, K3={int(s3[2])}, K4={int(s4[3])}"

    return build_and_run(
        73, SUITE, "adc_keypad", "073. ADC Keypad (TIM2+DMA+LEDs)", c_code, netlist, 4, verify
    )


# ---------------------------------------------------------------------------
# 074: Quadrature rotary encoder (PA0/PA1 A/B -> direction + step toggle)
# ---------------------------------------------------------------------------
def ex074_quad_encoder() -> ExampleResult:
    c_code = _stm32_head(exti0=True) + """
static volatile uint32_t g_prev = 0U;
static volatile uint32_t g_dir  = 0U;
static volatile uint32_t g_step = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    uint32_t curr = GPIOA_IDR & 0x3U;
    uint32_t prev = g_prev;
    if (curr != prev) {
        /* On PA0 edge: B==0 on rising A or B==1 on falling A => CW */
        uint32_t a = curr & 1U;
        uint32_t b = (curr >> 1) & 1U;
        g_dir = (a ^ b) ? 1U : 0U;
        g_step ^= 1U;
        g_prev = curr;
        GPIOB_ODR = g_dir | (g_step << 1);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000044UL; /* PA0=A, PA1=B input */
    GPIOB_CRL = 0x00000033UL; /* PB0=DIR, PB1=STEP_TOGGLE output */
    g_prev = GPIOA_IDR & 0x3U;

    /* EXTI0: rising & falling edge on PA0 (IRQ 6) */
    EXTI_RTSR = 1U;
    EXTI_FTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex074: Quadrature Rotary Encoder (EXTI0 IRQ 6 + WFI)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* CW: (0,0)->(1,0)->(1,1)->(0,1)->(0,0) on 0..450u; CCW: (0,0)->(0,1)->(1,1)->(1,0)->(0,0) on 550..950u
Va v_a 0 PWL(0 0  99u 0  100u 3.3  299u 3.3  300u 0  649u 0  650u 3.3  849u 3.3  850u 0  1m 0)
Vb v_b 0 PWL(0 0  199u 0 200u 3.3  399u 3.3  400u 0  549u 0  550u 3.3  749u 3.3  750u 0  1m 0)
a_in [v_a v_b] [d_a d_b] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_a d_b] [d_dir d_step] null mcu

a_out [d_dir d_step] [v_dir v_step] d2a
Rdir v_dir 0 100k
Rstp v_step 0 100k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dir) v(v_step)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_dir, v_step = ys
        cw_dir = val_at(t, v_dir, 350e-6)
        ccw_dir = val_at(t, v_dir, 800e-6)
        edges = int(np.sum(np.abs(np.diff((v_step > 1.65).astype(int)))))
        ok = (cw_dir > 2.5) and (ccw_dir < 0.5) and (edges >= 4)
        return ok, f"CW_dir={cw_dir:.1f}V, CCW_dir={ccw_dir:.1f}V, step_edges={edges}"

    return build_and_run(
        74, SUITE, "quad_encoder", "074. Quadrature Enc (EXTI0 IRQ6+WFI)", c_code, netlist, 2, verify
    )


# ---------------------------------------------------------------------------
# 075: Push-button debouncer (EXTI0 IRQ 6 edge + TIM2 IRQ 28 qualification)
# ---------------------------------------------------------------------------
def ex075_debouncer() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint32_t g_stable = 0U;
static volatile uint32_t g_cand   = 0U;
static volatile uint32_t g_qual   = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    uint32_t raw = GPIOA_IDR & 1U;
    if (raw != g_stable) {
        g_cand = raw;
        g_qual = 1U;
        TIM2_CR1 = 0U;
        (*(volatile uint32_t *)0x40000024UL) = 0U; /* TIM2_CNT */
        TIM2_SR  = 0U;
        TIM2_CR1 = 1U; /* start qualification window */
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_qual != 0U) {
        uint32_t raw = GPIOA_IDR & 1U;
        if (raw == g_cand) {
            g_stable = raw;
            GPIOB_ODR = g_stable;
        }
        g_qual = 0U;
    }
    TIM2_CR1 = 0U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    RCC_APB1ENR |= (1UL << 0); /* TIM2 */
    GPIOA_CRL = 0x00000004UL; /* PA0 = raw button input */
    GPIOB_CRL = 0x00000003UL; /* PB0 = debounced output */
    GPIOB_ODR = 0U;

    /* TIM2 one-shot qualification window: 72 MHz / 72 = 1 MHz, ARR = 44 -> 45 us (>10 us bounce) */
    TIM2_PSC  = 71U;
    TIM2_ARR  = 44U;
    TIM2_DIER = 1U;
    TIM2_CR1  = 0U;

    /* EXTI0: rising & falling edge on PA0 */
    EXTI_RTSR = 1U;
    EXTI_FTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex075: Push-Button Debouncer (EXTI0 IRQ 6 + TIM2 IRQ 28 Qualification)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Two narrow bounce glitches (100..110u, 140..150u), then real press (300..680u), then release
Vbtn v_btn 0 PWL(0 0  99u 0  100u 3.3  110u 3.3  111u 0  139u 0  140u 3.3  150u 3.3  151u 0  299u 0  300u 3.3  680u 3.3  681u 0  1m 0)
a_in [v_btn] [d_btn] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_btn] [d_deb] null mcu

a_out [d_deb] [v_deb] d2a
Rdeb v_deb 0 100k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_btn) v(v_deb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_deb = ys
        glitch_max = float(np.max(v_deb[(t >= 0) & (t <= 260e-6)]))
        press_v = val_at(t, v_deb, 580e-6)
        rel_v = val_at(t, v_deb, 950e-6)
        ok = (glitch_max < 0.5) and (press_v > 2.8) and (rel_v < 0.5)
        return ok, f"GlitchMax={glitch_max:.2f}V, Press={press_v:.1f}V, Release={rel_v:.1f}V"

    return build_and_run(
        75, SUITE, "debouncer", "075. Debouncer (EXTI0+TIM2 Qual)", c_code, netlist, 2, verify
    )


# ---------------------------------------------------------------------------
# 076: 4-LED bargraph voltmeter (TIM2 + DMA1_CH1 + RC + LEDs)
# ---------------------------------------------------------------------------
def ex076_bargraph_voltmeter() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00003333UL;  /* PA0..PA3 bargraph LEDs (50 MHz PP) */
    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 19U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t v = (uint32_t)(g_adc_buf[0] + g_adc_buf[1]) >> 1;
        uint32_t bar = 0U;
        if (v > 745U)  bar |= (1UL << 0); /* > 0.6 V */
        if (v > 1613U) bar |= (1UL << 1); /* > 1.3 V */
        if (v > 2482U) bar |= (1UL << 2); /* > 2.0 V */
        if (v > 3351U) bar |= (1UL << 3); /* > 2.7 V */
        GPIOA_ODR = bar;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex076: 4-LED Bargraph Voltmeter (TIM2 + DMA1_CH1 + RC + LEDs)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_b0 d_b1 d_b2 d_b3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_b0 d_b1 d_b2 d_b3] [v_b0 v_b1 v_b2 v_b3] d2a
Rb0 v_b0 0 100k
Rb1 v_b1 0 100k
Rb2 v_b2 0 100k
Rb3 v_b3 0 100k

* 4 bargraph indicator LEDs
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)
Rl0 v_b0 a_l0 330
Dl0 a_l0 0 d_led
Rl1 v_b1 a_l1 330
Dl1 a_l1 0 d_led
Rl2 v_b2 a_l2 330
Dl2 a_l2 0 d_led
Rl3 v_b3 a_l3 330
Dl3 a_l3 0 d_led

Vin v_in 0 PWL(0 0.2  180u 0.2  185u 0.9  360u 0.9  365u 1.6  540u 1.6  545u 2.3  720u 2.3  725u 3.0  1.0m 3.0)
Rser v_in v_adc 1k
Cin v_adc 0 500p
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_adc] v_in_m jit_adc0
Rm0 v_in_m 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_b0) v(v_b1) v(v_b2) v(v_b3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        def code_at(ts: float) -> int:
            return sum((1 << i) for i, y in enumerate(ys) if val_at(t, y, ts) > 2.5)
        c = [code_at(100e-6), code_at(280e-6), code_at(460e-6), code_at(640e-6), code_at(860e-6)]
        ok = c == [0x0, 0x1, 0x3, 0x7, 0xF]
        return ok, f"Codes={[hex(x) for x in c]}"

    return build_and_run(
        76, SUITE, "bargraph_voltmeter", "076. Bargraph (TIM2+DMA+LEDs)", c_code, netlist, 4, verify
    )


# ---------------------------------------------------------------------------
# 077: Traffic-light timed state machine (TIM2 IRQ 28 + 3x 2N2222)
# ---------------------------------------------------------------------------
def ex077_traffic_light() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint32_t g_state = 0U; /* 0=G, 1=Y, 2=R */
static volatile uint32_t g_cnt   = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_state;
    uint32_t c = g_cnt + 1U;
    if (s == 0U) {
        GPIOA_ODR = (1UL << 0); /* GREEN */
        if (c >= 10U) { g_state = 1U; c = 0U; }
    } else if (s == 1U) {
        GPIOA_ODR = (1UL << 1); /* YELLOW */
        if (c >= 6U) { g_state = 2U; c = 0U; }
    } else {
        GPIOA_ODR = (1UL << 2); /* RED */
        if (c >= 10U) { g_state = 0U; c = 0U; }
    }
    g_cnt = c;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000333UL;  /* PA0=G, PA1=Y, PA2=R (50 MHz PP) */
    GPIOA_ODR = (1UL << 0);    /* Start on GREEN */
    /* TIM2: 72 MHz / 72 = 1 MHz, ARR = 19 -> 20 us tick (520 us full cycle) */
    tim2_init_irq(71U, 19U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex077: Traffic-Light Timed State Machine (TIM2 IRQ 28 + 3x 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_g d_y d_r] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_g d_y d_r] [v_g v_y v_r] d2a
Rg v_g 0 100k
Ry v_y 0 100k
Rr v_r 0 100k

{_SPICE_2N2222}
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)

Vsup v_sup 0 DC 5.0

* Green channel: 2N2222 low-side driver
Rbg v_g b_g 1k
Q_g c_g b_g e_g Q2N2222
Reg e_g 0 10
Dg_led v_sup a_g d_led
Rcg a_g c_g 100

* Yellow channel: 2N2222 low-side driver
Rby v_y b_y 1k
Q_y c_y b_y e_y Q2N2222
Rey e_y 0 10
Dy_led v_sup a_y d_led
Rcy a_y c_y 100

* Red channel: 2N2222 low-side driver
Rbr v_r b_r 1k
Q_r c_r b_r e_r Q2N2222
Rer e_r 0 10
Dr_led v_sup a_r d_led
Rcr a_r c_r 100

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_g) v(v_y) v(v_r)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vg, vy, vr = ys
        # Find first active state transition order
        states: list[str] = []
        for i in range(len(t)):
            g, y, r = vg[i] > 2.5, vy[i] > 2.5, vr[i] > 2.5
            s = "G" if (g and not y and not r) else "Y" if (y and not g and not r) else "R" if (r and not g and not y) else "?"
            if s != "?" and (not states or states[-1] != s):
                states.append(s)
        ok = (len(states) >= 3) and ("G" in states and "Y" in states and "R" in states)
        # Check G -> Y -> R sequence appears
        seq_str = "".join(states)
        ok = ok and ("GYR" in seq_str)
        return ok, f"Sequence={seq_str[:12]}"

    return build_and_run(
        77, SUITE, "traffic_light", "077. Traffic (TIM2+3x 2N2222)", c_code, netlist, 3, verify
    )


# ---------------------------------------------------------------------------
# 078: Emergency strobe double-flash beacon (TIM2 IRQ 28 + 2x 2N2222)
# ---------------------------------------------------------------------------
def ex078_emergency_strobe() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t t = g_tick;
    if (t < 2U || (t >= 4U && t < 6U)) {
        GPIOA_ODR = (1UL << 0); /* Double-flash burst */
    } else if (t < 4U) {
        GPIOA_ODR = 0U;         /* Inter-flash dark gap */
    } else {
        GPIOA_ODR = (1UL << 1); /* Quiet gap w/ alt beacon */
    }
    g_tick = (t + 1U) & 15U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = STROBE, PA1 = ALT_BEACON (50 MHz PP) */
    /* TIM2: 72 MHz / 72 = 1 MHz, ARR = 19 -> 20 us tick (320 us burst cycle) */
    tim2_init_irq(71U, 19U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex078: Emergency Strobe Double-Flash Beacon (TIM2 IRQ 28 + 2x 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_st d_alt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_st d_alt] [v_st v_alt] d2a
Rst v_st 0 100k
Ralt v_alt 0 100k

{_SPICE_2N2222}
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)

Vsup v_sup 0 DC 5.0

* Strobe LED low-side 2N2222 driver
Rb_st v_st b_st 1k
Q_st c_st b_st e_st Q2N2222
Re_st e_st 0 10
D_st v_sup a_st d_led
Rc_st a_st c_st 100

* Alt beacon LED low-side 2N2222 driver
Rb_alt v_alt b_alt 1k
Q_alt c_alt b_alt e_alt Q2N2222
Re_alt e_alt 0 10
D_alt v_sup a_alt d_led
Rc_alt a_alt c_alt 100

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_st) v(v_alt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_st, v_alt = ys
        hi = (v_st > 2.0).astype(int)
        rises = int(np.sum(np.diff(hi) == 1))
        alt_edges = int(np.sum(np.abs(np.diff((v_alt > 2.0).astype(int)))))
        ok = (rises >= 2) and (alt_edges >= 2)
        return ok, f"StrobePulses={rises}, AltEdges={alt_edges}"

    return build_and_run(
        78, SUITE, "emergency_strobe", "078. Strobe (TIM2+2x 2N2222)", c_code, netlist, 2, verify
    )


# ---------------------------------------------------------------------------
# 079: Capacitive touch RC charge-time detector (TIM2 + DMA1_CH1 + 2N2222 LED)
# ---------------------------------------------------------------------------
def ex079_cap_touch() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[1];
static volatile uint32_t g_state = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_state;
    if (s == 0U || s == 1U) {
        /* 30 us discharge phase */
        GPIOA_ODR = 0U;
    } else if (s == 2U) {
        /* 15 us RC charge phase */
        GPIOA_ODR = 1U;
    } else {
        /* End of charge window: trigger ADC1 -> DMA1_CH1 while PA0 still high */
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
    g_state = (s + 1U) & 3U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    GPIOA_CRL = 0x00000003UL; /* PA0 = RC charge drive (50 MHz PP) */
    GPIOB_CRL = 0x00000003UL; /* PB0 = TOUCH_DETECTED (50 MHz PP) */
    dma1_ch1_adc_init(g_adc_buf, 1U);
    /* TIM2: 72 MHz / 72 = 1 MHz, ARR = 14 -> 15 us per state */
    tim2_init_irq(71U, 14U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        /* Touched = larger C -> lower voltage after fixed charge window */
        GPIOB_ODR = (g_adc_buf[0] < 2600U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex079: Capacitive Touch RC Charge-Time Detector (TIM2 + DMA1_CH1 + 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PB0"] delay=1n)
a_mcu null [d_drv d_tch] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_drv d_tch] [v_drv v_tch] d2a
Rtch v_tch 0 100k

{_SPICE_2N2222}
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)

* 2N2222 low-side touch indicator LED driven by PB0
Vsup v_sup 0 DC 5.0
Rb_t v_tch b_t 1k
Q_t c_t b_t e_t Q2N2222
Re_t e_t 0 10
D_t v_sup a_t d_led
Rc_t a_t c_t 100

* Baseline pad capacitance (1n) + finger touch capacitance (22n) switched in at t=500us
Rchg v_drv v_pad 3k
Cbase v_pad 0 1n
Vfinger v_fng 0 PWL(0 0  499u 0  500u 3.3  1.2m 3.3)
.model sw_tch VSWITCH(Ron=1 Roff=10Meg Von=2.0 Voff=0.8)
Stch v_pad v_ct v_fng 0 sw_tch
Ctouch v_ct 0 22n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pad] v_pm jit_adc0
Rm0 v_pm 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_fng) v(v_pad) v(v_tch)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_tch = ys
        pre = avg_in(t, v_tch, 100e-6, 450e-6)
        post = avg_in(t, v_tch, 650e-6, 1150e-6)
        ok = (pre < 0.5) and (post > 2.5)
        return ok, f"Untouched={pre:.2f}V, Touched={post:.2f}V"

    return build_and_run(
        79, SUITE, "cap_touch", "079. Cap Touch (TIM2+DMA+2N2222)", c_code, netlist, 3, verify
    )


# ---------------------------------------------------------------------------
# 080: Backlight auto-brightness controller (ambient vioarm_adc0 -> PWM PA0)
# ---------------------------------------------------------------------------
def ex080_auto_backlight() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_amb_buf[4];
static volatile uint32_t g_phase = 0U;
static volatile uint32_t g_duty  = 4U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_phase;
    GPIOA_BSRR = (s < g_duty) ? (1UL << 0) : (1UL << 16);
    if (s == 0U) {
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
    g_phase = (s + 1U) & 31U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = backlight PWM */
    dma1_ch1_adc_init(g_amb_buf, 4U);
    tim2_init_irq(8U, 19U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t amb = (uint32_t)(g_amb_buf[0] + g_amb_buf[1] + g_amb_buf[2] + g_amb_buf[3]) >> 2;
        uint32_t d = (amb * 32U) / 4096U;
        if (d < 4U)  d = 4U;
        if (d > 30U) d = 30U;
        g_duty = d;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex080: Backlight Auto-Brightness (TIM2 + DMA1_CH1 + 2N2222 2-LED String)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

{_SPICE_2N2222}
.model d_bl D(Is=1e-13 N=1.9 Rs=0.3)

Vsup v_sup 0 DC 5.0
Rb v_pwm b_q 1k
Q_bl c_q b_q e_sh Q2N2222
R_sh e_sh 0 10
D_bl1 v_sup m_l d_bl
D_bl2 m_l c_q d_bl

Rfm v_pwm v_blm 1k
Cfm v_blm 0 10n

Vamb v_amb 0 PWL(0 0.4  250u 0.4  750u 2.9  1.2m 2.9)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_amb] v_am jit_adc0
Rm0 v_am 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_blm) v(e_sh)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bl, e_sh = ys
        dark = avg_in(t, v_bl, 100e-6, 260e-6)
        bright = avg_in(t, v_bl, 920e-6, 1.18e-3)
        i_dark = avg_in(t, e_sh, 100e-6, 260e-6) / 10.0 * 1e3
        i_bright = avg_in(t, e_sh, 920e-6, 1.18e-3) / 10.0 * 1e3
        ok = (dark < 1.0) and (bright > 2.2) and (bright > dark + 1.4) and (i_bright > i_dark + 15.0)
        return ok, f"Dark={dark:.2f}V({i_dark:.0f}mA), Bright={bright:.2f}V({i_bright:.0f}mA)"

    return build_and_run(
        80, SUITE, "auto_backlight", "080. Backlight (TIM2+DMA+2N2222)", c_code, netlist, 2, verify
    )


# ---------------------------------------------------------------------------
# 081: LED string open-circuit & short-circuit fault detector (TIM2 + DMA1_CH1 + 2N2222)
# ---------------------------------------------------------------------------
def ex081_led_fault_detect() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[1];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00003333UL;  /* PA0=OK, PA1=OPEN, PA2=SHORT, PA3=DRV_EN */
    dma1_ch1_adc_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    tim2_init_irq(8U, 19U);

    uint32_t ch = 0U;
    uint32_t v_led = 2234U;
    uint32_t i_led = 1862U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sample = (uint32_t)g_adc_buf[0];
        if (ch == 0U) {
            v_led = sample;
            ch = 1U;
            ADC1_SQR3 = 1U;
        } else {
            i_led = sample;
            ch = 0U;
            ADC1_SQR3 = 0U;
            uint32_t out;
            if (v_led > 2900U && i_led < 600U) {
                out = (1UL << 1); /* OPEN-CIRCUIT -> DRV_EN=0 */
            } else if (v_led < 600U && i_led > 2600U) {
                out = (1UL << 2); /* SHORT-CIRCUIT -> DRV_EN=0 */
            } else {
                out = (1UL << 0) | (1UL << 3); /* NORMAL OK -> DRV_EN=1 */
            }
            GPIOA_ODR = out;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex081: LED Open/Short Fault Detector (TIM2 + DMA1_CH1 + 2N2222 Cutoff)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_ok d_open d_sht d_en] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_ok d_open d_sht d_en] [v_ok v_open v_sht v_en] d2a
Rok v_ok 0 100k
Rop v_open 0 100k
Rsh v_sht 0 100k

{_SPICE_2N2222}
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)

* Hardware 2N2222 low-side LED driver gated by PA3 (DRV_EN)
Vsup v_sup 0 DC 5.0
Rb_en v_en b_q 1k
Q_drv c_q b_q e_sh Q2N2222
R_sh e_sh 0 10
D_l1 v_sup m_l d_led
D_l2 m_l c_q d_led

* Normal (0..320u), Open (350..650u), Short (680..1000u)
Vled v_led 0 PWL(0 1.8  320u 1.8  325u 3.0  650u 3.0  655u 0.2  1.0m 0.2)
Viled v_il  0 PWL(0 1.5  320u 1.5  325u 0.1  650u 0.1  655u 2.8  1.0m 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_led] v_lm jit_adc0
a_adc1 [v_il]  v_im jit_adc1
Rm0 v_lm 0 1Meg
Rm1 v_im 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ok) v(v_open) v(v_sht) v(e_sh)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ok, v_op, v_sh, e_sh = ys
        n_ok = val_at(t, v_ok, 180e-6) > 2.5 and val_at(t, v_op, 180e-6) < 0.5 and val_at(t, v_sh, 180e-6) < 0.5
        n_op = val_at(t, v_op, 500e-6) > 2.5 and val_at(t, v_ok, 500e-6) < 0.5 and val_at(t, v_sh, 500e-6) < 0.5
        n_sh = val_at(t, v_sh, 850e-6) > 2.5 and val_at(t, v_ok, 850e-6) < 0.5 and val_at(t, v_op, 850e-6) < 0.5
        i_norm = avg_in(t, e_sh, 100e-6, 280e-6) / 10.0 * 1e3
        i_off = avg_in(t, e_sh, 450e-6, 620e-6) / 10.0 * 1e3
        ok = n_ok and n_op and n_sh and (i_norm > 20.0) and (i_off < 1.0)
        return ok, f"OK={int(n_ok)}({i_norm:.0f}mA), Open={int(n_op)}({i_off:.0f}mA), Short={int(n_sh)}"

    return build_and_run(
        81, SUITE, "led_fault_detect", "081. LED Fault (TIM2+DMA+2N2222)", c_code, netlist, 4, verify
    )


# ---------------------------------------------------------------------------
# 082: 4-bit BCD voltage band display driver (TIM2 + DMA1_CH1 + RC + LEDs)
# ---------------------------------------------------------------------------
def ex082_bcd_display() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3); /* GPIOB */
    GPIOB_CRL = 0x00003333UL;  /* PB0..PB3 BCD output (50 MHz PP) */
    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 19U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t v = (uint32_t)(g_adc_buf[0] + g_adc_buf[1]) >> 1;
        uint32_t bcd = (v * 10U) / 4096U;
        if (bcd > 9U) bcd = 9U;
        GPIOB_ODR = bcd & 0x0FU;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex082: 4-Bit BCD Voltage Band Display Driver (TIM2 + DMA1_CH1 + RC + LEDs)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu null [d_q0 d_q1 d_q2 d_q3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_q0 d_q1 d_q2 d_q3] [v_q0 v_q1 v_q2 v_q3] d2a
Rq0 v_q0 0 100k
Rq1 v_q1 0 100k
Rq2 v_q2 0 100k
Rq3 v_q3 0 100k

* 4-bit BCD indicator LEDs
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)
Rl0 v_q0 a_l0 330
Dl0 a_l0 0 d_led
Rl1 v_q1 a_l1 330
Dl1 a_l1 0 d_led
Rl2 v_q2 a_l2 330
Dl2 a_l2 0 d_led
Rl3 v_q3 a_l3 330
Dl3 a_l3 0 d_led

* Steps targeting BCD 0 (0.15V), 2 (0.82V), 5 (1.82V), 7 (2.48V), 9 (3.15V) + RC filter
Vin v_in 0 PWL(0 0.15  180u 0.15  185u 0.82  360u 0.82  365u 1.82  540u 1.82  545u 2.48  720u 2.48  725u 3.15  1.0m 3.15)
Rser v_in v_adc 1k
Cin v_adc 0 500p
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_adc] v_im jit_adc0
Rm0 v_im 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_q0) v(v_q1) v(v_q2) v(v_q3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        def bcd_at(ts: float) -> int:
            return sum((1 << i) for i, y in enumerate(ys) if val_at(t, y, ts) > 2.0)
        got = [bcd_at(100e-6), bcd_at(280e-6), bcd_at(460e-6), bcd_at(640e-6), bcd_at(860e-6)]
        ok = got == [0, 2, 5, 7, 9]
        return ok, f"BCD={got}"

    return build_and_run(
        82, SUITE, "bcd_display", "082. 4-Bit BCD (TIM2+DMA+LEDs)", c_code, netlist, 4, verify
    )


# ---------------------------------------------------------------------------
# 083: Smart dimmer switch with soft-on / soft-off ramp
# ---------------------------------------------------------------------------
def ex083_soft_dimmer() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint32_t g_target = 0U;
static volatile int32_t  g_duty   = 0;
static volatile uint32_t g_phase  = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    g_target = (GPIOA_IDR & 1U) ? 1U : 0U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_phase;
    GPIOB_BSRR = ((int32_t)s < g_duty) ? (1UL << 0) : (1UL << 16);
    if (s == 31U) {
        if (g_target != 0U) {
            if (g_duty < 32) g_duty += 8;
        } else {
            if (g_duty > 0)  g_duty -= 8;
        }
    }
    g_phase = (s + 1U) & 31U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000004UL; /* PA0 = dimmer switch input */
    GPIOB_CRL = 0x00000003UL; /* PB0 = PWM lamp output */
    g_target = (GPIOA_IDR & 1U) ? 1U : 0U;

    /* EXTI0: rising & falling edge on PA0 */
    EXTI_RTSR = 1U;
    EXTI_FTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    tim2_init_irq(8U, 19U);
    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex083: Smart Dimmer (EXTI0 + TIM2 Soft-On/Off + IRFZ44N VDMOS)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vsw v_sw 0 PWL(0 0  99u 0  100u 3.3  649u 3.3  650u 0  1.4m 0)
a_in [v_sw] [d_sw] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_sw] [d_pwm] null mcu

a_out [d_pwm] [v_pwm] d2a

{_SPICE_IRFZ44N}
.model d_lamp D(Is=5e-26 N=2.0 Rs=0.2)

* 12 V gate driver for IRFZ44N VDMOS
B_gdrv g_drv 0 V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg g_drv g_mos 10

* 9 V rail -> 2-LED string -> IRFZ44N -> 2.2 Ohm shunt
Vsup v_sup 0 DC 9.0
Rlamp v_sup a_l1 10
D_l1 a_l1 a_l2 d_lamp
D_l2 a_l2 d_mos d_lamp
M_dim d_mos g_mos s_mos s_mos IRFZ44N
R_sh s_mos 0 2.2

Rfm v_pwm v_lm 1k
Cfm v_lm 0 10n

.tran 2u 1.4m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lm) v(s_mos)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_lamp, s_mos = ys
        off0 = val_at(t, v_lamp, 60e-6)
        on_ss = avg_in(t, v_lamp, 450e-6, 620e-6)
        i_on_ma = avg_in(t, s_mos, 450e-6, 620e-6) / 2.2 * 1e3
        end_off = val_at(t, v_lamp, 1.38e-3)
        ok = (off0 < 0.3) and (on_ss > 2.2) and (i_on_ma > 50.0) and (end_off < 0.6)
        return ok, f"Start={off0:.2f}V, On={on_ss:.2f}V({i_on_ma:.0f}mA), EndOff={end_off:.2f}V"

    return build_and_run(
        83, SUITE, "soft_dimmer", "083. Soft Dimmer (EXTI0+TIM2+IRFZ44N)", c_code, netlist, 2, verify
    )


# ---------------------------------------------------------------------------
# 084: Dual-zone architectural lighting controller (TIM2 + DMA1_CH1 + 2x 2N2222)
# ---------------------------------------------------------------------------
def ex084_dual_zone_lighting() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[1];
static volatile uint32_t g_phase = 0U;
static volatile uint32_t g_da    = 22U;
static volatile uint32_t g_db    = 4U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_phase;
    uint32_t out = 0U;
    if (s < g_da) out |= (1UL << 0);
    if (s < g_db) out |= (1UL << 1);
    GPIOA_ODR = out;
    if (s == 0U || s == 16U) {
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
    g_phase = (s + 1U) & 31U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = Zone A PWM, PA1 = Zone B PWM */
    dma1_ch1_adc_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    tim2_init_irq(8U, 19U);

    uint32_t ch = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t d = ((uint32_t)g_adc_buf[0] * 32U) / 4096U;
        if (ch == 0U) {
            g_da = d;
            ch = 1U;
        } else {
            g_db = d;
            ch = 0U;
        }
        ADC1_SQR3 = ch;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex084: Dual-Zone Architectural Lighting Controller (TIM2 + DMA1_CH1 + 2x 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_za d_zb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_za d_zb] [v_pa v_pb] d2a

{_SPICE_2N2222}
.model d_led D(Is=1e-13 N=1.9 Rs=0.3)

Vsup v_sup 0 DC 5.0

* Zone A: 2N2222 low-side switch + 100 Ohm series + 10 Ohm shunt
Rba v_pa b_a 1k
Q_a c_a b_a e_a Q2N2222
Rea e_a 0 10
D_la v_sup a_la d_led
Rca a_la c_a 100

* Zone B: 2N2222 low-side switch + 100 Ohm series + 10 Ohm shunt
Rbb v_pb b_b 1k
Q_b c_b b_b e_b Q2N2222
Reb e_b 0 10
D_lb v_sup a_lb d_led
Rcb a_lb c_b 100

* Linear RC-averaged PWM monitors
Rfma v_pa v_zam 1k
Cfma v_zam 0 10n
Rfmb v_pb v_zbm 1k
Cfmb v_zbm 0 10n

* Phase 1: Zone A high (2.9V), Zone B low (0.5V); Phase 2: swapped
Vcmda v_ca 0 PWL(0 2.9  495u 2.9  500u 0.5  1.0m 0.5)
Vcmdb v_cb 0 PWL(0 0.5  495u 0.5  500u 2.9  1.0m 2.9)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_ca] v_cam jit_adc0
a_adc1 [v_cb] v_cbm jit_adc1
Rm0 v_cam 0 1Meg
Rm1 v_cbm 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_zam) v(v_zbm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_za, v_zb = ys
        a1 = avg_in(t, v_za, 200e-6, 460e-6)
        b1 = avg_in(t, v_zb, 200e-6, 460e-6)
        a2 = avg_in(t, v_za, 700e-6, 980e-6)
        b2 = avg_in(t, v_zb, 700e-6, 980e-6)
        ok = (a1 > 2.0) and (b1 < 1.0) and (a2 < 1.0) and (b2 > 2.0)
        return ok, f"P1: A={a1:.2f}V B={b1:.2f}V | P2: A={a2:.2f}V B={b2:.2f}V"

    return build_and_run(
        84, SUITE, "dual_zone_lighting", "084. Dual-Zone (TIM2+DMA+2x 2N2222)", c_code, netlist, 2, verify
    )


ALL_RUNNERS = [
    ex069_cc_led_driver,
    ex070_rgb_mixer,
    ex071_breathing_led,
    ex072_cob_thermal_derating,
    ex073_adc_keypad,
    ex074_quad_encoder,
    ex075_debouncer,
    ex076_bargraph_voltmeter,
    ex077_traffic_light,
    ex078_emergency_strobe,
    ex079_cap_touch,
    ex080_auto_backlight,
    ex081_led_fault_detect,
    ex082_bcd_display,
    ex083_soft_dimmer,
    ex084_dual_zone_lighting,
]

if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
