#!/usr/bin/env python3
"""Suite 4 (Examples 052-068): Signal Generation, Audio, DAC & Analog Filters.

17 CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE co-simulation examples.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_04_signal_audio_dac"

# Shared 16-point sine LUT centered at 2048 (approx 0.65V..2.65V for 3.3V ref)
_SINE16_C = """static const uint16_t kSine16[16] = {
    2048, 2522, 2925, 3194, 3289, 3194, 2925, 2522,
    2048, 1574, 1171,  902,  807,  902, 1171, 1574
};"""

# Shared bare-metal STM32F103 preamble with 72 MHz HSE->PLL x9, full NVIC vector
# table including TIM2 (IRQ 28), DMA1_CH1, ADC1, and dual DAC register defines.
_STM32_TIM2_PREAMBLE = """#include <stdint.h>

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
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) {
        __asm__ volatile("wfi");
    }
}

static inline void clock_init_72mhz(void) {
    FLASH_ACR = (1UL << 4) | 2UL; /* PRFTBE + 2 wait states */
    RCC_CR |= (1UL << 16);        /* HSEON */
    while ((RCC_CR & (1UL << 17)) == 0UL) {}
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);        /* PLLON */
    while ((RCC_CR & (1UL << 25)) == 0UL) {}
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL;
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {}
}

static inline void tim2_init_irq(uint32_t psc, uint32_t arr) {
    RCC_APB1ENR |= (1UL << 0);
    TIM2_PSC = psc;
    TIM2_ARR = arr;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;
}

static inline void startup_copy_init(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
}
"""


def ex052_dual_dac_mixer_vu() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
{_SINE16_C}

static const uint16_t kTri8[8] = {{
    1055, 1551, 2048, 2544, 3040, 2544, 2048, 1551
}};

#define VU_BUF_LEN 4U
static volatile uint16_t g_vu_buf[VU_BUF_LEN];
static volatile uint32_t g_idx = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t i = g_idx++;
    DAC_DHR12R1 = kSine16[i & 15U];
    DAC_DHR12R2 = kTri8[(i * 2U) & 7U];
    /* Trigger ADC1 CH0 -> DMA1_CH1 circular buffer */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_AHBENR  |= (1UL << 0);                   /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);      /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 29);                  /* DAC */
    GPIOA_CRL = 0x00000333UL;                    /* PA0..PA2 50 MHz push-pull */
    GPIOA_ODR = 0U;

    DAC_CR = (1UL << 0) | (1UL << 16);           /* EN1 | EN2 */

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_vu_buf[0];
    DMA1_CNDTR1 = VU_BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;                /* DMA | ADON */

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) -> 3.125 kHz sine + harmonic triangle */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);

        uint32_t peak = 0U;
        for (uint32_t k = 0U; k < VU_BUF_LEN; k++) {{
            uint32_t s = g_vu_buf[k] & 0x0FFFU;
            if (s > peak) peak = s;
        }}
        uint32_t vu = 0U;
        if (peak > 1241U) vu |= (1UL << 0); /* > 1.0 V */
        if (peak > 1861U) vu |= (1UL << 1); /* > 1.5 V */
        if (peak > 2482U) vu |= (1UL << 2); /* > 2.0 V */
        GPIOA_ODR = vu;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex052: 72MHz TIM2-ISR Dual-DAC Mixer + Class-AB BJT Push-Pull + DMA1 VU Bargraph
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_vu0 d_vu1 d_vu2] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_vu0 d_vu1 d_vu2] [v_vu0 v_vu1 v_vu2] d2a
Rvu0 v_vu0 0 100k
Rvu1 v_vu1 0 100k
Rvu2 v_vu2 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_dac0 jit_dac0
a_dac1 [v_zero] v_dac1 jit_dac1

* Passive mixer -> unity-gain buffer -> diode-biased 2N2222/2N3906 Class-AB stage
Rs0 v_dac0 v_sum 10k
Rs1 v_dac1 v_sum 10k
Cfilt v_sum 0 2.2n
E_buf v_buf 0 v_sum 0 1.0

Vcc v_cc 0 DC 5.0
.model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100)
.model Q2N3906 PNP(IS=1e-14 BF=200 VAF=100)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
Rbh v_cc v_bh 4.7k
Db1 v_bh v_buf D1N4148
Db2 v_buf v_bl D1N4148
Rbl v_bl 0 4.7k
Q_npn v_cc v_bh v_e1 Q2N2222
Q_pnp 0    v_bl v_e2 Q2N3906
Re1 v_e1 v_ab 10
Re2 v_ab v_e2 10
Rload v_ab 0 1k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ab] v_ab_m jit_adc0
Rm0 v_ab_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_dac1) v(v_ab) v(v_vu0) v(v_vu2)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vd0, vd1, vab, vvu0, vvu2 = ys
        p0 = ptp_in(t, vd0, 100e-6, 1.2e-3)
        p1 = ptp_in(t, vd1, 100e-6, 1.2e-3)
        pab = ptp_in(t, vab, 100e-6, 1.2e-3)
        aab = avg_in(t, vab, 100e-6, 1.2e-3)
        vu0_hi = float(np.max(vvu0[t >= 100e-6]))
        vu2_hi = float(np.max(vvu2[t >= 100e-6]))
        ok = (p0 > 1.5) and (p1 > 1.0) and (pab > 0.9) and (1.2 < aab < 2.1) and (vu0_hi > 3.0) and (vu2_hi > 3.0)
        return ok, f"DAC0={p0:.2f}V, DAC1={p1:.2f}V, ClassAB={pab:.2f}V (dc={aab:.2f}V), VU0/2={vu0_hi:.1f}/{vu2_hi:.1f}V"

    return build_and_run(52, SUITE, "dual_dac_mixer_vu", "TIM2 Dual-DAC Class-AB mixer + DMA VU", c_code, netlist, 5, verify)


def ex053_single_dac_sine_2nd_rc() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
static const uint16_t kSine16[16] = {{
    2048, 2688, 3230, 3592, 3720, 3592, 3230, 2688,
    2048, 1408,  866,  504,  376,  504,  866, 1408
}};

static volatile uint32_t g_idx = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t i = (g_idx++) & 15U;
    DAC_DHR12R1 = kSine16[i];
    GPIOA_BSRR = (i < 8U) ? (1UL << 0) : (1UL << 16);
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 sync output */
    DAC_CR = (1UL << 0);        /* EN1 */

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) -> 3.125 kHz sine */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex053: 72MHz TIM2-ISR DAC Sine + 2nd-Order Sallen-Key Butterworth LPF
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sync] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sync] [v_sync] d2a
Rsync v_sync 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* Unity-gain 2nd-order Sallen-Key Butterworth LPF (fc = 11.25 kHz, Q = 0.707)
R1 v_dac0 v_n1 1k
R2 v_n1   v_n2 1k
C1 v_n1   v_out 20n
C2 v_n2   0     10n
E_op v_out 0 v_n2 0 1.0
R_load v_out 0 10k

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_out) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vd, vo, vs = ys
        mask = t >= 150e-6
        pd = float(np.ptp(vd[mask]))
        po = float(np.ptp(vo[mask]))
        ao = float(np.mean(vo[mask]))
        ps = float(np.ptp(vs[mask]))
        # Reconstruction filter should dramatically reduce max dv/dt (ZOH step edges)
        dt = np.diff(t[mask])
        slew_raw = float(np.max(np.abs(np.diff(vd[mask])) / np.maximum(dt, 1e-9)))
        slew_flt = float(np.max(np.abs(np.diff(vo[mask])) / np.maximum(dt, 1e-9)))
        ok = (pd > 2.2) and (po > 2.0) and (1.3 < ao < 2.0) and (ps > 3.0) and (slew_flt < 0.25 * slew_raw)
        return ok, f"DAC0={pd:.2f}V, SK2={po:.2f}V (dc={ao:.2f}V), slew {slew_raw/1e3:.0f}->{slew_flt/1e3:.0f}V/ms"

    return build_and_run(53, SUITE, "single_dac_sine_rc2", "TIM2 DAC sine + Sallen-Key Butterworth", c_code, netlist, 3, verify)


def ex054_sawtooth_comparator_pwm() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
static volatile uint32_t g_ramp = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t r = g_ramp;
    DAC_DHR12R1 = r;
    GPIOA_BSRR = (r >= 2000U) ? (1UL << 0) : (1UL << 16);
    r += 250U;
    if (r > 3800U) {{
        r = 0U;
    }}
    g_ramp = r;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 half-ramp indicator */
    DAC_CR = (1UL << 0);        /* EN1 */

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) -> 3.125 kHz sawtooth */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex054: 72MHz TIM2-ISR Sawtooth Ramp + RC Filter + VSWITCH Comparator PWM Modulator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_saw_raw jit_dac0
Rsaw_in v_saw_raw v_saw 470
Csaw v_saw 0 1n
Rsaw v_saw 0 100k

* Modulating reference voltage at mid-scale driving VSWITCH comparator stage
Vdd v_dd 0 DC 3.3
Vmod v_mod 0 DC 1.65
.model sw_cmp VSWITCH(Ron=10 Roff=1Meg Von=0.05 Voff=-0.05)
S_pwm v_dd v_pwm v_mod v_saw sw_cmp
R_pwm v_pwm 0 10k
C_pwm v_pwm 0 200p

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_saw) v(v_pwm) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vsaw, vpwm, vhi = ys
        psaw = ptp_in(t, vsaw, 50e-6, 1.2e-3)
        ppwm = ptp_in(t, vpwm, 50e-6, 1.2e-3)
        duty = avg_in(t, vpwm, 50e-6, 1.2e-3) / 3.3
        phi = ptp_in(t, vhi, 50e-6, 1.2e-3)
        ok = (psaw > 2.4) and (ppwm > 3.0) and (0.25 < duty < 0.75) and (phi > 3.0)
        return ok, f"Saw p2p={psaw:.2f}V, PWM p2p={ppwm:.2f}V, duty={duty*100:.0f}%, PA0 p2p={phi:.1f}V"

    return build_and_run(54, SUITE, "sawtooth_comp_pwm", "TIM2 sawtooth + VSWITCH comparator PWM", c_code, netlist, 3, verify)


def ex055_vca_divider_monitor() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
static volatile uint32_t g_step = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t s = g_step++;
    /* Alternate low-gain (PA1=0 -> 0.50x) and high-gain (PA1=1 -> 0.75x) every 16 ticks */
    uint32_t hi_gain = ((s / 16U) & 1U);
    DAC_DHR12R1 = 2800U; /* ~2.25 V test signal */
    if (hi_gain) GPIOA_BSRR = (1UL << 1);
    else         GPIOA_BSRR = (1UL << 17);

    /* Sample divided tap via ADC1 CH0 and flag PA0 when > 1.35 V (code 1675) */
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {{}}
    uint32_t tap = ADC1_DR & 0x0FFFU;
    if (tap > 1675U) GPIOA_BSRR = (1UL << 0);
    else             GPIOA_BSRR = (1UL << 16);
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 29);             /* DAC */
    GPIOA_CRL = 0x00000033UL;               /* PA0=thresh, PA1=gain_sel */
    GPIOA_ODR = 0U;
    DAC_CR = (1UL << 0);
    ADC1_CR2 = 1UL;

    /* TIM2 @ 40 kHz (72 MHz / 9 / 200) */
    tim2_init_irq(8U, 199U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex055: TIM2-ISR Programmable VSWITCH Gain Divider / VCA Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_hi d_gsel] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_hi d_gsel] [v_hi v_gsel] d2a
Rhi v_hi 0 100k
Rgs v_gsel 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* VSWITCH selects between 0.50x (10k/(10k+10k)) and 0.75x (30k/(10k+30k)) divider
.model sw_gain VSWITCH(Ron=1 Roff=10Meg Von=2.0 Voff=0.8)
Rtop v_dac0 v_tap 10k
Rbot v_tap 0 10k
Raux v_tap v_sw 20k
S_g v_sw 0 v_gsel 0 sw_gain
Ctap v_tap 0 500p

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_tap] v_tap_m jit_adc0
Rm0 v_tap_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_tap) v(v_gsel) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vd0, vtap, vgsel, vhi = ys
        m_lo = (t >= 100e-6) & (vgsel < 0.5)
        m_hi = (t >= 100e-6) & (vgsel > 2.8)
        r_lo = float(np.mean(vtap[m_lo]) / max(np.mean(vd0[m_lo]), 0.1)) if np.any(m_lo) else 0.0
        r_hi = float(np.mean(vtap[m_hi]) / max(np.mean(vd0[m_hi]), 0.1)) if np.any(m_hi) else 0.0
        phi = ptp_in(t, vhi, 100e-6, 1.2e-3)
        # Note: PA1=0 -> S_g open -> Rbot=10k -> 0.50x; PA1=1 -> S_g closed -> Rbot||Raux=6.67k -> 0.40x
        ok = (0.44 < r_lo < 0.56) and (0.34 < r_hi < 0.46) and (r_lo > r_hi + 0.05) and (ptp_in(t, vgsel, 100e-6, 1.2e-3) > 3.0)
        return ok, f"Ratio(swOFF)={r_lo:.2f}, Ratio(swON)={r_hi:.2f}, PA1 p2p={ptp_in(t, vgsel, 100e-6, 1.2e-3):.1f}V, PA0 p2p={phi:.1f}V"

    return build_and_run(55, SUITE, "vca_divider_monitor", "TIM2 VSWITCH programmable gain divider", c_code, netlist, 4, verify)


def ex056_dtmf_dual_tone() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
{_SINE16_C}

/* 16-bit fixed-point phase accumulators for dual-tone DDS synthesis */
static volatile uint32_t g_ph_row = 0U;
static volatile uint32_t g_ph_col = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    /* Phase increments @ 50 kSa/s: ~3.1 kHz row, ~5.5 kHz col */
    g_ph_row += 4096U;
    g_ph_col += 7168U;
    DAC_DHR12R1 = kSine16[(g_ph_row >> 12) & 15U];
    DAC_DHR12R2 = kSine16[(g_ph_col >> 12) & 15U];
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 active indicator */
    GPIOA_ODR = 1UL;
    DAC_CR = (1UL << 0) | (1UL << 16);

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex056: 72MHz TIM2 Phase-Accumulator DTMF DDS + Sallen-Key Butterworth LPF
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_act] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_act] [v_act] d2a
Ract v_act 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_row jit_dac0
a_dac1 [v_zero] v_col jit_dac1

* Passive resistor summing junction -> 2nd-order Sallen-Key Butterworth LPF (fc ~ 11 kHz)
R0 v_row v_sum 10k
R1 v_col v_sum 10k
E_sum v_sbuf 0 v_sum 0 1.0

Rsk1 v_sbuf v_n1 1k
Rsk2 v_n1   v_n2 1k
Csk1 v_n1   v_dtmf 20n
Csk2 v_n2   0      10n
E_sk v_dtmf 0 v_n2 0 1.0
R_ld v_dtmf 0 10k

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_row) v(v_col) v(v_dtmf) v(v_act)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vr, vc, vd, va = ys
        pr = ptp_in(t, vr, 100e-6, 1.2e-3)
        pc = ptp_in(t, vc, 100e-6, 1.2e-3)
        pd = ptp_in(t, vd, 150e-6, 1.2e-3)
        ad = avg_in(t, vd, 150e-6, 1.2e-3)
        act = val_at(t, va, 500e-6)
        ok = (pr > 1.5) and (pc > 1.5) and (pd > 1.2) and (1.3 < ad < 2.0) and (act > 3.0)
        return ok, f"Row={pr:.2f}V, Col={pc:.2f}V, SK2-DTMF={pd:.2f}V (dc={ad:.2f}V)"

    return build_and_run(56, SUITE, "dtmf_dual_tone", "TIM2 DDS DTMF + Sallen-Key LPF", c_code, netlist, 4, verify)


def ex057_diode_peak_detector() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
#define ENV_LEN 4U
static volatile uint16_t g_env_buf[ENV_LEN];

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_AHBENR  |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    GPIOA_CRL = 0x00000033UL; /* PA0=sig_present, PA1=clip_warn */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_env_buf[0];
    DMA1_CNDTR1 = ENV_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kSa/s */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);

        uint32_t env = g_env_buf[ENV_LEN - 1U] & 0x0FFFU;
        uint32_t out = 0U;
        if (env > 620U)  out |= (1UL << 0); /* > 0.5 V */
        if (env > 2482U) out |= (1UL << 1); /* > 2.0 V clip */
        GPIOA_ODR = out;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex057: TIM2+DMA1 Audio Diode Peak-Detector & Antiparallel Soft-Clipper
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_sig d_clip] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sig d_clip] [v_sig v_clip] d2a
Rsig v_sig 0 100k
Rclip v_clip 0 100k

* Ramped-amplitude 8 kHz audio source -> antiparallel 4x silicon diode soft clipper (~2.6 V limit)
B_aud v_aud 0 V=(0.3 + 3.5*(time/1m))*sin(6.283185*8000*time)
.model dclip D(Is=1e-12 N=1.0 Rs=1.0)
Rlim v_aud v_soft 220
D_p1 v_soft v_p2 dclip
D_p2 v_p2   v_p3 dclip
D_p3 v_p3   v_p4 dclip
D_p4 v_p4   0    dclip
D_n1 0      v_n2 dclip
D_n2 v_n2   v_n3 dclip
D_n3 v_n3   v_n4 dclip
D_n4 v_n4   v_soft dclip

* Schottky diode envelope peak detector on clipped audio node
Dpeak v_soft v_env dmod
.model dmod D(Is=1e-5 N=1.0)
Cenv v_env 0 100n
Renv v_env 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_env] v_env_m jit_adc0
Rm0 v_env_m 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_soft) v(v_env) v(v_sig) v(v_clip)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vsoft, venv, vsig, vclip = ys
        e_lo = avg_in(t, venv, 0.0, 120e-6)
        e_hi = avg_in(t, venv, 780e-6, 1.0e-3)
        soft_pk = float(np.max(np.abs(vsoft)))
        c_lo = val_at(t, vclip, 100e-6)
        c_hi = val_at(t, vclip, 920e-6)
        s_hi = val_at(t, vsig, 920e-6)
        ok = (e_lo < 0.7) and (e_hi > 1.9) and (soft_pk < 3.0) and (c_lo < 0.2) and (c_hi > 3.0) and (s_hi > 3.0)
        return ok, f"SoftPk={soft_pk:.2f}V, Env {e_lo:.2f}->{e_hi:.2f}V, Clip {c_lo:.1f}->{c_hi:.1f}V"

    return build_and_run(57, SUITE, "diode_peak_detector", "TIM2+DMA1 diode clipper & peak detector", c_code, netlist, 4, verify)


def ex058_agc_feedback_loop() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
static volatile int32_t g_gain = 3600;
static volatile uint32_t g_pad = 0U;
static volatile uint32_t g_att = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {{}}
    uint32_t level = ADC1_DR & 0x0FFFU;

    if (level > 2100U) {{
        g_att = 1U;
        if (g_gain > 500) {{
            g_gain -= 250;
        }} else {{
            g_pad = 1U; /* Engage VSWITCH -6dB pad if DAC gain floor reached */
        }}
    }} else if (level < 1300U) {{
        g_att = 0U;
        if (g_gain < 3800) {{
            g_gain += 250;
        }}
    }}
    DAC_DHR12R1 = (uint32_t)g_gain;
    GPIOA_ODR = (g_att << 0) | (g_pad << 1);
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 29);
    GPIOA_CRL = 0x00000033UL; /* PA0=attenuating, PA1=pad_en */
    GPIOA_ODR = 0U;
    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = (uint32_t)g_gain;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 40 kHz */
    tim2_init_irq(8U, 199U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex058: 72MHz TIM2-ISR AGC Feedback Loop + VSWITCH -6dB Attenuator Pad
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_att d_pad] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_att d_pad] [v_att v_pad] d2a
Ratt v_att 0 100k
Rpad v_pad 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_gain jit_dac0
Rgn v_gain 0 100k

* Input jumps from quiet (1.0V) to loud (2.8V) at 300us
Vin v_in 0 PWL(0 1.0  290u 1.0  310u 2.8  1.2m 2.8)
* VSWITCH-controlled -6dB input pad (PA1=1 shorts R_shunt to GND)
.model sw_pad VSWITCH(Ron=1 Roff=10Meg Von=2.0 Voff=0.8)
R_ser v_in v_padded 10k
R_shu v_padded v_ps 10k
S_pad v_ps 0 v_pad 0 sw_pad

B_vca v_vca 0 V=max(0, min(3.3, V(v_padded) * (0.25 + 0.75 * (V(v_gain) / 3.3))))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_vca] v_vca_m jit_adc0
Rm0 v_vca_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_gain) v(v_vca) v(v_att)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vin, vgain, vvca, _ = ys
        g_early = avg_in(t, vgain, 50e-6, 250e-6)
        g_late = avg_in(t, vgain, 900e-6, 1.2e-3)
        o_late = avg_in(t, vvca, 900e-6, 1.2e-3)
        in_late = avg_in(t, vin, 900e-6, 1.2e-3)
        ok = (g_early > g_late + 0.5) and (o_late < in_late - 0.5) and (o_late < 2.2)
        return ok, f"Gain {g_early:.2f}->{g_late:.2f}V, OutLate={o_late:.2f}V (vs In={in_late:.2f}V)"

    return build_and_run(58, SUITE, "agc_feedback_loop", "TIM2 AGC + VSWITCH -6dB pad loop", c_code, netlist, 4, verify)


def ex059_lpf_freq_responder() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
#define BUF_LEN 4U
static volatile uint16_t g_lpf_buf[BUF_LEN];

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;               /* PA0 pass indicator */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_lpf_buf[0];
    DMA1_CNDTR1 = BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    uint32_t hold = 0U;
    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);

        int32_t max_dev = 0;
        for (uint32_t k = 0U; k < BUF_LEN; k++) {{
            int32_t v = (int32_t)(g_lpf_buf[k] & 0x0FFFU);
            int32_t dev = v - 2048;
            if (dev < 0) dev = -dev;
            if (dev > max_dev) max_dev = dev;
        }}
        if (max_dev > 550) {{
            hold = 4U;
        }} else if (hold > 0U) {{
            hold--;
        }}
        GPIOA_ODR = (hold > 0U) ? 1UL : 0UL;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex059: 72MHz TIM2+DMA1 Sallen-Key Butterworth LPF Frequency Responder (2kHz vs 40kHz)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass] [v_pass] d2a
Rp v_pass 0 100k

* 0..0.6ms: 2 kHz; 0.6..1.2ms: 40 kHz
B_in v_in 0 V=1.65 + ((time < 0.6m) ? 1.2*sin(6.283185*2000*time) : 1.2*sin(6.283185*40000*time))
* Unity-gain 2nd-order Sallen-Key Butterworth LPF (fc = 5.63 kHz, Q = 0.707)
R1 v_in v_n1 1k
R2 v_n1 v_n2 1k
C1 v_n1 v_lpf 40n
C2 v_n2 0 20n
E_op v_lpf 0 v_n2 0 1.0
R_load v_lpf 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lpf] v_lpf_m jit_adc0
Rm0 v_lpf_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_lpf) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vlpf, vpass = ys
        p_lo = ptp_in(t, vlpf, 100e-6, 560e-6)
        p_hi = ptp_in(t, vlpf, 750e-6, 1.18e-3)
        ratio = p_lo / max(p_hi, 1e-6)
        pa_lo = avg_in(t, vpass, 200e-6, 550e-6)
        ok = (p_lo > 1.5) and (p_hi < 0.6) and (ratio > 3.0) and (pa_lo > 1.5)
        return ok, f"2kHz p2p={p_lo:.2f}V, 40kHz p2p={p_hi:.2f}V (ratio={ratio:.1f}x), PA0avg={pa_lo:.2f}V"

    return build_and_run(59, SUITE, "lpf_freq_responder", "TIM2+DMA1 Sallen-Key LPF responder", c_code, netlist, 3, verify)


def ex060_hpf_ac_detector() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
#define BUF_LEN 4U
static volatile uint16_t g_hp_buf[BUF_LEN];

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;               /* PA0 AC signal detected */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_hp_buf[0];
    DMA1_CNDTR1 = BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    uint32_t hold = 0U;
    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);

        int32_t max_dev = 0;
        for (uint32_t k = 0U; k < BUF_LEN; k++) {{
            int32_t v = (int32_t)(g_hp_buf[k] & 0x0FFFU);
            int32_t dev = v - 2048;
            if (dev < 0) dev = -dev;
            if (dev > max_dev) max_dev = dev;
        }}
        if (max_dev > 400) {{
            hold = 4U;
        }} else if (hold > 0U) {{
            hold--;
        }}
        GPIOA_ODR = (hold > 0U) ? 1UL : 0UL;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex060: 72MHz TIM2+DMA1 High-Pass AC-Coupled Detector + D1N4148 Rail Clamp
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ac] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ac] [v_ac_det] d2a
Rac v_ac_det 0 100k

* Pure DC 2.5V for 0..0.45ms, then DC 2.5V + 10kHz 1.0V sine
B_in v_in 0 V=2.5 + ((time < 0.45m) ? 0.0 : 1.0*sin(6.283185*10000*time))
Vdd v_dd 0 DC 3.3
C_hp v_in v_hp_raw 10n
R_b1 v_dd v_hp_raw 20k
R_b2 v_hp_raw 0 20k

* Unity buffer + series protection resistor + D1N4148 rail-clamp diodes
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
E_buf v_hp_b 0 v_hp_raw 0 1.0
R_prot v_hp_b v_hp 100
D_ch v_hp v_dd D1N4148
D_cl 0    v_hp D1N4148

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_hp] v_hp_m jit_adc0
Rm0 v_hp_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_hp) v(v_ac_det)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vhp, vdet = ys
        dc_avg = avg_in(t, vhp, 250e-6, 420e-6)
        dc_ptp = ptp_in(t, vhp, 250e-6, 420e-6)
        ac_ptp = ptp_in(t, vhp, 650e-6, 1.15e-3)
        det_dc = val_at(t, vdet, 380e-6)
        det_ac = val_at(t, vdet, 900e-6)
        ok = (1.35 < dc_avg < 1.95) and (dc_ptp < 0.4) and (ac_ptp > 1.2) and (det_dc < 0.2) and (det_ac > 3.0)
        return ok, f"DC avg={dc_avg:.2f}V (p2p={dc_ptp:.2f}V), AC p2p={ac_ptp:.2f}V, Det {det_dc:.1f}->{det_ac:.1f}V"

    return build_and_run(60, SUITE, "hpf_ac_detector", "TIM2+DMA1 HPF AC detector + clamp", c_code, netlist, 3, verify)


def ex061_bandpass_rlc_detector() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
#define BUF_LEN 4U
static volatile uint16_t g_bp_buf[BUF_LEN];

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;               /* PA0 resonant tone detected */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_bp_buf[0];
    DMA1_CNDTR1 = BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    uint32_t hold = 0U;
    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);

        uint32_t peak = 0U;
        for (uint32_t k = 0U; k < BUF_LEN; k++) {{
            uint32_t s = g_bp_buf[k] & 0x0FFFU;
            if (s > peak) peak = s;
        }}
        if (peak > 750U) {{ /* > 0.60 V after Schottky drop */
            hold = 4U;
        }} else if (hold > 0U) {{
            hold--;
        }}
        GPIOA_ODR = (hold > 0U) ? 1UL : 0UL;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex061: 72MHz TIM2+DMA1 Band-Pass RLC Tone Detector + Schottky Diode Envelope
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_tone] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_tone] [v_tone] d2a
Rt v_tone 0 100k

* Off-resonance 2 kHz (0..0.6ms), then resonant 10 kHz (0.6..1.2ms)
B_in v_in 0 V=(time < 0.6m) ? 1.5*sin(6.283185*2000*time) : 1.5*sin(6.283185*10000*time)
L_bp v_in v_l 10m
C_bp v_l v_bp 25.3n
R_bp v_bp 0 200

* Schottky diode peak/envelope detector
.model dmod D(Is=1e-5 N=1.0 Rs=0.5)
D_bp v_bp v_det dmod
C_det v_det 0 47n
R_det v_det 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_det] v_det_m jit_adc0
Rm0 v_det_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_bp) v(v_tone)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vbp, vtone = ys
        p_off = ptp_in(t, vbp, 150e-6, 550e-6)
        p_on = ptp_in(t, vbp, 800e-6, 1.18e-3)
        ratio = p_on / max(p_off, 1e-6)
        t_off = avg_in(t, vtone, 150e-6, 550e-6)
        t_on = avg_in(t, vtone, 850e-6, 1.18e-3)
        ok = (ratio > 3.0) and (p_on > 1.8) and (t_off < 0.5) and (t_on > 2.5)
        return ok, f"OffRes p2p={p_off:.2f}V, Res p2p={p_on:.2f}V ({ratio:.1f}x), PA0 {t_off:.1f}->{t_on:.1f}V"

    return build_and_run(61, SUITE, "bandpass_rlc_detector", "TIM2+DMA1 RLC + Schottky detector", c_code, netlist, 3, verify)


def ex062_dac_staircase_linearity() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
static const uint16_t kSteps[4] = {{ 512U, 1536U, 2560U, 3584U }};
static volatile uint32_t g_step = 0U;
static volatile uint32_t g_any_fail = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t cur = g_step;
    uint32_t code = kSteps[cur & 3U];

    /* Sample settled output of current step via ADC1 CH0 (skip t=0 startup tick) */
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {{}}
    int32_t meas = (int32_t)(ADC1_DR & 0x0FFFU);
    if (cur > 0U) {{
        int32_t err = meas - (int32_t)code;
        if (err < 0) err = -err;
        if (err > 180) {{
            g_any_fail = 1U;
        }}
    }}
    GPIOA_ODR = g_any_fail ? (1UL << 1) : (1UL << 0);

    /* Advance DAC to next staircase code for full 50 us settling */
    cur++;
    g_step = cur;
    DAC_DHR12R1 = kSteps[cur & 3U];
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 29);             /* DAC */
    GPIOA_CRL = 0x00000033UL;               /* PA0=PASS, PA1=FAIL */
    GPIOA_ODR = (1UL << 0);
    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = kSteps[0];
    ADC1_CR2 = 1UL;

    /* TIM2 @ 20 kHz (72 MHz / 9 / 400 -> 50 us per step) */
    tim2_init_irq(8U, 399U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex062: 72MHz TIM2-ISR DAC Staircase Linearity Self-Test + Sallen-Key Butterworth Loopback
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pass d_fail] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass d_fail] [v_pass v_fail] d2a
Rp v_pass 0 100k
Rf v_fail 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* Unity-gain 2nd-order Sallen-Key Butterworth loopback buffer (fc = 47.9 kHz)
R1 v_dac0 v_n1 470
R2 v_n1   v_n2 470
C1 v_n1   v_loop 10n
C2 v_n2   0      5n
E_buf v_loop 0 v_n2 0 1.0
R_ld v_loop 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_loop] v_loop_m jit_adc0
Rm0 v_loop_m 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_loop) v(v_pass) v(v_fail)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vl, vp, vf = ys
        mask = t >= 100e-6
        vmin = float(np.min(vl[mask]))
        vmax = float(np.max(vl[mask]))
        p_end = val_at(t, vp, 950e-6)
        f_end = val_at(t, vf, 950e-6)
        ok = (vmin < 0.6) and (vmax > 2.6) and (p_end > 3.0) and (f_end < 0.2)
        return ok, f"Steps [{vmin:.2f}..{vmax:.2f}V], Pass={p_end:.1f}V, Fail={f_end:.1f}V"

    return build_and_run(62, SUITE, "dac_staircase_linearity", "TIM2 DAC staircase + Sallen-Key", c_code, netlist, 3, verify)


def ex063_lissajous_quadrature() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
{_SINE16_C}

static volatile uint32_t g_idx = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t i = (g_idx++) & 15U;
    DAC_DHR12R1 = kSine16[i];
    DAC_DHR12R2 = kSine16[(i + 4U) & 15U]; /* 90 deg quadrature */
    GPIOA_BSRR = (i < 4U) ? (1UL << 0) : (1UL << 16);
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);
    RCC_APB1ENR |= (1UL << 29);
    GPIOA_CRL = 0x00000003UL; /* PA0 quadrant-0 marker */
    DAC_CR = (1UL << 0) | (1UL << 16);

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) -> 3.125 kHz X/Y quadrature */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex063: 72MHz TIM2-ISR X-Y Lissajous Quadrature + Matched Sallen-Key Butterworth LPFs
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_q0] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_q0] [v_q0] d2a
Rq v_q0 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_x_raw jit_dac0
a_dac1 [v_zero] v_y_raw jit_dac1

* Matched 2nd-order Sallen-Key Butterworth reconstruction filters (fc = 11.25 kHz)
Rx1 v_x_raw v_xn1 1k
Rx2 v_xn1   v_xn2 1k
Cx1 v_xn1   v_x 20n
Cx2 v_xn2   0   10n
Ex  v_x 0 v_xn2 0 1.0
Rlx v_x 0 10k

Ry1 v_y_raw v_yn1 1k
Ry2 v_yn1   v_yn2 1k
Cy1 v_yn1   v_y 20n
Cy2 v_yn2   0   10n
Ey  v_y 0 v_yn2 0 1.0
Rly v_y 0 10k

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_x) v(v_y) v(v_q0)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vx, vy, vq = ys
        mask = t >= 150e-6
        px = float(np.ptp(vx[mask]))
        py = float(np.ptp(vy[mask]))
        corr = float(np.corrcoef(vx[mask], vy[mask])[0, 1])
        pq = float(np.ptp(vq[mask]))
        ok = (px > 1.7) and (py > 1.7) and (abs(corr) < 0.25) and (pq > 3.0)
        return ok, f"X={px:.2f}V, Y={py:.2f}V, corr={corr:+.2f} (90deg~0), Q0={pq:.1f}V"

    return build_and_run(63, SUITE, "lissajous_quadrature", "TIM2 Lissajous + matched Sallen-Key", c_code, netlist, 3, verify)


def ex064_adsr_envelope() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
static volatile uint32_t g_tick = 0U;
static volatile uint32_t g_env = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t tick = g_tick++;
    uint32_t env = g_env;
    if (tick < 10U) {{
        env += 380U;
        if (env > 3800U) env = 3800U;
        GPIOA_BSRR = (1UL << 0);
    }} else if (tick < 20U) {{
        if (env > 2000U) env -= 180U;
        GPIOA_BSRR = (1UL << 0);
    }} else if (tick < 30U) {{
        env = 2000U;
        GPIOA_BSRR = (1UL << 0);
    }} else {{
        if (env > 200U) env -= 200U;
        else env = 0U;
        GPIOA_BSRR = (1UL << 16);
    }}
    g_env = env;
    DAC_DHR12R1 = env;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);
    RCC_APB1ENR |= (1UL << 29);
    GPIOA_CRL = 0x00000003UL; /* PA0 gate indicator */
    DAC_CR = (1UL << 0);

    /* TIM2 @ 40 kHz (25 us per ADSR tick -> 1.0 ms full ADSR contour) */
    tim2_init_irq(8U, 199U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex064: 72MHz TIM2-ISR ADSR Envelope + 2N2222 Emitter Follower + VSWITCH Gate
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_gate] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_gate] [v_gate] d2a
Rg v_gate 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_env_raw jit_dac0

* 2N2222 NPN emitter-follower current buffer driving smoothed CV load
Vcc v_cc 0 DC 5.0
.model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100)
Rdrv v_env_raw v_base 100
Cdrv v_base 0 1n
Q_ef v_cc v_base v_env Q2N2222
Re_ld v_env 0 1k

* VSWITCH-gated audio carrier driven by PA0 gate
V_car v_car 0 SIN(0 1.0 10k)
.model sw_env VSWITCH(Ron=1 Roff=1Meg Von=2.0 Voff=0.8)
S_env v_car v_gated v_gate 0 sw_env
R_gt v_gated 0 10k

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_env) v(v_gate) v(v_gated)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        venv, vgate, vgated = ys
        pk = float(np.max(venv))
        sus = avg_in(t, venv, 500e-6, 720e-6)
        rel_end = val_at(t, venv, 1.15e-3)
        g_sus = val_at(t, vgate, 550e-6)
        g_end = val_at(t, vgate, 1.15e-3)
        car_on = ptp_in(t, vgated, 400e-6, 700e-6)
        car_off = ptp_in(t, vgated, 950e-6, 1.18e-3)
        ok = (pk > 1.9) and (0.6 < sus < 1.5) and (rel_end < 0.2) and (g_sus > 3.0) and (g_end < 0.2) and (car_on > 1.5) and (car_off < 0.05)
        return ok, f"EF Peak={pk:.2f}V, Sus={sus:.2f}V, Rel={rel_end:.2f}V, Gate={g_sus:.1f}->{g_end:.1f}V, Car={car_on:.2f}->{car_off:.3f}V"

    return build_and_run(64, SUITE, "adsr_envelope", "TIM2 ADSR + 2N2222 buffer + VSWITCH gate", c_code, netlist, 3, verify)


def ex065_audio_noise_gate() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
#define BUF_LEN 4U
static volatile uint16_t g_env_buf[BUF_LEN];

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;               /* PA0 unmute gate */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_env_buf[0];
    DMA1_CNDTR1 = BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);

        uint32_t peak = 0U;
        for (uint32_t k = 0U; k < BUF_LEN; k++) {{
            uint32_t s = g_env_buf[k] & 0x0FFFU;
            if (s > peak) peak = s;
        }}
        GPIOA_ODR = (peak > 700U) ? 1UL : 0UL; /* > 0.56 V */
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex065: 72MHz TIM2+DMA1 Audio Noise-Gate / Squelch + Schottky Envelope & VSWITCH Gate
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_gate] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_gate] [v_gate] d2a
Rg v_gate 0 100k

* Quiet noise floor (0.2V) 0..0.4ms, then active audio (2.0V) 0.4..1.0ms
B_aud v_aud 0 V=((time < 0.4m) ? 0.2 : 2.0) * sin(6.283185*10000*time)

* Real Schottky diode envelope detector feeding ADC0
.model dmod D(Is=1e-5 N=1.0 Rs=0.5)
D_env v_aud v_env dmod
C_env v_env 0 47n
R_env v_env 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_env] v_env_m jit_adc0
Rm0 v_env_m 0 1Meg

.model sw_gate VSWITCH(Ron=1 Roff=1Meg Von=2.0 Voff=0.8)
S_gate v_aud v_out v_gate 0 sw_gate
R_load v_out 0 10k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_aud) v(v_out) v(v_gate)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vout, vgate = ys
        g_q = avg_in(t, vgate, 100e-6, 350e-6)
        o_q = ptp_in(t, vout, 100e-6, 350e-6)
        g_a = avg_in(t, vgate, 550e-6, 950e-6)
        o_a = ptp_in(t, vout, 550e-6, 950e-6)
        ok = (g_q < 0.2) and (o_q < 0.05) and (g_a > 3.0) and (o_a > 3.0)
        return ok, f"Muted p2p={o_q:.3f}V (gate={g_q:.1f}V), Active p2p={o_a:.2f}V (gate={g_a:.1f}V)"

    return build_and_run(65, SUITE, "audio_noise_gate", "TIM2+DMA1 Schottky noise gate", c_code, netlist, 3, verify)


def ex066_fullwave_rectifier_rms() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
#define BUF_LEN 4U
static volatile uint16_t g_fw_buf[BUF_LEN];

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 29);             /* DAC */
    GPIOA_CRL = 0x00000003UL;               /* PA0 high-level indicator */
    GPIOA_ODR = 0U;
    DAC_CR = (1UL << 0);

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_fw_buf[0];
    DMA1_CNDTR1 = BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    uint32_t avg = 0U;
    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);

        uint32_t sum = 0U;
        for (uint32_t k = 0U; k < BUF_LEN; k++) {{
            sum += (g_fw_buf[k] & 0x0FFFU);
        }}
        uint32_t s = sum / BUF_LEN;
        avg = (avg * 3U + s) >> 2;
        DAC_DHR12R1 = avg;
        GPIOA_ODR = (avg > 950U) ? 1UL : 0UL;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex066: 72MHz TIM2+DMA1 Full-Wave 4-Diode Schottky Bridge Rectifier / RMS Estimator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_est jit_dac0
Rest v_est 0 100k

* Low AC (0.5Vpk) 0..0.45ms, then High AC (2.2Vpk) 0.45..1.2ms (floating bridge input)
B_ac v_ac_p v_ac_n V=((time < 0.45m) ? 0.5 : 2.2) * sin(6.283185*12000*time)
.model dmod D(Is=1e-5 N=1.0 Rs=0.5)
D1 v_ac_p v_fw dmod
D2 v_ac_n v_fw dmod
D3 0      v_ac_p dmod
D4 0      v_ac_n dmod
R_fw v_fw 0 10k
R_s v_fw v_fw_s 470
C_s v_fw_s 0 47n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fw_s] v_fw_m jit_adc0
Rm0 v_fw_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_fw_s) v(v_est) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vfw, vest, vhi = ys
        f_lo = avg_in(t, vfw, 100e-6, 400e-6)
        f_hi = avg_in(t, vfw, 750e-6, 1.15e-3)
        e_lo = avg_in(t, vest, 100e-6, 400e-6)
        e_hi = avg_in(t, vest, 750e-6, 1.15e-3)
        h_lo = val_at(t, vhi, 350e-6)
        h_hi = val_at(t, vhi, 1.0e-3)
        ok = (f_lo < 0.6) and (f_hi > 1.0) and (e_hi > e_lo + 0.5) and (h_lo < 0.2) and (h_hi > 3.0)
        return ok, f"Rect {f_lo:.2f}->{f_hi:.2f}V, Est {e_lo:.2f}->{e_hi:.2f}V, PA0 {h_lo:.1f}->{h_hi:.1f}V"

    return build_and_run(66, SUITE, "fullwave_rectifier_rms", "TIM2+DMA1 Schottky bridge RMS", c_code, netlist, 3, verify)


def ex067_dual_vref_trim() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
static volatile int32_t g_d0 = 1100;
static volatile int32_t g_d1 = 2600;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    const int32_t t0 = 1550; /* ~1.25 V */
    const int32_t t1 = 3100; /* ~2.50 V */

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {{}}
    int32_t m0 = (int32_t)(ADC1_DR & 0x0FFFU);

    ADC1_SQR3 = 1U;
    ADC1_CR2  = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {{}}
    int32_t m1 = (int32_t)(ADC1_DR & 0x0FFFU);

    int32_t e0 = t0 - m0;
    int32_t e1 = t1 - m1;

    int32_t d0 = g_d0 + (e0 / 2);
    int32_t d1 = g_d1 + (e1 / 2);
    if (d0 < 0) d0 = 0; if (d0 > 4095) d0 = 4095;
    if (d1 < 0) d1 = 0; if (d1 > 4095) d1 = 4095;
    g_d0 = d0;
    g_d1 = d1;

    DAC_DHR12R1 = (uint32_t)d0;
    DAC_DHR12R2 = (uint32_t)d1;

    if ((e0 > -80 && e0 < 80) && (e1 > -80 && e1 < 80)) {{
        GPIOA_BSRR = (1UL << 0);
    }} else {{
        GPIOA_BSRR = (1UL << 16);
    }}
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 29);             /* DAC */
    GPIOA_CRL = 0x00000003UL;               /* PA0 both refs locked */
    GPIOA_ODR = 0U;

    DAC_CR = (1UL << 0) | (1UL << 16);
    DAC_DHR12R1 = (uint32_t)g_d0;
    DAC_DHR12R2 = (uint32_t)g_d1;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 20 kHz (72 MHz / 9 / 400 -> 50 us per trim tick) */
    tim2_init_irq(8U, 399U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex067: 72MHz TIM2-ISR Dual-Channel Vref Trim + Matched Sallen-Key Butterworth Buffers
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok] [v_ok] d2a
Rok v_ok 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_r0_raw jit_dac0
a_dac1 [v_zero] v_r1_raw jit_dac1

* Matched 2nd-order Sallen-Key Butterworth output buffers (fc = 22.5 kHz)
R0a v_r0_raw v_0n1 1k
R0b v_0n1    v_0n2 1k
C0a v_0n1    v_ref0 10n
C0b v_0n2    0      5n
E_b0 v_ref0 0 v_0n2 0 1.0
Rl0 v_ref0 0 10k

R1a v_r1_raw v_1n1 1k
R1b v_1n1    v_1n2 1k
C1a v_1n1    v_ref1 10n
C1b v_1n2    0      5n
E_b1 v_ref1 0 v_1n2 0 1.0
Rl1 v_ref1 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_ref0] v_m0 jit_adc0
a_adc1 [v_ref1] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ref0) v(v_ref1) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vr0, vr1, vok = ys
        a0 = avg_in(t, vr0, 700e-6, 1.2e-3)
        a1 = avg_in(t, vr1, 700e-6, 1.2e-3)
        ok_end = val_at(t, vok, 1.1e-3)
        ok = (1.10 < a0 < 1.40) and (2.35 < a1 < 2.65) and (ok_end > 3.0)
        return ok, f"Ref0={a0:.2f}V (tgt 1.25V), Ref1={a1:.2f}V (tgt 2.50V), Lock={ok_end:.1f}V"

    return build_and_run(67, SUITE, "dual_vref_trim", "TIM2 dual Vref trim + Sallen-Key", c_code, netlist, 3, verify)


def ex068_diff_instrumentation_mon() -> ExampleResult:
    c_code = f"""{_STM32_TIM2_PREAMBLE}
void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {{}}
    int32_t vp = (int32_t)(ADC1_DR & 0x0FFFU);

    ADC1_SQR3 = 1U;
    ADC1_CR2  = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {{}}
    int32_t vm = (int32_t)(ADC1_DR & 0x0FFFU);

    int32_t diff = vp - vm;
    uint32_t flags = 0U;
    if (diff > 500)  flags |= (1UL << 0);
    if (diff < -500) flags |= (1UL << 1);
    GPIOA_ODR = flags;

    int32_t out = 2048 + (diff / 2);
    if (out < 0) out = 0;
    if (out > 4095) out = 4095;
    DAC_DHR12R1 = (uint32_t)out;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 29);             /* DAC */
    GPIOA_CRL = 0x00000033UL;               /* PA0=POS_DIFF, PA1=NEG_DIFF */
    GPIOA_ODR = 0U;
    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = 2048U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex068: 72MHz TIM2-ISR 2-Ch Differential Monitor + D1N4148 Clamps + Sallen-Key Output
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pos d_neg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pos d_neg] [v_pos v_neg] d2a
Rp v_pos 0 100k
Rn v_neg 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_diff_raw jit_dac0

* 2nd-order Sallen-Key Butterworth output buffer (fc = 22.5 kHz)
Rd1 v_diff_raw v_dn1 1k
Rd2 v_dn1      v_dn2 1k
Cd1 v_dn1      v_diff_out 10n
Cd2 v_dn2      0          5n
E_d v_diff_out 0 v_dn2 0 1.0
R_ld v_diff_out 0 10k

* 0..300u: diff=0; 350..650u: diff=+1.4V; 700..1000u: diff=-1.4V
Vdd v_dd 0 DC 3.3
Vp v_p 0 PWL(0 1.0  300u 1.0  350u 2.4  650u 2.4  700u 0.9  1m 0.9)
Vm v_m 0 PWL(0 1.0  300u 1.0  350u 1.0  650u 1.0  700u 2.3  1m 2.3)

* Front-end RC anti-aliasing + D1N4148 rail-protection clamps
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
Rp_in v_p v_pf 470
Cp_in v_pf 0 1n
Dp_h v_pf v_dd D1N4148
Dp_l 0    v_pf D1N4148

Rm_in v_m v_mf 470
Cm_in v_mf 0 1n
Dm_h v_mf v_dd D1N4148
Dm_l 0    v_mf D1N4148

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_pf] v_pm jit_adc0
a_adc1 [v_mf] v_mm jit_adc1
Rm0 v_pm 0 1Meg
Rm1 v_mm 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_diff_out) v(v_pos) v(v_neg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vd, vp, vn = ys
        p0, n0 = val_at(t, vp, 150e-6), val_at(t, vn, 150e-6)
        p1, n1, d1 = val_at(t, vp, 500e-6), val_at(t, vn, 500e-6), val_at(t, vd, 500e-6)
        p2, n2, d2 = val_at(t, vp, 850e-6), val_at(t, vn, 850e-6), val_at(t, vd, 850e-6)
        ok = (
            (p0 < 0.2 and n0 < 0.2)
            and (p1 > 3.0 and n1 < 0.2 and d1 > 2.0)
            and (p2 < 0.2 and n2 > 3.0 and d2 < 1.3)
        )
        return ok, f"Zero=({p0:.1f},{n0:.1f}), +1.4V=({p1:.1f},{n1:.1f},D={d1:.2f}V), -1.4V=({p2:.1f},{n2:.1f},D={d2:.2f}V)"

    return build_and_run(68, SUITE, "diff_instrumentation_mon", "TIM2 diff monitor + clamps + Sallen-Key", c_code, netlist, 3, verify)


ALL_RUNNERS = [
    ex052_dual_dac_mixer_vu,
    ex053_single_dac_sine_2nd_rc,
    ex054_sawtooth_comparator_pwm,
    ex055_vca_divider_monitor,
    ex056_dtmf_dual_tone,
    ex057_diode_peak_detector,
    ex058_agc_feedback_loop,
    ex059_lpf_freq_responder,
    ex060_hpf_ac_detector,
    ex061_bandpass_rlc_detector,
    ex062_dac_staircase_linearity,
    ex063_lissajous_quadrature,
    ex064_adsr_envelope,
    ex065_audio_noise_gate,
    ex066_fullwave_rectifier_rms,
    ex067_dual_vref_trim,
    ex068_diff_instrumentation_mon,
]

if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
