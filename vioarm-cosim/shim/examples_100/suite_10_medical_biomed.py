#!/usr/bin/env python3
"""Suite 10 (Examples 176-200): Medical, Biomedical, Lab & Scientific Instruments.

25 CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE co-simulation examples.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_10_medical_biomed"

# Shared verified SPICE device models (VioMATRIXC)
_SPICE_SCHOTTKY = ".model DBAT54 D(Is=1e-7 N=1.05 Rs=1.2 Cjo=10p BV=30)"
_SPICE_D1N4148 = ".model D1N4148 D(Is=2.52e-9 N=1.752 Rs=0.568 BV=75)"
_SPICE_DLED = ".model DLED D(Is=1e-15 N=1.8 Rs=2.0)"
_SPICE_2N2222 = ".model Q2N2222 NPN(Is=1e-14 Bf=200 Vaf=100 Ikf=0.3 Rc=1 Rb=10)"
_SPICE_IRLZ44N = (
    ".model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=22m Rs=10m Rb=10m Kp=30 "
    "Cgdmax=1.0n Cgdmin=50p Cgs=1.5n Cjo=900p Is=1e-11 mtriode=1.2)"
)

# Shared bare-metal STM32F103 preamble with 72 MHz HSE->PLL x9, TIM2 (IRQ 28),
# EXTI0 (IRQ 6), DMA1_CH1, ADC1, DAC, and WFI support.
_STM32_MED_PREAMBLE = r"""#include <stdint.h>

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
#define GPIOA_IDR    REG32(0x40010808UL)
#define GPIOA_ODR    REG32(0x4001080CUL)
#define GPIOA_BSRR   REG32(0x40010810UL)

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

static inline void startup_copy_init(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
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

static inline void dma1_adc1_init(volatile uint16_t *buf, uint32_t len) {
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 9); /* ADC1 */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)buf;
    DMA1_CNDTR1 = len;
    /* MSIZE=16b | PSIZE=16b | MINC | CIRC | EN */
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);
    ADC1_SQR3   = 0U;
    ADC1_CR2    = (1UL << 8) | 1UL; /* DMA | ADON */
}

static inline void exti0_init_rising(void) {
    EXTI_IMR  |= 1UL;
    EXTI_RTSR |= 1UL;
    EXTI_PR    = 1UL;
    NVIC_ISER0 = (1UL << 6); /* IRQ 6: EXTI0 */
}
"""

_VEC_TABLE_TIM2 = r"""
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

void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }
"""

_VEC_TABLE_EXTI0_TIM2 = r"""
void EXTI0_IRQHandler(void);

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
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)EXTI0_IRQHandler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }
"""


# ---------------------------------------------------------------------------
# 176: ECG R-peak heartbeat detector (TIM2+DMA1+EXTI0+WFI + INA + Sallen-Key)
# ---------------------------------------------------------------------------
def ex176_ecg_rpeak_detector() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_beat = 0U;
static volatile uint32_t g_qrs_irq = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_qrs_irq++;
    g_beat = 1U;
    GPIOA_ODR = (1UL << 1); /* PA1 = beat LED via 2N2222 */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL; /* SWSTART | DMA | ADON */
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    /* PA0 = EXTI0 QRS comparator in (0x4), PA1 = beat LED out (0x3) */
    GPIOA_CRL = 0x00000034UL;
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    exti0_init_rising();
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) */
    tim2_init_irq(8U, 79U);

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t code = g_adc_buf[0] & 0x0FFFU;
            if (!g_beat && code > 2234U) {        /* > 1.80 V R-peak */
                g_beat = 1U;
            } else if (g_beat && code < 1241U) {  /* < 1.00 V re-arm */
                g_beat = 0U;
            }
            GPIOA_ODR = (g_beat << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex176: ECG R-Peak Detector (TIM2+DMA1+EXTI0+WFI + INA + Sallen-Key + BAT54S + 2N2222)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_in [v_qrs] [d_qrs] a2d
a_mcu [d_qrs] [d_beat] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_beat] [v_beat] d2a
Rled_pd v_beat 0 100k

* 2N2222 beat indicator LED driver
{_SPICE_2N2222}
{_SPICE_DLED}
Vsup v_sup 0 DC 3.3
Rb_drv v_beat v_b 1k
Q_drv v_c v_b 0 Q2N2222
D_led v_sup v_a DLED
R_led v_a v_c 220

* Differential ECG lead + dual-Schottky ESD/defib input clamps
{_SPICE_SCHOTTKY}
Vecg_p v_ep 0 PWL(0 0.06  160u 0.06  200u 0.26  240u 0.06  560u 0.06  600u 0.26  640u 0.06  900u 0.06)
Vecg_n v_en 0 DC 0.0
Rprot_p v_ep v_inp 1k
Rprot_n v_en v_inn 1k
D_esd1 v_inp v_sup DBAT54
D_esd2 0     v_inp DBAT54
Rin_p v_inp 0 10Meg
Rin_n v_inn 0 10Meg

* 3-op-amp Instrumentation Amplifier (G=10)
E_ina v_ina 0 v_inp v_inn 10.0

* 2nd-order Sallen-Key Butterworth anti-alias LPF (fc=50kHz, Q=0.707)
Rsk1 v_ina v_sk1 1.5k
Rsk2 v_sk1 v_sk2 1.5k
Csk1 v_sk1 v_flt 3.0n
Csk2 v_sk2 0     1.5n
E_sk v_flt 0 v_sk2 0 1.0

* Hardware QRS comparator -> EXTI0 (PA0) when filtered ECG > 1.80 V
B_qrs v_qrs 0 V = (V(v_flt) > 1.8) ? 3.3 : 0.0
Rqrs v_qrs 0 100k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_flt] v_em jit_adc0
Rm0 v_em 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_flt) v(v_beat)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_ecg, v_beat = ys
        b0 = val_at(t, v_beat, 100e-6)
        p1 = val_at(t, v_beat, 205e-6)
        mid = val_at(t, v_beat, 400e-6)
        p2 = val_at(t, v_beat, 605e-6)
        end = val_at(t, v_beat, 820e-6)
        ok = (b0 < 0.2) and (p1 > 3.0) and (mid < 0.2) and (p2 > 3.0) and (end < 0.2)
        return ok, f"Base={b0:.1f}V Peak1={p1:.1f}V Mid={mid:.1f}V Peak2={p2:.1f}V End={end:.1f}V"

    return build_and_run(176, SUITE, "ecg_rpeak_detector", "ECG R-Peak (TIM2+DMA1+EXTI0+INA+SK)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 177: Pulse oximeter (SpO2) red/IR dual-LED alternating driver (TIM2 + 2N2222)
# ---------------------------------------------------------------------------
def ex177_spo2_dual_led() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_phase = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t p = g_phase++ & 3U;
    if (p == 0U) {
        GPIOA_ODR = (1UL << 0); /* RED on, IR off */
    } else if (p == 2U) {
        GPIOA_ODR = (1UL << 1); /* IR on, RED off */
    } else {
        GPIOA_ODR = 0U;         /* non-overlapping dead-time */
    }
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = RED LED, PA1 = IR LED */
    GPIOA_ODR = 0U;

    /* TIM2 @ 10 kHz phase tick (72 MHz / 72 / 100) -> 2.5 kHz mux cycle */
    tim2_init_irq(71U, 99U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex177: SpO2 Dual-LED Alternating Driver (TIM2+WFI + Dual 2N2222 Optical Drivers)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_red d_ir] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_red d_ir] [v_red v_ir] d2a
R1 v_red 0 100k
R2 v_ir 0 100k

{_SPICE_2N2222}
{_SPICE_DLED}
Vsup v_sup 0 DC 3.3
* Red LED channel (2N2222 low-side driver)
Rb_r v_red v_br 1k
Q_red v_rc v_br 0 Q2N2222
D_red v_sup v_ra DLED
R_red v_ra v_rc 120
* IR LED channel (2N2222 low-side driver)
Rb_i v_ir v_bi 1k
Q_ir v_ic v_bi 0 Q2N2222
D_ir v_sup v_ia DLED
R_ir v_ia v_ic 120

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_red) v(v_ir) v(v_rc) v(v_ic)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_r, v_i, v_rc, v_ic = ys
        pr = ptp_in(t, v_r, 0.0, 600e-6)
        pi = ptp_in(t, v_i, 0.0, 600e-6)
        overlap = float(np.max(np.minimum(v_r, v_i)))
        rc_low = float(np.min(v_rc))
        ic_low = float(np.min(v_ic))
        ok = (pr > 2.8) and (pi > 2.8) and (overlap < 0.5) and (rc_low < 0.5) and (ic_low < 0.5)
        return ok, f"RedPTP={pr:.2f}V IrPTP={pi:.2f}V Ovlp={overlap:.2f}V VceMin={rc_low:.2f}/{ic_low:.2f}V"

    return build_and_run(177, SUITE, "spo2_dual_led", "SpO2 Red/IR (TIM2+WFI+2N2222)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 178: Infusion pump occlusion pressure alarm (TIM2+DMA1+INA+Sallen-Key)
# ---------------------------------------------------------------------------
def ex178_infusion_occlusion() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_alarm = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = pump enable, PA1 = occlusion alarm */
    GPIOA_ODR = 1U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t p = g_adc_buf[0] & 0x0FFFU;
            if (!g_alarm && p > 2730U) {          /* > 2.20 V occlusion */
                g_alarm = 1U;
            } else if (g_alarm && p < 1489U) {    /* < 1.20 V cleared */
                g_alarm = 0U;
            }
            uint32_t pump = g_alarm ? 0U : 1U;
            GPIOA_ODR = (pump << 0) | (g_alarm << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex178: Infusion Pump Occlusion Alarm (TIM2+DMA1+WFI + INA + Sallen-Key + 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pump d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pump d_alm] [v_pump v_alm] d2a
Rp v_pump 0 100k
Ra v_alm 0 100k

{_SPICE_2N2222}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
Rb_p v_pump v_bp 1k
Q_pump v_pc v_bp 0 Q2N2222
R_pump v_sup v_pc 330

* Pressure bridge differential sense + dual-Schottky clamp + INA (G=5) + Sallen-Key LPF
Vp_p v_pp 0 PWL(0 0.16  200u 0.16  300u 0.54  550u 0.54  650u 0.16  900u 0.16)
Vp_n v_pn 0 DC 0.0
Rpr v_pp v_in 500
D_c1 v_in v_sup DBAT54
D_c2 0    v_in  DBAT54
Rin_p v_in 0 10Meg
E_ina v_ina 0 v_in v_pn 5.0
Rsk1 v_ina v_sk1 1.5k
Rsk2 v_sk1 v_sk2 1.5k
Csk1 v_sk1 v_p 3.0n
Csk2 v_sk2 0   1.5n
E_sk v_p 0 v_sk2 0 1.0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_pm jit_adc0
Rm0 v_pm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_p) v(v_pump) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vp, v_pump, v_alm = ys
        p0, a0 = val_at(t, v_pump, 150e-6), val_at(t, v_alm, 150e-6)
        p1, a1 = val_at(t, v_pump, 420e-6), val_at(t, v_alm, 420e-6)
        p2, a2 = val_at(t, v_pump, 800e-6), val_at(t, v_alm, 800e-6)
        ok = (p0 > 3.0 and a0 < 0.2) and (p1 < 0.2 and a1 > 3.0) and (p2 > 3.0 and a2 < 0.2)
        return ok, f"Norm={p0:.1f}/{a0:.1f}V Occ={p1:.1f}/{a1:.1f}V Clr={p2:.1f}/{a2:.1f}V"

    return build_and_run(178, SUITE, "infusion_occlusion", "Infusion Pump (TIM2+DMA1+INA+SK)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 179: Incubator precision 37C PI thermal controller (TIM2+DMA1+VDMOS heater)
# ---------------------------------------------------------------------------
def ex179_incubator_pi_37c() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile int32_t g_duty = 18;
static volatile uint32_t g_pwm_cnt = 0U;
static int32_t g_integ = 18 << 8;
static const int32_t kSp = 2296; /* 1.85 V -> 37.0 C */

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t c = g_pwm_cnt++ & 15U;
    GPIOA_ODR = ((int32_t)c < g_duty) ? 1U : 0U;
    if (c == 0U) {
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 = heater PWM */
    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = (uint32_t)kSp;

    dma1_adc1_init(g_adc_buf, 2U);
    /* TIM2 @ 100 kHz PWM tick (72 MHz / 9 / 80) -> 6.25 kHz heater PWM */
    tim2_init_irq(8U, 79U);

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            int32_t meas = (int32_t)(g_adc_buf[0] & 0x0FFFU);
            int32_t err = kSp - meas;
            g_integ += err;
            if (g_integ < 0) g_integ = 0;
            if (g_integ > (16 << 8)) g_integ = (16 << 8);
            int32_t d = (err >> 6) + (g_integ >> 8);
            if (d < 0) d = 0;
            if (d > 16) d = 16;
            g_duty = d;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex179: Incubator 37C PI Thermal Controller (TIM2+DMA1+WFI + VDMOS Heater)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

* IRLZ44N VDMOS low-side heater switch driving thermal RC plant
{_SPICE_IRLZ44N}
Vhtr v_htr 0 DC 3.3
Rg_h v_pwm v_g 22
Rpd_h v_g 0 100k
M_htr v_d v_g 0 0 IRLZ44N
R_htr v_htr v_d 100
* Damped thermal RC plant driven from high-side PWM node
R1 v_pwm v_temp 2k
C1 v_temp 0 50n
Ramb v_temp 0 47k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_tm jit_adc0
Rm0 v_tm 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sp) v(v_temp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_sp, v_temp = ys
        sp = avg_in(t, v_sp, 0.8e-3, 1.2e-3)
        y = avg_in(t, v_temp, 0.8e-3, 1.2e-3)
        ok = (abs(y - sp) < 0.25) and (sp > 1.7)
        return ok, f"SP={sp:.2f}V(37C) Temp={y:.2f}V Err={abs(y-sp):.2f}V"

    return build_and_run(179, SUITE, "incubator_pi_37c", "Incubator 37C PI (TIM2+DMA1+VDMOS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 180: Blood-pressure cuff inflate/bleed solenoid sequencer (TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex180_bp_cuff_sequencer() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_state = 0U; /* 0=INFLATE, 1=BLEED, 2=DONE */

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = inflate, PA1 = bleed */
    GPIOA_ODR = 1U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t p = g_adc_buf[0] & 0x0FFFU;
            if (g_state == 0U && p >= 2978U) {         /* >= 2.40 V peak cuff */
                g_state = 1U;
            } else if (g_state == 1U && p <= 744U) {   /* <= 0.60 V deflated */
                g_state = 2U;
            }
            uint32_t inf = (g_state == 0U) ? 1U : 0U;
            uint32_t bld = (g_state == 1U) ? 1U : 0U;
            GPIOA_ODR = (inf << 0) | (bld << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex180: BP Cuff Sequencer (TIM2+DMA1+WFI + Dual IRLZ44N VDMOS + Flyback + BAT54S)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_inf d_bld] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_inf d_bld] [v_inf v_bld] d2a
Ri v_inf 0 100k
Rb v_bld 0 100k

* Dual IRLZ44N VDMOS solenoid drivers with 1N4148 flyback clamps
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
V12 v_12 0 DC 12
Rg_i v_inf v_gi 22
M_inf v_di v_gi 0 0 IRLZ44N
R_inf v_12 v_di 120
D_fi v_di v_12 D1N4148
Rg_b v_bld v_gb 22
M_bld v_db v_gb 0 0 IRLZ44N
R_bld v_12 v_db 120
D_fb v_db v_12 D1N4148

* Cuff pressure sensor + dual-Schottky clamp + RC anti-alias filter
Vp v_p_raw 0 PWL(0 0.3  300u 2.7  400u 2.5  700u 0.4  900u 0.4)
Raa v_p_raw v_p 470
Caa v_p 0 2.2n
D_c1 v_p v_sup DBAT54
D_c2 0   v_p   DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_pm jit_adc0
Rm0 v_pm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_p) v(v_inf) v(v_bld)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vp, v_inf, v_bld = ys
        i0, b0 = val_at(t, v_inf, 200e-6), val_at(t, v_bld, 200e-6)
        i1, b1 = val_at(t, v_inf, 450e-6), val_at(t, v_bld, 450e-6)
        i2, b2 = val_at(t, v_inf, 820e-6), val_at(t, v_bld, 820e-6)
        ok = (i0 > 3.0 and b0 < 0.2) and (i1 < 0.2 and b1 > 3.0) and (i2 < 0.2 and b2 < 0.2)
        return ok, f"Inf={i0:.1f}/{b0:.1f}V Bleed={i1:.1f}/{b1:.1f}V Done={i2:.1f}/{b2:.1f}V"

    return build_and_run(180, SUITE, "bp_cuff_sequencer", "BP Cuff (TIM2+DMA1+VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 181: Centrifuge lid-interlock & spin-up speed governor (EXTI0+TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex181_centrifuge_governor() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_lid_closed = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_lid_closed = GPIOA_IDR & 1UL;
    if (!g_lid_closed) {
        GPIOA_ODR = 0U; /* Immediate hardware lid-open motor cutoff */
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = EXTI0 lid closed (0x4), PA1 = motor drive (0x3) */
    GPIOA_CRL = 0x00000034UL;
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    exti0_init_rising();
    EXTI_FTSR |= 1UL; /* Also trip immediately on lid-open falling edge */
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        g_lid_closed = GPIOA_IDR & 1UL;
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t spd = g_adc_buf[0] & 0x0FFFU;
            uint32_t drv = (g_lid_closed && spd < 2482U) ? 1U : 0U; /* < 2.0 V target */
            GPIOA_ODR = (drv << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex181: Centrifuge Lid-Interlock & Governor (EXTI0+TIM2+DMA1 + IRLZ44N VDMOS)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
Vlid v_lid 0 PWL(0 0.0  150u 0.0  160u 3.3  700u 3.3  710u 0.0  900u 0.0)
a_in [v_lid] [d_lid] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_lid] [d_drv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_drv] [v_drv] d2a
Rd v_drv 0 100k

* IRLZ44N VDMOS motor drive switch + flyback clamp diode
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
V12 v_12 0 DC 12
Rg_m v_drv v_g 22
M_mtr v_d v_g 0 0 IRLZ44N
R_mtr v_12 v_d 50
D_fly v_d v_12 D1N4148

* Speed sensor front-end + dual-Schottky clamp + RC filter
Vspd v_spd_raw 0 PWL(0 0.5  400u 0.5  450u 2.5  600u 2.5  620u 1.0  900u 1.0)
Raa v_spd_raw v_spd 470
Caa v_spd 0 2.2n
D_c1 v_spd v_sup DBAT54
D_c2 0     v_spd DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_spd] v_sm jit_adc0
Rm0 v_sm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lid) v(v_spd) v(v_drv)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vl, _vs, v_drv = ys
        open0 = val_at(t, v_drv, 80e-6)
        spin = val_at(t, v_drv, 300e-6)
        over = val_at(t, v_drv, 520e-6)
        open1 = val_at(t, v_drv, 820e-6)
        ok = (open0 < 0.2) and (spin > 3.0) and (over < 0.2) and (open1 < 0.2)
        return ok, f"Open0={open0:.1f}V Spin={spin:.1f}V OverSpd={over:.1f}V Open1={open1:.1f}V"

    return build_and_run(181, SUITE, "centrifuge_governor", "Centrifuge (EXTI0+TIM2+DMA1+VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 182: PCR thermal cycler 3-temperature step sequencer (95/55/72C)
# ---------------------------------------------------------------------------
def ex182_pcr_cycler() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static uint32_t g_last_sp = 0xFFFFFFFFUL;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 = VDMOS heater active */
    DAC_CR = (1UL << 0);

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t ph = g_adc_buf[0] & 0x0FFFU;
            uint32_t sp;
            uint32_t htr;
            if (ph < 1365U) {          /* Phase 0 (<1.1V): 95C denature -> 2.85V */
                sp = 3537U;
                htr = 1U;
            } else if (ph < 2730U) {   /* Phase 1 (1.1-2.2V): 55C anneal -> 1.65V */
                sp = 2048U;
                htr = 0U;
            } else {                   /* Phase 2 (>2.2V): 72C extend -> 2.16V */
                sp = 2681U;
                htr = 1U;
            }
            if (sp != g_last_sp) {
                DAC_DHR12R1 = sp;
                g_last_sp = sp;
            }
            GPIOA_ODR = htr;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex182: PCR Thermal Cycler 3-Temp Sequencer (TIM2+DMA1+WFI + VDMOS Heater)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_htr] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_htr] [v_htr] d2a
Rh v_htr 0 100k

* IRLZ44N VDMOS PCR block heater actuator
{_SPICE_IRLZ44N}
Vsup v_sup 0 DC 3.3
Rg_h v_htr v_g 22
M_htr v_d v_g 0 0 IRLZ44N
R_blk v_sup v_d 10

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

Vph v_ph 0 PWL(0 0.5  290u 0.5  300u 1.6  590u 1.6  600u 2.7  900u 2.7)
* Anti-alias RC filter on phase sense
Raa v_ph v_pf 470
Caa v_pf 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pf] v_pm jit_adc0
Rm0 v_pm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sp) v(v_htr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_sp, _v_htr = ys
        s95 = avg_in(t, v_sp, 100e-6, 250e-6)
        s55 = avg_in(t, v_sp, 400e-6, 550e-6)
        s72 = avg_in(t, v_sp, 700e-6, 850e-6)
        ok = (abs(s95 - 2.85) < 0.15) and (abs(s55 - 1.65) < 0.15) and (abs(s72 - 2.16) < 0.15)
        return ok, f"95C={s95:.2f}V 55C={s55:.2f}V 72C={s72:.2f}V"

    return build_and_run(182, SUITE, "pcr_cycler", "PCR 3-Temp (TIM2+DMA1+VDMOS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 183: Spectrophotometer photodiode TIA gain switcher (TIM2+DMA1+BAT54S)
# ---------------------------------------------------------------------------
def ex183_spectrophotometer_tia() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_hgain = 1U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = high-gain switch */
    GPIOA_ODR = 1U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t v = g_adc_buf[0] & 0x0FFFU;
            if (g_hgain && v > 2730U) {           /* > 2.20 V bright -> low gain */
                g_hgain = 0U;
            } else if (!g_hgain && v < 1241U) {   /* < 1.00 V dim -> high gain */
                g_hgain = 1U;
            }
            GPIOA_ODR = g_hgain;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex183: Spectrophotometer Photodiode TIA Gain Switcher (TIM2+DMA1+BAT54S)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_gain] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_gain] [v_gain] d2a
Rg v_gain 0 100k

* Analog gain switch element
Vref v_ref 0 DC 3.3
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sgain v_ref v_gnode v_gain 0 sw1
Rload v_gnode 0 1k

* TIA output with dual-Schottky clamp + anti-alias filter
{_SPICE_SCHOTTKY}
Vpd v_pd_raw 0 PWL(0 0.4  200u 0.4  300u 2.8  550u 2.8  650u 0.4  900u 0.4)
Rtia v_pd_raw v_pd 470
Ctia v_pd 0 2.2n
D_c1 v_pd v_ref DBAT54
D_c2 0    v_pd  DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pd] v_pm jit_adc0
Rm0 v_pm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pd) v(v_gain) v(v_gnode)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vpd, v_gain, v_gn = ys
        g0 = val_at(t, v_gain, 150e-6)
        g1 = val_at(t, v_gain, 420e-6)
        g2 = val_at(t, v_gain, 800e-6)
        ok = (g0 > 3.0) and (g1 < 0.2) and (g2 > 3.0) and (val_at(t, v_gn, 150e-6) > 3.0)
        return ok, f"Dim={g0:.1f}V Bright={g1:.1f}V Dim2={g2:.1f}V"

    return build_and_run(183, SUITE, "spectrophotometer_tia", "Spectrophotometer TIA (TIM2+DMA1+ESD)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 184: Electrophoresis HV current-limit monitor (EXTI0 IRQ 6 latch + VDMOS)
# ---------------------------------------------------------------------------
def ex184_electrophoresis_hv() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_tripped = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_tripped = 1U;
    GPIOA_ODR = (1UL << 2); /* PA1=HV_EN off, PA2=TRIP on */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Periodic heartbeat/watchdog refresh keeping latch state */
    uint32_t hv_en = g_tripped ? 0U : 1U;
    GPIOA_ODR = (hv_en << 1) | (g_tripped << 2);
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = EXTI0 OC comparator in (0x4), PA1 = HV_EN (0x3), PA2 = TRIP (0x3) */
    GPIOA_CRL = 0x00000334UL;
    GPIOA_ODR = (1UL << 1);

    exti0_init_rising();
    tim2_init_irq(71U, 49U); /* 20 kHz supervisory tick */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex184: Electrophoresis HV Current-Limit (EXTI0 IRQ6 Latch + VDMOS + BAT54S)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_in [v_oc] [d_oc] a2d
a_mcu [d_oc] [d_en d_trip] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_trip] [v_en v_trip] d2a
Re v_en 0 100k
Rt v_trip 0 100k

* IRLZ44N VDMOS HV supply enable switch
{_SPICE_IRLZ44N}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
Rg_hv v_en v_g 22
M_hv v_d v_g 0 0 IRLZ44N
R_hv v_sup v_d 100

* Current-sense amplifier + dual-Schottky clamp + fast OC comparator -> EXTI0 (PA0)
Vi v_is_raw 0 PWL(0 0.8  250u 0.8  300u 2.8  450u 2.8  500u 0.5  800u 0.5)
Ris v_is_raw v_is 220
D_c1 v_is v_sup DBAT54
D_c2 0    v_is  DBAT54
B_oc v_oc 0 V = (V(v_is) > 2.0) ? 3.3 : 0.0
Roc v_oc 0 100k

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_en) v(v_trip)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vi, v_en, v_tr = ys
        e0, t0 = val_at(t, v_en, 150e-6), val_at(t, v_tr, 150e-6)
        e1, t1 = val_at(t, v_en, 400e-6), val_at(t, v_tr, 400e-6)
        e2, t2 = val_at(t, v_en, 700e-6), val_at(t, v_tr, 700e-6)
        ok = (e0 > 3.0 and t0 < 0.2) and (e1 < 0.2 and t1 > 3.0) and (e2 < 0.2 and t2 > 3.0)
        return ok, f"Norm={e0:.1f}/{t0:.1f}V Fault={e1:.1f}/{t1:.1f}V Latched={e2:.1f}/{t2:.1f}V"

    return build_and_run(184, SUITE, "electrophoresis_hv", "Electrophoresis HV (EXTI0+VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 185: CPAP blower pressure closed-loop PWM regulator (TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex185_cpap_blower_pwm() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile int32_t g_duty = 8;
static volatile uint32_t g_pwm_cnt = 0U;
static int32_t g_integ = 8 << 8;
static const int32_t kSp = 2048; /* 1.65 V target CPAP pressure */

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t c = g_pwm_cnt++ & 15U;
    GPIOA_ODR = ((int32_t)c < g_duty) ? 1U : 0U;
    if (c == 0U) {
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 = blower PWM */
    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = (uint32_t)kSp;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kHz tick -> 6.25 kHz PWM */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            int32_t meas = (int32_t)(g_adc_buf[0] & 0x0FFFU);
            int32_t err = kSp - meas;
            g_integ += err;
            if (g_integ < 0) g_integ = 0;
            if (g_integ > (16 << 8)) g_integ = (16 << 8);
            int32_t d = (err >> 6) + (g_integ >> 8);
            if (d < 0) d = 0;
            if (d > 16) d = 16;
            g_duty = d;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex185: CPAP Blower Pressure Regulator (TIM2+DMA1+WFI + VDMOS + Pneumatic RC)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

* IRLZ44N VDMOS blower PWM driver + flyback diode
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
Vsup v_sup 0 DC 3.3
Rg_b v_pwm v_g 22
M_blw v_d v_g 0 0 IRLZ44N
R_blw v_sup v_d 50
D_fly v_d v_sup D1N4148

* Fast damped blower pneumatic RC pressure model
Rb1 v_pwm v_pr 2k
Cb1 v_pr 0 50n
Rleak v_pr 0 47k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pr] v_pm jit_adc0
Rm0 v_pm 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sp) v(v_pr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_sp, v_pr = ys
        sp = avg_in(t, v_sp, 0.8e-3, 1.2e-3)
        pr = avg_in(t, v_pr, 0.8e-3, 1.2e-3)
        ok = (abs(pr - sp) < 0.25) and (sp > 1.5)
        return ok, f"SP={sp:.2f}V Press={pr:.2f}V Err={abs(pr-sp):.2f}V"

    return build_and_run(185, SUITE, "cpap_blower_pwm", "CPAP Blower (TIM2+DMA1+VDMOS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 186: Ultrasonic nebulizer piezoelectric burst driver (TIM2+WFI+VDMOS)
# ---------------------------------------------------------------------------
def ex186_ultrasonic_nebulizer() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_step = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_step++ & 15U;
    /* 12 half-cycles of ultrasonic burst followed by 4-tick inter-burst gap */
    GPIOA_ODR = (s < 12U && (s & 1U) == 0U) ? 1U : 0U;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = piezo burst drive */
    GPIOA_ODR = 0U;

    /* TIM2 @ 50 kHz toggle tick (72 MHz / 9 / 160) -> 25 kHz piezo excitation */
    tim2_init_irq(8U, 159U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex186: Ultrasonic Nebulizer Piezo Burst (TIM2+WFI + IRLZ44N VDMOS + RLC Tank)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_drv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_drv] [v_drv] d2a
Rd v_drv 0 100k

* IRLZ44N VDMOS driver + flyback clamp + piezo equivalent RLC tank
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
Vsup v_sup 0 DC 3.3
Rg_p v_drv v_g 22
M_pzo v_in v_g 0 0 IRLZ44N
R_pull v_sup v_in 100
D_fly v_in v_sup D1N4148
Lpiezo v_in v_pzo 47u
Rpiezo v_pzo v_cap 47
Cpiezo v_cap 0 10n

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_drv) v(v_cap)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_drv, v_cap = ys
        pd = ptp_in(t, v_drv, 0.0, 600e-6)
        pc = ptp_in(t, v_cap, 0.0, 600e-6)
        ok = (pd > 2.8) and (pc > 1.0)
        return ok, f"DrvPTP={pd:.2f}V PiezoPTP={pc:.2f}V"

    return build_and_run(186, SUITE, "ultrasonic_nebulizer", "Nebulizer Piezo (TIM2+WFI+VDMOS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 187: Lab pH titrator acid/base dual-pump controller (TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex187_ph_titrator() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = base pump, PA1 = acid pump */
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t ph = g_adc_buf[0] & 0x0FFFU;
            uint32_t base = (ph < 1613U) ? 1U : 0U; /* < 1.30 V acidic */
            uint32_t acid = (ph > 2482U) ? 1U : 0U; /* > 2.00 V basic */
            GPIOA_ODR = (base << 0) | (acid << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex187: Lab pH Titrator (TIM2+DMA1+WFI + Dual IRLZ44N VDMOS + High-Z Buffer)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_base d_acid] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_base d_acid] [v_base v_acid] d2a
Rb v_base 0 100k
Ra v_acid 0 100k

* Dual IRLZ44N VDMOS dosing pump drivers + 1N4148 flyback diodes
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
V12 v_12 0 DC 12
Rg_b v_base v_gb 22
M_base v_db v_gb 0 0 IRLZ44N
R_base v_12 v_db 120
D_fb v_db v_12 D1N4148
Rg_a v_acid v_ga 22
M_acid v_da v_ga 0 0 IRLZ44N
R_acid v_12 v_da 120
D_fa v_da v_12 D1N4148

* High-Z pH glass electrode buffer + dual-Schottky clamp + RC filter
Vph v_ph_el 0 PWL(0 0.5  250u 0.5  300u 1.65  550u 1.65  600u 2.8  900u 2.8)
Rin_el v_ph_el 0 10Meg
E_ph v_ph_buf 0 v_ph_el 0 1.0
Raa v_ph_buf v_ph 470
Caa v_ph 0 2.2n
D_c1 v_ph v_sup DBAT54
D_c2 0    v_ph  DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ph] v_pm jit_adc0
Rm0 v_pm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ph) v(v_base) v(v_acid)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vp, vb, va = ys
        b0, a0 = val_at(t, vb, 150e-6), val_at(t, va, 150e-6)
        b1, a1 = val_at(t, vb, 450e-6), val_at(t, va, 450e-6)
        b2, a2 = val_at(t, vb, 780e-6), val_at(t, va, 780e-6)
        ok = (b0 > 3.0 and a0 < 0.2) and (b1 < 0.2 and a1 < 0.2) and (b2 < 0.2 and a2 > 3.0)
        return ok, f"Acidic={b0:.1f}/{a0:.1f}V Neut={b1:.1f}/{a1:.1f}V Basic={b2:.1f}/{a2:.1f}V"

    return build_and_run(187, SUITE, "ph_titrator", "pH Titrator (TIM2+DMA1+VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 188: Dissolved-oxygen sensor low-O2 aeration relay (TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex188_dissolved_oxygen_relay() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_aer = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = aeration relay */
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t o2 = g_adc_buf[0] & 0x0FFFU;
            if (!g_aer && o2 < 1489U) {          /* < 1.20 V hypoxic */
                g_aer = 1U;
            } else if (g_aer && o2 > 2358U) {    /* > 1.90 V recovered */
                g_aer = 0U;
            }
            GPIOA_ODR = g_aer;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex188: Dissolved-O2 Aeration Relay (TIM2+DMA1+WFI + IRLZ44N VDMOS + Flyback)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_aer] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_aer] [v_aer] d2a
Ra v_aer 0 100k

* IRLZ44N VDMOS low-side relay coil driver + 1N4148 flyback clamp
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
V12 v_12 0 DC 12
Rg_r v_aer v_g 22
M_rly v_fd v_g 0 0 IRLZ44N
Rcoil v_12 v_fd 120
D_fly v_fd v_12 D1N4148

* Dissolved-O2 sensor front-end + dual-Schottky clamp + RC filter
Vo2 v_o2_raw 0 PWL(0 2.5  200u 2.5  300u 0.6  550u 0.6  650u 2.3  900u 2.3)
Raa v_o2_raw v_o2 470
Caa v_o2 0 2.2n
D_c1 v_o2 v_sup DBAT54
D_c2 0    v_o2  DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_o2] v_om jit_adc0
Rm0 v_om 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_o2) v(v_aer) v(v_fd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vo, va, vfd = ys
        a0, a1, a2 = val_at(t, va, 100e-6), val_at(t, va, 420e-6), val_at(t, va, 800e-6)
        ok = (a0 < 0.2) and (a1 > 3.0) and (val_at(t, vfd, 420e-6) < 0.5) and (a2 < 0.2)
        return ok, f"Sat={a0:.1f}V LowO2={a1:.1f}V Recov={a2:.1f}V"

    return build_and_run(188, SUITE, "dissolved_oxygen_relay", "Dissolved-O2 (TIM2+DMA1+VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 189: Conductivity / TDS bridge probe monitor (TIM2+DMA1+2N2222)
# ---------------------------------------------------------------------------
def ex189_conductivity_tds() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = OK LED, PA1 = High-TDS alarm */
    GPIOA_ODR = 1U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t tds = g_adc_buf[0] & 0x0FFFU;
            uint32_t hi = (tds > 2606U) ? 1U : 0U; /* > 2.10 V */
            uint32_t ok = hi ? 0U : 1U;
            GPIOA_ODR = (ok << 0) | (hi << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex189: Conductivity/TDS Monitor (TIM2+DMA1+WFI + Dual 2N2222 + BAT54S)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ok d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok d_hi] [v_ok v_hi] d2a
Ro v_ok 0 100k
Rh v_hi 0 100k

* Dual 2N2222 BJT indicator LED drivers
{_SPICE_2N2222}
{_SPICE_DLED}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
Rb_ok v_ok v_bo 1k
Q_ok v_co v_bo 0 Q2N2222
D_ok v_sup v_ao DLED
R_ok v_ao v_co 220
Rb_hi v_hi v_bh 1k
Q_hi v_ch v_bh 0 Q2N2222
D_hi v_sup v_ah DLED
R_hi v_ah v_ch 220

* TDS bridge front-end + dual-Schottky clamp + RC filter
Vtds v_tds_raw 0 PWL(0 0.4  250u 1.5  350u 2.7  600u 2.7  700u 1.0  900u 1.0)
Raa v_tds_raw v_tds 470
Caa v_tds 0 2.2n
D_c1 v_tds v_sup DBAT54
D_c2 0     v_tds DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_tds] v_tm jit_adc0
Rm0 v_tm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tds) v(v_ok) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vt, v_ok, v_hi = ys
        o0, h0 = val_at(t, v_ok, 150e-6), val_at(t, v_hi, 150e-6)
        o1, h1 = val_at(t, v_ok, 480e-6), val_at(t, v_hi, 480e-6)
        o2, h2 = val_at(t, v_ok, 820e-6), val_at(t, v_hi, 820e-6)
        ok = (o0 > 3.0 and h0 < 0.2) and (o1 < 0.2 and h1 > 3.0) and (o2 > 3.0 and h2 < 0.2)
        return ok, f"Pure={o0:.1f}/{h0:.1f}V HighTDS={o1:.1f}/{h1:.1f}V Norm={o2:.1f}/{h2:.1f}V"

    return build_and_run(189, SUITE, "conductivity_tds", "TDS Monitor (TIM2+DMA1+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 190: Analytical balance vibration-settle ready indicator (TIM2+DMA1+2N2222)
# ---------------------------------------------------------------------------
def ex190_balance_settle() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = READY LED */
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    int32_t prev = 0;
    uint32_t stable_cnt = 0U;
    uint32_t primed = 0U;
    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            int32_t cur = (int32_t)(g_adc_buf[0] & 0x0FFFU);
            if (!primed) {
                prev = cur;
                primed = 1U;
                continue;
            }
            int32_t diff = cur - prev;
            if (diff < 0) diff = -diff;
            prev = cur;

            if (diff < 80) { /* < ~0.064 V delta */
                if (stable_cnt < 4U) stable_cnt++;
            } else {
                stable_cnt = 0U;
            }
            GPIOA_ODR = (stable_cnt >= 4U) ? 1U : 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex190: Analytical Balance Settle (TIM2+DMA1+WFI + 2N2222 + BAT54S)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_rdy] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_rdy] [v_rdy] d2a
Rr v_rdy 0 100k

* 2N2222 READY indicator LED driver
{_SPICE_2N2222}
{_SPICE_DLED}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
Rb_r v_rdy v_b 1k
Q_rdy v_c v_b 0 Q2N2222
D_rdy v_sup v_a DLED
R_rdy v_a v_c 220

* Oscillating load-cell signal + dual-Schottky clamp + RC filter
Vlc v_lc_raw 0 PWL(0 1.0  60u 2.6  120u 1.1  180u 2.5  240u 1.2  300u 2.4  360u 1.3  420u 1.8  900u 1.8)
Raa v_lc_raw v_lc 470
Caa v_lc 0 2.2n
D_c1 v_lc v_sup DBAT54
D_c2 0    v_lc  DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lc] v_lm jit_adc0
Rm0 v_lm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lc) v(v_rdy)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vl, v_rdy = ys
        r0 = val_at(t, v_rdy, 200e-6)
        r1 = val_at(t, v_rdy, 820e-6)
        ok = (r0 < 0.2) and (r1 > 3.0)
        return ok, f"Vibrating={r0:.1f}V Settled={r1:.1f}V"

    return build_and_run(190, SUITE, "balance_settle", "Balance Settle (TIM2+DMA1+2N2222)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 191: Autoclave sterilization pressure+temp interlock (TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex191_autoclave_interlock() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_ch = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_SQR3 = g_ch;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = door lock, PA1 = sterilize valid */
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s alternating CH0/CH1 */

    uint32_t press = 0U;
    uint32_t temp = 0U;
    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t sample = g_adc_buf[0] & 0x0FFFU;
            if (g_ch == 0U) {
                press = sample;
                g_ch = 1U;
            } else {
                temp = sample;
                g_ch = 0U;
            }
            uint32_t lock = (press > 1861U || temp > 1861U) ? 1U : 0U;   /* > 1.50 V */
            uint32_t valid = (press > 2482U && temp > 2482U) ? 1U : 0U;  /* > 2.00 V */
            GPIOA_ODR = (lock << 0) | (valid << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex191: Autoclave Interlock (TIM2+DMA1+WFI + Dual IRLZ44N VDMOS + BAT54S)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_lock d_val] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lock d_val] [v_lock v_val] d2a
Rl v_lock 0 100k
Rv v_val 0 100k

* IRLZ44N VDMOS door-lock solenoid + valid LED driver with flyback clamp
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
{_SPICE_2N2222}
{_SPICE_DLED}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
V12 v_12 0 DC 12
Rg_l v_lock v_gl 22
M_lock v_dl v_gl 0 0 IRLZ44N
R_lock v_12 v_dl 120
D_fl v_dl v_12 D1N4148
Rb_v v_val v_bv 1k
Q_val v_cv v_bv 0 Q2N2222
D_val v_sup v_av DLED
R_val v_av v_cv 220

* Pressure & temperature sensors + dual-Schottky clamps + RC filters
Vp v_p_raw 0 PWL(0 0.5  450u 0.5  500u 2.5  900u 2.5)
Vt v_t_raw 0 PWL(0 0.5  220u 0.5  260u 2.6  900u 2.6)
Rp_aa v_p_raw v_p 470
Cp_aa v_p 0 2.2n
Rt_aa v_t_raw v_t 470
Ct_aa v_t 0 2.2n
D_p1 v_p v_sup DBAT54
D_p2 0   v_p   DBAT54
D_t1 v_t v_sup DBAT54
D_t2 0   v_t   DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_p] v_pm jit_adc0
a_adc1 [v_t] v_tm jit_adc1
Rm0 v_pm 0 1Meg
Rm1 v_tm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lock) v(v_val)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_lk, v_vl = ys
        l0, v0 = val_at(t, v_lk, 100e-6), val_at(t, v_vl, 100e-6)
        l1, v1 = val_at(t, v_lk, 360e-6), val_at(t, v_vl, 360e-6)
        l2, v2 = val_at(t, v_lk, 700e-6), val_at(t, v_vl, 700e-6)
        ok = (l0 < 0.2 and v0 < 0.2) and (l1 > 3.0 and v1 < 0.2) and (l2 > 3.0 and v2 > 3.0)
        return ok, f"Idle={l0:.1f}/{v0:.1f}V HotOnly={l1:.1f}/{v1:.1f}V Ster={l2:.1f}/{v2:.1f}V"

    return build_and_run(191, SUITE, "autoclave_interlock", "Autoclave (TIM2+DMA1+VDMOS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 192: Syringe-pump end-of-travel limit & flow-rate controller (EXTI0+TIM2+DMA1)
# ---------------------------------------------------------------------------
def ex192_syringe_pump() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_lim = 0U;
static volatile uint32_t g_duty = 0U;
static volatile uint32_t g_pwm_cnt = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_lim = 1U;
    GPIOA_ODR = 0U; /* Immediate hardware end-of-travel cutoff */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_lim) {
        GPIOA_ODR = 0U;
        return;
    }
    uint32_t c = g_pwm_cnt++ & 31U;
    GPIOA_ODR = (c < g_duty) ? (1UL << 1) : 0U;
    if (c == 0U) {
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = EXTI0 end-of-travel limit (0x4), PA1 = pump motor PWM (0x3) */
    GPIOA_CRL = 0x00000034UL;
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 1U);
    exti0_init_rising();
    /* TIM2 @ 400 kHz tick (72 MHz / 9 / 20) -> 12.5 kHz 32-step PWM */
    tim2_init_irq(8U, 19U);

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t cmd = g_adc_buf[0] & 0x0FFFU;
            g_duty = cmd >> 7; /* 0..31 */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex192: Syringe-Pump (EXTI0+TIM2+DMA1+WFI + IRLZ44N VDMOS + Flyback)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
Vlim v_lim 0 PWL(0 0.0  700u 0.0  710u 3.3  1.0m 3.3)
a_in [v_lim] [d_lim] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_lim] [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a
Rp v_pwm 0 100k

* IRLZ44N VDMOS pump motor driver + 1N4148 flyback diode
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
V12 v_12 0 DC 12
Rg_p v_pwm v_g 22
M_pump v_d v_g 0 0 IRLZ44N
R_pump v_12 v_d 50
D_fly v_d v_12 D1N4148

* Flow-rate command + dual-Schottky clamp + RC filter
Vcmd v_cmd_raw 0 PWL(0 0.9  340u 0.9  360u 2.6  1.0m 2.6)
Raa v_cmd_raw v_cmd 470
Caa v_cmd 0 2.2n
D_c1 v_cmd v_sup DBAT54
D_c2 0     v_cmd DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cmd] v_cm jit_adc0
Rm0 v_cm 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lim) v(v_pwm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vl, v_pwm = ys
        def tw_avg(t0: float, t1: float) -> float:
            m = (t >= t0) & (t <= t1)
            tt, yy = t[m], v_pwm[m]
            return float(np.trapezoid(yy, tt) / (tt[-1] - tt[0])) if len(tt) > 1 else 0.0
        lo = tw_avg(100e-6, 300e-6)
        hi = tw_avg(450e-6, 650e-6)
        stop = tw_avg(800e-6, 980e-6)
        ok = (lo > 0.3) and (hi > lo + 0.8) and (stop < 0.2)
        return ok, f"Low={lo:.2f}V High={hi:.2f}V LimitStop={stop:.2f}V"

    return build_and_run(192, SUITE, "syringe_pump", "Syringe-Pump (EXTI0+TIM2+VDMOS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 193: EEG/EMG bandpass analog front-end saturation detector
# ---------------------------------------------------------------------------
def ex193_eeg_sat_detector() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = saturation flag */
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t v = g_adc_buf[0] & 0x0FFFU;
            uint32_t sat = (v < 620U || v > 3475U) ? 1U : 0U; /* <0.5V or >2.8V */
            GPIOA_ODR = sat;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex193: EEG/EMG AFE Saturation Detector (TIM2+DMA1+INA+Sallen-Key+BAT54S)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sat] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sat] [v_sat] d2a
Rs v_sat 0 100k

* Differential EEG/EMG electrode input + dual-Schottky ESD/defib clamps
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
Vref_cm v_cm 0 DC 1.65
Veeg_p v_ep 0 PWL(0 1.65  200u 1.65  250u 1.79  380u 1.79  420u 1.65  540u 1.65  580u 1.51  720u 1.51  760u 1.65  900u 1.65)
Rprot_p v_ep v_inp 1k
D_esd1 v_inp v_sup DBAT54
D_esd2 0     v_inp DBAT54
Rin_p v_inp 0 10Meg

* 3-op-amp Instrumentation Amplifier (G=10 around Vcm=1.65V)
E_ina v_ina v_cm v_inp v_cm 10.0

* 2nd-order Sallen-Key Butterworth anti-alias LPF (fc=50kHz, Q=0.707)
Rsk1 v_ina v_sk1 1.5k
Rsk2 v_sk1 v_sk2 1.5k
Csk1 v_sk1 v_afe 3.0n
Csk2 v_sk2 0     1.5n
E_sk v_afe 0 v_sk2 0 1.0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_afe] v_am jit_adc0
Rm0 v_am 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_afe) v(v_sat)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _va, vs = ys
        n0 = val_at(t, vs, 120e-6)
        ps = val_at(t, vs, 320e-6)
        n1 = val_at(t, vs, 480e-6)
        ns = val_at(t, vs, 650e-6)
        n2 = val_at(t, vs, 840e-6)
        ok = (n0 < 0.2) and (ps > 3.0) and (n1 < 0.2) and (ns > 3.0) and (n2 < 0.2)
        return ok, f"Norm={n0:.1f}V +Sat={ps:.1f}V Mid={n1:.1f}V -Sat={ns:.1f}V End={n2:.1f}V"

    return build_and_run(193, SUITE, "eeg_sat_detector", "EEG/EMG AFE (TIM2+DMA1+INA+SK)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 194: Hearing-aid dynamic range compressor (DRC) gain controller (TIM2+DMA1+2N2222)
# ---------------------------------------------------------------------------
def ex194_hearing_aid_drc() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 = compress LED */
    DAC_CR = (1UL << 0);

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    uint32_t last_g = 0xFFFFFFFFUL;
    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t env = g_adc_buf[0] & 0x0FFFU;
            uint32_t gain;
            uint32_t comp;
            if (env < 1489U) {          /* < 1.20 V quiet -> high gain 2.60 V */
                gain = 3226U;
                comp = 0U;
            } else if (env < 2482U) {   /* 1.20-2.00 V mid -> 1.70 V */
                gain = 2110U;
                comp = 0U;
            } else {                    /* >= 2.00 V loud -> compressed 0.80 V */
                gain = 993U;
                comp = 1U;
            }
            if (gain != last_g) {
                DAC_DHR12R1 = gain;
                last_g = gain;
            }
            GPIOA_ODR = comp;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex194: Hearing-Aid DRC (TIM2+DMA1+DAC+WFI + 2N2222 + Sallen-Key + BAT54S)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_comp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_comp] [v_comp] d2a
Rc v_comp 0 100k

* 2N2222 compression indicator LED driver
{_SPICE_2N2222}
{_SPICE_DLED}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
Rb_c v_comp v_b 1k
Q_comp v_c v_b 0 Q2N2222
D_comp v_sup v_a DLED
R_comp v_a v_c 220

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_gain jit_dac0
Rg v_gain 0 100k

* Envelope detector + dual-Schottky clamp + 2nd-order Sallen-Key LPF
Venv v_env_raw 0 PWL(0 0.5  250u 0.5  300u 1.6  550u 1.6  600u 2.8  900u 2.8)
Rsk1 v_env_raw v_sk1 1.5k
Rsk2 v_sk1 v_sk2 1.5k
Csk1 v_sk1 v_env 3.0n
Csk2 v_sk2 0     1.5n
E_sk v_env 0 v_sk2 0 1.0
D_c1 v_env v_sup DBAT54
D_c2 0     v_env DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_env] v_em jit_adc0
Rm0 v_em 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_gain) v(v_comp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_g, v_c = ys
        gq = avg_in(t, v_g, 100e-6, 220e-6)
        gm = avg_in(t, v_g, 380e-6, 520e-6)
        gl = avg_in(t, v_g, 680e-6, 860e-6)
        cl = val_at(t, v_c, 780e-6)
        ok = (abs(gq - 2.60) < 0.15) and (abs(gm - 1.70) < 0.15) and (abs(gl - 0.80) < 0.15) and (cl > 3.0)
        return ok, f"Quiet={gq:.2f}V Mid={gm:.2f}V Loud={gl:.2f}V CompLED={cl:.1f}V"

    return build_and_run(194, SUITE, "hearing_aid_drc", "Hearing-Aid DRC (TIM2+DMA1+SK)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 195: TENS biphasic stimulation pulse generator (PA0/PA1 H-bridge)
# ---------------------------------------------------------------------------
def ex195_tens_biphasic() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_phase = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t p = g_phase++ & 3U;
    if (p == 0U) {
        GPIOA_ODR = (1UL << 0); /* +phase pulse */
    } else if (p == 2U) {
        GPIOA_ODR = (1UL << 1); /* -phase pulse */
    } else {
        GPIOA_ODR = 0U;         /* non-overlapping dead-time / rest */
    }
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = +phase, PA1 = -phase */
    GPIOA_ODR = 0U;

    /* TIM2 @ 12.5 kHz phase tick (72 MHz / 72 / 80) -> 3.125 kHz biphasic */
    tim2_init_irq(71U, 79U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex195: TENS Biphasic Stimulation Generator (TIM2+WFI + H-Bridge + BAT54S Clamps)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_p d_n] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_p d_n] [v_p v_n] d2a
Rp v_p 0 100k
Rn v_n 0 100k

* H-bridge differential electrode driver + dual-Schottky protection clamps
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sp1 v_sup v_a v_p 0 sw1
Sp2 v_b 0 v_p 0 sw1
Sn1 v_sup v_b v_n 0 sw1
Sn2 v_a 0 v_n 0 sw1
D_a1 v_a v_sup DBAT54
D_a2 0   v_a   DBAT54
D_b1 v_b v_sup DBAT54
D_b2 0   v_b   DBAT54
Rskin v_a v_b 500
Ra_pd v_a 0 100k
Rb_pd v_b 0 100k

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_a) v(v_b)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_a, v_b = ys
        diff = v_a - v_b
        vmax = float(np.max(diff))
        vmin = float(np.min(diff))
        ok = (vmax > 2.8) and (vmin < -2.8)
        return ok, f"Vpos={vmax:.2f}V Vneg={vmin:.2f}V"

    return build_and_run(195, SUITE, "tens_biphasic", "TENS Biphasic (TIM2+WFI+H-Bridge)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 196: Cryo-freezer -80C alarm with door-open grace timer (EXTI0+TIM2+DMA1+2N2222)
# ---------------------------------------------------------------------------
def ex196_cryo_freezer_alarm() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_door_open = 0U;
static volatile uint32_t g_grace = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_door_open = GPIOA_IDR & 1UL;
    if (!g_door_open) {
        g_grace = 0U;
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_door_open = GPIOA_IDR & 1UL;
    if (g_door_open) {
        if (g_grace < 50U) g_grace++;
    } else {
        g_grace = 0U;
    }
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = EXTI0 door open (0x4), PA1 = alarm (0x3) */
    GPIOA_CRL = 0x00000034UL;
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    exti0_init_rising();
    EXTI_FTSR |= 1UL;
    /* TIM2 @ 50 kHz (72 MHz / 9 / 160) -> 20 us tick; 20 ticks = 400 us grace */
    tim2_init_irq(8U, 159U);

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t temp = g_adc_buf[0] & 0x0FFFU;
            uint32_t alm = (temp > 2730U || g_grace >= 20U) ? 1U : 0U;
            GPIOA_ODR = (alm << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex196: Cryo-Freezer -80C Alarm (EXTI0+TIM2+DMA1+WFI + 2N2222 + BAT54S)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
Vdoor v_door 0 PWL(0 0.0  200u 0.0  210u 3.3  1.2m 3.3)
a_in [v_door] [d_door] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_door] [d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alm] [v_alm] d2a
Ra v_alm 0 100k

* 2N2222 alarm LED/buzzer driver
{_SPICE_2N2222}
{_SPICE_DLED}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
Rb_a v_alm v_b 1k
Q_alm v_c v_b 0 Q2N2222
D_alm v_sup v_a DLED
R_alm v_a v_c 220

* RTD temperature sense + dual-Schottky clamp + RC filter
Vt v_temp_raw 0 DC 0.6
Raa v_temp_raw v_temp 470
Caa v_temp 0 2.2n
D_c1 v_temp v_sup DBAT54
D_c2 0      v_temp DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_tm jit_adc0
Rm0 v_tm 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_door) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vd, v_alm = ys
        a_closed = val_at(t, v_alm, 100e-6)
        a_grace = val_at(t, v_alm, 260e-6)
        a_exp = val_at(t, v_alm, 1.1e-3)
        ok = (a_closed < 0.2) and (a_grace < 0.2) and (a_exp > 3.0)
        return ok, f"Closed={a_closed:.1f}V Grace={a_grace:.1f}V Expired={a_exp:.1f}V"

    return build_and_run(196, SUITE, "cryo_freezer_alarm", "Cryo-Freezer (EXTI0+TIM2+2N2222)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 197: Microfluidic heater-cooler Peltier H-bridge bipolar controller (TIM2+DMA1)
# ---------------------------------------------------------------------------
def ex197_peltier_hbridge() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0 = heat leg, PA1 = cool leg */
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t err = g_adc_buf[0] & 0x0FFFU;
            uint32_t heat = (err < 1489U) ? 1U : 0U; /* < 1.20 V -> heat */
            uint32_t cool = (err > 2606U) ? 1U : 0U; /* > 2.10 V -> cool */
            GPIOA_ODR = (heat << 0) | (cool << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex197: Peltier H-Bridge (TIM2+DMA1+WFI + H-Bridge + BAT54S Clamps)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ht d_cl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ht d_cl] [v_ht v_cl] d2a
Rh v_ht 0 100k
Rc v_cl 0 100k

* H-bridge bipolar Peltier driver + dual-Schottky clamp diodes
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sh1 v_sup v_a v_ht 0 sw1
Sh2 v_b 0 v_ht 0 sw1
Sc1 v_sup v_b v_cl 0 sw1
Sc2 v_a 0 v_cl 0 sw1
D_a1 v_a v_sup DBAT54
D_a2 0   v_a   DBAT54
D_b1 v_b v_sup DBAT54
D_b2 0   v_b   DBAT54
Rpelt v_a v_b 100
Ra_pd v_a 0 100k
Rb_pd v_b 0 100k

* Thermal error sense + dual-Schottky clamp + RC filter
Verr v_err_raw 0 PWL(0 0.6  250u 0.6  300u 1.65  550u 1.65  600u 2.7  900u 2.7)
Raa v_err_raw v_err 470
Caa v_err 0 2.2n
D_e1 v_err v_sup DBAT54
D_e2 0     v_err DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_err] v_em jit_adc0
Rm0 v_em 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_a) v(v_b)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        va, vb = ys
        diff = va - vb
        d_heat = val_at(t, diff, 150e-6)
        d_dead = val_at(t, diff, 450e-6)
        d_cool = val_at(t, diff, 780e-6)
        ok = (d_heat > 2.8) and (abs(d_dead) < 0.2) and (d_cool < -2.8)
        return ok, f"Heat={d_heat:.2f}V Dead={d_dead:.2f}V Cool={d_cool:.2f}V"

    return build_and_run(197, SUITE, "peltier_hbridge", "Peltier H-Bridge (TIM2+DMA1+SW)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 198: CO2 incubator NDIR sensor gas-valve regulator (TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex198_co2_valve_regulator() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_valve = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = CO2 gas solenoid */
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t co2 = g_adc_buf[0] & 0x0FFFU;
            if (!g_valve && co2 < 1737U) {         /* < 1.40 V low CO2 */
                g_valve = 1U;
            } else if (g_valve && co2 > 2606U) {   /* > 2.10 V target reached */
                g_valve = 0U;
            }
            GPIOA_ODR = g_valve;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex198: CO2 Incubator NDIR Valve (TIM2+DMA1+WFI + IRLZ44N VDMOS + Flyback)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_vlv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_vlv] [v_vlv] d2a
Rv v_vlv 0 100k

* IRLZ44N VDMOS low-side gas solenoid driver + 1N4148 flyback clamp
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
V12 v_12 0 DC 12
Rg_v v_vlv v_g 22
M_vlv v_fd v_g 0 0 IRLZ44N
Rsol v_12 v_fd 120
D_fly v_fd v_12 D1N4148

* NDIR CO2 sensor front-end + dual-Schottky clamp + RC filter
Vco2 v_co2_raw 0 PWL(0 0.8  220u 0.8  300u 2.5  550u 2.5  650u 1.0  900u 1.0)
Raa v_co2_raw v_co2 470
Caa v_co2 0 2.2n
D_c1 v_co2 v_sup DBAT54
D_c2 0     v_co2 DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_co2] v_cm jit_adc0
Rm0 v_cm 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_co2) v(v_vlv) v(v_fd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vc, vv, vfd = ys
        v0 = val_at(t, vv, 120e-6)
        v1 = val_at(t, vv, 420e-6)
        v2 = val_at(t, vv, 800e-6)
        ok = (v0 > 3.0) and (val_at(t, vfd, 120e-6) < 0.5) and (v1 < 0.2) and (v2 > 3.0)
        return ok, f"Low={v0:.1f}V Full={v1:.1f}V Drop={v2:.1f}V"

    return build_and_run(198, SUITE, "co2_valve_regulator", "CO2 NDIR Valve (TIM2+DMA1+VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 199: Pipette liquid-level capacitive touch detector (TIM2+DMA1+2N2222)
# ---------------------------------------------------------------------------
def ex199_pipette_liquid_level() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_det = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = liquid detect */
    GPIOA_ODR = 0U;

    dma1_adc1_init(g_adc_buf, 2U);
    tim2_init_irq(8U, 79U); /* 100 kSa/s */

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
            uint32_t cap = g_adc_buf[0] & 0x0FFFU;
            if (!g_det && cap > 1985U) {          /* > 1.60 V liquid contact */
                g_det = 1U;
            } else if (g_det && cap < 1489U) {    /* < 1.20 V air */
                g_det = 0U;
            }
            GPIOA_ODR = g_det;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex199: Pipette Liquid-Level Detector (TIM2+DMA1+WFI + 2N2222 + BAT54S)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_det] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_det] [v_det] d2a
Rd v_det 0 100k

* 2N2222 liquid-detect indicator LED driver
{_SPICE_2N2222}
{_SPICE_DLED}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
Rb_d v_det v_b 1k
Q_det v_c v_b 0 Q2N2222
D_det v_sup v_a DLED
R_det v_a v_c 220

* Capacitive sense front-end + dual-Schottky ESD clamp + RC filter
Vcap v_cap_raw 0 PWL(0 0.7  200u 0.7  260u 2.4  520u 2.4  580u 0.7  850u 0.7)
Raa v_cap_raw v_cap 470
Caa v_cap 0 2.2n
D_c1 v_cap v_sup DBAT54
D_c2 0     v_cap DBAT54

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cap] v_cm jit_adc0
Rm0 v_cm 0 1Meg

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cap) v(v_det)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vc, vd = ys
        a0 = val_at(t, vd, 100e-6)
        c1 = val_at(t, vd, 400e-6)
        a2 = val_at(t, vd, 750e-6)
        ok = (a0 < 0.2) and (c1 > 3.0) and (a2 < 0.2)
        return ok, f"Air={a0:.1f}V Liquid={c1:.1f}V Retract={a2:.1f}V"

    return build_and_run(199, SUITE, "pipette_liquid_level", "Pipette Level (TIM2+DMA1+2N2222)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 200: Medical isolated supply leakage-current monitor
# ---------------------------------------------------------------------------
def ex200_medical_leakage_monitor() -> ExampleResult:
    c_code = _STM32_MED_PREAMBLE + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_fault = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_fault = 1U;
    GPIOA_ODR = (1UL << 2); /* PA1=ISO_EN off, PA2=ALARM on */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t en = g_fault ? 0U : 1U;
    GPIOA_ODR = (en << 1) | (g_fault << 2);
}

void Reset_Handler(void) {
    startup_copy_init();
    clock_init_72mhz();

    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = EXTI0 leakage comparator in (0x4), PA1 = ISO_EN (0x3), PA2 = ALARM (0x3) */
    GPIOA_CRL = 0x00000334UL;
    GPIOA_ODR = (1UL << 1);

    exti0_init_rising();
    tim2_init_irq(71U, 49U); /* 20 kHz supervisory tick */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex200: Medical Leakage-Current Monitor (EXTI0 IRQ6 + VDMOS Relay + BAT54S)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_in [v_trip] [d_trip] a2d
a_mcu [d_trip] [d_en d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_alm] [v_en v_alm] d2a
Re v_en 0 100k
Ra v_alm 0 100k

* IRLZ44N VDMOS isolation relay driver + flyback clamp diode
{_SPICE_IRLZ44N}
{_SPICE_D1N4148}
{_SPICE_SCHOTTKY}
Vsup v_sup 0 DC 3.3
V12 v_12 0 DC 12
Rg_r v_en v_g 22
M_rly v_d v_g 0 0 IRLZ44N
R_coil v_12 v_d 120
D_fly v_d v_12 D1N4148

* Leakage current-sense front-end + dual-Schottky clamp + comparator -> EXTI0 (PA0)
Vlk v_lk_raw 0 PWL(0 0.5  220u 0.5  280u 2.6  450u 2.6  520u 0.4  850u 0.4)
Rlk v_lk_raw v_lk 220
D_c1 v_lk v_sup DBAT54
D_c2 0    v_lk  DBAT54
B_trip v_trip 0 V = (V(v_lk) > 1.9) ? 3.3 : 0.0
Rtr v_trip 0 100k

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lk) v(v_en) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vl, v_en, v_alm = ys
        e0, a0 = val_at(t, v_en, 120e-6), val_at(t, v_alm, 120e-6)
        e1, a1 = val_at(t, v_en, 380e-6), val_at(t, v_alm, 380e-6)
        e2, a2 = val_at(t, v_en, 750e-6), val_at(t, v_alm, 750e-6)
        ok = (e0 > 3.0 and a0 < 0.2) and (e1 < 0.2 and a1 > 3.0) and (e2 < 0.2 and a2 > 3.0)
        return ok, f"Safe={e0:.1f}/{a0:.1f}V Fault={e1:.1f}/{a1:.1f}V Latched={e2:.1f}/{a2:.1f}V"

    return build_and_run(200, SUITE, "medical_leakage_monitor", "Medical Leakage (EXTI0+VDMOS)", c_code, netlist, 3, verify)


ALL_RUNNERS = [
    ex176_ecg_rpeak_detector,
    ex177_spo2_dual_led,
    ex178_infusion_occlusion,
    ex179_incubator_pi_37c,
    ex180_bp_cuff_sequencer,
    ex181_centrifuge_governor,
    ex182_pcr_cycler,
    ex183_spectrophotometer_tia,
    ex184_electrophoresis_hv,
    ex185_cpap_blower_pwm,
    ex186_ultrasonic_nebulizer,
    ex187_ph_titrator,
    ex188_dissolved_oxygen_relay,
    ex189_conductivity_tds,
    ex190_balance_settle,
    ex191_autoclave_interlock,
    ex192_syringe_pump,
    ex193_eeg_sat_detector,
    ex194_hearing_aid_drc,
    ex195_tens_biphasic,
    ex196_cryo_freezer_alarm,
    ex197_peltier_hbridge,
    ex198_co2_valve_regulator,
    ex199_pipette_liquid_level,
    ex200_medical_leakage_monitor,
]


def main() -> int:
    results = run_suite(SUITE, ALL_RUNNERS)
    return 0 if all(r.passed for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
