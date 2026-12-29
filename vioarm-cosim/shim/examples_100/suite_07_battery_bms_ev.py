#!/usr/bin/env python3
"""Suite 7 (Examples 101-125): Battery Management, EV Charging & Energy Storage."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_07_battery_bms_ev"


# ---------------------------------------------------------------------------
# 101: 4-cell LiFePO4 pack over-voltage monitor (TIM2 IRQ 28 + WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex101() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t c0 = adc1_read_ch(0U);
    uint32_t c1 = adc1_read_ch(1U);
    uint32_t c2 = adc1_read_ch(2U);
    uint32_t c3 = adc1_read_ch(3U);
    /* 0.5x divider: 3.30V->1.65V(2048), 3.65V->1.825V(2265), 3.84V->1.92V(2383) */
    uint32_t ov = (c0 > 2265U) || (c1 > 2265U) || (c2 > 2265U) || (c3 > 2265U);
    GPIOA_ODR = ov ? 1U : (1U << 1);
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28: periodic BMS cell scan */
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* IOPAEN | ADC1EN */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2EN */
    GPIOA_CRL = 0x00000033UL;               /* PA0=OV_FAULT, PA1=CHG_EN (50MHz PP) */
    GPIOA_ODR = (1U << 1);
    ADC1_CR2 = 1UL;

    /* TIM2 @ 50 kHz scan rate (8 MHz HSI / 8 / 20 = 50 kHz, 20 us period) */
    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex101: 4-Cell LiFePO4 Over-Voltage Monitor (TIM2 IRQ 28 + RC Thevenin + VDMOS Charge FET)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ov d_chg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ov d_chg] [v_ov v_chg] d2a
Rov v_ov 0 100k
Rchg v_chg 0 100k

* Logic-level VDMOS charge FET + blocking Schottky diode
.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

* 4-cell Thevenin RC tap models (0.5x scaled; cell 2 surges >3.65V at 220..540us)
Vc0 v_oc0 0 DC 1.65
R0_0 v_oc0 v_p0 0.05
R1_0 v_p0 v_c0 0.1
C1_0 v_p0 v_c0 10n

Vc1 v_oc1 0 DC 1.65
R0_1 v_oc1 v_p1 0.05
R1_1 v_p1 v_c1 0.1
C1_1 v_p1 v_c1 10n

Vc2 v_oc2 0 PWL(0 1.65  220u 1.65  260u 1.92  500u 1.92  540u 1.65  750u 1.65)
R0_2 v_oc2 v_p2 0.05
R1_2 v_p2 v_c2 0.1
C1_2 v_p2 v_c2 10n

Vc3 v_oc3 0 DC 1.65
R0_3 v_oc3 v_p3 0.05
R1_3 v_p3 v_c3 0.1
C1_3 v_p3 v_c3 10n

* Charger bus gated by VDMOS charge FET (PA1=CHG_EN) + blocking Schottky
Vchgsup v_chgin 0 DC 14.6
Dblk v_chgin v_chgd dsch
Rpack v_chgd v_chgdr 10
Mchg v_chgdr v_chg 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
a_adc0 [v_c0] v_m0 jit_adc0
a_adc1 [v_c1] v_m1 jit_adc1
a_adc2 [v_c2] v_m2 jit_adc2
a_adc3 [v_c3] v_m3 jit_adc3
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg

.tran 3u 750u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_c2) v(v_ov) v(v_chg) v(v_chgdr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_ov, v_chg, v_chgdr = ys
        ok = (
            val_at(t, v_ov, 120e-6) < 0.2
            and val_at(t, v_chg, 120e-6) > 3.0
            and val_at(t, v_chgdr, 120e-6) < 0.5
            and val_at(t, v_ov, 380e-6) > 3.0
            and val_at(t, v_chg, 380e-6) < 0.2
            and val_at(t, v_chgdr, 380e-6) > 12.0
            and val_at(t, v_ov, 680e-6) < 0.2
            and val_at(t, v_chg, 680e-6) > 3.0
        )
        return ok, f"OV={val_at(t,v_ov,120e-6):.1f}/{val_at(t,v_ov,380e-6):.1f}/{val_at(t,v_ov,680e-6):.1f}V, FET_D={val_at(t,v_chgdr,120e-6):.1f}->{val_at(t,v_chgdr,380e-6):.1f}V"

    return build_and_run(101, SUITE, "lifepo4_ov_mon", "4-Cell LiFePO4 Over-Voltage Monitor", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 102: 4-cell Li-Ion under-voltage cutoff (TIM2 IRQ 28 + WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex102() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t c0 = adc1_read_ch(0U);
    uint32_t c1 = adc1_read_ch(1U);
    uint32_t c2 = adc1_read_ch(2U);
    uint32_t c3 = adc1_read_ch(3U);
    /* 0.5x divider: 3.70V->1.85V(2296), 2.90V->1.45V(1800), 2.60V->1.30V(1613) */
    uint32_t uv = (c0 < 1800U) || (c1 < 1800U) || (c2 < 1800U) || (c3 < 1800U);
    GPIOA_ODR = uv ? 1U : (1U << 1);
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=UV_FAULT, PA1=DSG_EN */
    GPIOA_ODR = (1U << 1);
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex102: 4-Cell Li-Ion Under-Voltage Cutoff (TIM2 IRQ 28 + RC Thevenin + VDMOS Discharge FET)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_uv d_dsg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_uv d_dsg] [v_uv v_dsg] d2a
Ruv v_uv 0 100k
Rdsg v_dsg 0 100k

.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

* 4-cell Thevenin RC tap models (cell 3 sags <2.90V during 220..560us)
Vc0 v_oc0 0 DC 1.85
R0_0 v_oc0 v_p0 0.05
R1_0 v_p0 v_c0 0.1
C1_0 v_p0 v_c0 10n

Vc1 v_oc1 0 DC 1.85
R0_1 v_oc1 v_p1 0.05
R1_1 v_p1 v_c1 0.1
C1_1 v_p1 v_c1 10n

Vc2 v_oc2 0 DC 1.85
R0_2 v_oc2 v_p2 0.05
R1_2 v_p2 v_c2 0.1
C1_2 v_p2 v_c2 10n

Vc3 v_oc3 0 PWL(0 1.85  220u 1.85  260u 1.30  520u 1.30  560u 1.85  750u 1.85)
R0_3 v_oc3 v_p3 0.05
R1_3 v_p3 v_c3 0.1
C1_3 v_p3 v_c3 10n

* Pack discharge path through VDMOS low-side FET + flyback Schottky diode
Vpack v_pack 0 DC 14.8
Rload v_pack v_load 10
Dfw v_load v_pack dsch
Mdsg v_load v_dsg 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
a_adc0 [v_c0] v_m0 jit_adc0
a_adc1 [v_c1] v_m1 jit_adc1
a_adc2 [v_c2] v_m2 jit_adc2
a_adc3 [v_c3] v_m3 jit_adc3
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg

.tran 3u 750u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_c3) v(v_uv) v(v_dsg) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_uv, v_dsg, v_load = ys
        ok = (
            val_at(t, v_uv, 120e-6) < 0.2
            and val_at(t, v_dsg, 120e-6) > 3.0
            and val_at(t, v_load, 120e-6) < 0.5
            and val_at(t, v_uv, 400e-6) > 3.0
            and val_at(t, v_dsg, 400e-6) < 0.2
            and val_at(t, v_load, 400e-6) > 13.5
            and val_at(t, v_uv, 680e-6) < 0.2
            and val_at(t, v_dsg, 680e-6) > 3.0
        )
        return ok, f"UV={val_at(t,v_uv,120e-6):.1f}/{val_at(t,v_uv,400e-6):.1f}/{val_at(t,v_uv,680e-6):.1f}V, DSG_D={val_at(t,v_load,120e-6):.1f}->{val_at(t,v_load,400e-6):.1f}V"

    return build_and_run(102, SUITE, "liion_uv_cutoff", "4-Cell Li-Ion Under-Voltage Cutoff", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 103: Passive cell-bleed resistor balancer (TIM2 IRQ 28 + 3x VDMOS bleed FETs)
# ---------------------------------------------------------------------------
def ex103() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t c0 = adc1_read_ch(0U);
    uint32_t c1 = adc1_read_ch(1U);
    uint32_t c2 = adc1_read_ch(2U);
    /* 0.5x divider: 3.90V -> 1.95V (2420) */
    uint32_t max_v = c0;
    uint32_t idx = 0U;
    if (c1 > max_v) { max_v = c1; idx = 1U; }
    if (c2 > max_v) { max_v = c2; idx = 2U; }
    GPIOA_ODR = (max_v > 2420U) ? (1U << idx) : 0U;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000333UL; /* PA0=BLEED0, PA1=BLEED1, PA2=BLEED2 */
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex103: Passive Cell-Bleed Balancer (TIM2 IRQ 28 + 3x VDMOS Bleed FETs + RC Thevenin Cells)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_b0 d_b1 d_b2] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_b0 d_b1 d_b2] [v_b0 v_b1 v_b2] d2a
Rb0 v_b0 0 100k
Rb1 v_b1 0 100k
Rb2 v_b2 0 100k

.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)

* 3-cell RC Thevenin models (0.5x scaled: C1 is highest at 4.18V -> 2.09V)
Vc0 v_oc0 0 DC 1.80
R0_0 v_oc0 v_p0 0.05
R1_0 v_p0 v_c0 0.1
C1_0 v_p0 v_c0 10n

Vc1 v_oc1 0 DC 2.09
R0_1 v_oc1 v_p1 0.05
R1_1 v_p1 v_c1 0.1
C1_1 v_p1 v_c1 10n

Vc2 v_oc2 0 DC 1.85
R0_2 v_oc2 v_p2 0.05
R1_2 v_p2 v_c2 0.1
C1_2 v_p2 v_c2 10n

* 3x VDMOS passive bleed stages (100 ohm bleed resistors switched across cell indicators)
Vind0 v_ind0 0 DC 3.60
Rbl0 v_ind0 v_bl0 100
Mb0 v_bl0 v_b0 0 0 IRLZ44N

Vind1 v_ind1 0 DC 4.18
Rbl1 v_ind1 v_bl1 100
Mb1 v_bl1 v_b1 0 0 IRLZ44N

Vind2 v_ind2 0 DC 3.70
Rbl2 v_ind2 v_bl2 100
Mb2 v_bl2 v_b2 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_c0] v_m0 jit_adc0
a_adc1 [v_c1] v_m1 jit_adc1
a_adc2 [v_c2] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_b0) v(v_b1) v(v_b2) v(v_bl1)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_b0, v_b1, v_b2, v_bl1 = ys
        i_bleed1_ma = (4.18 - val_at(t, v_bl1, 350e-6)) / 100.0 * 1e3
        ok = (
            val_at(t, v_b0, 350e-6) < 0.2
            and val_at(t, v_b1, 350e-6) > 3.0
            and val_at(t, v_b2, 350e-6) < 0.2
            and val_at(t, v_bl1, 350e-6) < 0.2
            and i_bleed1_ma > 39.0
        )
        return ok, f"B0={val_at(t,v_b0,350e-6):.1f}V, B1={val_at(t,v_b1,350e-6):.1f}V, B2={val_at(t,v_b2,350e-6):.1f}V, Ibleed1={i_bleed1_ma:.1f}mA"

    return build_and_run(103, SUITE, "passive_cell_balancer", "Passive Cell-Bleed Balancer", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 104: Battery pack NTC over-temperature charge inhibit (TIM2 IRQ 28 + WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex104() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    /* NTC divider: 25C->1.65V(2048), 60C->0.66V(819); trip < 1.00V(1241) */
    GPIOA_ODR = (v < 1241U) ? (1U << 1) : 1U;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=CHG_EN, PA1=OT_FLT */
    GPIOA_ODR = 1U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex104: Battery Pack NTC Over-Temp Charge Inhibit (TIM2 IRQ 28 + IRLZ44N VDMOS + Schottky)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_chg d_ot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_chg d_ot] [v_chg v_ot] d2a
Rchg v_chg 0 100k
Rot v_ot 0 100k

.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

* Simulated NTC divider voltage drops as pack overheats (200..450us, with RC thermal filter)
Vntc v_ntc_raw 0 PWL(0 1.65  180u 1.65  220u 0.66  440u 0.66  480u 1.65  650u 1.65)
Rth v_ntc_raw v_ntc 100
Cth v_ntc 0 10n

* Charger bus gated by IRLZ44N VDMOS (PA0=CHG_EN) + blocking Schottky diode
Vchgsup v_chgin 0 DC 12.0
Dblk v_chgin v_chgd dsch
Rpack v_chgd v_chgdr 10
Mchg v_chgdr v_chg 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ntc) v(v_chg) v(v_ot) v(v_chgdr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_chg, v_ot, v_chgdr = ys
        ok = (
            val_at(t, v_chg, 100e-6) > 3.0
            and val_at(t, v_ot, 100e-6) < 0.2
            and val_at(t, v_chgdr, 100e-6) < 0.5
            and val_at(t, v_chg, 330e-6) < 0.2
            and val_at(t, v_ot, 330e-6) > 3.0
            and val_at(t, v_chgdr, 330e-6) > 10.0
            and val_at(t, v_chg, 600e-6) > 3.0
            and val_at(t, v_chgdr, 600e-6) < 0.5
        )
        return ok, f"CHG={val_at(t,v_chg,100e-6):.1f}/{val_at(t,v_chg,330e-6):.1f}/{val_at(t,v_chg,600e-6):.1f}V, OT={val_at(t,v_ot,330e-6):.1f}V, FET_D={val_at(t,v_chgdr,100e-6):.1f}->{val_at(t,v_chgdr,330e-6):.1f}V"

    return build_and_run(104, SUITE, "ntc_overtemp_inhibit", "NTC Over-Temp Charge Inhibit", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 105: Battery cold-temperature (<0C) charge lockout (TIM2 IRQ 28 + WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex105() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    /* NTC rises when cold: 25C->1.65V(2048), <0C-> >2.45V(3040) */
    GPIOA_ODR = (v > 3040U) ? (1U << 1) : 1U;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=CHG_EN, PA1=COLD_FLT */
    GPIOA_ODR = 1U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex105: Battery Cold-Temp (<0C) Charge Lockout (TIM2 IRQ 28 + IRLZ44N VDMOS + Schottky)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_chg d_cold] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_chg d_cold] [v_chg v_cold] d2a
Rchg v_chg 0 100k
Rcold v_cold 0 100k

.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

* Cold ambient pulls NTC divider above 2.45V during 200..450us (with RC thermal filter)
Vntc v_ntc_raw 0 PWL(0 1.65  180u 1.65  220u 2.65  440u 2.65  480u 1.65  650u 1.65)
Rth v_ntc_raw v_ntc 100
Cth v_ntc 0 10n

* Charger bus gated by IRLZ44N VDMOS (PA0=CHG_EN) + blocking Schottky diode
Vchgsup v_chgin 0 DC 12.0
Dblk v_chgin v_chgd dsch
Rpack v_chgd v_chgdr 10
Mchg v_chgdr v_chg 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ntc) v(v_chg) v(v_cold) v(v_chgdr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_chg, v_cold, v_chgdr = ys
        ok = (
            val_at(t, v_chg, 100e-6) > 3.0
            and val_at(t, v_cold, 100e-6) < 0.2
            and val_at(t, v_chgdr, 100e-6) < 0.5
            and val_at(t, v_chg, 330e-6) < 0.2
            and val_at(t, v_cold, 330e-6) > 3.0
            and val_at(t, v_chgdr, 330e-6) > 10.0
            and val_at(t, v_chg, 600e-6) > 3.0
            and val_at(t, v_chgdr, 600e-6) < 0.5
        )
        return ok, f"CHG={val_at(t,v_chg,100e-6):.1f}/{val_at(t,v_chg,330e-6):.1f}/{val_at(t,v_chg,600e-6):.1f}V, COLD={val_at(t,v_cold,330e-6):.1f}V, FET_D={val_at(t,v_chgdr,100e-6):.1f}->{val_at(t,v_chgdr,330e-6):.1f}V"

    return build_and_run(105, SUITE, "cold_temp_lockout", "Cold-Temp (<0C) Charge Lockout", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 106: High-side coulomb-counter (TIM2 IRQ 28 + DMA1_CH1 + Shunt CSA)
# ---------------------------------------------------------------------------
def ex106() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_AHBENR  REG32(0x40021014UL)
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR_ADDR 0x4001244CUL
#define DAC_CR      REG32(0x40007400UL)
#define DAC_DHR12R1 REG32(0x40007408UL)
#define DMA1_ISR    REG32(0x40020000UL)
#define DMA1_IFCR   REG32(0x40020004UL)
#define DMA1_CCR1   REG32(0x40020008UL)
#define DMA1_CNDTR1 REG32(0x4002000CUL)
#define DMA1_CPAR1  REG32(0x40020010UL)
#define DMA1_CMAR1  REG32(0x40020014UL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

#define CAP_LEN 4U
static volatile uint16_t g_shunt_buf[CAP_LEN];

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> hardware DMA1_CH1 transfers to g_shunt_buf[] */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_AHBENR  |= (1UL << 0);               /* DMA1EN */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);  /* IOPAEN | ADC1EN */
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29); /* TIM2EN | DACEN */
    GPIOA_CRL = 0x00000003UL;                /* PA0=HIGH_Q */
    DAC_CR = 1UL;
    DAC_DHR12R1 = 0U;

    /* Circular DMA1_CH1: 16-bit ADC1_DR -> g_shunt_buf[CAP_LEN] */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_shunt_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kHz sample clock (8 MHz / 8 / 10 = 100 kHz, 10 us period) */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1U;

    uint32_t acc = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) { __asm__ volatile("wfi"); }
        DMA1_IFCR = (1UL << 1);
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            uint32_t raw = g_shunt_buf[i] & 0x0FFFU;
            if (raw > 400U) {
                acc += (raw >> 2);
                if (acc > 4095U) { acc = 4095U; }
            }
        }
        DAC_DHR12R1 = acc & 0x0FF0U;
        GPIOA_ODR = (acc > 2048U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex106: High-Side Coulomb-Counter (TIM2 + DMA1_CH1 + 10mOhm Shunt CSA)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_q] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_q] [v_q] d2a
Rq v_q 0 100k

* High-side 10 mOhm shunt resistor + 100x differential current-sense amplifier (2.2A -> 2.2V)
Vpack v_p 0 DC 12.0
Rshunt v_p v_s 0.01
Ichg v_s 0 PWL(0 0.1  100u 0.1  120u 2.2  550u 2.2  600u 0.1)
Bcsa v_ish 0 V = min(3.3, max(0.0, 100.0 * (V(v_p) - V(v_s))))
Rcsa v_ish 0 100k

Vref0 v_zero 0 DC 0
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_adc0 [v_ish] v_m0 jit_adc0
a_dac0 [v_zero] v_soc jit_dac0
Rm0 v_m0 0 1Meg
Rsoc v_soc 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ish) v(v_soc) v(v_q)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ish, v_soc, v_q = ys
        soc_early = val_at(t, v_soc, 80e-6)
        soc_late = val_at(t, v_soc, 520e-6)
        q_late = val_at(t, v_q, 520e-6)
        ok = (val_at(t, v_ish, 300e-6) > 2.0) and (soc_early < 0.2) and (soc_late > 2.0) and (q_late > 3.0)
        return ok, f"CSA={val_at(t,v_ish,300e-6):.2f}V, SoC={soc_early:.2f}V->{soc_late:.2f}V, HIGH_Q={q_late:.1f}V"

    return build_and_run(106, SUITE, "coulomb_counter", "Coulomb-Counter Current Integrator", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 107: State-of-Charge (SoC) 4-LED fuel gauge (TIM2 IRQ 28 + DMA1_CH1 + WFI + LEDs)
# ---------------------------------------------------------------------------
def ex107() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_AHBENR  REG32(0x40021014UL)
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR_ADDR 0x4001244CUL
#define DMA1_ISR    REG32(0x40020000UL)
#define DMA1_IFCR   REG32(0x40020004UL)
#define DMA1_CCR1   REG32(0x40020008UL)
#define DMA1_CNDTR1 REG32(0x4002000CUL)
#define DMA1_CPAR1  REG32(0x40020010UL)
#define DMA1_CMAR1  REG32(0x40020014UL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

#define CAP_LEN 4U
static volatile uint16_t g_soc_buf[CAP_LEN];

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> hardware DMA1_CH1 transfers to g_soc_buf[] */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_AHBENR  |= (1UL << 0);               /* DMA1EN */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);  /* IOPAEN | ADC1EN */
    RCC_APB1ENR |= (1UL << 0);               /* TIM2EN */
    GPIOA_CRL = 0x00003333UL;                /* PA0..PA3 LEDs */
    GPIOA_ODR = 0U;

    /* Circular DMA1_CH1: 16-bit ADC1_DR -> g_soc_buf[CAP_LEN] */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_soc_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kHz sample clock (10 us period -> 4-sample DMA burst every 40 us) */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) { __asm__ volatile("wfi"); }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += (g_soc_buf[i] & 0x0FFFU);
        }
        uint32_t v = sum >> 2;
        uint32_t leds = 0U;
        if (v >= 800U)  { leds |= (1U << 0); } /* >25% */
        if (v >= 1600U) { leds |= (1U << 1); } /* >50% */
        if (v >= 2400U) { leds |= (1U << 2); } /* >75% */
        if (v >= 3200U) { leds |= (1U << 3); } /* >90% */
        GPIOA_ODR = leds;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex107: State-of-Charge (SoC) 4-LED Fuel Gauge (TIM2 IRQ 28 + DMA1_CH1 + RC Thevenin + LEDs)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a

* 4 LED bar-graph diode loads with 220 ohm series resistors
.model dled D(Is=1e-19 N=1.8 Rs=2.0)
R0 v0 v_l0 220
D0 v_l0 0 dled
R1 v1 v_l1 220
D1 v_l1 0 dled
R2 v2 v_l2 220
D2 v_l2 0 dled
R3 v3 v_l3 220
D3 v_l3 0 dled

* RC Thevenin ramp voltage 0.4V -> 2.9V (0% -> 100% SoC)
Vsoc v_soc_oc 0 PWL(0 0.4  600u 2.9  700u 2.9)
R0_s v_soc_oc v_sp 0.05
R1_s v_sp v_soc 0.1
C1_s v_sp v_soc 10n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_soc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_soc) v(v0) v(v1) v(v2) v(v3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v0, v1, v2, v3 = ys
        ok = (
            val_at(t, v0, 50e-6) < 0.2 and val_at(t, v0, 650e-6) > 3.0
            and val_at(t, v1, 650e-6) > 3.0
            and val_at(t, v2, 650e-6) > 3.0
            and val_at(t, v3, 650e-6) > 3.0
            and val_at(t, v3, 250e-6) < 0.2
        )
        return ok, f"End=[{val_at(t,v0,650e-6):.0f},{val_at(t,v1,650e-6):.0f},{val_at(t,v2,650e-6):.0f},{val_at(t,v3,650e-6):.0f}]V"

    return build_and_run(107, SUITE, "soc_4led_gauge", "SoC 4-LED Fuel Gauge", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 108: Pre-charge contactor sequencer (TIM2 IRQ 28 + WFI + Thevenin + Shunt)
# ---------------------------------------------------------------------------
def ex108() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint32_t g_main_closed = 0U;

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t vbus = adc1_read_ch(0U);
    /* Target 3.0V -> close main contactor above ~2.58V (3200 counts) */
    if (!g_main_closed && vbus >= 3200U) {
        g_main_closed = 1U;
        GPIOA_ODR = (1U << 1); /* Open pre-charge, close main contactor */
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=PRE_SW, PA1=MAIN_SW */
    ADC1_CR2 = 1UL;
    GPIOA_ODR = 1U;           /* Start pre-charge immediately */

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;           /* 50 kHz scan (20 us) */
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex108: Pre-Charge Contactor Sequencer (TIM2 IRQ 28 + Thevenin + Shunt + Blocking Diode)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pre d_main] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pre d_main] [v_pre v_main] d2a
Rpre_pd v_pre 0 100k
Rmain_pd v_main 0 100k

* Scaled battery Thevenin RC model (3.0V Voc, 0.2ohm R0, 0.3ohm||10nF)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)
Vbat v_oc 0 DC 3.0
R0 v_oc v_p 0.2
R1 v_p v_bat 0.3
C1 v_p v_bat 10n

* Pre-charge branch (Rpre=100 ohm + 1 ohm shunt) & Main contactor branch
Spre v_bat v_p1 v_pre 0 sw1
Rpre v_p1 v_p2 100
Rshunt v_p2 v_bus 1.0
Dblk v_bus v_bus_d dsch
Smain v_bat v_bus v_main 0 sw1
Cbus v_bus 0 1u ic=0
Rbleed_bus v_bus 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bus] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_bus) v(v_pre) v(v_main) v(v_p2)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bus, v_pre, v_main, _ = ys
        ok = (
            val_at(t, v_pre, 60e-6) > 3.0
            and val_at(t, v_main, 60e-6) < 0.2
            and val_at(t, v_bus, 60e-6) < 2.2
            and val_at(t, v_bus, 500e-6) > 2.7
            and val_at(t, v_main, 500e-6) > 3.0
            and val_at(t, v_pre, 500e-6) < 0.2
        )
        return ok, f"Pre60u={val_at(t,v_pre,60e-6):.1f}V(Bus={val_at(t,v_bus,60e-6):.2f}V), Main500u={val_at(t,v_main,500e-6):.1f}V(Bus={val_at(t,v_bus,500e-6):.2f}V)"

    return build_and_run(108, SUITE, "precharge_sequencer", "Pre-Charge Contactor Sequencer", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 109: EV J1772 pilot PWM duty-cycle decoder (TIM2 IRQ 28 @ 200 kHz + WFI)
# ---------------------------------------------------------------------------
def ex109() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_IDR   REG32(0x40010808UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint32_t g_samp = 0U;
static volatile uint32_t g_high = 0U;

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (GPIOA_IDR & 1U) { g_high++; }
    g_samp++;
    /* 20 samples @ 5us = 100us window (2 full 20kHz pilot periods) */
    if (g_samp >= 20U) {
        /* >40% duty (>8/20 samples high) asserts HIGH_CURR (PA1) */
        GPIOA_ODR = (g_high > 8U) ? (1U << 1) : 0U;
        g_samp = 0U;
        g_high = 0U;
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000034UL; /* PA0=input floating (pilot), PA1=HIGH_CURR */
    GPIOA_ODR = 0U;

    /* TIM2 @ 200 kHz (8 MHz HSI / 2 / 20 = 200 kHz, 5 us period) */
    TIM2_PSC = 1U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex109: EV J1772 Pilot PWM Duty-Cycle Decoder (TIM2 IRQ 28 @ 200 kHz)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

* Two-phase 20 kHz pilot PWM: 25% duty (0..450us) -> 60% duty (450..900us)
Vpil_lo v_lo 0 PULSE(0 3.3 0 50n 50n 12.5u 50u)
Vpil_hi v_hi 0 PULSE(0 3.3 0 50n 50n 30u 50u)
Vsel v_sel 0 PWL(0 0  445u 0  455u 1  900u 1)
Bpil v_raw 0 V = V(v_sel) * V(v_hi) + (1 - V(v_sel)) * V(v_lo)
* Input protection resistor + Schottky clamp to 3.3V rail
V3v3 v_3v3 0 DC 3.3
Rpil v_raw v_pil 1k
Dcl_hi v_pil v_3v3 dsch
Dcl_lo 0 v_pil dsch
a_in [v_pil] [d_pil] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_pil] [d_hc] null mcu

a_out [d_hc] [v_hc] d2a
Rhc v_hc 0 100k

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pil) v(v_hc)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_hc = ys
        hc_lo = val_at(t, v_hc, 350e-6)
        hc_hi = val_at(t, v_hc, 750e-6)
        ok = (hc_lo < 0.2) and (hc_hi > 3.0)
        return ok, f"25%->{hc_lo:.1f}V, 60%->{hc_hi:.1f}V"

    return build_and_run(109, SUITE, "j1772_pilot_pwm", "EV J1772 Pilot PWM Reader", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 110: EV proximity pilot (PP) cable rating detector (TIM2 IRQ 28 + WFI + PP divider + SW)
# ---------------------------------------------------------------------------
def ex110() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    /* 0.6V(745)=63A(11), 1.34V(1663)=32A(10), 1.98V(2458)=16A(01), >2.8V=unplugged(00) */
    if (v > 3400U) {
        GPIOA_ODR = 0U;
    } else if (v > 2050U) {
        GPIOA_ODR = (1U << 2) | 1U;
    } else if (v > 1200U) {
        GPIOA_ODR = (1U << 2) | 2U;
    } else {
        GPIOA_ODR = (1U << 2) | 3U;
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000333UL; /* PA0..PA1=code, PA2=PLUGGED */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex110: EV Proximity Pilot (PP) Cable Rating Detector (TIM2 IRQ 28 + IEC 61851 Divider + SW)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d0 d1 d_plg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d0 d1 d_plg] [v0 v1 v_plg] d2a
R0 v0 0 100k
R1 v1 0 100k
Rp v_plg 0 100k

* Real PP divider: 3.3V pull-up (1k) + switched cable coding resistors (1.5k=16A, 680=32A, 220=63A)
.model swpp SW(Ron=1 Roff=10Meg Vt=1.5 Vh=0.2)
Vpu v_pu 0 DC 3.3
Rpu v_pu v_pp_raw 1k
Cpp v_pp 0 1n
Rfilt v_pp_raw v_pp 10

Vc16 v_c16 0 PWL(0 0  150u 0  160u 3.3  330u 3.3  340u 0  700u 0)
S16 v_pp_raw v_n16 v_c16 0 swpp
R16 v_n16 0 1.5k

Vc32 v_c32 0 PWL(0 0  340u 0  350u 3.3  510u 3.3  520u 0  700u 0)
S32 v_pp_raw v_n32 v_c32 0 swpp
R32 v_n32 0 680

Vc63 v_c63 0 PWL(0 0  520u 0  530u 3.3  700u 3.3)
S63 v_pp_raw v_n63 v_c63 0 swpp
R63 v_n63 0 220

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pp) v(v0) v(v1) v(v_plg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v0, v1, vp = ys
        ok = (
            val_at(t, vp, 80e-6) < 0.2
            and val_at(t, vp, 250e-6) > 3.0 and val_at(t, v0, 250e-6) > 3.0 and val_at(t, v1, 250e-6) < 0.2
            and val_at(t, v0, 430e-6) < 0.2 and val_at(t, v1, 430e-6) > 3.0
            and val_at(t, v0, 620e-6) > 3.0 and val_at(t, v1, 620e-6) > 3.0
        )
        return ok, f"16A=[{val_at(t,v1,250e-6):.0f},{val_at(t,v0,250e-6):.0f}] 32A=[{val_at(t,v1,430e-6):.0f},{val_at(t,v0,430e-6):.0f}] 63A=[{val_at(t,v1,620e-6):.0f},{val_at(t,v0,620e-6):.0f}]"

    return build_and_run(110, SUITE, "ev_pp_cable_detect", "EV PP Cable Rating Detector", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 111: Lead-acid 12V 3-stage Bulk/Absorption/Float charger (TIM2 PWM + VDMOS)
# ---------------------------------------------------------------------------
def ex111() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define GPIOA_BSRR  REG32(0x40010810UL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_CCMR1  REG32(0x40000018UL)
#define TIM2_CCER   REG32(0x40000020UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define TIM2_CCR1   REG32(0x40000034UL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint32_t g_stage = 0U;   /* 0=BULK, 1=ABS, 2=FLOAT */
static volatile uint32_t g_abs_cnt = 0U;

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        /* UIF: start of PWM period -> PA3=1 and update stage LEDs PA0..PA2 */
        uint32_t v = adc1_read_ch(0U);
        /* 1/6 divider: 14.2V -> 2.367V (2937) */
        if (g_stage == 0U && v >= 2937U) {
            g_stage = 1U;
            TIM2_CCR1 = 9U; /* Absorption: 45% duty */
        } else if (g_stage == 1U) {
            g_abs_cnt++;
            if (g_abs_cnt >= 6U) {
                g_stage = 2U;
                TIM2_CCR1 = 4U; /* Float: 20% duty */
            }
        }
        GPIOA_ODR = (1UL << g_stage) | (1UL << 3);
    } else {
        /* CC1IF: end of PWM high pulse -> PA3=0 */
        GPIOA_ODR = (1UL << g_stage);
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00003333UL; /* PA0=BULK, PA1=ABS, PA2=FLOAT, PA3=CHG_PWM */
    GPIOA_ODR = 1U;
    ADC1_CR2 = 1UL;

    /* TIM2 PWM @ 25 kHz (8 MHz HSI / 16 = 500 kHz, ARR=19 -> 40 us period) */
    TIM2_PSC   = 15U;
    TIM2_ARR   = 19U;
    TIM2_CCR1  = 15U;  /* Bulk: 75% duty */
    TIM2_CCMR1 = 0x60U; /* OC1M = PWM1 */
    TIM2_CCER  = 1U;    /* CC1E */
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U;    /* UIE | CC1IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex111: Lead-Acid 12V 3-Stage Charger (TIM2 Hardware PWM + IRFZ44N VDMOS Buck)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_bk d_ab d_fl d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_bk d_ab d_fl d_pwm] [v_bk v_ab v_fl v_pwm] d2a
Rbk v_bk 0 100k
Rab v_ab 0 100k
Rfl v_fl 0 100k
Rpwm v_pwm 0 100k

* Real IRFZ44N VDMOS buck switch + floating 12V gate driver + Schottky freewheeling diode
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22 Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05 Cjo=200p)
B_gate v_g v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
V_in v_in 0 DC 18.0
M_sw v_in v_g v_sw v_sw IRFZ44N
D_fw 0 v_sw dsch
L_bk v_sw v_out 100u
R_ld v_out 0 10
C_bk v_out 0 1u ic=12.0

* Scaled battery sense voltage ramping from Bulk (11.7V) to Absorption (14.4V)
Vbat v_bat 0 PWL(0 1.95  220u 2.40  750u 2.40)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bat] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 750u 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_bk) v(v_ab) v(v_fl) v(v_pwm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_bk, v_ab, v_fl, v_pwm = ys
        duty_bulk = avg_in(t, v_pwm, 80e-6, 215e-6) / 3.3 * 100.0
        duty_abs = avg_in(t, v_pwm, 240e-6, 440e-6) / 3.3 * 100.0
        duty_float = avg_in(t, v_pwm, 500e-6, 720e-6) / 3.3 * 100.0
        ok = (
            val_at(t, v_bk, 80e-6) > 3.0
            and float(np.max(v_ab)) > 3.0
            and val_at(t, v_fl, 650e-6) > 3.0
            and duty_bulk > duty_abs + 5.0
            and duty_abs > duty_float + 5.0
        )
        return ok, f"Bulk={duty_bulk:.0f}%, Abs={duty_abs:.0f}%, Float={duty_float:.0f}%"

    return build_and_run(111, SUITE, "lead_acid_3stage", "Lead-Acid 3-Stage Charger", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 112: NiMH delta-V peak termination charger monitor (TIM2 IRQ 28 + WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex112() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint32_t g_peak = 0U;
static volatile uint32_t g_done = 0U;

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    if (v > g_peak) { g_peak = v; }
    /* Terminate on >150mV drop from peak (~180 counts) */
    if (!g_done && g_peak > 2500U && (g_peak - v) > 180U) {
        g_done = 1U;
    }
    GPIOA_ODR = g_done ? 1U : (1U << 1);
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=DONE, PA1=CHG_EN */
    GPIOA_ODR = (1U << 1);
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex112: NiMH Delta-V Peak Termination Charger (TIM2 IRQ 28 + Thevenin + IRLZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_done d_chg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_done d_chg] [v_done v_chg] d2a
Rdn v_done 0 100k
Rch v_chg 0 100k

.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

* RC Thevenin NiMH cell voltage rises to 2.96V peak then dips -0.26V
Vcell v_cell_oc 0 PWL(0 2.40  260u 2.96  420u 2.70  650u 2.70)
R0_c v_cell_oc v_cp 0.05
R1_c v_cp v_cell 0.1
C1_c v_cp v_cell 10n

* Charger bus gated by IRLZ44N VDMOS + Schottky blocking diode
Vchgsup v_chgin 0 DC 5.0
Dblk v_chgin v_chgd dsch
Rchg v_chgd v_chgdr 10
M_chg v_chgdr v_chg 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cell] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cell) v(v_done) v(v_chg) v(v_chgdr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_done, v_chg, v_chgdr = ys
        ok = (
            val_at(t, v_done, 150e-6) < 0.2
            and val_at(t, v_chg, 150e-6) > 3.0
            and val_at(t, v_chgdr, 150e-6) < 0.5
            and val_at(t, v_done, 580e-6) > 3.0
            and val_at(t, v_chg, 580e-6) < 0.2
            and val_at(t, v_chgdr, 580e-6) > 3.8
        )
        return ok, f"DONE={val_at(t,v_done,150e-6):.1f}->{val_at(t,v_done,580e-6):.1f}V, CHG={val_at(t,v_chg,580e-6):.1f}V, FET_D={val_at(t,v_chgdr,150e-6):.1f}->{val_at(t,v_chgdr,580e-6):.1f}V"

    return build_and_run(112, SUITE, "nimh_deltav_term", "NiMH Delta-V Termination Monitor", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 113: Solar MPPT dual-panel shading detector (TIM2 IRQ 28 + WFI + Schottky + VDMOS)
# ---------------------------------------------------------------------------
def ex113() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t a = adc1_read_ch(0U);
    uint32_t b = adc1_read_ch(1U);
    uint32_t diff = (a > b) ? (a - b) : (b - a);
    /* >0.5V mismatch (~620 counts) */
    if (diff > 620U) {
        GPIOA_ODR = (a > b) ? 3U : 1U;
    } else {
        GPIOA_ODR = 0U;
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=SHADE_FLT, PA1=BYPASS_B */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex113: Solar MPPT Dual-Panel Shading Detector (TIM2 IRQ 28 + Thevenin + Schottky + VDMOS Bypass)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_shd d_byp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_shd d_byp] [v_shd v_byp] d2a
Rsh v_shd 0 100k
Rbp v_byp 0 100k

.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

* Solar string A & B RC Thevenin tap models
Vpa v_pa_oc 0 DC 2.40
R0_a v_pa_oc v_pa 0.2
C1_a v_pa 0 5n

Vpb v_pb_oc 0 PWL(0 2.40  180u 2.40  220u 0.90  460u 0.90  500u 2.40  650u 2.40)
R0_b v_pb_oc v_pb 0.2
C1_b v_pb 0 5n

* Active bypass switch stage for panel B (Schottky + IRLZ44N VDMOS gated by PA1=BYPASS_B)
Vstr v_str 0 DC 12.0
Dbyp v_str v_bypa dsch
Rbyp v_bypa v_bypd 10
M_byp v_bypd v_byp 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_pa] v_m0 jit_adc0
a_adc1 [v_pb] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pb) v(v_shd) v(v_byp) v(v_bypd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_shd, v_byp, v_bypd = ys
        ok = (
            val_at(t, v_shd, 100e-6) < 0.2
            and val_at(t, v_bypd, 100e-6) > 10.0
            and val_at(t, v_shd, 350e-6) > 3.0
            and val_at(t, v_byp, 350e-6) > 3.0
            and val_at(t, v_bypd, 350e-6) < 0.5
            and val_at(t, v_shd, 600e-6) < 0.2
            and val_at(t, v_bypd, 600e-6) > 10.0
        )
        return ok, f"SHADE={val_at(t,v_shd,100e-6):.1f}/{val_at(t,v_shd,350e-6):.1f}/{val_at(t,v_shd,600e-6):.1f}V, BYP_B={val_at(t,v_byp,350e-6):.1f}V, FET_D={val_at(t,v_bypd,100e-6):.1f}->{val_at(t,v_bypd,350e-6):.1f}V"

    return build_and_run(113, SUITE, "solar_mppt_shading", "Solar MPPT Shading Detector", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 114: Dual-battery OR-ing ideal diode failover (TIM2 IRQ 28 + 2x VDMOS)
# ---------------------------------------------------------------------------
def ex114() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t a = adc1_read_ch(0U);
    uint32_t b = adc1_read_ch(1U);
    GPIOA_ODR = (a >= b) ? 1U : 2U;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=SW_A, PA1=SW_B */
    GPIOA_ODR = 1U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U; /* 50 kHz scan */
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex114: Dual-Battery OR-ing Ideal Diode Failover (TIM2 IRQ 28 + 2x IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_sa d_sb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sa d_sb] [v_sa v_sb] d2a
Rsa v_sa 0 100k
Rsb v_sb 0 100k

* Bat A starts at 12.2V (2.44V), sags to 8.0V (1.60V); Bat B steady at 12.0V (2.40V)
Vba v_ba 0 PWL(0 2.44  180u 2.44  220u 1.60  600u 1.60)
Vbb v_bb 0 DC 2.40

* 2x IRFZ44N VDMOS ideal-diode switches with floating 12V gate drivers + RC Thevenin packs
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22 Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

VloadA v_la_oc 0 DC 12.2
R0_a v_la_oc v_la_p 0.1
R1_a v_la_p v_la 0.1
C1_a v_la_p v_la 10n
DblkA v_la v_la_d dsch
B_ga v_ga v_bus V = 6 * (1 + tanh(4 * (V(v_sa) - 1.65)))
M_a v_la_d v_ga v_bus v_bus IRFZ44N

VloadB v_lb_oc 0 DC 12.0
R0_b v_lb_oc v_lb_p 0.1
R1_b v_lb_p v_lb 0.1
C1_b v_lb_p v_lb 10n
DblkB v_lb v_lb_d dsch
B_gb v_gb v_bus V = 6 * (1 + tanh(4 * (V(v_sb) - 1.65)))
M_b v_lb_d v_gb v_bus v_bus IRFZ44N

Rbus v_bus 0 100
Cbus v_bus 0 10n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_ba] v_m0 jit_adc0
a_adc1 [v_bb] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sa) v(v_sb) v(v_bus)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_sa, v_sb, v_bus = ys
        ok = (
            val_at(t, v_sa, 100e-6) > 3.0
            and val_at(t, v_sb, 100e-6) < 0.2
            and val_at(t, v_sa, 450e-6) < 0.2
            and val_at(t, v_sb, 450e-6) > 3.0
            and val_at(t, v_bus, 100e-6) > 11.2
            and val_at(t, v_bus, 450e-6) > 11.0
        )
        return ok, f"Pre:SA={val_at(t,v_sa,100e-6):.1f}/bus={val_at(t,v_bus,100e-6):.1f}V, Fail:SB={val_at(t,v_sb,450e-6):.1f}/bus={val_at(t,v_bus,450e-6):.1f}V"

    return build_and_run(114, SUITE, "dual_bat_oring", "Dual-Battery OR-ing Failover", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 115: Battery internal resistance (ESR) load-pulse estimator (TIM2 IRQ 28 + WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex115() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint32_t g_state = 0U;
static volatile uint32_t g_voc = 0U;

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_state == 0U) {
        GPIOA_ODR = 0U;
        g_state = 1U;
    } else if (g_state == 1U) {
        g_voc = adc1_read_ch(0U);
        GPIOA_ODR = 1U; /* Apply load pulse via IRLZ44N */
        g_state = 2U;
    } else if (g_state == 2U) {
        /* Allow RC polarization to settle 1 tick */
        g_state = 3U;
    } else if (g_state == 3U) {
        uint32_t vload = adc1_read_ch(0U);
        uint32_t dv = (g_voc > vload) ? (g_voc - vload) : 0U;
        /* Drop > 0.35V (~434 counts) flags high ESR */
        GPIOA_ODR = (dv > 434U) ? (1U << 1) : 0U;
        g_state = 4U;
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=LOAD_ON, PA1=HIGH_ESR */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 39U; /* 40 us pulse measurement steps */
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex115: Battery ESR Load-Pulse Estimator (TIM2 IRQ 28 + RC Thevenin + IRLZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ld d_esr] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ld d_esr] [v_ld v_esr] d2a
Rld v_ld 0 100k
Resr_pd v_esr 0 100k

* Degraded cell: 3.0V Voc with 2.0 ohm total Thevenin ESR (R0=1.2, R1=0.8||10nF)
* Low-side IRLZ44N VDMOS switches 8.0 ohm test load -> drops terminal voltage to ~2.40V (dv=0.60V)
.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
Vbat v_bat 0 DC 3.0
R0_esr v_bat v_pol 1.2
R1_esr v_pol v_term 0.8
C1_esr v_pol v_term 10n
Rtest v_term v_drn 8.0
Mload v_drn v_ld 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_term] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_term) v(v_ld) v(v_esr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_term, v_ld, v_esr = ys
        ok = (float(np.max(v_ld)) > 3.0) and (float(np.min(v_term)) < 2.5) and (val_at(t, v_esr, 550e-6) > 3.0)
        return ok, f"Vmin={np.min(v_term):.2f}V, LoadPulse={np.max(v_ld):.1f}V, HIGH_ESR={val_at(t,v_esr,550e-6):.1f}V"

    return build_and_run(115, SUITE, "battery_esr_estimator", "Battery ESR Load-Pulse Estimator", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 116: Supercap active voltage balancing midpoint regulator (TIM2 IRQ 28 + WFI + 2x VDMOS)
# ---------------------------------------------------------------------------
def ex116() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t vmid = adc1_read_ch(0U);
    /* Ideal mid = 1.50V (1862); >1.60V (1986) shunt lower, <1.40V (1738) shunt upper */
    if (vmid > 1986U) {
        GPIOA_ODR = 1U;
    } else if (vmid < 1738U) {
        GPIOA_ODR = (1U << 1);
    } else {
        GPIOA_ODR = 0U;
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=SHUNT_LO, PA1=SHUNT_HI */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex116: Supercap Active Voltage Balancing (TIM2 IRQ 28 + 2x IRLZ44N VDMOS Shunts)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_lo d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lo d_hi] [v_lo v_hi] d2a
Rlo v_lo 0 100k
Rhi v_hi 0 100k

.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)

* Midpoint drifts low -> ideal -> high through RC supercap sense impedance
Vmid v_mid_oc 0 PWL(0 1.25  200u 1.25  230u 1.50  420u 1.50  450u 1.80  650u 1.80)
R0_m v_mid_oc v_mid 1.0
C_m v_mid 0 1n

* Active bleed shunt FETs driven by PA0 (lower bank) and PA1 (upper bank)
Vrail v_rail 0 DC 3.0
Rbleed_lo v_rail v_dlo 10
M_lo v_dlo v_lo 0 0 IRLZ44N
Rbleed_hi v_rail v_dhi 10
M_hi v_dhi v_hi 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_mid] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mid) v(v_lo) v(v_hi) v(v_dlo) v(v_dhi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_lo, v_hi, v_dlo, v_dhi = ys
        ok = (
            val_at(t, v_hi, 100e-6) > 3.0 and val_at(t, v_lo, 100e-6) < 0.2
            and val_at(t, v_dhi, 100e-6) < 0.5 and val_at(t, v_dlo, 100e-6) > 2.8
            and val_at(t, v_hi, 320e-6) < 0.2 and val_at(t, v_lo, 320e-6) < 0.2
            and val_at(t, v_lo, 580e-6) > 3.0 and val_at(t, v_hi, 580e-6) < 0.2
            and val_at(t, v_dlo, 580e-6) < 0.5 and val_at(t, v_dhi, 580e-6) > 2.8
        )
        return ok, f"HI={val_at(t,v_hi,100e-6):.1f}V, MID=({val_at(t,v_hi,320e-6):.1f}/{val_at(t,v_lo,320e-6):.1f})V, LO={val_at(t,v_lo,580e-6):.1f}V, D_hi={val_at(t,v_dhi,100e-6):.1f}->{val_at(t,v_dhi,580e-6):.1f}V"

    return build_and_run(116, SUITE, "supercap_midpoint_bal", "Supercap Midpoint Balancer", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 117: Deep-discharge sleep latch with wake button (TIM2 IRQ 28 + EXTI0 IRQ 6 + WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex117() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define EXTI_IMR    REG32(0x40010400UL)
#define EXTI_RTSR   REG32(0x40010408UL)
#define EXTI_PR     REG32(0x40010414UL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint32_t g_sleeping = 0U;

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    uint32_t v = adc1_read_ch(0U);
    if (g_sleeping && v >= 1800U) {
        g_sleeping = 0U;
        GPIOA_ODR = (1U << 2);
    }
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    if (v < 1800U) {
        g_sleeping = 1U;
    }
    GPIOA_ODR = g_sleeping ? (1U << 1) : (1U << 2);
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)EXTI0_IRQHandler,  /* IRQ 6: wake button on PA0 */
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,   /* IRQ 28: periodic UV monitor */
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000334UL; /* PA0=EXTI0 WAKE in, PA1=SLEEP, PA2=SYS_EN */
    GPIOA_ODR = (1U << 2);
    ADC1_CR2 = 1UL;

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex117: Deep-Discharge Sleep Latch (TIM2 IRQ 28 + EXTI0 IRQ 6 + IRLZ44N VDMOS + Thevenin)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

Vwake v_wake 0 PWL(0 0  480u 0  500u 3.3  560u 3.3  580u 0  700u 0)
a_in [v_wake] [d_wake] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_wake] [d_slp d_en] null mcu

a_out [d_slp d_en] [v_slp v_en] d2a
Rslp v_slp 0 100k
Ren v_en 0 100k

* Drops below UV (1.45V) at 150us, recovers to 2.0V at 300us (stays latched until wake at 500us)
Vbat v_bat_oc 0 PWL(0 2.0  140u 2.0  160u 1.2  280u 1.2  300u 2.0  700u 2.0)
R0_b v_bat_oc v_bp 0.05
R1_b v_bp v_bat 0.1
C1_b v_bp v_bat 10n

* System power gate: Schottky + IRLZ44N VDMOS controlled by PA2=SYS_EN
Vsys v_sysin 0 DC 5.0
Dblk v_sysin v_sysd dsch
Rsys v_sysd v_endr 10
M_sys v_endr v_en 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bat] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_slp) v(v_en) v(v_endr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_slp, v_en, v_endr = ys
        ok = (
            val_at(t, v_en, 80e-6) > 3.0
            and val_at(t, v_endr, 80e-6) < 0.5
            and val_at(t, v_slp, 220e-6) > 3.0
            and val_at(t, v_endr, 220e-6) > 3.8
            and val_at(t, v_slp, 420e-6) > 3.0  # stays latched after Vbat recovers
            and val_at(t, v_en, 650e-6) > 3.0   # wakes after EXTI0 button
            and val_at(t, v_slp, 650e-6) < 0.2
            and val_at(t, v_endr, 650e-6) < 0.5
        )
        return ok, f"SLP={val_at(t,v_slp,80e-6):.1f}/{val_at(t,v_slp,420e-6):.1f}/{val_at(t,v_slp,650e-6):.1f}V, EN650u={val_at(t,v_en,650e-6):.1f}V, FET_D={val_at(t,v_endr,80e-6):.1f}->{val_at(t,v_endr,420e-6):.1f}->{val_at(t,v_endr,650e-6):.1f}V"

    return build_and_run(117, SUITE, "deep_discharge_latch", "Deep-Discharge Sleep Latch", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 118: BMS short-circuit fast trip latch (EXTI0 IRQ 6 + WFI + VDMOS + Shunt)
# ---------------------------------------------------------------------------
def ex118() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define EXTI_IMR    REG32(0x40010400UL)
#define EXTI_RTSR   REG32(0x40010408UL)
#define EXTI_PR     REG32(0x40010414UL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;           /* W1C clear pending EXTI0 */
    GPIOA_ODR = (1UL << 1);  /* Latch PA1=SC_TRIP high, drop PA2=CONTACTOR low */
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 7] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)EXTI0_IRQHandler, /* IRQ 6: hardware short-circuit comparator trip */
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* IOPAEN | AFIOEN */
    GPIOA_CRL = 0x00000334UL;               /* PA0=EXTI0 in, PA1=SC_TRIP, PA2=CONTACTOR */
    GPIOA_ODR = (1UL << 2);                 /* Close main contactor at boot */

    /* EXTI0: rising-edge hardware interrupt on PA0 */
    EXTI_RTSR  = 1UL;
    EXTI_IMR   = 1UL;
    NVIC_ISER0 = (1UL << 6);

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex118: BMS Short-Circuit Fast Trip Latch (EXTI0 IRQ 6 + IRFZ44N VDMOS + Shunt CSA)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22 Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Is=1e-11)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)

a_in [v_comp] [d_exti] a2d
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_exti] [d_trip d_con] null mcu

a_out [d_trip d_con] [v_trip v_con] d2a
Rtr v_trip 0 100k
Rcn v_con 0 100k

* 12V pack -> 10mOhm shunt -> IRFZ44N main disconnect FET -> normal load + fault short switch
Vpack v_p 0 DC 12.0
Rshunt v_p v_s 0.01
B_gc v_gc v_bus V = 6 * (1 + tanh(4 * (V(v_con) - 1.65)))
M_con v_s v_gc v_bus v_bus IRFZ44N
Rload v_bus 0 12.0
* Short-circuit fault pulse at 200..280us (drops load to 0.5 ohm -> >20A spike)
Vflt v_flt 0 PWL(0 0  195u 0  200u 3.3  280u 3.3  285u 0  600u 0)
Sflt v_bus v_fs v_flt 0 sw1
Rflt v_fs 0 0.5

* Shunt differential CSA (gain=10x -> 1A=0.1V, 20A=2.0V) -> hardware comparator (trip > 1.0V = 10A)
Bcsa v_csa 0 V = min(3.3, max(0.0, 10.0 * (V(v_p) - V(v_s))))
Bcomp v_comp 0 V = 3.3 * (0.5 + 0.5 * tanh(40 * (V(v_csa) - 1.0)))
Rcmp v_comp 0 100k

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bus) v(v_trip) v(v_con) v(v_csa)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bus, v_trip, v_con, _ = ys
        ok = (
            val_at(t, v_con, 100e-6) > 3.0
            and val_at(t, v_trip, 100e-6) < 0.2
            and val_at(t, v_bus, 100e-6) > 10.0
            and val_at(t, v_trip, 520e-6) > 3.0
            and val_at(t, v_con, 520e-6) < 0.2
            and val_at(t, v_bus, 520e-6) < 0.5
        )
        return ok, f"TRIP={val_at(t,v_trip,100e-6):.1f}->{val_at(t,v_trip,520e-6):.1f}V, CON={val_at(t,v_con,520e-6):.1f}V, Vbus={val_at(t,v_bus,100e-6):.1f}->{val_at(t,v_bus,520e-6):.2f}V"

    return build_and_run(118, SUITE, "bms_sc_trip_latch", "BMS Short-Circuit Trip Latch", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 119: Bidirectional V2L inverter enable interlock (TIM2 IRQ 28 + WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex119() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_IDR   REG32(0x40010808UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    uint32_t hv_ok = idr & 1U;
    uint32_t gnd_ok = (idr >> 1) & 1U;
    uint32_t soc = adc1_read_ch(0U);
    GPIOA_ODR = (hv_ok && gnd_ok && soc > 820U) ? (1U << 2) : 0U;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000344UL; /* PA0=HV_OK in, PA1=GND_OK in, PA2=INV_EN */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex119: Bidirectional V2L Inverter Enable Interlock (TIM2 IRQ 28 + IRFZ44N VDMOS + Thevenin SoC)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22 Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Is=1e-11)
.model dsch D(Is=1e-5 N=1.05 Rs=0.05)

Vhv v_hv 0 DC 3.3
Vgnd v_gnd 0 PWL(0 0  200u 0  220u 3.3  600u 3.3)
a_in [v_hv v_gnd] [d_hv d_gnd] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PA2"] delay=1n)
a_mcu [d_hv d_gnd] [d_inv] null mcu

a_out [d_inv] [v_inv] d2a
Rinv v_inv 0 100k

* V2L inverter bus enable stage: 12V DC link -> Schottky -> 10 ohm -> IRFZ44N gated by PA2
Vbus v_busin 0 DC 12.0
Dblk v_busin v_busd dsch
Rbus v_busd v_invd 10
B_gv v_gv 0 V = 6 * (0.5 + 0.5 * tanh(4 * (V(v_inv) - 1.65)))
M_inv v_invd v_gv 0 0 IRFZ44N

* RC Thevenin SoC tap: starts high (2.0V), drops below 20% (0.5V) at 420us
Vsoc v_soc_oc 0 PWL(0 2.0  400u 2.0  420u 0.5  600u 0.5)
R0_s v_soc_oc v_sp 0.05
R1_s v_sp v_soc 0.1
C1_s v_sp v_soc 10n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_soc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_gnd) v(v_soc) v(v_inv) v(v_invd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_inv, v_invd = ys
        ok = (
            val_at(t, v_inv, 100e-6) < 0.2
            and val_at(t, v_invd, 100e-6) > 10.0
            and val_at(t, v_inv, 320e-6) > 3.0
            and val_at(t, v_invd, 320e-6) < 0.5
            and val_at(t, v_inv, 540e-6) < 0.2
            and val_at(t, v_invd, 540e-6) > 10.0
        )
        return ok, f"INV_EN={val_at(t,v_inv,100e-6):.1f}/{val_at(t,v_inv,320e-6):.1f}/{val_at(t,v_inv,540e-6):.1f}V, FET_D={val_at(t,v_invd,100e-6):.1f}->{val_at(t,v_invd,320e-6):.1f}V"

    return build_and_run(119, SUITE, "v2l_inverter_interlock", "V2L Inverter Interlock", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 120: Pack isolation resistance (IMD) fault monitor (TIM2 IRQ 28 + WFI + Schottky clamp + VDMOS)
# ---------------------------------------------------------------------------
def ex120() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    /* Healthy midpoint 1.65V; fault outside [1.0V(1241), 2.3V(2854)] */
    uint32_t flt = (v < 1241U || v > 2854U);
    GPIOA_ODR = flt ? 1U : (1U << 1);
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=IMD_FLT, PA1=RELAY_OK */
    GPIOA_ODR = (1U << 1);
    ADC1_CR2 = 1UL;

    /* TIM2 @ 50 kHz on 8 MHz HSI */
    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex120: Pack Isolation Resistance (IMD) Fault Monitor (TIM2 IRQ 28 + Schottky Clamp + IRLZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_flt d_rly] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_flt d_rly] [v_flt v_rly] d2a
Rflt v_flt 0 100k
Rrly v_rly 0 100k

* Leakage pulls IMD sense voltage below 1.0V at 200..420us through RC filter + Schottky rail clamp
.model dsch D(Is=1e-6 N=1.05 Rs=0.05)
.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
Vdd v_dd 0 DC 3.3
Vimd_src v_imd_s 0 PWL(0 1.65  180u 1.65  210u 0.70  420u 0.70  450u 1.65  650u 1.65)
Rimd v_imd_s v_imd 1k
Cimd v_imd 0 1n
Dclamp v_imd v_dd dsch

* VDMOS safety-relay driver stage gated by RELAY_OK (PA1)
Vbus_rly v_bus 0 DC 12.0
Rcoil_rly v_bus v_rlyd 100
Mrly v_rlyd v_rly 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_imd] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_imd) v(v_flt) v(v_rly)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_flt, v_rly = ys
        ok = (
            val_at(t, v_rly, 100e-6) > 3.0
            and val_at(t, v_flt, 320e-6) > 3.0
            and val_at(t, v_rly, 320e-6) < 0.2
            and val_at(t, v_rly, 600e-6) > 3.0
        )
        return ok, f"IMD_FLT={val_at(t,v_flt,100e-6):.1f}/{val_at(t,v_flt,320e-6):.1f}/{val_at(t,v_flt,600e-6):.1f}V"

    return build_and_run(120, SUITE, "imd_isolation_monitor", "Pack Isolation (IMD) Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 121: Charge-pump high-side MOSFET gate supply monitor (TIM2 IRQ 28 + WFI)
# ---------------------------------------------------------------------------
def ex121() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint32_t g_clk = 0U;
static volatile uint32_t g_rdy = 0U;

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_clk ^= 1U;
    uint32_t v = adc1_read_ch(0U);
    /* 0.5x divider: Vcp >= 3.8V -> 1.9V (2358) */
    if (v > 2358U) { g_rdy = 1U; }
    GPIOA_ODR = g_clk | (g_rdy << 1);
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=CP_CLK, PA1=GATE_RDY */
    ADC1_CR2 = 1UL;

    /* TIM2 @ 50 kHz toggle -> 25 kHz charge-pump clock */
    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex121: Charge-Pump High-Side MOSFET Gate Supply Monitor (TIM2 IRQ 28 + VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_clk d_rdy] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_clk d_rdy] [v_clk v_rdy] d2a
Rclk v_clk 0 100k
Rrdy v_rdy 0 100k

* Schottky voltage doubler charge pump fed by TIM2 25 kHz clock
.model dsch D(Is=1e-6 N=1.05 Rs=0.05)
.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
Vsup v_sup 0 DC 3.3
Cp v_clk v_cp 10n
D1 v_sup v_cp dsch
D2 v_cp v_boost dsch
Cb v_boost 0 22n ic=2.8
Rdiv1 v_boost v_sense 10k
Rdiv2 v_sense 0 10k
* High-side VDMOS switch biased by charge-pump boost rail (enabled by GATE_RDY)
Vbus_hs v_hs 0 DC 3.3
Rld_hs v_hs v_hsd 100
Mhs v_hsd v_boost 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sense] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.2m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_boost) v(v_rdy) v(v_clk)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_boost, v_rdy, v_clk = ys
        edges = int(np.sum((v_clk[:-1] < 1.65) & (v_clk[1:] >= 1.65)))
        ok = (val_at(t, v_boost, 1.1e-3) > 4.2) and (val_at(t, v_rdy, 1.1e-3) > 3.0) and (edges >= 20)
        return ok, f"Vboost={val_at(t,v_boost,1.1e-3):.2f}V, GATE_RDY={val_at(t,v_rdy,1.1e-3):.1f}V, CLK_edges={edges}"

    return build_and_run(121, SUITE, "charge_pump_gate_mon", "Charge-Pump Gate Supply Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 122: USB-PD 5V/9V/12V/20V rail negotiator monitor (TIM2 IRQ 28 + WFI + RC/Schottky clamp)
# ---------------------------------------------------------------------------
def ex122() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    /* 1/10 divider: 5V->0.5V(620), 9V->0.9V(1117), 12V->1.2V(1489), 20V->2.0V(2482) */
    if (v < 870U) {
        GPIOA_ODR = 0U;
    } else if (v < 1300U) {
        GPIOA_ODR = 1U;
    } else if (v < 1900U) {
        GPIOA_ODR = 2U;
    } else {
        GPIOA_ODR = 3U;
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0..PA1 = tier code */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 50 kHz on 8 MHz HSI */
    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex122: USB-PD 5V/9V/12V/20V Rail Negotiator Monitor (TIM2 IRQ 28 + 1/10 Divider + Schottky Clamp)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d0 d1] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d0 d1] [v0 v1] d2a
R0 v0 0 100k
R1 v1 0 100k

* USB-PD bus steps 5V -> 9V -> 12V -> 20V through 1/10 divider (90k/10k) + RC filter + Schottky clamp
.model dsch D(Is=1e-6 N=1.05 Rs=0.05)
Vdd v_dd 0 DC 3.3
Vpd_bus v_bus 0 PWL(0 5.0  160u 5.0  180u 9.0  340u 9.0  360u 12.0  520u 12.0  540u 20.0  700u 20.0)
Rdiv1 v_bus v_pd 90k
Rdiv2 v_pd 0 10k
Cflt v_pd 0 100p
Dclamp v_pd v_dd dsch

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pd] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pd) v(v0) v(v1)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v0, v1 = ys
        ok = (
            val_at(t, v1, 80e-6) < 0.2 and val_at(t, v0, 80e-6) < 0.2     # 5V = 00
            and val_at(t, v1, 260e-6) < 0.2 and val_at(t, v0, 260e-6) > 3.0  # 9V = 01
            and val_at(t, v1, 440e-6) > 3.0 and val_at(t, v0, 440e-6) < 0.2  # 12V = 10
            and val_at(t, v1, 630e-6) > 3.0 and val_at(t, v0, 630e-6) > 3.0  # 20V = 11
        )
        return ok, f"5V=00 9V=01 12V=10 20V=[{val_at(t,v1,630e-6):.0f},{val_at(t,v0,630e-6):.0f}]"

    return build_and_run(122, SUITE, "usb_pd_rail_mon", "USB-PD 5/9/12/20V Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 123: Wireless Qi coil rectifier voltage regulator monitor (TIM2 IRQ 28 + WFI + Schottky/Zener/VDMOS)
# ---------------------------------------------------------------------------
def ex123() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    /* Valid in [1.2V(1489), 2.5V(3103)], OV > 2.5V */
    if (v > 3103U) {
        GPIOA_ODR = (1U << 1);
    } else if (v >= 1489U) {
        GPIOA_ODR = 1U;
    } else {
        GPIOA_ODR = 0U;
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=QI_VALID, PA1=QI_OV */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 50 kHz on 8 MHz HSI */
    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex123: Wireless Qi Coil Rectifier Voltage Monitor (TIM2 IRQ 28 + Schottky/Zener + IRLZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_val d_ov] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_val d_ov] [v_val v_ov] d2a
Rval v_val 0 100k
Rov v_ov 0 100k

* Coil AC signal rectified by Schottky diode into RC filter + 5.1V Zener clamp (scaled 0.5x)
.model dsch D(Is=1e-6 N=1.05 Rs=0.05)
.model dz5v1 D(Is=1e-12 N=1.0 Bv=5.1 Ibv=1m Rs=0.5)
.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
Vcoil v_coil 0 SIN(0 4.5 100k)
Drect v_coil v_dc dsch
Dzclk 0 v_dc dz5v1
Cfilt v_dc 0 100n
Rload v_dc 0 1k
Rdiv1 v_dc v_sense 10k
Rdiv2 v_sense 0 10k

* VDMOS output enable stage driven by QI_VALID (PA0)
Vsup v_sup 0 DC 3.3
Rld_en v_sup v_end 100
Mval v_end v_val 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sense] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dc) v(v_sense) v(v_val) v(v_ov)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_dc, v_sense, v_val, v_ov = ys
        ok = (val_at(t, v_dc, 500e-6) > 3.5) and (val_at(t, v_val, 500e-6) > 3.0) and (val_at(t, v_ov, 500e-6) < 0.2)
        return ok, f"Vdc={val_at(t,v_dc,500e-6):.2f}V, Sense={val_at(t,v_sense,500e-6):.2f}V, VALID={val_at(t,v_val,500e-6):.1f}V"

    return build_and_run(123, SUITE, "qi_rectifier_mon", "Qi Coil Rectifier Monitor", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 124: Coin-cell backup battery health tester (TIM2 IRQ 28 + WFI + IRLZ44N VDMOS load switch)
# ---------------------------------------------------------------------------
def ex124() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR     REG32(0x4001244CUL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint32_t g_tick = 0U;
static volatile uint32_t g_done = 0U;
static volatile uint32_t g_status = 0U;

static uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick++;
    if (g_tick == 1U) {
        GPIOA_ODR = 1U; /* Turn on VDMOS test load */
    } else if (g_tick == 4U && !g_done) {
        uint32_t v = adc1_read_ch(0U);
        /* Healthy > 2.5V(3103), Weak < 2.2V(2730) */
        g_status = (v > 3103U) ? (1U << 1) : (1U << 2);
        GPIOA_ODR = g_status;
        g_done = 1U;
    }
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000333UL; /* PA0=TEST_EN, PA1=BATT_OK, PA2=BATT_LOW */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 50 kHz (20 us tick) on 8 MHz HSI */
    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex124: Coin-Cell Backup Battery Health Tester (TIM2 IRQ 28 + IRLZ44N VDMOS Load Switch)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_en d_ok d_low] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_ok d_low] [v_en v_ok v_low] d2a
Ren v_en 0 100k
Rok v_ok 0 100k
Rlw v_low 0 100k

* Weak CR2032 cell (3.0V Voc, 50 ohm ESR) with 100 ohm test load switched by IRLZ44N VDMOS -> drops to ~2.0V
.model IRLZ44N VDMOS(Rg=2.0 Vto=1.5 Rd=15m Rs=10m Rb=10m Kp=30 Cgdmax=1n Cgdmin=50p Cgs=1.2n Is=1e-11)
Vcoin v_coin 0 DC 3.0
Resr v_coin v_term 50
Rtest v_term v_sl 100
Mload v_sl v_en 0 0 IRLZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_term] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_term) v(v_ok) v(v_low)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_term, v_ok, v_low = ys
        ok = (float(np.min(v_term)) < 2.2) and (val_at(t, v_low, 450e-6) > 3.0) and (val_at(t, v_ok, 450e-6) < 0.2)
        return ok, f"Vmin={np.min(v_term):.2f}V, LOW={val_at(t,v_low,450e-6):.1f}V, OK={val_at(t,v_ok,450e-6):.1f}V"

    return build_and_run(124, SUITE, "coincell_health_test", "Coin-Cell Health Tester", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 125: 12V AGM automotive cranking-dip ride-through supervisor (TIM2 IRQ 28 + DMA1_CH1 + WFI + BJT/VDMOS)
# ---------------------------------------------------------------------------
def ex125() -> ExampleResult:
    c_code = """
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_AHBENR  REG32(0x40021014UL)
#define RCC_APB2ENR REG32(0x40021018UL)
#define RCC_APB1ENR REG32(0x4002101CUL)
#define GPIOA_CRL   REG32(0x40010800UL)
#define GPIOA_ODR   REG32(0x4001080CUL)
#define TIM2_CR1    REG32(0x40000000UL)
#define TIM2_DIER   REG32(0x4000000CUL)
#define TIM2_SR     REG32(0x40000010UL)
#define TIM2_EGR    REG32(0x40000014UL)
#define TIM2_PSC    REG32(0x40000028UL)
#define TIM2_ARR    REG32(0x4000002CUL)
#define ADC1_SR     REG32(0x40012400UL)
#define ADC1_CR2    REG32(0x40012408UL)
#define ADC1_SQR3   REG32(0x40012434UL)
#define ADC1_DR_ADDR 0x4001244CUL
#define DMA1_ISR    REG32(0x40020000UL)
#define DMA1_IFCR   REG32(0x40020004UL)
#define DMA1_CCR1   REG32(0x40020008UL)
#define DMA1_CNDTR1 REG32(0x4002000CUL)
#define DMA1_CPAR1  REG32(0x40020010UL)
#define DMA1_CMAR1  REG32(0x40020014UL)
#define NVIC_ISER0  REG32(0xE000E100UL)

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_sample_ready = 0U;

static void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> hardware DMA1_CH1 transfers into g_adc_buf[] */
    ADC1_SQR3 = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    g_sample_ready = 1U;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }

    RCC_AHBENR  |= (1UL << 0);               /* DMA1EN */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);  /* IOPAEN | ADC1EN */
    RCC_APB1ENR |= (1UL << 0);               /* TIM2EN */
    GPIOA_CRL = 0x00000033UL; /* PA0=SYS_EN, PA1=CRANK_WARN */
    GPIOA_ODR = 1U;

    /* Circular DMA1_CH1: 16-bit ADC1_DR -> g_adc_buf[2] */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_adc_buf[0];
    DMA1_CNDTR1 = 2U;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;
    ADC1_CR2    = (1UL << 8) | 1UL; /* DMA | ADON */

    /* TIM2 @ 50 kHz on 8 MHz HSI */
    TIM2_PSC = 7U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        while (!g_sample_ready) { __asm__ volatile("wfi"); }
        g_sample_ready = 0U;
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            if ((ADC1_SR & (1UL << 1)) != 0UL) { break; }
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t v = (uint32_t)g_adc_buf[0] & 0x0FFFU;
        /* 1/6 divider: 12.6V->2.1V(2606), 7.2V crank->1.2V(1489), 6.0V drop->1.0V(1241) */
        if (v < 1241U) {
            GPIOA_ODR = (1U << 1);
        } else if (v < 1986U) {
            GPIOA_ODR = 3U; /* SYS_EN stays ON during ride-through */
        } else {
            GPIOA_ODR = 1U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex125: 12V AGM Automotive Cranking-Dip Ride-Through Supervisor (TIM2 IRQ 28 + DMA1_CH1 + Schottky + 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_wrn] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_wrn] [v_en v_wrn] d2a
Ren v_en 0 100k
Rwrn v_wrn 0 100k

* Normal 12.6V -> crank dip 7.2V -> severe drop 4.8V -> recover 12.6V through 1/6 divider + RC filter + Schottky clamp
.model dsch D(Is=1e-6 N=1.05 Rs=0.05)
.model Q2N2222 NPN(Is=14.34f Xti=3 Eg=1.11 Bf=200 Vaf=74.03 Ikf=0.2847 Rb=10 Rc=1)
Vdd v_dd 0 DC 3.3
Vagm_raw v_bat 0 PWL(0 12.6  140u 12.6  160u 7.2  320u 7.2  340u 4.8  480u 4.8  500u 12.6  700u 12.6)
Rdiv1 v_bat v_agm 50k
Rdiv2 v_agm 0 10k
Cflt v_agm 0 100p
Dclamp v_agm v_dd dsch

* 2N2222 NPN cranking warning indicator driver gated by PA1=CRANK_WARN
Rb_w v_wrn v_bw 4.7k
Qwrn v_cw v_bw 0 Q2N2222
Rld_w v_dd v_cw 1k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_agm] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_agm) v(v_en) v(v_wrn)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_en, v_wrn = ys
        ok = (
            val_at(t, v_en, 80e-6) > 3.0 and val_at(t, v_wrn, 80e-6) < 0.2
            and val_at(t, v_en, 240e-6) > 3.0 and val_at(t, v_wrn, 240e-6) > 3.0
            and val_at(t, v_en, 410e-6) < 0.2 and val_at(t, v_wrn, 410e-6) > 3.0
            and val_at(t, v_en, 620e-6) > 3.0 and val_at(t, v_wrn, 620e-6) < 0.2
        )
        return ok, f"EN={val_at(t,v_en,240e-6):.1f}/{val_at(t,v_en,410e-6):.1f}/{val_at(t,v_en,620e-6):.1f}V, WRN={val_at(t,v_wrn,240e-6):.1f}V"

    return build_and_run(125, SUITE, "agm_crank_ridethrough", "12V AGM Crank Ride-Through", c_code, netlist, 3, verify)


ALL_RUNNERS = [
    ex101, ex102, ex103, ex104, ex105,
    ex106, ex107, ex108, ex109, ex110,
    ex111, ex112, ex113, ex114, ex115,
    ex116, ex117, ex118, ex119, ex120,
    ex121, ex122, ex123, ex124, ex125,
]

if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
