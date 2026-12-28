#!/usr/bin/env python3
"""Suite 1 (Examples 001-017): Power Electronics & DC-DC Converters.

Compiles 17 bare-metal STM32F103 CubeIDE-style (0x0800_0000) .HEX firmwares
and co-simulates them with real VioMATRIXC SPICE power stages via
`libvioarm_xspice_shim.so`.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import (
    ExampleResult,
    avg_in,
    build_and_run,
    ptp_in,
    run_suite,
    val_at,
)

SUITE_NAME = "suite_01_power_supply"


# ---------------------------------------------------------------------------
# 001: Buck 12V -> 5V closed-loop PI regulator
# ---------------------------------------------------------------------------
def ex001_buck_12v_5v() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = REG_OK */
    adc1_init();

    const int32_t target = 3102; /* 5.0V / 2 = 2.5V -> 3102 */
    int32_t integ = 600;
    int32_t duty = 6;
    const uint32_t period = 16U;

    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = target - fb;
        integ += err / 16;
        if (integ < 100) integ = 100;
        if (integ > 1400) integ = 1400;
        duty = (integ + err / 4) / 100;
        if (duty < 1) duty = 1;
        if (duty > 15) duty = 15;
        uint32_t ok = (fb >= 2700 && fb <= 3500) ? (1UL << 1) : 0U;

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | ok;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex001: Buck 12V->5V closed-loop PI regulator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

Vin v_in 0 DC 12
.model sw_hi SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Shi v_in v_sw v_pwm 0 sw_hi
Dfree 0 v_sw dschottky
L1 v_sw v_out 47u
Cout v_out 0 22u IC=0
Rload v_out 0 10

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.2m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.8e-3, 1.2e-3)
        rip = ptp_in(t, v_out, 0.8e-3, 1.2e-3)
        ok_hi = val_at(t, v_ok, 1.1e-3)
        pwm_p = ptp_in(t, v_pwm, 0.8e-3, 1.2e-3)
        ok = (4.2 <= vo <= 5.8) and (pwm_p > 2.5)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        1, SUITE_NAME, "buck_12v_5v", "Buck 12V->5V PI Regulator",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 002: Buck 24V -> 3.3V step-down regulator
# ---------------------------------------------------------------------------
def ex002_buck_24v_3v3() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = REG_OK */
    adc1_init();

    const int32_t target = 2048; /* 3.3V / 2 = 1.65V -> 2048 */
    int32_t integ = 250;
    int32_t duty = 3;
    const uint32_t period = 20U;

    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = target - fb;
        integ += err / 64;
        if (integ < 50) integ = 50;
        if (integ > 1200) integ = 1200;
        duty = (integ + err / 16) / 100;
        if (duty < 1) duty = 1;
        if (duty > 12) duty = 12;
        uint32_t ok = (fb >= 1700 && fb <= 2400) ? (1UL << 1) : 0U;

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | ok;
            delay_loops(2U);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex002: Buck 24V->3.3V step-down regulator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

Vin v_in 0 DC 24
.model sw_hi SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Shi v_in v_sw v_pwm 0 sw_hi
Dfree 0 v_sw dschottky
L1 v_sw v_out 68u
Cout v_out 0 33u IC=0
Rload v_out 0 6.8

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.4m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.9e-3, 1.4e-3)
        rip = ptp_in(t, v_out, 0.9e-3, 1.4e-3)
        ok_hi = val_at(t, v_ok, 1.3e-3)
        pwm_p = ptp_in(t, v_pwm, 0.9e-3, 1.4e-3)
        ok = (2.6 <= vo <= 4.0) and (pwm_p > 2.5)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        2, SUITE_NAME, "buck_24v_3v3", "Buck 24V->3.3V Step-Down Regulator",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 003: Boost 5V -> 12V step-up converter
# ---------------------------------------------------------------------------
def ex003_boost_5v_12v() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = REG_OK */
    adc1_init();

    const int32_t target = 2482; /* 12.0V / 6 = 2.0V -> 2482 */
    int32_t integ = 750;
    int32_t duty = 8;
    const uint32_t period = 16U;

    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = target - fb;
        integ += err / 16;
        if (integ < 100) integ = 100;
        if (integ > 1100) integ = 1100;
        duty = (integ + err / 4) / 100;
        if (duty < 1) duty = 1;
        if (duty > 11) duty = 11;
        uint32_t ok = (fb >= 2000 && fb <= 2900) ? (1UL << 1) : 0U;

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | ok;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex003: Boost 5V->12V step-up converter
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

Vin v_in 0 DC 5
L1 v_in v_sw 47u
.model sw_lo SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Slo v_sw 0 v_pwm 0 sw_lo
Dboost v_sw v_out dschottky
Cout v_out 0 15u IC=5
Rload v_out 0 40

Rfb1 v_out v_fb 50k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.4m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.9e-3, 1.4e-3)
        rip = ptp_in(t, v_out, 0.9e-3, 1.4e-3)
        ok_hi = val_at(t, v_ok, 1.3e-3)
        ok = (9.5 <= vo <= 14.5) and (vo > 5.0)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        3, SUITE_NAME, "boost_5v_12v", "Boost 5V->12V Step-Up Converter",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 004: Boost 3.3V -> 9V portable boost supply
# ---------------------------------------------------------------------------
def ex004_boost_3v3_9v() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = REG_OK */
    adc1_init();

    const int32_t target = 2792; /* 9.0V / 4 = 2.25V -> 2792 */
    int32_t integ = 950;
    int32_t duty = 10;
    const uint32_t period = 16U;

    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = target - fb;
        integ += err / 64;
        if (integ < 100) integ = 100;
        if (integ > 1200) integ = 1200;
        duty = (integ + err / 16) / 100;
        if (duty < 1) duty = 1;
        if (duty > 12) duty = 12;
        uint32_t ok = (fb >= 2200 && fb <= 3300) ? (1UL << 1) : 0U;

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | ok;
            delay_loops(2U);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex004: Boost 3.3V->9V portable boost supply
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

Vin v_in 0 DC 3.3
L1 v_in v_sw 33u
.model sw_lo SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Slo v_sw 0 v_pwm 0 sw_lo
Dboost v_sw v_out dschottky
Cout v_out 0 15u IC=3.3
Rload v_out 0 33

Rfb1 v_out v_fb 30k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.4m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.9e-3, 1.4e-3)
        rip = ptp_in(t, v_out, 0.9e-3, 1.4e-3)
        ok_hi = val_at(t, v_ok, 1.3e-3)
        ok = (7.0 <= vo <= 11.2) and (vo > 3.3)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        4, SUITE_NAME, "boost_3v3_9v", "Boost 3.3V->9V Portable Supply",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 005: Inverting buck-boost level-shifted negative rail monitor
# ---------------------------------------------------------------------------
def ex005_inv_buck_boost_mon() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = NEG_OK */
    adc1_init();

    /* Level shifter: V_fb = 1.65 + V_neg / 6.0  => -5.0V maps to 0.817V (code 1013) */
    const int32_t target = 1013;
    int32_t integ = 800;
    int32_t duty = 8;
    const uint32_t period = 16U;

    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        /* Note inverted sign: more negative V_neg => lower fb => reduce duty */
        int32_t err = fb - target;
        integ += err / 64;
        if (integ < 150) integ = 150;
        if (integ > 1200) integ = 1200;
        duty = (integ + err / 16) / 100;
        if (duty < 1) duty = 1;
        if (duty > 12) duty = 12;
        uint32_t ok = (fb < 1400) ? (1UL << 1) : 0U; /* V_neg < -2.2V */

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | ok;
            delay_loops(2U);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex005: Inverting buck-boost + level-shifted negative rail monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

Vin v_in 0 DC 5
.model sw_hi SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Shi v_in v_sw v_pwm 0 sw_hi
L1 v_sw 0 47u
Dinv v_neg v_sw dschottky
Cout v_neg 0 15u IC=0
Rload v_neg 0 30

B_lvl v_fb 0 V=max(0, min(3.3, 1.65 + V(v_neg)/6.0))
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.4m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_neg) v(v_fb) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_neg, v_fb, v_ok = ys
        vn = avg_in(t, v_neg, 0.9e-3, 1.4e-3)
        fb = avg_in(t, v_fb, 0.9e-3, 1.4e-3)
        ok_hi = val_at(t, v_ok, 1.3e-3)
        ok = (vn < -3.0) and (ok_hi > 3.0)
        return ok, f"Vneg={vn:.2f}V, Vfb={fb:.2f}V, NEG_OK={ok_hi:.1f}V"

    return build_and_run(
        5, SUITE_NAME, "inv_buck_boost_mon", "Inverting Buck-Boost Neg Rail Mon",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 006: Solar 18V PV panel P&O MPPT buck charger (dual ADC Vpv + Ipv)
# ---------------------------------------------------------------------------
def ex006_solar_pv_mppt() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = MPPT_ACT */
    adc1_init();

    int32_t duty = 8;
    int32_t dir = 1;
    uint32_t prev_p = 0U;
    uint32_t act = 0U;
    const uint32_t period = 16U;

    for (;;) {
        uint32_t vpv = adc1_read(0U);
        uint32_t ipv = adc1_read(1U);
        uint32_t p = vpv * ipv;
        if (p < prev_p) {
            dir = -dir;
        }
        prev_p = p;
        duty += dir;
        if (duty < 2) { duty = 2; dir = 1; }
        if (duty > 14) { duty = 14; dir = -1; }
        act ^= (1UL << 1);

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | act;
            delay_loops(2U);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex006: Solar 18V PV panel P&O MPPT buck charger (dual ADC)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_act] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_act] [v_pwm v_act] d2a
Rp0 v_pwm 0 100k
Rp1 v_act 0 100k

Vpv_oc v_oc 0 DC 18
Rpv_s v_oc v_pv 6
Cin v_pv 0 10u

.model sw_hi SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Shi v_pv v_sw v_pwm 0 sw_hi
Dfree 0 v_sw dschottky
L1 v_sw v_out 100u
Cout v_out 0 22u
Rload v_out 0 4

Rvp1 v_pv v_vp_s 50k
Rvp2 v_vp_s 0 10k
B_ipv v_ip_s 0 V=max(0, (18.0 - V(v_pv))/6.0)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vp_s] v_m0 jit_adc0
a_adc1 [v_ip_s] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 1.5m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pv) v(v_out) v(v_ip_s)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pv, v_out, v_ip = ys
        vpv = avg_in(t, v_pv, 1.0e-3, 1.5e-3)
        vo = avg_in(t, v_out, 1.0e-3, 1.5e-3)
        ipv = avg_in(t, v_ip, 1.0e-3, 1.5e-3)
        p_pv = vpv * ipv
        ok = (6.0 <= vpv <= 14.0) and (vo >= 4.0) and (p_pv >= 8.0)
        return ok, f"Vpv={vpv:.2f}V, Ipv={ipv:.2f}A, P={p_pv:.1f}W, Vout={vo:.2f}V"

    return build_and_run(
        6, SUITE_NAME, "solar_pv_mppt", "Solar 18V PV P&O MPPT Buck Charger",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 007: Li-Ion 4.2V CC/CV battery charger (CC -> CV mode transition)
# ---------------------------------------------------------------------------
def ex007_liion_cc_cv() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = CV_MODE */
    adc1_init();

    const int32_t v_target = 2606; /* 4.2V / 2 = 2.10V */
    const int32_t i_target = 1241; /* 1.0A * 1.0V/A = 1.0V */
    uint32_t cv_mode = 0U;
    int32_t duty = 10;
    const uint32_t period = 16U;

    for (;;) {
        int32_t vbat = (int32_t)adc1_read(0U);
        int32_t ichg = (int32_t)adc1_read(1U);
        if (vbat >= 2540) { /* >= 4.09V -> enter CV mode */
            cv_mode = 1U;
        }
        if (cv_mode) {
            if (vbat > v_target + 30) duty = 0;
            else if (vbat > v_target - 30) duty -= 2;
            else duty += 1;
            if (duty > 10) duty = 10;
        } else {
            int32_t err = i_target - ichg;
            if (err > 60) duty++;
            else if (err < -60) duty--;
            if (duty > 15) duty = 15;
        }
        if (duty < 0) duty = 0;

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | (cv_mode << 1);
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex007: Li-Ion 4.2V CC/CV battery charger
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_cv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_cv] [v_pwm v_cv] d2a
Rp0 v_pwm 0 100k
Rp1 v_cv 0 100k

Vin v_in 0 DC 5.5
.model sw_hi SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Shi v_in v_sw v_pwm 0 sw_hi
Dfree 0 v_sw dschottky
L1 v_sw v_f 47u
Cf v_f 0 4.7u IC=3.2
Rsense v_f v_bat 0.2
Cbat v_bat 0 150u IC=3.2
Rleak v_bat 0 1k

Rvb1 v_bat v_vb_s 10k
Rvb2 v_vb_s 0 10k
B_ichg v_is 0 V=max(0, min(3.3, (V(v_f) - V(v_bat)) / 0.2))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vb_s] v_m0 jit_adc0
a_adc1 [v_is] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 1.2m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_is) v(v_cv)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bat, v_is, v_cv = ys
        vb_start = val_at(t, v_bat, 50e-6)
        vb_end = avg_in(t, v_bat, 0.9e-3, 1.2e-3)
        cv_start = val_at(t, v_cv, 50e-6)
        cv_end = val_at(t, v_cv, 1.1e-3)
        ok = (vb_start < 3.5) and (cv_start < 0.5) and (vb_end >= 4.0) and (vb_end <= 4.6) and (cv_end > 3.0)
        return ok, f"Vbat={vb_start:.2f}V->{vb_end:.2f}V, CV={cv_start:.1f}V->{cv_end:.1f}V"

    return build_and_run(
        7, SUITE_NAME, "liion_cc_cv", "Li-Ion 4.2V CC/CV Battery Charger",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 008: Supercapacitor constant-current precharge & ready flag
# ---------------------------------------------------------------------------
def ex008_supercap_precharge() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = SC_READY */
    adc1_init();

    const int32_t v_ready = 2482; /* 4.0V / 2 = 2.0V */
    const int32_t i_target = 993; /* 0.8A */
    uint32_t ready = 0U;
    int32_t duty = 8;
    const uint32_t period = 16U;

    for (;;) {
        int32_t vsc = (int32_t)adc1_read(0U);
        int32_t ichg = (int32_t)adc1_read(1U);
        if (vsc >= v_ready) {
            ready = 1U;
        }
        int32_t err = ready ? (v_ready - vsc) : (i_target - ichg);
        if (err > 60) duty++;
        else if (err < -60) duty--;
        if (duty < 1) duty = 1;
        if (duty > 15) duty = 15;

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | (ready << 1);
            delay_loops(2U);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex008: Supercapacitor CC precharge & ready flag
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_rdy] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_rdy] [v_pwm v_rdy] d2a
Rp0 v_pwm 0 100k
Rp1 v_rdy 0 100k

Vin v_in 0 DC 5.5
.model sw_hi SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Shi v_in v_sw v_pwm 0 sw_hi
Dfree 0 v_sw dschottky
L1 v_sw v_f 33u
Rsense v_f v_sc 0.5
Csc v_sc 0 47u IC=0
Rleak v_sc 0 1k

Rvs1 v_sc v_vs_s 10k
Rvs2 v_vs_s 0 10k
B_ichg v_is 0 V=max(0, min(3.3, (V(v_f) - V(v_sc)) / 0.5))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vs_s] v_m0 jit_adc0
a_adc1 [v_is] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 1.2m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_sc) v(v_is) v(v_rdy)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_sc, v_is, v_rdy = ys
        vs_start = val_at(t, v_sc, 20e-6)
        vs_end = avg_in(t, v_sc, 0.9e-3, 1.2e-3)
        rdy_start = val_at(t, v_rdy, 20e-6)
        rdy_end = val_at(t, v_rdy, 1.1e-3)
        ok = (vs_start < 0.5) and (rdy_start < 0.5) and (vs_end >= 3.7) and (rdy_end > 3.0)
        return ok, f"Vsc={vs_start:.2f}V->{vs_end:.2f}V, RDY={rdy_start:.1f}V->{rdy_end:.1f}V"

    return build_and_run(
        8, SUITE_NAME, "supercap_precharge", "Supercapacitor CC Precharge & Ready",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 009: LDO soft-start ramp & Power-Good (PGOOD) sequencer
# ---------------------------------------------------------------------------
def ex009_ldo_soft_start_pg() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = LDO_EN, PA1 = PGOOD */
    adc1_init();

    GPIOA_ODR = 0U;
    delay_loops(40U);

    for (;;) {
        uint32_t vfb = adc1_read(0U); /* Vout / 2 => 2.97V is code 1843 */
        uint32_t pg = (vfb >= 1843U) ? (1UL << 1) : 0U;
        GPIOA_ODR = (1UL << 0) | pg;
        delay_loops(10U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex009: LDO soft-start ramp & Power-Good (PGOOD) sequencer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_pg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_pg] [v_en v_pg] d2a
R0 v_en 0 100k
R1 v_pg 0 100k

* Soft-start RC ramp fed by EN, driving clamped 3.3V LDO output
Rss v_en v_ss 10k
Css v_ss 0 15n IC=0
B_ldo v_out 0 V=min(3.3, V(v_ss) * 1.05)
Rload v_out 0 33

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.8m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_en) v(v_pg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_en, v_pg = ys
        vo_mid = val_at(t, v_out, 120e-6)
        pg_mid = val_at(t, v_pg, 120e-6)
        vo_end = val_at(t, v_out, 650e-6)
        pg_end = val_at(t, v_pg, 650e-6)
        ok = (vo_mid < 2.8) and (pg_mid < 0.5) and (vo_end >= 3.1) and (pg_end > 3.0)
        return ok, f"Ramp@120u={vo_mid:.2f}V(PG={pg_mid:.1f}V), End={vo_end:.2f}V(PG={pg_end:.1f}V)"

    return build_and_run(
        9, SUITE_NAME, "ldo_soft_start_pg", "LDO Soft-Start Ramp & PGOOD",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 010: Dual-rail (3.3V + 5V) power-on sequencer with fault abort
# ---------------------------------------------------------------------------
def ex010_dual_rail_seq() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=EN_3V3, PA1=EN_5V, PA2=FAULT */
    adc1_init();

    uint32_t state = 0U; /* 0: ramp 3V3, 1: ramp 5V, 2: run, 3: fault */
    for (;;) {
        uint32_t v3 = adc1_read(0U); /* 3.3V / 2 = 1.65V -> 2048 */
        uint32_t v5 = adc1_read(1U); /* 5.0V / 2 = 2.50V -> 3102 */

        if (state == 0U) {
            GPIOA_ODR = (1UL << 0);
            if (v3 >= 1750U) state = 1U;
        } else if (state == 1U) {
            GPIOA_ODR = (1UL << 0) | (1UL << 1);
            if (v5 >= 2600U) state = 2U;
        } else if (state == 2U) {
            if (v5 < 2000U || v3 < 1500U) {
                state = 3U;
                GPIOA_ODR = (1UL << 2);
            } else {
                GPIOA_ODR = (1UL << 0) | (1UL << 1);
            }
        } else {
            GPIOA_ODR = (1UL << 2);
        }
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex010: Dual-rail (3.3V + 5V) power-on sequencer with fault abort
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_e3 d_e5 d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_e3 d_e5 d_flt] [v_e3 v_e5 v_flt] d2a
R0 v_e3 0 100k
R1 v_e5 0 100k
R2 v_flt 0 100k

Rrc1 v_e3 v_rc1 4.7k
Crc1 v_rc1 0 15n IC=0
B_3v3 v_3v3 0 V=min(3.3, V(v_rc1) * 1.15)

Rrc2 v_e5 v_rc2 4.7k
Crc2 v_rc2 0 15n IC=0
Vinj v_inj 0 PWL(0 1.0  580u 1.0  590u 0.3  900u 0.3)
B_5v v_5v 0 V=min(5.0, V(v_rc2) * 1.75) * V(v_inj)

R31 v_3v3 v_fb3 10k
R32 v_fb3 0 10k
R51 v_5v v_fb5 10k
R52 v_fb5 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_fb3] v_m0 jit_adc0
a_adc1 [v_fb5] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 0.9m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_3v3) v(v_5v) v(v_e3) v(v_e5) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_3v3, v_5v, v_e3, v_e5, v_flt = ys
        e3_seq = val_at(t, v_e3, 80e-6)
        e5_seq = val_at(t, v_e5, 80e-6)
        v3_run = val_at(t, v_3v3, 480e-6)
        v5_run = val_at(t, v_5v, 480e-6)
        flt_run = val_at(t, v_flt, 480e-6)
        flt_end = val_at(t, v_flt, 800e-6)
        e3_end = val_at(t, v_e3, 800e-6)
        e5_end = val_at(t, v_e5, 800e-6)
        ok = (
            (e3_seq > 3.0) and (e5_seq < 0.5)
            and (v3_run > 2.9) and (v5_run > 4.4) and (flt_run < 0.5)
            and (flt_end > 3.0) and (e3_end < 0.5) and (e5_end < 0.5)
        )
        return ok, f"Seq(E3={e3_seq:.1f},E5={e5_seq:.1f}), Run=({v3_run:.1f}V,{v5_run:.1f}V), Abort(FLT={flt_end:.1f}V)"

    return build_and_run(
        10, SUITE_NAME, "dual_rail_seq", "Dual-Rail 3.3V+5V Sequencer + Abort",
        c_code, netlist, 5, verify,
    )


# ---------------------------------------------------------------------------
# 011: Active crowbar over-voltage protection (OVP > 14V trip)
# ---------------------------------------------------------------------------
def ex011_ovp_crowbar() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = CROWBAR, PA1 = OVP_FAULT */
    adc1_init();

    uint32_t latched = 0U;
    for (;;) {
        uint32_t vbus = adc1_read(0U); /* Vbus/6 => 14.0V is code 2896 */
        if (vbus > 2896U) {
            latched = 1U;
        }
        GPIOA_ODR = latched ? ((1UL << 0) | (1UL << 1)) : 0U;
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex011: Active crowbar OVP (>14V trip)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_crow d_ovp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_crow d_ovp] [v_crow v_ovp] d2a
R0 v_crow 0 100k
R1 v_ovp 0 100k

Vsrc v_src 0 PWL(0 12  240u 12  320u 15.5  600u 15.5)
Rfuse v_src v_bus 2
.model sw_crow SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Scrow v_bus 0 v_crow 0 sw_crow
Rload v_bus 0 100

Rfb1 v_bus v_fb 50k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.6m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bus) v(v_crow) v(v_ovp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bus, v_crow, v_ovp = ys
        vb_pre = val_at(t, v_bus, 150e-6)
        cr_pre = val_at(t, v_crow, 150e-6)
        vb_post = val_at(t, v_bus, 500e-6)
        cr_post = val_at(t, v_crow, 500e-6)
        ovp_post = val_at(t, v_ovp, 500e-6)
        ok = (vb_pre > 11.0) and (cr_pre < 0.2) and (vb_post < 2.0) and (cr_post > 3.0) and (ovp_post > 3.0)
        return ok, f"Pre={vb_pre:.1f}V(Crow={cr_pre:.1f}V), Post={vb_post:.2f}V(OVP={ovp_post:.1f}V)"

    return build_and_run(
        11, SUITE_NAME, "ovp_crowbar", "Active Crowbar OVP (>14V Trip)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 012: Under-voltage lockout (UVLO) with hysteresis
# ---------------------------------------------------------------------------
def ex012_uvlo_hysteresis() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = LOAD_EN, PA1 = UVLO_FLT */
    adc1_init();

    /* V_in / 6 => 9.0V trip OFF (1861), 10.5V recover ON (2172) */
    uint32_t enabled = 1U;
    for (;;) {
        uint32_t vin = adc1_read(0U);
        if (enabled && vin < 1861U) {
            enabled = 0U;
        } else if (!enabled && vin > 2172U) {
            enabled = 1U;
        }
        GPIOA_ODR = enabled ? 1UL : (1UL << 1);
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex012: UVLO with hysteresis (trip < 9V, recover > 10.5V)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_uv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_en d_uv] [v_en v_uv] d2a
R0 v_en 0 100k
R1 v_uv 0 100k

* 12V -> 8.0V (trip) -> 9.5V (stay off in hyst band) -> 11.5V (recover)
Vin v_in 0 PWL(0 12  140u 12  160u 8.0  340u 8.0  360u 9.5  540u 9.5  560u 11.5  800u 11.5)
.model sw_ld SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sload v_in v_out v_en 0 sw_ld
Rload v_out 0 20

Rfb1 v_in v_fb 50k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_en) v(v_out)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_in, v_en, v_out = ys
        en_12 = val_at(t, v_en, 100e-6)
        en_8 = val_at(t, v_en, 260e-6)
        en_95 = val_at(t, v_en, 460e-6)
        en_115 = val_at(t, v_en, 700e-6)
        ok = (en_12 > 3.0) and (en_8 < 0.2) and (en_95 < 0.2) and (en_115 > 3.0)
        return ok, f"12V={en_12:.1f}V, 8V={en_8:.1f}V, 9.5V(Hyst)={en_95:.1f}V, 11.5V={en_115:.1f}V"

    return build_and_run(
        12, SUITE_NAME, "uvlo_hysteresis", "UVLO with Hysteresis (9V/10.5V)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 013: Hot-swap inrush current limiter (eFuse) with overcurrent latch
# ---------------------------------------------------------------------------
def ex013_hotswap_efuse() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = EFUSE_EN, PA1 = OC_LATCH */
    adc1_init();

    uint32_t tripped = 0U;
    for (;;) {
        uint32_t isense = adc1_read(0U); /* 0.5V/A => 3.0A is 1.5V (code 1861) */
        if (isense >= 1861U) {
            tripped = 1U;
        }
        GPIOA_ODR = tripped ? (1UL << 1) : (1UL << 0);
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex013: Hot-swap eFuse with overcurrent latch
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_oc] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_en d_oc] [v_en v_oc] d2a
R0 v_en 0 100k
R1 v_oc 0 100k

Vin v_in 0 DC 12
Rsense v_in v_mid 0.1
.model sw_ef SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sef v_mid v_out v_en 0 sw_ef
Rload v_out 0 12

* Inject short-circuit fault at t=420us
Vinj v_inj 0 PWL(0 0  419u 0  420u 3.3  800u 3.3)
.model sw_flt SW(Ron=1.0 Roff=1Meg Vt=1.5 Vh=0.2)
Sflt v_out 0 v_inj 0 sw_flt

B_is v_is 0 V=max(0, min(3.3, abs(V(v_in, v_mid)) / 0.1 * 0.5))
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_en) v(v_oc)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_en, v_oc = ys
        vo_pre = val_at(t, v_out, 250e-6)
        en_pre = val_at(t, v_en, 250e-6)
        vo_post = val_at(t, v_out, 650e-6)
        en_post = val_at(t, v_en, 650e-6)
        oc_post = val_at(t, v_oc, 650e-6)
        ok = (vo_pre > 10.0) and (en_pre > 3.0) and (vo_post < 0.5) and (en_post < 0.2) and (oc_post > 3.0)
        return ok, f"Pre={vo_pre:.1f}V(EN={en_pre:.1f}V), Post={vo_post:.2f}V(OC={oc_post:.1f}V)"

    return build_and_run(
        13, SUITE_NAME, "hotswap_efuse", "Hot-Swap eFuse Overcurrent Latch",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 014: UPS mains-failover + hardware BOR reset & clean reboot (vioarm_vdd)
# ---------------------------------------------------------------------------
def ex014_ups_bor_recovery() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = SYS_ALIVE, PA1 = MAINS_LOSS */
    adc1_init();

    for (;;) {
        uint32_t mains = adc1_read(0U);
        uint32_t loss = (mains < 2234U) ? 1U : 0U; /* < 1.80V */
        GPIOA_ODR = (1UL << 0) | (loss << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex014: UPS mains-failover & hardware BOR recovery (vioarm_vdd)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_alive d_loss] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alive d_loss] [v_alive v_loss] d2a
R0 v_alive 0 100k
R1 v_loss 0 100k

Vmains v_mains 0 PWL(0 2.5  115u 2.5  125u 1.0  420u 1.0  430u 2.5  600u 2.5)
Vvdd   v_vdd   0 PWL(0 3.3  210u 3.3  230u 1.2  340u 1.2  360u 3.3  600u 3.3)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_mains] v_m0 jit_adc0
a_vdd  [v_vdd]   v_vm jit_vdd
Rm0 v_m0 0 1Meg
Rmv v_vm 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vdd) v(v_alive) v(v_loss)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_vdd, v_alive, v_loss = ys
        a_pre = val_at(t, v_alive, 80e-6)
        l_warn = val_at(t, v_loss, 170e-6)
        a_bor = val_at(t, v_alive, 290e-6)
        a_rec = val_at(t, v_alive, 520e-6)
        l_rec = val_at(t, v_loss, 520e-6)
        ok = (a_pre > 3.0) and (l_warn > 3.0) and (a_bor < 0.2) and (a_rec > 3.0) and (l_rec < 0.2)
        return ok, f"Norm={a_pre:.1f}V, Warn={l_warn:.1f}V, BOR={a_bor:.1f}V, Reboot={a_rec:.1f}V"

    return build_and_run(
        14, SUITE_NAME, "ups_bor_recovery", "UPS Failover + Hardware BOR Reboot",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 015: Flyback auxiliary bias voltage regulator (isolated divider feedback)
# ---------------------------------------------------------------------------
def ex015_flyback_aux_bias() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PRI_PWM, PA1 = BIAS_OK */
    adc1_init();

    const int32_t target = 3102; /* 5.0V / 2 = 2.5V -> 3102 */
    int32_t integ = 500;
    int32_t duty = 5;
    const uint32_t period = 16U;

    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = target - fb;
        integ += err / 16;
        if (integ < 100) integ = 100;
        if (integ > 1200) integ = 1200;
        duty = (integ + err / 4) / 100;
        if (duty < 1) duty = 1;
        if (duty > 12) duty = 12;
        uint32_t ok = (fb >= 2650 && fb <= 3550) ? (1UL << 1) : 0U;

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | ok;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex015: Flyback auxiliary bias regulator (isolated divider feedback)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

* Behavioral isolated flyback secondary (Vin=24V, N=0.5 => 12Vpk pulses)
B_sec v_sec 0 V=12.0 * (V(v_pwm) / 3.3)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Dsec v_sec v_d dschottky
Dfree 0 v_d dschottky
Lsec v_d v_out 47u
Cout v_out 0 22u IC=0
Rload v_out 0 20

* Isolated feedback divider (opto-coupler modeled ratio 1:2)
Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.2m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.8e-3, 1.2e-3)
        rip = ptp_in(t, v_out, 0.8e-3, 1.2e-3)
        ok_hi = val_at(t, v_ok, 1.1e-3)
        ok = (4.2 <= vo <= 5.8) and (ok_hi > 3.0)
        return ok, f"Vaux={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        15, SUITE_NAME, "flyback_aux_bias", "Flyback Aux Bias Voltage Regulator",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 016: Dual-phase interleaved buck PWM controller (180-deg PA0/PA1)
# ---------------------------------------------------------------------------
def ex016_dual_phase_buck() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PH_A, PA1 = PH_B (180 deg) */
    adc1_init();

    const int32_t target = 3102; /* 5.0V / 2 = 2.5V -> 3102 */
    int32_t integ = 500;
    int32_t duty = 7;
    const uint32_t period = 16U;

    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = target - fb;
        integ += err / 64;
        if (integ < 100) integ = 100;
        if (integ > 1400) integ = 1400;
        duty = (integ + err / 16) / 100;
        if (duty < 1) duty = 1;
        if (duty > 15) duty = 15;

        for (uint32_t t = 0U; t < period; t++) {
            uint32_t pha = (t < (uint32_t)duty) ? 1UL : 0U;
            uint32_t phb = (((t + (period >> 1)) & (period - 1U)) < (uint32_t)duty) ? (1UL << 1) : 0U;
            GPIOA_ODR = pha | phb;
            delay_loops(2U);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex016: Dual-phase interleaved buck PWM controller (180-deg)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pha d_phb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pha d_phb] [v_pha v_phb] d2a
Rp0 v_pha 0 100k
Rp1 v_phb 0 100k

Vin v_in 0 DC 12
.model sw_hi SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)

ShiA v_in v_swA v_pha 0 sw_hi
DfreeA 0 v_swA dschottky
LA v_swA v_out 68u

ShiB v_in v_swB v_phb 0 sw_hi
DfreeB 0 v_swB dschottky
LB v_swB v_out 68u

Cout v_out 0 33u IC=0
Rload v_out 0 5

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.2m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pha) v(v_phb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pha, v_phb = ys
        vo = avg_in(t, v_out, 0.8e-3, 1.2e-3)
        rip = ptp_in(t, v_out, 0.8e-3, 1.2e-3)
        pa = ptp_in(t, v_pha, 0.8e-3, 1.2e-3)
        pb = ptp_in(t, v_phb, 0.8e-3, 1.2e-3)
        ok = (4.2 <= vo <= 5.8) and (pa > 2.5) and (pb > 2.5)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, PhA/B={pa:.1f}/{pb:.1f}V"

    return build_and_run(
        16, SUITE_NAME, "dual_phase_buck", "Dual-Phase Interleaved Buck (180deg)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 017: Programmable bench power supply (DAC Vref -> closed-loop buck -> ADC)
# ---------------------------------------------------------------------------
def ex017_prog_bench_psu() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 = PWM, PA1 = STEP2_FLAG */
    adc1_init();
    dac_init_dual();

    /* Only write DAC_DHR12R1 when the setpoint changes (Rule 4) */
    uint32_t vref_code = 2048U; /* 1.65V -> Vout target = 3.30V */
    DAC_DHR12R1 = vref_code;

    int32_t integ = 400;
    int32_t duty = 5;
    uint32_t step2 = 0U;
    uint32_t iter = 0U;
    const uint32_t period = 16U;

    for (;;) {
        iter++;
        if (!step2 && iter == 25U) {
            step2 = 1U;
            vref_code = 3102U; /* 2.50V -> Vout target = 5.00V */
            DAC_DHR12R1 = vref_code;
        }
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = (int32_t)vref_code - fb;
        integ += err / 16;
        if (integ < 100) integ = 100;
        if (integ > 1400) integ = 1400;
        duty = (integ + err / 4) / 100;
        if (duty < 1) duty = 1;
        if (duty > 15) duty = 15;

        for (uint32_t t = 0U; t < period; t++) {
            GPIOA_ODR = ((t < (uint32_t)duty) ? 1UL : 0U) | (step2 << 1);
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex017: Programmable bench PSU (vioarm_dac0 Vref -> buck -> vioarm_adc0)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_s2] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_s2] [v_pwm v_s2] d2a
Rp0 v_pwm 0 100k
Rp1 v_s2 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0
Rdac v_dac0 0 100k

Vin v_in 0 DC 12
.model sw_hi SW(Ron=0.08 Roff=1Meg Vt=1.5 Vh=0.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Shi v_in v_sw v_pwm 0 sw_hi
Dfree 0 v_sw dschottky
L1 v_sw v_out 47u
Cout v_out 0 22u IC=0
Rload v_out 0 10

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.6m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_out) v(v_s2)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_dac0, v_out, v_s2 = ys
        d1 = val_at(t, v_dac0, 300e-6)
        d2 = val_at(t, v_dac0, 1400e-6)
        v1 = avg_in(t, v_out, 300e-6, 500e-6)
        v2 = avg_in(t, v_out, 1250e-6, 1550e-6)
        ok = (1.3 <= d1 <= 2.0) and (2.2 <= d2 <= 2.9) and (2.5 <= v1 <= 4.1) and (4.2 <= v2 <= 5.8) and (v2 > v1 + 1.0)
        return ok, f"DAC={d1:.2f}->{d2:.2f}V, Vout={v1:.2f}->{v2:.2f}V"

    return build_and_run(
        17, SUITE_NAME, "prog_bench_psu", "Programmable Bench PSU (DAC->Buck)",
        c_code, netlist, 3, verify,
    )


RUNNERS = [
    ex001_buck_12v_5v,
    ex002_buck_24v_3v3,
    ex003_boost_5v_12v,
    ex004_boost_3v3_9v,
    ex005_inv_buck_boost_mon,
    ex006_solar_pv_mppt,
    ex007_liion_cc_cv,
    ex008_supercap_precharge,
    ex009_ldo_soft_start_pg,
    ex010_dual_rail_seq,
    ex011_ovp_crowbar,
    ex012_uvlo_hysteresis,
    ex013_hotswap_efuse,
    ex014_ups_bor_recovery,
    ex015_flyback_aux_bias,
    ex016_dual_phase_buck,
    ex017_prog_bench_psu,
]

if __name__ == "__main__":
    res = run_suite(SUITE_NAME, RUNNERS)
    sys.exit(0 if all(r.passed for r in res) else 1)
