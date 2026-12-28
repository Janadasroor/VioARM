#!/usr/bin/env python3
"""Suite 3 (Examples 035-051): Sensors, Thermal Control & Industrial Instrumentation.

17 CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE co-simulation examples.
"""
from __future__ import annotations

import sys
from pathlib import Path

from common_harness import ExampleResult, avg_in, build_and_run, run_suite, val_at

SUITE = "suite_03_sensors_thermal"


# ---------------------------------------------------------------------------
# 035: NTC thermistor hysteretic cooling fan controller + over-temp LED
# ---------------------------------------------------------------------------
def ex035_ntc_fan_hyst() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = FAN, PA1 = OVERTEMP LED */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t fan_on = 0U;
    for (;;) {
        uint32_t code = adc1_read(0U);
        if (!fan_on && code > 2234U) {        /* > 1.80 V */
            fan_on = 1U;
        } else if (fan_on && code < 1613U) {  /* < 1.30 V */
            fan_on = 0U;
        }
        uint32_t ot = (code > 3040U) ? 1U : 0U; /* > 2.45 V */
        GPIOA_ODR = (fan_on << 0) | (ot << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex035: NTC Thermistor Hysteretic Cooling Fan + Over-Temp LED
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_fan d_ot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_fan d_ot] [v_fan_g v_ot] d2a
Rgf v_fan_g 0 100k
Rot v_ot 0 100k

* NTC high-side divider voltage: 25C (0.8V) -> 75C (2.8V) -> 25C (0.8V)
Vntc v_ntc 0 PWL(0 0.8  100u 0.8  450u 2.8  550u 2.8  900u 0.8  1m 0.8)
Rfilt v_ntc v_ntc_f 100
Cfilt v_ntc_f 0 10n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc_f] v_ntc_m jit_adc0
Rm0 v_ntc_m 0 1Meg

* Low-side NMOS fan driver (12 V fan coil + flyback diode)
V12 v_12 0 DC 12
Lfan v_12 v_fn 200u
Rfan v_fn v_fd 12
Dfly v_fd v_12 dmod
.model dmod D(Is=1e-9 N=1.5)
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)
Sfan v_fd 0 v_fan_g 0 sw_nmos

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ntc_f) v(v_fan_g) v(v_ot)
quit
.endc
.end
"""

    def verify(t, ys):
        v_ntc, v_fan, v_ot = ys
        c_fan = val_at(t, v_fan, 80e-6)
        h_fan = val_at(t, v_fan, 500e-6)
        h_ot = val_at(t, v_ot, 500e-6)
        hys_fan = val_at(t, v_fan, 720e-6)
        end_fan = val_at(t, v_fan, 960e-6)
        ok = (c_fan < 0.2) and (h_fan > 3.0) and (h_ot > 3.0) and (hys_fan > 3.0) and (end_fan < 0.2)
        return ok, f"Cool={c_fan:.1f}V Hot={h_fan:.1f}V/OT={h_ot:.1f}V HystHold={hys_fan:.1f}V End={end_fan:.1f}V"

    return build_and_run(35, SUITE, "ntc_fan_hyst", "NTC Fan Hysteretic + Over-Temp", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 036: Closed-loop PI thermal heater with dynamic vioarm_dac0 setpoint step
# ---------------------------------------------------------------------------
def ex036_pi_thermal_heater() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = PWM heater, PA1 = SP_HIGH */
    dac_init_dual();
    adc1_init();

    int32_t integ = 20 << 8;
    int32_t last_sp = -1;
    uint32_t frame = 0U;

    for (;;) {
        uint32_t hi = (frame >= 20U) ? 1U : 0U;
        int32_t sp = hi ? 2606 : 1365; /* 2.10 V vs 1.10 V */
        if (sp != last_sp) {
            DAC_DHR12R1 = (uint32_t)sp;
            last_sp = sp;
        }

        int32_t meas = (int32_t)adc1_read(0U);
        int32_t err = sp - meas;

        integ += (err << 1);
        if (integ < 0) integ = 0;
        if (integ > (64 << 8)) integ = (64 << 8);

        int32_t duty = (err >> 4) + (integ >> 8);
        if (duty < 0) duty = 0;
        if (duty > 64) duty = 64;

        for (int32_t s = 0; s < 64; s++) {
            uint32_t pwm = (s < duty) ? 1U : 0U;
            GPIOA_ODR = pwm | (hi << 1);
            __asm__ volatile("nop");
        }
        frame++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex036: Closed-Loop PI Thermal Heater with Dynamic Setpoint Step
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_hi] [v_pwm v_hi] d2a
Rhi v_hi 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

* 2-stage RC thermal plant
Rth1 v_pwm v_t1 2k
Cth1 v_t1 0 10n
Rth2 v_t1 v_temp 4k
Cth2 v_temp 0 10n
Ramb v_temp 0 47k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_tm jit_adc0
Rm0 v_tm 0 1Meg

.tran 2u 3.5m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sp) v(v_temp) v(v_hi)
quit
.endc
.end
"""

    def verify(t, ys):
        v_sp, v_temp, _v_hi = ys
        sp1 = avg_in(t, v_sp, 0.8e-3, 1.1e-3)
        y1 = avg_in(t, v_temp, 0.8e-3, 1.1e-3)
        sp2 = avg_in(t, v_sp, 2.8e-3, 3.4e-3)
        y2 = avg_in(t, v_temp, 2.8e-3, 3.4e-3)
        ok = (abs(y1 - sp1) < 0.12) and (abs(y2 - sp2) < 0.12) and (sp2 > sp1 + 0.8)
        return ok, f"SP1={sp1:.2f}V->Y1={y1:.2f}V SP2={sp2:.2f}V->Y2={y2:.2f}V"

    return build_and_run(36, SUITE, "pi_thermal_heater", "PI Thermal Heater + DAC0 Step", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 037: RTD PT100 Wheatstone bridge differential temperature monitor
# ---------------------------------------------------------------------------
def ex037_rtd_pt100_bridge() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = WARM, PA1 = HOT */
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t code = adc1_read(0U);
        uint32_t warm = (code > 1117U) ? 1U : 0U; /* > 0.90 V */
        uint32_t hot  = (code > 2110U) ? 1U : 0U; /* > 1.70 V */
        GPIOA_ODR = (warm << 0) | (hot << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex037: RTD PT100 Wheatstone Bridge Differential Temperature Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_warm d_hot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_warm d_hot] [v_warm v_hot] d2a
R1o v_warm 0 100k
R2o v_hot 0 100k

* Wheatstone bridge excited at 3.3V: PT100 = 100 + 0.385 * T(degC)
Vexc v_exc 0 DC 3.3
R1 v_exc v_a 1k
R2 v_a 0 100
R3 v_exc v_b 1k
Vtemp v_tc 0 PWL(0 0  150u 0  450u 100  550u 100  850u 200  1m 200)
B_rtd v_b 0 I=V(v_b)/(100.0 + 0.385 * V(v_tc))

* Instrumentation diff-amp gain = 12 clamped to 0..3.25V
B_amp v_amp 0 V=max(0, min(3.25, 12.0 * (V(v_b) - V(v_a))))
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_amp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_amp) v(v_warm) v(v_hot)
quit
.endc
.end
"""

    def verify(t, ys):
        v_amp, v_warm, v_hot = ys
        a0 = val_at(t, v_amp, 100e-6)
        w0, h0 = val_at(t, v_warm, 100e-6), val_at(t, v_hot, 100e-6)
        w1, h1 = val_at(t, v_warm, 500e-6), val_at(t, v_hot, 500e-6)
        w2, h2 = val_at(t, v_warm, 920e-6), val_at(t, v_hot, 920e-6)
        ok = (w0 < 0.2 and h0 < 0.2) and (w1 > 3.0 and h1 < 0.2) and (w2 > 3.0 and h2 > 3.0)
        return ok, f"0C({a0:.2f}V):W={w0:.1f}/H={h0:.1f} 100C:W={w1:.1f}/H={h1:.1f} 200C:W={w2:.1f}/H={h2:.1f}"

    return build_and_run(37, SUITE, "rtd_pt100_bridge", "RTD PT100 Wheatstone Bridge", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 038: Thermocouple amp + cold-junction compensation (vioarm_adc0 + adc1)
# ---------------------------------------------------------------------------
def ex038_thermocouple_cjc() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = ALARM, PA1 = CJC_HIGH */
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t tc = adc1_read(0U);
        uint32_t cj = adc1_read(1U);
        uint32_t total = tc + cj;
        uint32_t alarm = (total > 2110U) ? 1U : 0U; /* > 1.70 V equiv */
        uint32_t cj_hi = (cj > 558U) ? 1U : 0U;     /* > 0.45 V */
        GPIOA_ODR = (alarm << 0) | (cj_hi << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex038: Thermocouple Amp + Cold-Junction Compensation (ADC0 + ADC1)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_alm d_cjh] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alm d_cjh] [v_alm v_cjh] d2a
R1o v_alm 0 100k
R2o v_cjh 0 100k

* Constant TC delta = 1.25V (125C above CJ). CJ rises from 0.25V (25C) to 0.60V (60C).
Vtc v_tc 0 DC 1.25
Vcj v_cj 0 PWL(0 0.25  250u 0.25  350u 0.60  800u 0.60)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_tc] v_m0 jit_adc0
a_adc1 [v_cj] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cj) v(v_alm) v(v_cjh)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_cj, v_alm, v_cjh = ys
        a_pre, c_pre = val_at(t, v_alm, 150e-6), val_at(t, v_cjh, 150e-6)
        a_post, c_post = val_at(t, v_alm, 650e-6), val_at(t, v_cjh, 650e-6)
        ok = (a_pre < 0.2 and c_pre < 0.2) and (a_post > 3.0 and c_post > 3.0)
        return ok, f"CJ=0.25V:Alm={a_pre:.1f}V CJ=0.60V:Alm={a_post:.1f}V/CJH={c_post:.1f}V"

    return build_and_run(38, SUITE, "thermocouple_cjc", "Thermocouple + CJC (ADC0+ADC1)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 039: 3-channel industrial sensor window comparator
# ---------------------------------------------------------------------------
def ex039_3ch_window_comp() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0=OK, PA1=FAULT, PA2=BUZZ */
    adc1_init();

    for (;;) {
        uint32_t bus  = adc1_read(0U);
        uint32_t loop = adc1_read(1U);
        uint32_t temp = adc1_read(2U);

        uint32_t ok0 = (bus >= 2110U && bus <= 2854U) ? 1U : 0U;
        uint32_t ok1 = (loop >= 745U && loop <= 3723U) ? 1U : 0U;
        uint32_t ok2 = (temp < 2730U) ? 1U : 0U;

        uint32_t all_ok = ok0 & ok1 & ok2;
        uint32_t flt = all_ok ^ 1U;
        GPIOA_ODR = (all_ok << 0) | (flt << 1) | (flt << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex039: 3-Channel Industrial Sensor Window Comparator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_ok d_flt d_buz] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok d_flt d_buz] [v_ok v_flt v_buz] d2a
R1o v_ok 0 100k
R2o v_flt 0 100k
R3o v_buz 0 100k

* 24V bus divider (10k/910 -> ~2.0V nominal)
V24 v_24 0 DC 24
Rtop v_24 v_ch0 11k
Rbot v_ch0 0 1k

* 4-20mA loop across 150 Ohm (12mA = 1.8V)
Iloop 0 v_ch1 DC 12m
Rloop v_ch1 0 150

* Temp channel ramps from 1.2V (OK) to 2.7V (FAULT)
Vtemp v_ch2 0 PWL(0 1.2  200u 1.2  300u 2.7  600u 2.7)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_ch0] v_m0 jit_adc0
a_adc1 [v_ch1] v_m1 jit_adc1
a_adc2 [v_ch2] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ch2) v(v_ok) v(v_flt)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_t, v_ok, v_flt = ys
        ok0, flt0 = val_at(t, v_ok, 120e-6), val_at(t, v_flt, 120e-6)
        ok1, flt1 = val_at(t, v_ok, 500e-6), val_at(t, v_flt, 500e-6)
        ok = (ok0 > 3.0 and flt0 < 0.2) and (ok1 < 0.2 and flt1 > 3.0)
        return ok, f"Pre:OK={ok0:.1f}/FLT={flt0:.1f} Post:OK={ok1:.1f}/FLT={flt1:.1f}"

    return build_and_run(39, SUITE, "3ch_window_comp", "3-Ch Industrial Window Comparator", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 040: 4-20mA current loop receiver with open-wire (<3.5mA) & short (>21mA)
# ---------------------------------------------------------------------------
def ex040_4_20ma_loop() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0=OPEN, PA1=SHORT, PA2=OK */
    adc1_init();

    for (;;) {
        /* 120 Ohm sense: 3.5mA=0.42V (521), 21mA=2.52V (3127) */
        uint32_t code = adc1_read(0U);
        uint32_t open_f  = (code < 521U)  ? 1U : 0U;
        uint32_t short_f = (code > 3127U) ? 1U : 0U;
        uint32_t ok_f    = (!open_f && !short_f) ? 1U : 0U;
        GPIOA_ODR = (open_f << 0) | (short_f << 1) | (ok_f << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex040: 4-20mA Current Loop Receiver (Open-Wire & Short Fault)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_opn d_sht d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_opn d_sht d_ok] [v_opn v_sht v_ok] d2a
R1o v_opn 0 100k
R2o v_sht 0 100k
R3o v_ok 0 100k

* Current loop: 2mA (open) -> 12mA (normal) -> 24mA (short)
Iloop 0 v_loop PWL(0 2m  200u 2m  220u 12m  500u 12m  520u 24m  800u 24m)
Rsense v_loop 0 120
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_loop] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_loop) v(v_opn) v(v_sht) v(v_ok)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_l, v_opn, v_sht, v_ok = ys
        o1, s1, k1 = val_at(t, v_opn, 120e-6), val_at(t, v_sht, 120e-6), val_at(t, v_ok, 120e-6)
        o2, s2, k2 = val_at(t, v_opn, 400e-6), val_at(t, v_sht, 400e-6), val_at(t, v_ok, 400e-6)
        o3, s3, k3 = val_at(t, v_opn, 700e-6), val_at(t, v_sht, 700e-6), val_at(t, v_ok, 700e-6)
        ok = (
            (o1 > 3.0 and s1 < 0.2 and k1 < 0.2)
            and (o2 < 0.2 and s2 < 0.2 and k2 > 3.0)
            and (o3 < 0.2 and s3 > 3.0 and k3 < 0.2)
        )
        return ok, f"2mA:OPN={o1:.1f} 12mA:OK={k2:.1f} 24mA:SHT={s3:.1f}"

    return build_and_run(40, SUITE, "4_20ma_loop", "4-20mA Loop Open/Short Fault", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 041: Strain-gauge load cell tare & overload threshold detector
# ---------------------------------------------------------------------------
def ex041_load_cell_tare() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = TARE input (floating=0x4), PA1 = LOAD, PA2 = OVERLOAD */
    GPIOA_CRL = 0x00000224UL;
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t tare = 0U;
    for (;;) {
        uint32_t code = adc1_read(0U);
        if (GPIOA_IDR & (1UL << 0)) {
            tare = code;
        }
        uint32_t net = (code > tare) ? (code - tare) : 0U;
        uint32_t load = (net > 400U)  ? 1U : 0U;  /* > 0.32 V net */
        uint32_t ovld = (net > 1800U) ? 1U : 0U;  /* > 1.45 V net */
        GPIOA_ODR = (load << 1) | (ovld << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex041: Strain-Gauge Load Cell Tare & Overload Detector
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vtare v_tare 0 PWL(0 0  40u 0  50u 3.3  120u 3.3  130u 0  900u 0)
a_in [v_tare] [d_tare] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_tare] [d_load d_ovld] null mcu
a_out [d_load d_ovld] [v_load v_ovld] d2a
R1o v_load 0 100k
R2o v_ovld 0 100k

* Load cell bridge amp output: 0.6V tare offset -> 1.5V load -> 2.5V overload
Vlc v_lc 0 PWL(0 0.6  250u 0.6  300u 1.5  550u 1.5  600u 2.5  900u 2.5)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lc) v(v_load) v(v_ovld)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_lc, v_load, v_ovld = ys
        l0, o0 = val_at(t, v_load, 200e-6), val_at(t, v_ovld, 200e-6)
        l1, o1 = val_at(t, v_load, 450e-6), val_at(t, v_ovld, 450e-6)
        l2, o2 = val_at(t, v_load, 750e-6), val_at(t, v_ovld, 750e-6)
        ok = (l0 < 0.2 and o0 < 0.2) and (l1 > 3.0 and o1 < 0.2) and (l2 > 3.0 and o2 > 3.0)
        return ok, f"Tare:L={l0:.1f}/O={o0:.1f} Load:L={l1:.1f}/O={o1:.1f} Ovld:L={l2:.1f}/O={o2:.1f}"

    return build_and_run(41, SUITE, "load_cell_tare", "Strain-Gauge Load Cell Tare/Ovld", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 042: Photodiode / LDR ambient light auto-dimming streetlamp controller
# ---------------------------------------------------------------------------
def ex042_ldr_streetlamp() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = LAMP_ON, PA1 = LAMP_FULL */
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t code = adc1_read(0U);
        uint32_t on   = (code < 2482U) ? 1U : 0U; /* < 2.00 V (twilight/dark) */
        uint32_t full = (code < 1241U) ? 1U : 0U; /* < 1.00 V (dark) */
        GPIOA_ODR = (on << 0) | (full << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex042: LDR Ambient Light Auto-Dimming Streetlamp Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_on d_full] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_on d_full] [v_on v_full] d2a
R1o v_on 0 100k
R2o v_full 0 100k

* Ambient light divider: bright (2.6V) -> twilight (1.5V) -> dark (0.5V)
Vlux v_lux 0 PWL(0 2.6  200u 2.6  250u 1.5  500u 1.5  550u 0.5  800u 0.5)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lux] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lux) v(v_on) v(v_full)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_lux, v_on, v_full = ys
        on0, f0 = val_at(t, v_on, 120e-6), val_at(t, v_full, 120e-6)
        on1, f1 = val_at(t, v_on, 400e-6), val_at(t, v_full, 400e-6)
        on2, f2 = val_at(t, v_on, 700e-6), val_at(t, v_full, 700e-6)
        ok = (on0 < 0.2 and f0 < 0.2) and (on1 > 3.0 and f1 < 0.2) and (on2 > 3.0 and f2 > 3.0)
        return ok, f"Day:ON={on0:.1f}/F={f0:.1f} Dim:ON={on1:.1f}/F={f1:.1f} Night:ON={on2:.1f}/F={f2:.1f}"

    return build_and_run(42, SUITE, "ldr_streetlamp", "LDR Auto-Dimming Streetlamp", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 043: PIR motion sensor comparator + retriggerable occupancy timer
# ---------------------------------------------------------------------------
def ex043_pir_occupancy() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = OCCUPIED, PA1 = MOTION_RAW */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t timer = 0U;
    for (;;) {
        uint32_t code = adc1_read(0U);
        uint32_t mot = (code > 2606U) ? 1U : 0U; /* > 2.10 V */
        if (mot) {
            timer = 200U;
        } else if (timer > 0U) {
            timer--;
        }
        uint32_t occ = (timer > 0U) ? 1U : 0U;
        GPIOA_ODR = (occ << 0) | (mot << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex043: PIR Motion Sensor Comparator + Retriggerable Occupancy Timer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_occ d_mot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_occ d_mot] [v_occ v_mot] d2a
R1o v_occ 0 100k
R2o v_mot 0 100k

* PIR signal: baseline 1.65V, motion pulse 100..160u, then quiet to 1.2m
Vpir v_pir 0 PWL(0 1.65  95u 1.65  100u 2.7  160u 2.7  165u 1.65  1.2m 1.65)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pir] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pir) v(v_occ) v(v_mot)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_pir, v_occ, v_mot = ys
        o_pre = val_at(t, v_occ, 50e-6)
        m_hi = val_at(t, v_mot, 130e-6)
        o_hold = val_at(t, v_occ, 220e-6)
        o_end = val_at(t, v_occ, 1.15e-3)
        ok = (o_pre < 0.2) and (m_hi > 3.0) and (o_hold > 3.0) and (o_end < 0.2)
        return ok, f"Pre={o_pre:.1f}V Mot={m_hi:.1f}V Hold={o_hold:.1f}V Expired={o_end:.1f}V"

    return build_and_run(43, SUITE, "pir_occupancy", "PIR Motion + Retriggerable Timer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 044: Hall-effect magnetic pulse detector & speed-ok flag
# ---------------------------------------------------------------------------
def ex044_hall_speed_ok() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = PULSE_OUT, PA1 = SPEED_OK */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t hi = 0U;
    uint32_t count = 0U;
    for (;;) {
        uint32_t code = adc1_read(0U);
        if (!hi && code > 2482U) {        /* > 2.0 V */
            hi = 1U;
            count++;
        } else if (hi && code < 1241U) {  /* < 1.0 V */
            hi = 0U;
        }
        uint32_t spd_ok = (count >= 3U) ? 1U : 0U;
        GPIOA_ODR = (hi << 0) | (spd_ok << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex044: Hall-Effect Magnetic Pulse Detector & Speed-OK Flag
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pls d_spd] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pls d_spd] [v_pls v_spd] d2a
R1o v_pls 0 100k
R2o v_spd 0 100k

* Hall sensor pulses: 0.3V low, 2.9V high, 4 pulses over 800u
Vhall v_hall 0 PULSE(0.3 2.9 100u 5u 5u 60u 160u)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_hall] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_hall) v(v_pls) v(v_spd)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_hall, v_pls, v_spd = ys
        spd_early = val_at(t, v_spd, 140e-6)
        pls_hi = val_at(t, v_pls, 130e-6)
        spd_late = val_at(t, v_spd, 650e-6)
        ok = (spd_early < 0.2) and (pls_hi > 3.0) and (spd_late > 3.0)
        return ok, f"Pulse1:SPD={spd_early:.1f}V/PLS={pls_hi:.1f}V After3+:SPD={spd_late:.1f}V"

    return build_and_run(44, SUITE, "hall_speed_ok", "Hall-Effect Pulse + Speed-OK", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 045: Capacitive soil moisture sensor irrigation valve controller
# ---------------------------------------------------------------------------
def ex045_soil_moisture() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = VALVE_EN, PA1 = DRY_WARN */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t valve = 0U;
    for (;;) {
        uint32_t code = adc1_read(0U);
        if (!valve && code > 2730U) {       /* dry > 2.20 V */
            valve = 1U;
        } else if (valve && code < 1489U) { /* wet < 1.20 V */
            valve = 0U;
        }
        uint32_t warn = (code > 2234U) ? 1U : 0U; /* > 1.80 V */
        GPIOA_ODR = (valve << 0) | (warn << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex045: Capacitive Soil Moisture Irrigation Valve Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_vlv d_wrn] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_vlv d_wrn] [v_vlv v_wrn] d2a
R1o v_vlv 0 100k
R2o v_wrn 0 100k

* Soil probe: wet 0.8V -> dry 2.7V -> hyst 1.7V -> wet 0.8V
Vsoil v_soil 0 PWL(0 0.8  150u 0.8  300u 2.7  450u 2.7  600u 1.7  700u 1.7  850u 0.8  1m 0.8)
Rfilt v_soil v_sf 100
Cfilt v_sf 0 10n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sf] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sf) v(v_vlv) v(v_wrn)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_sf, v_vlv, v_wrn = ys
        w0 = val_at(t, v_vlv, 100e-6)
        d_v, d_w = val_at(t, v_vlv, 380e-6), val_at(t, v_wrn, 380e-6)
        h_v, h_w = val_at(t, v_vlv, 650e-6), val_at(t, v_wrn, 650e-6)
        end_v = val_at(t, v_vlv, 950e-6)
        ok = (w0 < 0.2) and (d_v > 3.0 and d_w > 3.0) and (h_v > 3.0 and h_w < 0.2) and (end_v < 0.2)
        return ok, f"Wet={w0:.1f}V Dry={d_v:.1f}V/W={d_w:.1f}V Hyst={h_v:.1f}V/W={h_w:.1f}V End={end_v:.1f}V"

    return build_and_run(45, SUITE, "soil_moisture", "Soil Moisture Valve Controller", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 046: Gas/MQ-2 smoke sensor PPM alarm latch with clear button
# ---------------------------------------------------------------------------
def ex046_mq2_smoke_latch() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = CLEAR input (0x4), PA1 = ALARM_LATCH, PA2 = SMOKE_LIVE */
    GPIOA_CRL = 0x00000224UL;
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t latch = 0U;
    for (;;) {
        uint32_t code = adc1_read(0U);
        uint32_t smoke = (code > 2234U) ? 1U : 0U; /* > 1.80 V */
        if (smoke) {
            latch = 1U;
        } else if (GPIOA_IDR & (1UL << 0)) {
            latch = 0U;
        }
        GPIOA_ODR = (latch << 1) | (smoke << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex046: Gas/MQ-2 Smoke Sensor PPM Alarm Latch + Clear Button
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vclr v_clr 0 PWL(0 0  580u 0  600u 3.3  700u 3.3  720u 0  900u 0)
a_in [v_clr] [d_clr] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_clr] [d_lat d_smk] null mcu
a_out [d_lat d_smk] [v_lat v_smk] d2a
R1o v_lat 0 100k
R2o v_smk 0 100k

* MQ-2 divider: clean 0.6V -> smoke 2.6V (150..350u) -> clean 0.6V
Vmq2 v_mq2 0 PWL(0 0.6  140u 0.6  160u 2.6  340u 2.6  360u 0.6  900u 0.6)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_mq2] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mq2) v(v_lat) v(v_smk)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_mq2, v_lat, v_smk = ys
        l0 = val_at(t, v_lat, 80e-6)
        l1, s1 = val_at(t, v_lat, 250e-6), val_at(t, v_smk, 250e-6)
        l2, s2 = val_at(t, v_lat, 480e-6), val_at(t, v_smk, 480e-6)
        l3 = val_at(t, v_lat, 820e-6)
        ok = (l0 < 0.2) and (l1 > 3.0 and s1 > 3.0) and (l2 > 3.0 and s2 < 0.2) and (l3 < 0.2)
        return ok, f"Pre={l0:.1f} Smoke:L={l1:.1f}/S={s1:.1f} Hold:L={l2:.1f}/S={s2:.1f} Clr={l3:.1f}"

    return build_and_run(46, SUITE, "mq2_smoke_latch", "MQ-2 Smoke Latch + Clear Button", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 047: Ultrasonic echo pulse-width distance threshold detector (PA0 -> PA1)
# ---------------------------------------------------------------------------
def ex047_ultrasonic_echo() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = ECHO input (0x4), PA1 = NEAR_ALARM output (0x2) */
    GPIOA_CRL = 0x00000024UL;
    GPIOA_ODR = 0U;

    for (;;) {
        while ((GPIOA_IDR & (1UL << 0)) == 0U) {}
        uint32_t w = 0U;
        while ((GPIOA_IDR & (1UL << 0)) != 0U) {
            w++;
        }
        /* Narrow pulse (near object, 30us) < 50 counts vs far (200us) -> PA1 = 1 */
        uint32_t near = (w < 50U) ? 1U : 0U;
        GPIOA_ODR = (near << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex047: Ultrasonic Echo Pulse-Width Distance Threshold Detector
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

* Pulse 1 (far): 200us wide (50..250u). Pulse 2 (near): 30us wide (400..430u).
Vecho v_echo 0 PWL(0 0  49u 0  50u 3.3  250u 3.3  251u 0  399u 0  400u 3.3  430u 3.3  431u 0  700u 0)
a_in [v_echo] [d_echo] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_echo] [d_near] null mcu
a_out [d_near] [v_near] d2a
R1o v_near 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_echo) v(v_near)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_echo, v_near = ys
        n_far = val_at(t, v_near, 340e-6)
        n_near = val_at(t, v_near, 580e-6)
        ok = (n_far < 0.2) and (n_near > 3.0)
        return ok, f"Far(200us):Near={n_far:.1f}V Near(30us):Near={n_near:.1f}V"

    return build_and_run(47, SUITE, "ultrasonic_echo", "Ultrasonic Echo Pulse-Width", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 048: Pressure transducer 2-point alarm (low-pressure + high-pressure LEDs)
# ---------------------------------------------------------------------------
def ex048_pressure_2pt_alarm() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0=LOW_P, PA1=HIGH_P, PA2=OK */
    adc1_init();

    for (;;) {
        uint32_t code = adc1_read(0U);
        uint32_t lo = (code < 1117U) ? 1U : 0U; /* < 0.90 V */
        uint32_t hi = (code > 2978U) ? 1U : 0U; /* > 2.40 V */
        uint32_t ok = (!lo && !hi) ? 1U : 0U;
        GPIOA_ODR = (lo << 0) | (hi << 1) | (ok << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex048: Pressure Transducer 2-Point Alarm (Low + High LEDs)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_lo d_hi d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lo d_hi d_ok] [v_lo v_hi v_ok] d2a
R1o v_lo 0 100k
R2o v_hi 0 100k
R3o v_ok 0 100k

* Pressure sweep: low 0.4V -> nominal 1.65V -> high 2.9V
Vpres v_p 0 PWL(0 0.4  200u 0.4  240u 1.65  500u 1.65  540u 2.9  800u 2.9)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_p) v(v_lo) v(v_hi) v(v_ok)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_p, v_lo, v_hi, v_ok = ys
        l1, h1, k1 = val_at(t, v_lo, 120e-6), val_at(t, v_hi, 120e-6), val_at(t, v_ok, 120e-6)
        l2, h2, k2 = val_at(t, v_lo, 380e-6), val_at(t, v_hi, 380e-6), val_at(t, v_ok, 380e-6)
        l3, h3, k3 = val_at(t, v_lo, 680e-6), val_at(t, v_hi, 680e-6), val_at(t, v_ok, 680e-6)
        ok = (
            (l1 > 3.0 and h1 < 0.2 and k1 < 0.2)
            and (l2 < 0.2 and h2 < 0.2 and k2 > 3.0)
            and (l3 < 0.2 and h3 > 3.0 and k3 < 0.2)
        )
        return ok, f"Low:LO={l1:.1f} Nom:OK={k2:.1f} High:HI={h3:.1f}"

    return build_and_run(48, SUITE, "pressure_2pt_alarm", "Pressure 2-Point Low/High Alarm", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 049: Dual-axis accelerometer tilt level indicator (vioarm_adc0 + adc1)
# ---------------------------------------------------------------------------
def ex049_accel_tilt() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0=LEVEL_OK, PA1=TILT_X, PA2=TILT_Y */
    adc1_init();

    for (;;) {
        int32_t x = (int32_t)adc1_read(0U);
        int32_t y = (int32_t)adc1_read(1U);
        int32_t dx = x - 2048; if (dx < 0) dx = -dx;
        int32_t dy = y - 2048; if (dy < 0) dy = -dy;
        uint32_t tx = (dx > 372) ? 1U : 0U; /* > 0.30 V from 1.65 V */
        uint32_t ty = (dy > 372) ? 1U : 0U;
        uint32_t lvl = (!tx && !ty) ? 1U : 0U;
        GPIOA_ODR = (lvl << 0) | (tx << 1) | (ty << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex049: Dual-Axis Accelerometer Tilt Level Indicator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_lvl d_tx d_ty] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lvl d_tx d_ty] [v_lvl v_tx v_ty] d2a
R1o v_lvl 0 100k
R2o v_tx 0 100k
R3o v_ty 0 100k

* Level (1.65, 1.65) -> Tilt X (2.30, 1.65) -> Tilt Y (1.65, 1.00)
Vx v_x 0 PWL(0 1.65  200u 1.65  220u 2.30  450u 2.30  470u 1.65  800u 1.65)
Vy v_y 0 PWL(0 1.65  450u 1.65  470u 1.00  800u 1.00)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_x] v_m0 jit_adc0
a_adc1 [v_y] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lvl) v(v_tx) v(v_ty)
quit
.endc
.end
"""

    def verify(t, ys):
        v_lvl, v_tx, v_ty = ys
        l0, x0, y0 = val_at(t, v_lvl, 120e-6), val_at(t, v_tx, 120e-6), val_at(t, v_ty, 120e-6)
        l1, x1, y1 = val_at(t, v_lvl, 340e-6), val_at(t, v_tx, 340e-6), val_at(t, v_ty, 340e-6)
        l2, x2, y2 = val_at(t, v_lvl, 660e-6), val_at(t, v_tx, 660e-6), val_at(t, v_ty, 660e-6)
        ok = (
            (l0 > 3.0 and x0 < 0.2 and y0 < 0.2)
            and (l1 < 0.2 and x1 > 3.0 and y1 < 0.2)
            and (l2 < 0.2 and x2 < 0.2 and y2 > 3.0)
        )
        return ok, f"Lvl={l0:.1f}V TiltX={x1:.1f}V TiltY={y2:.1f}V"

    return build_and_run(49, SUITE, "accel_tilt", "Dual-Axis Accel Tilt Indicator", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 050: pH electrochemical probe high-impedance buffer acid/alkaline alarm
# ---------------------------------------------------------------------------
def ex050_ph_probe_alarm() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0=ACID, PA1=ALK, PA2=NEUTRAL */
    adc1_init();

    for (;;) {
        uint32_t code = adc1_read(0U);
        uint32_t acid = (code > 2482U) ? 1U : 0U; /* > 2.00 V (pH < 5.5) */
        uint32_t alk  = (code < 1613U) ? 1U : 0U; /* < 1.30 V (pH > 8.5) */
        uint32_t neut = (!acid && !alk) ? 1U : 0U;
        GPIOA_ODR = (acid << 0) | (alk << 1) | (neut << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex050: pH Electrochemical Probe High-Z Buffer Acid/Alkaline Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_acd d_alk d_neu] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_acd d_alk d_neu] [v_acd v_alk v_neu] d2a
R1o v_acd 0 100k
R2o v_alk 0 100k
R3o v_neu 0 100k

* Electrochemical pH probe: high-Z source (1Meg) -> unity-gain buffer (100Meg Zin)
Vph v_ph_src 0 PWL(0 1.65  200u 1.65  240u 2.40  480u 2.40  520u 0.90  800u 0.90)
Rprobe v_ph_src v_ph_in 1Meg
Rin_buf v_ph_in 0 100Meg
E_buf v_ph_buf 0 v_ph_in 0 1.0
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ph_buf] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ph_buf) v(v_acd) v(v_alk) v(v_neu)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_buf, v_acd, v_alk, v_neu = ys
        a0, k0, n0 = val_at(t, v_acd, 120e-6), val_at(t, v_alk, 120e-6), val_at(t, v_neu, 120e-6)
        a1, k1, n1 = val_at(t, v_acd, 360e-6), val_at(t, v_alk, 360e-6), val_at(t, v_neu, 360e-6)
        a2, k2, n2 = val_at(t, v_acd, 660e-6), val_at(t, v_alk, 660e-6), val_at(t, v_neu, 660e-6)
        ok = (
            (a0 < 0.2 and k0 < 0.2 and n0 > 3.0)
            and (a1 > 3.0 and k1 < 0.2 and n1 < 0.2)
            and (a2 < 0.2 and k2 > 3.0 and n2 < 0.2)
        )
        return ok, f"pH7:N={n0:.1f} Acid:A={a1:.1f} Alk:K={k2:.1f}"

    return build_and_run(50, SUITE, "ph_probe_alarm", "pH Probe High-Z Acid/Alk Alarm", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 051: 4-channel multiplexed environmental logger (vioarm_adc0..3 health check)
# ---------------------------------------------------------------------------
def ex051_4ch_env_logger() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00022222UL;  /* PA0..PA3 = CH0..CH3_OK, PA4 = ALL_OK */
    adc1_init();

    for (;;) {
        uint32_t ok_mask = 0U;
        uint32_t all = 1U;
        for (uint32_t ch = 0U; ch < 4U; ch++) {
            uint32_t code = adc1_read(ch);
            uint32_t ch_ok = (code >= 600U && code <= 3500U) ? 1U : 0U;
            ok_mask |= (ch_ok << ch);
            all &= ch_ok;
        }
        GPIOA_ODR = ok_mask | (all << 4);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex051: 4-Channel Multiplexed Environmental Logger (ADC0..ADC3)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3;PA4"] delay=1n)
a_mcu null [d_c0 d_c1 d_c2 d_c3 d_all] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_c0 d_c1 d_c2 d_c3 d_all] [v_c0 v_c1 v_c2 v_c3 v_all] d2a
R0o v_c0 0 100k
R1o v_c1 0 100k
R2o v_c2 0 100k
R3o v_c3 0 100k
R4o v_all 0 100k

Vc0 v_in0 0 DC 1.2
Vc1 v_in1 0 DC 1.6
Vc2 v_in2 0 DC 2.1
Vc3 v_in3 0 PWL(0 1.8  250u 1.8  280u 3.1  600u 3.1)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
a_adc0 [v_in0] v_m0 jit_adc0
a_adc1 [v_in1] v_m1 jit_adc1
a_adc2 [v_in2] v_m2 jit_adc2
a_adc3 [v_in3] v_m3 jit_adc3
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_c0) v(v_c3) v(v_all)
quit
.endc
.end
"""

    def verify(t, ys):
        v_c0, v_c3, v_all = ys
        a_pre, c3_pre = val_at(t, v_all, 150e-6), val_at(t, v_c3, 150e-6)
        c0_post, c3_post, a_post = val_at(t, v_c0, 480e-6), val_at(t, v_c3, 480e-6), val_at(t, v_all, 480e-6)
        ok = (a_pre > 3.0 and c3_pre > 3.0) and (c0_post > 3.0 and c3_post < 0.2 and a_post < 0.2)
        return ok, f"Pre:ALL={a_pre:.1f}/CH3={c3_pre:.1f} Post:CH0={c0_post:.1f}/CH3={c3_post:.1f}/ALL={a_post:.1f}"

    return build_and_run(51, SUITE, "4ch_env_logger", "4-Ch Env Logger (ADC0..3 Health)", c_code, netlist, 3, verify)


RUNNERS = [
    ex035_ntc_fan_hyst,
    ex036_pi_thermal_heater,
    ex037_rtd_pt100_bridge,
    ex038_thermocouple_cjc,
    ex039_3ch_window_comp,
    ex040_4_20ma_loop,
    ex041_load_cell_tare,
    ex042_ldr_streetlamp,
    ex043_pir_occupancy,
    ex044_hall_speed_ok,
    ex045_soil_moisture,
    ex046_mq2_smoke_latch,
    ex047_ultrasonic_echo,
    ex048_pressure_2pt_alarm,
    ex049_accel_tilt,
    ex050_ph_probe_alarm,
    ex051_4ch_env_logger,
]


if __name__ == "__main__":
    results = run_suite(SUITE, RUNNERS, max_workers=6)
    if not all(r.passed for r in results):
        sys.exit(1)
