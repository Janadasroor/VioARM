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


# ---------------------------------------------------------------------------
# 176: ECG R-peak heartbeat pulse detector (vioarm_adc0 -> PA0 beat LED)
# ---------------------------------------------------------------------------
def ex176_ecg_rpeak_detector() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = beat LED */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t beat = 0U;
    for (;;) {
        uint32_t code = adc1_read(0U);
        if (!beat && code > 2234U) {        /* > 1.80 V R-peak */
            beat = 1U;
        } else if (beat && code < 1241U) {  /* < 1.00 V re-arm */
            beat = 0U;
        }
        GPIOA_ODR = beat;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex176: ECG R-Peak Heartbeat Pulse Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_beat] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_beat] [v_beat] d2a
Rled v_beat 0 100k

* Simulated ECG waveform with two R-peaks
Vecg v_ecg 0 PWL(0 0.6  160u 0.6  200u 2.6  240u 0.6  560u 0.6  600u 2.6  640u 0.6  900u 0.6)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ecg] v_em jit_adc0
Rm0 v_em 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ecg) v(v_beat)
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

    return build_and_run(176, SUITE, "ecg_rpeak_detector", "ECG R-Peak Heartbeat Detector", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 177: Pulse oximeter (SpO2) red/IR dual-LED alternating driver
# ---------------------------------------------------------------------------
def ex177_spo2_dual_led() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = RED LED, PA1 = IR LED */
    GPIOA_ODR = 0U;

    for (;;) {
        GPIOA_ODR = (1UL << 0); /* RED on, IR off */
        delay_loops(12U);
        GPIOA_ODR = 0U;         /* dead-time */
        delay_loops(4U);
        GPIOA_ODR = (1UL << 1); /* IR on, RED off */
        delay_loops(12U);
        GPIOA_ODR = 0U;         /* dead-time */
        delay_loops(4U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex177: Pulse Oximeter (SpO2) Red/IR Dual-LED Alternating Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_red d_ir] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_red d_ir] [v_red v_ir] d2a
R1 v_red 0 100k
R2 v_ir 0 100k

Vsup v_sup 0 DC 3.3
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sred v_sup v_rled v_red 0 sw1
Rred v_rled 0 220
Sir v_sup v_iled v_ir 0 sw1
Rir v_iled 0 220

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rled) v(v_iled)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_r, v_i = ys
        pr = ptp_in(t, v_r, 0.0, 600e-6)
        pi = ptp_in(t, v_i, 0.0, 600e-6)
        overlap = float(np.max(np.minimum(v_r, v_i)))
        ok = (pr > 2.8) and (pi > 2.8) and (overlap < 0.5)
        return ok, f"RedPTP={pr:.2f}V IrPTP={pi:.2f}V MaxOverlap={overlap:.2f}V"

    return build_and_run(177, SUITE, "spo2_dual_led", "SpO2 Red/IR Dual-LED Driver", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 178: Infusion pump occlusion pressure alarm
# ---------------------------------------------------------------------------
def ex178_infusion_occlusion() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = pump enable, PA1 = occlusion alarm */
    GPIOA_ODR = 1U;
    adc1_init();

    uint32_t alarm = 0U;
    for (;;) {
        uint32_t p = adc1_read(0U);
        if (!alarm && p > 2730U) {          /* > 2.20 V occlusion */
            alarm = 1U;
        } else if (alarm && p < 1489U) {    /* < 1.20 V cleared */
            alarm = 0U;
        }
        uint32_t pump = alarm ? 0U : 1U;
        GPIOA_ODR = (pump << 0) | (alarm << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex178: Infusion Pump Occlusion Pressure Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pump d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pump d_alm] [v_pump v_alm] d2a
Rp v_pump 0 100k
Ra v_alm 0 100k

Vp v_p 0 PWL(0 0.8  200u 0.8  300u 2.7  550u 2.7  650u 0.8  900u 0.8)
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
        p0, a0 = val_at(t, v_pump, 100e-6), val_at(t, v_alm, 100e-6)
        p1, a1 = val_at(t, v_pump, 420e-6), val_at(t, v_alm, 420e-6)
        p2, a2 = val_at(t, v_pump, 800e-6), val_at(t, v_alm, 800e-6)
        ok = (p0 > 3.0 and a0 < 0.2) and (p1 < 0.2 and a1 > 3.0) and (p2 > 3.0 and a2 < 0.2)
        return ok, f"Norm={p0:.1f}/{a0:.1f}V Occ={p1:.1f}/{a1:.1f}V Clr={p2:.1f}/{a2:.1f}V"

    return build_and_run(178, SUITE, "infusion_occlusion", "Infusion Pump Occlusion Alarm", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 179: Incubator precision 37C PI thermal controller (vioarm_dac0 SP)
# ---------------------------------------------------------------------------
def ex179_incubator_pi_37c() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = heater PWM */
    dac_init_dual();
    adc1_init();

    const int32_t sp = 2296; /* 1.85 V -> 37.0 C */
    DAC_DHR12R1 = (uint32_t)sp;
    int32_t integ = 18 << 8;

    for (;;) {
        int32_t meas = (int32_t)adc1_read(0U);
        int32_t err = sp - meas;
        integ += err;
        if (integ < 0) integ = 0;
        if (integ > (32 << 8)) integ = (32 << 8);
        int32_t duty = (err >> 5) + (integ >> 8);
        if (duty < 0) duty = 0;
        if (duty > 32) duty = 32;

        for (int32_t s = 0; s < 32; s++) {
            GPIOA_ODR = (s < duty) ? 1U : 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex179: Incubator Precision 37C PI Thermal Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

* Properly damped thermal RC plant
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
        ok = (abs(y - sp) < 0.2) and (sp > 1.7)
        return ok, f"SP={sp:.2f}V(37C) Temp={y:.2f}V Err={abs(y-sp):.2f}V"

    return build_and_run(179, SUITE, "incubator_pi_37c", "Incubator 37C PI Thermal Controller", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 180: Blood-pressure cuff inflate/bleed solenoid sequencer
# ---------------------------------------------------------------------------
def ex180_bp_cuff_sequencer() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = inflate, PA1 = bleed */
    GPIOA_ODR = 1U;
    adc1_init();

    uint32_t state = 0U; /* 0=INFLATE, 1=BLEED, 2=DONE */
    for (;;) {
        uint32_t p = adc1_read(0U);
        if (state == 0U && p >= 2978U) {         /* >= 2.40 V peak cuff */
            state = 1U;
        } else if (state == 1U && p <= 744U) {   /* <= 0.60 V deflated */
            state = 2U;
        }
        uint32_t inf = (state == 0U) ? 1U : 0U;
        uint32_t bld = (state == 1U) ? 1U : 0U;
        GPIOA_ODR = (inf << 0) | (bld << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex180: Blood-Pressure Cuff Inflate/Bleed Solenoid Sequencer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_inf d_bld] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_inf d_bld] [v_inf v_bld] d2a
Ri v_inf 0 100k
Rb v_bld 0 100k

Vp v_p 0 PWL(0 0.3  300u 2.7  400u 2.5  700u 0.4  900u 0.4)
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
        i0, b0 = val_at(t, v_inf, 100e-6), val_at(t, v_bld, 100e-6)
        i1, b1 = val_at(t, v_inf, 450e-6), val_at(t, v_bld, 450e-6)
        i2, b2 = val_at(t, v_inf, 820e-6), val_at(t, v_bld, 820e-6)
        ok = (i0 > 3.0 and b0 < 0.2) and (i1 < 0.2 and b1 > 3.0) and (i2 < 0.2 and b2 < 0.2)
        return ok, f"Inf={i0:.1f}/{b0:.1f}V Bleed={i1:.1f}/{b1:.1f}V Done={i2:.1f}/{b2:.1f}V"

    return build_and_run(180, SUITE, "bp_cuff_sequencer", "BP Cuff Inflate/Bleed Sequencer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 181: Centrifuge lid-interlock & spin-up speed governor
# ---------------------------------------------------------------------------
def ex181_centrifuge_governor() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = input (lid closed), PA1 = output (motor drive) */
    GPIOA_CRL = 0x00000024UL;
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t lid_closed = GPIOA_IDR & 1UL;
        uint32_t spd = adc1_read(0U);
        uint32_t drv = (lid_closed && spd < 2482U) ? 1U : 0U; /* < 2.0 V target */
        GPIOA_ODR = (drv << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex181: Centrifuge Lid-Interlock & Spin-Up Speed Governor
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
Vlid v_lid 0 PWL(0 0.0  150u 0.0  160u 3.3  700u 3.3  710u 0.0  900u 0.0)
a_in [v_lid] [d_lid] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_lid] [d_drv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_drv] [v_drv] d2a
Rd v_drv 0 100k

Vspd v_spd 0 PWL(0 0.5  400u 0.5  450u 2.5  600u 2.5  620u 1.0  900u 1.0)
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

    return build_and_run(181, SUITE, "centrifuge_governor", "Centrifuge Lid-Interlock & Governor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 182: PCR thermal cycler 3-temperature step sequencer (95/55/72C)
# ---------------------------------------------------------------------------
def ex182_pcr_cycler() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = heater active */
    dac_init_dual();
    adc1_init();

    uint32_t last_sp = 0xFFFFFFFFUL;
    for (;;) {
        uint32_t ph = adc1_read(0U);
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
        if (sp != last_sp) {
            DAC_DHR12R1 = sp;
            last_sp = sp;
        }
        GPIOA_ODR = htr;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex182: PCR Thermal Cycler 3-Temperature Step Sequencer (95/55/72C)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_htr] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_htr] [v_htr] d2a
Rh v_htr 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

Vph v_ph 0 PWL(0 0.5  290u 0.5  300u 1.6  590u 1.6  600u 2.7  900u 2.7)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ph] v_pm jit_adc0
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

    return build_and_run(182, SUITE, "pcr_cycler", "PCR 3-Temp Step Sequencer (95/55/72C)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 183: Spectrophotometer photodiode transimpedance gain switcher
# ---------------------------------------------------------------------------
def ex183_spectrophotometer_tia() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = high-gain switch */
    GPIOA_ODR = 1U;
    adc1_init();

    uint32_t hgain = 1U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        if (hgain && v > 2730U) {           /* > 2.20 V bright -> low gain */
            hgain = 0U;
        } else if (!hgain && v < 1241U) {   /* < 1.00 V dim -> high gain */
            hgain = 1U;
        }
        GPIOA_ODR = hgain;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex183: Spectrophotometer Photodiode TIA Gain Switcher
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

Vpd v_pd 0 PWL(0 0.4  200u 0.4  300u 2.8  550u 2.8  650u 0.4  900u 0.4)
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
        g0 = val_at(t, v_gain, 100e-6)
        g1 = val_at(t, v_gain, 420e-6)
        g2 = val_at(t, v_gain, 800e-6)
        ok = (g0 > 3.0) and (g1 < 0.2) and (g2 > 3.0) and (val_at(t, v_gn, 100e-6) > 3.0)
        return ok, f"Dim={g0:.1f}V Bright={g1:.1f}V Dim2={g2:.1f}V"

    return build_and_run(183, SUITE, "spectrophotometer_tia", "Spectrophotometer TIA Gain Switcher", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 184: Electrophoresis high-voltage current-limit monitor
# ---------------------------------------------------------------------------
def ex184_electrophoresis_hv() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = HV enable, PA1 = trip alarm */
    GPIOA_ODR = 1U;
    adc1_init();

    uint32_t tripped = 0U;
    for (;;) {
        uint32_t i_sense = adc1_read(0U);
        if (i_sense > 2482U) { /* > 2.00 V overcurrent -> latch trip */
            tripped = 1U;
        }
        uint32_t hv_en = tripped ? 0U : 1U;
        GPIOA_ODR = (hv_en << 0) | (tripped << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex184: Electrophoresis HV Current-Limit Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_trip] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_trip] [v_en v_trip] d2a
Re v_en 0 100k
Rt v_trip 0 100k

Vi v_is 0 PWL(0 0.8  250u 0.8  300u 2.8  450u 2.8  500u 0.5  800u 0.5)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_im jit_adc0
Rm0 v_im 0 1Meg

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

    return build_and_run(184, SUITE, "electrophoresis_hv", "Electrophoresis HV Current-Limit", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 185: CPAP blower pressure closed-loop PWM regulator
# ---------------------------------------------------------------------------
def ex185_cpap_blower_pwm() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = blower PWM */
    dac_init_dual();
    adc1_init();

    const int32_t sp = 2048; /* 1.65 V target CPAP pressure */
    DAC_DHR12R1 = (uint32_t)sp;
    int32_t integ = 24 << 8;

    for (;;) {
        int32_t meas = (int32_t)adc1_read(0U);
        int32_t err = sp - meas;
        integ += (err << 1);
        if (integ < 0) integ = 0;
        if (integ > (64 << 8)) integ = (64 << 8);
        int32_t duty = (err >> 4) + (integ >> 8);
        if (duty < 0) duty = 0;
        if (duty > 64) duty = 64;

        for (int32_t s = 0; s < 64; s++) {
            GPIOA_ODR = (s < duty) ? 1U : 0U;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex185: CPAP Blower Pressure Closed-Loop PWM Regulator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

* Fast blower RC pressure model
Rb1 v_pwm v_pr 1.5k
Cb1 v_pr 0 15n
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
        ok = (abs(pr - sp) < 0.2) and (sp > 1.5)
        return ok, f"SP={sp:.2f}V Press={pr:.2f}V Err={abs(pr-sp):.2f}V"

    return build_and_run(185, SUITE, "cpap_blower_pwm", "CPAP Blower Pressure Regulator", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 186: Ultrasonic nebulizer piezoelectric burst driver
# ---------------------------------------------------------------------------
def ex186_ultrasonic_nebulizer() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = piezo burst drive */
    GPIOA_ODR = 0U;

    for (;;) {
        for (uint32_t k = 0U; k < 6U; k++) {
            GPIOA_ODR = 1U;
            delay_loops(2U);
            GPIOA_ODR = 0U;
            delay_loops(2U);
        }
        delay_loops(10U); /* inter-burst gap */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex186: Ultrasonic Nebulizer Piezoelectric Burst Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_drv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_drv] [v_drv] d2a
Rd v_drv 0 100k

* Driver switch + piezo equivalent RLC tank
Vsup v_sup 0 DC 3.3
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sdrv v_sup v_in v_drv 0 sw1
Rpulldown v_in 0 1k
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

    return build_and_run(186, SUITE, "ultrasonic_nebulizer", "Ultrasonic Nebulizer Piezo Burst", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 187: Lab pH titrator acid/base dual-pump controller
# ---------------------------------------------------------------------------
def ex187_ph_titrator() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = base pump, PA1 = acid pump */
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t ph = adc1_read(0U);
        uint32_t base = (ph < 1613U) ? 1U : 0U; /* < 1.30 V acidic */
        uint32_t acid = (ph > 2482U) ? 1U : 0U; /* > 2.00 V basic */
        GPIOA_ODR = (base << 0) | (acid << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex187: Lab pH Titrator Acid/Base Dual-Pump Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_base d_acid] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_base d_acid] [v_base v_acid] d2a
Rb v_base 0 100k
Ra v_acid 0 100k

Vph v_ph 0 PWL(0 0.5  250u 0.5  300u 1.65  550u 1.65  600u 2.8  900u 2.8)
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

    return build_and_run(187, SUITE, "ph_titrator", "Lab pH Titrator Dual-Pump", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 188: Dissolved-oxygen sensor low-O2 aeration relay
# ---------------------------------------------------------------------------
def ex188_dissolved_oxygen_relay() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = aeration relay */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t aer = 0U;
    for (;;) {
        uint32_t o2 = adc1_read(0U);
        if (!aer && o2 < 1489U) {          /* < 1.20 V hypoxic */
            aer = 1U;
        } else if (aer && o2 > 2358U) {    /* > 1.90 V recovered */
            aer = 0U;
        }
        GPIOA_ODR = aer;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex188: Dissolved-Oxygen Sensor Low-O2 Aeration Relay
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_aer] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_aer] [v_aer] d2a
Ra v_aer 0 100k

V12 v_12 0 DC 12
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Srel v_fd 0 v_aer 0 sw1
Rcoil v_12 v_fd 120

Vo2 v_o2 0 PWL(0 2.5  200u 2.5  300u 0.6  550u 0.6  650u 2.3  900u 2.3)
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

    return build_and_run(188, SUITE, "dissolved_oxygen_relay", "Dissolved-O2 Aeration Relay", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 189: Conductivity / TDS bridge probe monitor
# ---------------------------------------------------------------------------
def ex189_conductivity_tds() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = OK LED, PA1 = High-TDS alarm */
    GPIOA_ODR = 1U;
    adc1_init();

    for (;;) {
        uint32_t tds = adc1_read(0U);
        uint32_t hi = (tds > 2606U) ? 1U : 0U; /* > 2.10 V */
        uint32_t ok = hi ? 0U : 1U;
        GPIOA_ODR = (ok << 0) | (hi << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex189: Conductivity / TDS Bridge Probe Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ok d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok d_hi] [v_ok v_hi] d2a
Ro v_ok 0 100k
Rh v_hi 0 100k

Vtds v_tds 0 PWL(0 0.4  250u 1.5  350u 2.7  600u 2.7  700u 1.0  900u 1.0)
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

    return build_and_run(189, SUITE, "conductivity_tds", "Conductivity/TDS Bridge Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 190: Analytical balance vibration-settle ready indicator
# ---------------------------------------------------------------------------
def ex190_balance_settle() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = READY LED */
    GPIOA_ODR = 0U;
    adc1_init();

    int32_t prev = (int32_t)adc1_read(0U);
    uint32_t stable_cnt = 0U;
    for (;;) {
        int32_t cur = (int32_t)adc1_read(0U);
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
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex190: Analytical Balance Vibration-Settle Ready Indicator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_rdy] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_rdy] [v_rdy] d2a
Rr v_rdy 0 100k

* Oscillating load-cell signal that settles at t=450us
Vlc v_lc 0 PWL(0 1.0  60u 2.6  120u 1.1  180u 2.5  240u 1.2  300u 2.4  360u 1.3  420u 1.8  900u 1.8)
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

    return build_and_run(190, SUITE, "balance_settle", "Analytical Balance Settle Indicator", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 191: Autoclave sterilization pressure+temp interlock (vioarm_adc0..1)
# ---------------------------------------------------------------------------
def ex191_autoclave_interlock() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = door lock, PA1 = sterilize valid */
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t press = adc1_read(0U);
        uint32_t temp = adc1_read(1U);
        uint32_t lock = (press > 1861U || temp > 1861U) ? 1U : 0U;   /* > 1.50 V */
        uint32_t valid = (press > 2482U && temp > 2482U) ? 1U : 0U;  /* > 2.00 V */
        GPIOA_ODR = (lock << 0) | (valid << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex191: Autoclave Sterilization Pressure+Temp Interlock
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_lock d_val] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lock d_val] [v_lock v_val] d2a
Rl v_lock 0 100k
Rv v_val 0 100k

Vp v_p 0 PWL(0 0.5  450u 0.5  500u 2.5  900u 2.5)
Vt v_t 0 PWL(0 0.5  220u 0.5  260u 2.6  900u 2.6)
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

    return build_and_run(191, SUITE, "autoclave_interlock", "Autoclave Pressure+Temp Interlock", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 192: Syringe-pump end-of-travel limit & flow-rate controller
# ---------------------------------------------------------------------------
def ex192_syringe_pump() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = end-of-travel limit (input), PA1 = pump motor PWM (output) */
    GPIOA_CRL = 0x00000024UL;
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t lim = GPIOA_IDR & 1UL;
        uint32_t cmd = adc1_read(0U);
        if (lim) {
            GPIOA_ODR = 0U;
        } else {
            uint32_t duty = cmd >> 7; /* 0..31 */
            for (uint32_t s = 0U; s < 32U; s++) {
                if (GPIOA_IDR & 1UL) {
                    GPIOA_ODR = 0U;
                    break;
                }
                GPIOA_ODR = (s < duty) ? (1UL << 1) : 0U;
            }
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex192: Syringe-Pump End-of-Travel Limit & Flow-Rate Controller
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
Vlim v_lim 0 PWL(0 0.0  700u 0.0  710u 3.3  1.0m 3.3)
a_in [v_lim] [d_lim] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_lim] [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a
Rp v_pwm 0 100k

Vcmd v_cmd 0 PWL(0 0.9  340u 0.9  360u 2.6  1.0m 2.6)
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
        lo = avg_in(t, v_pwm, 100e-6, 300e-6)
        hi = avg_in(t, v_pwm, 450e-6, 650e-6)
        stop = avg_in(t, v_pwm, 800e-6, 980e-6)
        ok = (lo > 0.3) and (hi > lo + 0.8) and (stop < 0.2)
        return ok, f"Low={lo:.2f}V High={hi:.2f}V LimitStop={stop:.2f}V"

    return build_and_run(192, SUITE, "syringe_pump", "Syringe-Pump Limit & Flow-Rate", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 193: EEG/EMG bandpass analog front-end saturation detector
# ---------------------------------------------------------------------------
def ex193_eeg_sat_detector() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = saturation flag */
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t sat = (v < 620U || v > 3475U) ? 1U : 0U; /* <0.5V or >2.8V */
        GPIOA_ODR = sat;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex193: EEG/EMG AFE Saturation Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sat] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sat] [v_sat] d2a
Rs v_sat 0 100k

Vafe v_afe 0 PWL(0 1.65  200u 1.65  250u 3.05  380u 3.05  420u 1.65  540u 1.65  580u 0.25  720u 0.25  760u 1.65  900u 1.65)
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

    return build_and_run(193, SUITE, "eeg_sat_detector", "EEG/EMG AFE Saturation Detector", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 194: Hearing-aid dynamic range compressor (DRC) gain controller
# ---------------------------------------------------------------------------
def ex194_hearing_aid_drc() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = compress LED */
    dac_init_dual();
    adc1_init();

    uint32_t last_g = 0xFFFFFFFFUL;
    for (;;) {
        uint32_t env = adc1_read(0U);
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
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex194: Hearing-Aid Dynamic Range Compressor (DRC) Gain Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_comp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_comp] [v_comp] d2a
Rc v_comp 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_gain jit_dac0
Rg v_gain 0 100k

Venv v_env 0 PWL(0 0.5  250u 0.5  300u 1.6  550u 1.6  600u 2.8  900u 2.8)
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

    return build_and_run(194, SUITE, "hearing_aid_drc", "Hearing-Aid DRC Gain Controller", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 195: TENS biphasic stimulation pulse generator (PA0/PA1 H-bridge)
# ---------------------------------------------------------------------------
def ex195_tens_biphasic() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = +phase, PA1 = -phase */
    GPIOA_ODR = 0U;

    for (;;) {
        GPIOA_ODR = (1UL << 0); /* positive pulse */
        delay_loops(8U);
        GPIOA_ODR = 0U;         /* dead-time */
        delay_loops(3U);
        GPIOA_ODR = (1UL << 1); /* negative pulse */
        delay_loops(8U);
        GPIOA_ODR = 0U;         /* inter-pulse rest */
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex195: TENS Biphasic Stimulation Pulse Generator (H-Bridge)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_p d_n] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_p d_n] [v_p v_n] d2a
Rp v_p 0 100k
Rn v_n 0 100k

* Simplified H-bridge differential load
Vsup v_sup 0 DC 3.3
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sp1 v_sup v_a v_p 0 sw1
Sp2 v_b 0 v_p 0 sw1
Sn1 v_sup v_b v_n 0 sw1
Sn2 v_a 0 v_n 0 sw1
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

    return build_and_run(195, SUITE, "tens_biphasic", "TENS Biphasic H-Bridge Generator", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 196: Cryo-freezer -80C alarm with door-open grace timer
# ---------------------------------------------------------------------------
def ex196_cryo_freezer_alarm() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = door open (input), PA1 = alarm (output) */
    GPIOA_CRL = 0x00000024UL;
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t grace = 0U;
    for (;;) {
        uint32_t door_open = GPIOA_IDR & 1UL;
        uint32_t temp = adc1_read(0U);
        if (door_open) {
            if (grace < 50U) grace++;
        } else {
            grace = 0U;
        }
        uint32_t alm = (temp > 2730U || grace >= 40U) ? 1U : 0U;
        GPIOA_ODR = (alm << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex196: Cryo-Freezer -80C Alarm with Door-Open Grace Timer
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
Vdoor v_door 0 PWL(0 0.0  200u 0.0  210u 3.3  1.2m 3.3)
a_in [v_door] [d_door] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_door] [d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alm] [v_alm] d2a
Ra v_alm 0 100k

Vt v_temp 0 DC 0.6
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

    return build_and_run(196, SUITE, "cryo_freezer_alarm", "Cryo-Freezer -80C Grace Alarm", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 197: Microfluidic heater-cooler Peltier H-bridge bipolar controller
# ---------------------------------------------------------------------------
def ex197_peltier_hbridge() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = heat leg, PA1 = cool leg */
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t err = adc1_read(0U);
        uint32_t heat = (err < 1489U) ? 1U : 0U; /* < 1.20 V -> heat */
        uint32_t cool = (err > 2606U) ? 1U : 0U; /* > 2.10 V -> cool */
        GPIOA_ODR = (heat << 0) | (cool << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex197: Microfluidic Peltier H-Bridge Bipolar Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ht d_cl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ht d_cl] [v_ht v_cl] d2a
Rh v_ht 0 100k
Rc v_cl 0 100k

Vsup v_sup 0 DC 3.3
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Sh1 v_sup v_a v_ht 0 sw1
Sh2 v_b 0 v_ht 0 sw1
Sc1 v_sup v_b v_cl 0 sw1
Sc2 v_a 0 v_cl 0 sw1
Rpelt v_a v_b 100
Ra_pd v_a 0 100k
Rb_pd v_b 0 100k

Verr v_err 0 PWL(0 0.6  250u 0.6  300u 1.65  550u 1.65  600u 2.7  900u 2.7)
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

    return build_and_run(197, SUITE, "peltier_hbridge", "Peltier H-Bridge Bipolar Controller", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 198: CO2 incubator NDIR sensor gas-valve regulator
# ---------------------------------------------------------------------------
def ex198_co2_valve_regulator() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = CO2 gas solenoid */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t valve = 0U;
    for (;;) {
        uint32_t co2 = adc1_read(0U);
        if (!valve && co2 < 1737U) {         /* < 1.40 V low CO2 */
            valve = 1U;
        } else if (valve && co2 > 2606U) {   /* > 2.10 V target reached */
            valve = 0U;
        }
        GPIOA_ODR = valve;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex198: CO2 Incubator NDIR Sensor Gas-Valve Regulator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_vlv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_vlv] [v_vlv] d2a
Rv v_vlv 0 100k

V12 v_12 0 DC 12
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Svlv v_fd 0 v_vlv 0 sw1
Rsol v_12 v_fd 120

Vco2 v_co2 0 PWL(0 0.8  220u 0.8  300u 2.5  550u 2.5  650u 1.0  900u 1.0)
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

    return build_and_run(198, SUITE, "co2_valve_regulator", "CO2 Incubator NDIR Valve Regulator", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 199: Pipette liquid-level capacitive touch detector
# ---------------------------------------------------------------------------
def ex199_pipette_liquid_level() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = liquid detect */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t det = 0U;
    for (;;) {
        uint32_t cap = adc1_read(0U);
        if (!det && cap > 1985U) {          /* > 1.60 V liquid contact */
            det = 1U;
        } else if (det && cap < 1489U) {    /* < 1.20 V air */
            det = 0U;
        }
        GPIOA_ODR = det;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex199: Pipette Liquid-Level Capacitive Touch Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_det] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_det] [v_det] d2a
Rd v_det 0 100k

Vcap v_cap 0 PWL(0 0.7  200u 0.7  260u 2.4  520u 2.4  580u 0.7  850u 0.7)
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

    return build_and_run(199, SUITE, "pipette_liquid_level", "Pipette Liquid-Level Touch Detector", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 200: Medical isolated supply leakage-current monitor
# ---------------------------------------------------------------------------
def ex200_medical_leakage_monitor() -> ExampleResult:
    c_code = r"""#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = iso relay enable, PA1 = leakage alarm */
    GPIOA_ODR = 1U;
    adc1_init();

    uint32_t fault = 0U;
    for (;;) {
        uint32_t ileak = adc1_read(0U);
        if (ileak > 2358U) { /* > 1.90 V leakage limit -> latch trip */
            fault = 1U;
        }
        uint32_t en = fault ? 0U : 1U;
        GPIOA_ODR = (en << 0) | (fault << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex200: Medical Isolated Supply Leakage-Current Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_alm] [v_en v_alm] d2a
Re v_en 0 100k
Ra v_alm 0 100k

Vlk v_lk 0 PWL(0 0.5  220u 0.5  280u 2.6  450u 2.6  520u 0.4  850u 0.4)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lk] v_lm jit_adc0
Rm0 v_lm 0 1Meg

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

    return build_and_run(200, SUITE, "medical_leakage_monitor", "Medical Leakage-Current Monitor", c_code, netlist, 3, verify)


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
