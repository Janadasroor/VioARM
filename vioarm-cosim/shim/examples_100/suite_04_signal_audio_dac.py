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


def ex052_dual_dac_mixer_vu() -> ExampleResult:
    c_code = f"""#include "stm32f103_common.h"

{_SINE16_C}

static const uint16_t kTri8[8] = {{
    1055, 1551, 2048, 2544, 3040, 2544, 2048, 1551
}};

void app_main(void) {{
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0..PA2 output */
    dac_init_dual();
    adc1_init();

    uint32_t idx = 0U;
    for (;;) {{
        DAC_DHR12R1 = kSine16[idx & 15U];
        DAC_DHR12R2 = kTri8[(idx * 2U) & 7U];
        delay_loops(15U);

        uint32_t mix = adc1_read(0U);
        uint32_t vu = 0U;
        if (mix > 1241U) vu |= (1UL << 0); /* > 1.0 V */
        if (mix > 1861U) vu |= (1UL << 1); /* > 1.5 V */
        if (mix > 2482U) vu |= (1UL << 2); /* > 2.0 V */
        GPIOA_ODR = vu;

        idx++;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex052: Dual-DAC Sine + Harmonic Triangle Mixer & VU Bargraph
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

Rs0 v_dac0 v_sum 10k
Rs1 v_dac1 v_sum 10k
Cfilt v_sum 0 1n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sum] v_sum_m jit_adc0
Rm0 v_sum_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_dac1) v(v_sum) v(v_vu0) v(v_vu2)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vd0, vd1, vsum, vvu0, vvu2 = ys
        p0 = ptp_in(t, vd0, 100e-6, 1.2e-3)
        p1 = ptp_in(t, vd1, 100e-6, 1.2e-3)
        ps = ptp_in(t, vsum, 100e-6, 1.2e-3)
        vu0_hi = float(np.max(vvu0[t >= 100e-6]))
        vu2_hi = float(np.max(vvu2[t >= 100e-6]))
        ok = (p0 > 1.5) and (p1 > 1.0) and (ps > 1.0) and (vu0_hi > 3.0) and (vu2_hi > 3.0)
        return ok, f"DAC0 p2p={p0:.2f}V, DAC1 p2p={p1:.2f}V, Mix p2p={ps:.2f}V, VU0/2max={vu0_hi:.1f}/{vu2_hi:.1f}V"

    return build_and_run(52, SUITE, "dual_dac_mixer_vu", "Dual-DAC mixer + RC + VU bargraph", c_code, netlist, 5, verify)


def ex053_single_dac_sine_2nd_rc() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

static const uint16_t kSine16[16] = {
    2048, 2688, 3230, 3592, 3720, 3592, 3230, 2688,
    2048, 1408,  866,  504,  376,  504,  866, 1408
};

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 sync output */
    dac_init_dual();

    uint32_t idx = 0U;
    for (;;) {
        uint32_t i = idx & 15U;
        DAC_DHR12R1 = kSine16[i];
        GPIOA_ODR = (i < 8U) ? 1UL : 0UL;
        delay_loops(20U);
        idx++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex053: Single-DAC Sine Synthesizer + 2nd-Order RC Reconstruction Filter
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sync] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sync] [v_sync] d2a
Rsync v_sync 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* 2nd-order RC reconstruction filter (fc ~ 80 kHz)
R1 v_dac0 v_mid 1k
C1 v_mid 0 2n
R2 v_mid v_out 1k
C2 v_out 0 2n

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
        pd = ptp_in(t, vd, 100e-6, 1.2e-3)
        po = ptp_in(t, vo, 100e-6, 1.2e-3)
        ao = avg_in(t, vo, 100e-6, 1.2e-3)
        ps = ptp_in(t, vs, 100e-6, 1.2e-3)
        ok = (pd > 2.2) and (po > 1.8) and (1.2 < ao < 2.1) and (ps > 3.0)
        return ok, f"DAC0 p2p={pd:.2f}V, RC2 out p2p={po:.2f}V, avg={ao:.2f}V, sync p2p={ps:.1f}V"

    return build_and_run(53, SUITE, "single_dac_sine_rc2", "Single-DAC sine + 2nd-order RC filter", c_code, netlist, 3, verify)


def ex054_sawtooth_comparator_pwm() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 half-ramp indicator */
    dac_init_dual();

    uint32_t ramp = 0U;
    for (;;) {
        DAC_DHR12R1 = ramp;
        GPIOA_ODR = (ramp >= 2000U) ? 1UL : 0UL;
        delay_loops(15U);
        ramp += 250U;
        if (ramp > 3800U) {
            ramp = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex054: Sawtooth Ramp Generator + Analog Comparator PWM Modulator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_saw jit_dac0
Rsaw v_saw 0 100k

* Modulating reference voltage at mid-scale
Vmod v_mod 0 DC 1.65
B_pwm v_pwm 0 V=(V(v_mod) > V(v_saw)) ? 3.3 : 0.0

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

    return build_and_run(54, SUITE, "sawtooth_comp_pwm", "Sawtooth DAC + comparator PWM modulator", c_code, netlist, 3, verify)


def ex055_vca_divider_monitor() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 high-gain indicator */
    dac_init_dual();
    adc1_init();

    uint32_t step = 0U;
    for (;;) {
        uint32_t code = ((step / 8U) & 1U) ? 3200U : 1400U;
        DAC_DHR12R1 = code;
        delay_loops(20U);

        uint32_t tap = adc1_read(0U);
        GPIOA_ODR = (tap > 1100U) ? 1UL : 0UL;
        step++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex055: Programmable Voltage Divider / VCA Gain Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

Rtop v_dac0 v_tap 10k
Rbot v_tap 0 10k
Ctap v_tap 0 500p

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_tap] v_tap_m jit_adc0
Rm0 v_tap_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_tap) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vd0, vtap, vhi = ys
        mask = t >= 100e-6
        ad = float(np.mean(vd0[mask]))
        at = float(np.mean(vtap[mask]))
        ratio = at / ad if ad > 0.1 else 0.0
        ptap = float(np.ptp(vtap[mask]))
        phi = float(np.ptp(vhi[mask]))
        ok = (0.42 < ratio < 0.58) and (ptap > 0.5) and (phi > 3.0)
        return ok, f"DAC0avg={ad:.2f}V, Tapavg={at:.2f}V (ratio={ratio:.2f}), Tap p2p={ptap:.2f}V"

    return build_and_run(55, SUITE, "vca_divider_monitor", "Voltage divider / VCA gain monitor", c_code, netlist, 3, verify)


def ex056_dtmf_dual_tone() -> ExampleResult:
    c_code = f"""#include "stm32f103_common.h"

{_SINE16_C}

void app_main(void) {{
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 active indicator */
    dac_init_dual();

    uint32_t i_row = 0U;
    uint32_t i_col = 0U;
    GPIOA_ODR = 1UL;
    for (;;) {{
        DAC_DHR12R1 = kSine16[i_row & 15U];
        DAC_DHR12R2 = kSine16[i_col & 15U];
        delay_loops(18U);
        i_row += 2U;
        i_col += 3U;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex056: DTMF Dual-Tone Generator (Resistor-Summed)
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

R0 v_row v_dtmf 10k
R1 v_col v_dtmf 10k
Cdtmf v_dtmf 0 500p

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
        pd = ptp_in(t, vd, 100e-6, 1.2e-3)
        ad = avg_in(t, vd, 100e-6, 1.2e-3)
        act = val_at(t, va, 500e-6)
        ok = (pr > 1.5) and (pc > 1.5) and (pd > 1.2) and (1.3 < ad < 2.0) and (act > 3.0)
        return ok, f"Row p2p={pr:.2f}V, Col p2p={pc:.2f}V, DTMF p2p={pd:.2f}V (avg={ad:.2f}V)"

    return build_and_run(56, SUITE, "dtmf_dual_tone", "DTMF dual-tone resistor-summed DAC", c_code, netlist, 4, verify)


def ex057_diode_peak_detector() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0 sig present, PA1 clip warn */
    adc1_init();

    for (;;) {
        uint32_t env = adc1_read(0U);
        uint32_t out = 0U;
        if (env > 620U)  out |= (1UL << 0); /* > 0.5 V */
        if (env > 2482U) out |= (1UL << 1); /* > 2.0 V clip */
        GPIOA_ODR = out;
        delay_loops(15U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex057: Audio Diode Peak-Detector & Clipping Indicator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_sig d_clip] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sig d_clip] [v_sig v_clip] d2a
Rsig v_sig 0 100k
Rclip v_clip 0 100k

* Ramped-amplitude 8 kHz audio source
B_aud v_aud 0 V=(0.3 + 2.8*(time/1m))*sin(6.283185*8000*time)
Dpeak v_aud v_env dmod
.model dmod D(Is=1e-6 N=1.0)
Cenv v_env 0 100n
Renv v_env 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_env] v_env_m jit_adc0
Rm0 v_env_m 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_aud) v(v_env) v(v_sig) v(v_clip)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, venv, vsig, vclip = ys
        e_lo = avg_in(t, venv, 0.0, 120e-6)
        e_hi = avg_in(t, venv, 820e-6, 1.0e-3)
        c_lo = val_at(t, vclip, 100e-6)
        c_hi = val_at(t, vclip, 920e-6)
        s_hi = val_at(t, vsig, 920e-6)
        ok = (e_lo < 0.7) and (e_hi > 2.0) and (c_lo < 0.2) and (c_hi > 3.0) and (s_hi > 3.0)
        return ok, f"Env {e_lo:.2f}->{e_hi:.2f}V, Clip {c_lo:.1f}->{c_hi:.1f}V, Sig={s_hi:.1f}V"

    return build_and_run(57, SUITE, "diode_peak_detector", "Audio diode peak-detector + clip LED", c_code, netlist, 4, verify)


def ex058_agc_feedback_loop() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 attenuating indicator */
    dac_init_dual();
    adc1_init();

    int32_t gain = 3600;
    DAC_DHR12R1 = (uint32_t)gain;
    for (;;) {
        delay_loops(18U);
        uint32_t level = adc1_read(0U);
        int32_t prev = gain;
        if (level > 2100U && gain > 400) {
            gain -= 250;
            GPIOA_ODR = 1UL;
        } else if (level < 1300U && gain < 3800) {
            gain += 250;
            GPIOA_ODR = 0UL;
        }
        if (gain != prev) {
            DAC_DHR12R1 = (uint32_t)gain;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex058: Automatic Gain Control (AGC) Feedback Loop
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_att] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_att] [v_att] d2a
Ratt v_att 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_gain jit_dac0
Rgn v_gain 0 100k

* Input jumps from quiet (1.0V) to loud (2.8V) at 300us
Vin v_in 0 PWL(0 1.0  290u 1.0  310u 2.8  1.2m 2.8)
B_vca v_vca 0 V=max(0, min(3.3, V(v_in) * (0.25 + 0.75 * (V(v_gain) / 3.3))))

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

    return build_and_run(58, SUITE, "agc_feedback_loop", "AGC digital attenuator feedback loop", c_code, netlist, 4, verify)


def ex059_lpf_freq_responder() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 pass indicator */
    adc1_init();

    uint32_t hold = 0U;
    for (;;) {
        int32_t v = (int32_t)adc1_read(0U);
        int32_t dev = v - 2048;
        if (dev < 0) dev = -dev;
        if (dev > 550) {
            hold = 8U;
        } else if (hold > 0U) {
            hold--;
        }
        GPIOA_ODR = (hold > 0U) ? 1UL : 0UL;
        delay_loops(12U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex059: Low-Pass RC Filter Frequency Responder (2kHz pass vs 40kHz atten)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass] [v_pass] d2a
Rp v_pass 0 100k

* 0..0.6ms: 2 kHz; 0.6..1.2ms: 40 kHz (RC fc ~ 3.4 kHz)
B_in v_in 0 V=1.65 + ((time < 0.6m) ? 1.2*sin(6.283185*2000*time) : 1.2*sin(6.283185*40000*time))
R_lp v_in v_lpf 10k
C_lp v_lpf 0 4.7n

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

    return build_and_run(59, SUITE, "lpf_freq_responder", "Low-pass RC frequency responder", c_code, netlist, 3, verify)


def ex060_hpf_ac_detector() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 AC signal detected */
    adc1_init();

    uint32_t hold = 0U;
    for (;;) {
        int32_t v = (int32_t)adc1_read(0U);
        int32_t dev = v - 2048;
        if (dev < 0) dev = -dev;
        if (dev > 400) {
            hold = 8U;
        } else if (hold > 0U) {
            hold--;
        }
        GPIOA_ODR = (hold > 0U) ? 1UL : 0UL;
        delay_loops(12U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex060: High-Pass AC-Coupled Signal Detector with DC Bias Midpoint
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ac] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ac] [v_ac_det] d2a
Rac v_ac_det 0 100k

* Pure DC 2.5V for 0..0.45ms, then DC 2.5V + 10kHz 1.0V sine
B_in v_in 0 V=2.5 + ((time < 0.45m) ? 0.0 : 1.0*sin(6.283185*10000*time))
Vdd v_dd 0 DC 3.3
C_hp v_in v_hp 10n
R_b1 v_dd v_hp 20k
R_b2 v_hp 0 20k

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

    return build_and_run(60, SUITE, "hpf_ac_detector", "High-pass AC-coupled signal detector", c_code, netlist, 3, verify)


def ex061_bandpass_rlc_detector() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 resonant tone detected */
    adc1_init();

    uint32_t hold = 0U;
    for (;;) {
        uint32_t lvl = adc1_read(0U);
        if (lvl > 900U) { /* > 0.72 V */
            hold = 8U;
        } else if (hold > 0U) {
            hold--;
        }
        GPIOA_ODR = (hold > 0U) ? 1UL : 0UL;
        delay_loops(12U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex061: Band-Pass RLC Resonant Tone Detector (f0 ~ 10 kHz)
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

B_det v_det 0 V=max(0, min(3.3, abs(V(v_bp))))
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

    return build_and_run(61, SUITE, "bandpass_rlc_detector", "Band-pass RLC resonant tone detector", c_code, netlist, 3, verify)


def ex062_dac_staircase_linearity() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

static const uint16_t kSteps[4] = { 512U, 1536U, 2560U, 3584U };

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=PASS, PA1=FAIL */
    dac_init_dual();
    adc1_init();

    uint32_t any_fail = 0U;
    uint32_t i = 0U;
    for (;;) {
        uint32_t code = kSteps[i & 3U];
        DAC_DHR12R1 = code;
        delay_loops(20U);

        int32_t meas = (int32_t)adc1_read(0U);
        int32_t err = meas - (int32_t)code;
        if (err < 0) err = -err;
        if (err > 180) {
            any_fail = 1U;
        }
        GPIOA_ODR = any_fail ? (1UL << 1) : (1UL << 0);
        i++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex062: Precision DAC Staircase Linearity Self-Test (4 Steps)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pass d_fail] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass d_fail] [v_pass v_fail] d2a
Rp v_pass 0 100k
Rf v_fail 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

Rfb v_dac0 v_loop 1k
Cfb v_loop 0 500p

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

    return build_and_run(62, SUITE, "dac_staircase_linearity", "DAC 4-step staircase linearity self-test", c_code, netlist, 3, verify)


def ex063_lissajous_quadrature() -> ExampleResult:
    c_code = f"""#include "stm32f103_common.h"

{_SINE16_C}

void app_main(void) {{
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 quadrant-0 marker */
    dac_init_dual();

    uint32_t idx = 0U;
    for (;;) {{
        uint32_t i = idx & 15U;
        DAC_DHR12R1 = kSine16[i];
        DAC_DHR12R2 = kSine16[(i + 4U) & 15U]; /* 90 deg quadrature */
        GPIOA_ODR = (i < 4U) ? 1UL : 0UL;
        delay_loops(18U);
        idx++;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex063: Dual-DAC X-Y Lissajous Quadrature (Sin/Cos 90-deg) Generator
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

Rx v_x_raw v_x 1k
Cx v_x 0 1n
Ry v_y_raw v_y 1k
Cy v_y 0 1n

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
        mask = t >= 100e-6
        px = float(np.ptp(vx[mask]))
        py = float(np.ptp(vy[mask]))
        corr = float(np.corrcoef(vx[mask], vy[mask])[0, 1])
        pq = float(np.ptp(vq[mask]))
        ok = (px > 1.7) and (py > 1.7) and (abs(corr) < 0.35) and (pq > 3.0)
        return ok, f"X p2p={px:.2f}V, Y p2p={py:.2f}V, corr={corr:+.2f} (90deg~0)"

    return build_and_run(63, SUITE, "lissajous_quadrature", "Dual-DAC X-Y Lissajous quadrature", c_code, netlist, 3, verify)


def ex064_adsr_envelope() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 gate indicator */
    dac_init_dual();

    /* Phase 0=Attack, 1=Decay, 2=Sustain, 3=Release */
    uint32_t tick = 0U;
    uint32_t env = 0U;
    for (;;) {
        if (tick < 10U) {
            /* Attack: 0 -> 3800 */
            env += 380U;
            if (env > 3800U) env = 3800U;
            GPIOA_ODR = 1UL;
        } else if (tick < 20U) {
            /* Decay: 3800 -> 2000 */
            if (env > 2000U) env -= 180U;
            GPIOA_ODR = 1UL;
        } else if (tick < 30U) {
            /* Sustain: hold 2000 */
            env = 2000U;
            GPIOA_ODR = 1UL;
        } else {
            /* Release: 2000 -> 0 */
            if (env > 200U) env -= 200U;
            else env = 0U;
            GPIOA_ODR = 0UL;
        }
        DAC_DHR12R1 = env;
        delay_loops(15U);
        tick++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex064: ADSR Synthesizer Envelope Contour Generator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_gate] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_gate] [v_gate] d2a
Rg v_gate 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_env_raw jit_dac0
Re v_env_raw v_env 1k
Ce v_env 0 1n

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_env) v(v_gate)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        venv, vgate = ys
        pk = float(np.max(venv))
        sus = avg_in(t, venv, 450e-6, 700e-6)
        rel_end = val_at(t, venv, 1.15e-3)
        g_sus = val_at(t, vgate, 500e-6)
        g_end = val_at(t, vgate, 1.15e-3)
        ok = (pk > 2.6) and (1.2 < sus < 2.1) and (rel_end < 0.6) and (g_sus > 3.0) and (g_end < 0.2)
        return ok, f"Peak={pk:.2f}V, Sustain={sus:.2f}V, RelEnd={rel_end:.2f}V, Gate {g_sus:.1f}->{g_end:.1f}V"

    return build_and_run(64, SUITE, "adsr_envelope", "ADSR synthesizer envelope generator", c_code, netlist, 2, verify)


def ex065_audio_noise_gate() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 unmute gate */
    adc1_init();

    for (;;) {
        uint32_t lvl = adc1_read(0U);
        GPIOA_ODR = (lvl > 700U) ? 1UL : 0UL; /* > 0.56 V */
        delay_loops(12U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex065: Audio Noise-Gate / Squelch Mute Switch (PA0 Mute Gate)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_gate] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_gate] [v_gate] d2a
Rg v_gate 0 100k

* Quiet noise floor (0.2V) 0..0.4ms, then active audio (2.0V) 0.4..1.0ms
B_aud v_aud 0 V=((time < 0.4m) ? 0.2 : 2.0) * sin(6.283185*10000*time)
B_env v_env 0 V=(time < 0.4m) ? 0.2 : 2.0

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

    return build_and_run(65, SUITE, "audio_noise_gate", "Audio noise-gate / squelch mute switch", c_code, netlist, 3, verify)


def ex066_fullwave_rectifier_rms() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 high-level indicator */
    dac_init_dual();
    adc1_init();

    uint32_t avg = 0U;
    uint32_t cnt = 0U;
    for (;;) {
        uint32_t s = adc1_read(0U);
        avg = (avg * 3U + s) >> 2;
        GPIOA_ODR = (avg > 1000U) ? 1UL : 0UL;
        if ((cnt & 3U) == 0U) {
            DAC_DHR12R1 = avg;
            delay_loops(15U);
        }
        cnt++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex066: Full-Wave Active Rectifier / RMS Level Estimator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_est jit_dac0
Rest v_est 0 100k

* Low AC (0.5Vpk) 0..0.45ms, then High AC (2.2Vpk) 0.45..1.2ms
B_ac v_ac 0 V=((time < 0.45m) ? 0.5 : 2.2) * sin(6.283185*12000*time)
B_fw v_fw 0 V=max(0, min(3.3, abs(V(v_ac))))
R_s v_fw v_fw_s 1k
C_s v_fw_s 0 20n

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

    return build_and_run(66, SUITE, "fullwave_rectifier_rms", "Full-wave rectifier / RMS estimator", c_code, netlist, 3, verify)


def ex067_dual_vref_trim() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 both refs locked */
    dac_init_dual();
    adc1_init();

    const int32_t t0 = 1550; /* ~1.25 V */
    const int32_t t1 = 3100; /* ~2.50 V */
    int32_t d0 = 1100;
    int32_t d1 = 2600;
    DAC_DHR12R1 = (uint32_t)d0;
    DAC_DHR12R2 = (uint32_t)d1;

    for (;;) {
        delay_loops(15U);
        int32_t m0 = (int32_t)adc1_read(0U);
        int32_t m1 = (int32_t)adc1_read(1U);
        int32_t e0 = t0 - m0;
        int32_t e1 = t1 - m1;

        d0 += e0 / 2;
        d1 += e1 / 2;
        if (d0 < 0) d0 = 0; if (d0 > 4095) d0 = 4095;
        if (d1 < 0) d1 = 0; if (d1 > 4095) d1 = 4095;

        DAC_DHR12R1 = (uint32_t)d0;
        DAC_DHR12R2 = (uint32_t)d1;

        if ((e0 > -80 && e0 < 80) && (e1 > -80 && e1 < 80)) {
            GPIOA_ODR = 1UL;
        } else {
            GPIOA_ODR = 0UL;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex067: Dual-Channel Programmable Voltage Reference Trim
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

R0 v_r0_raw v_ref0 1k
C0 v_ref0 0 500p
R1 v_r1_raw v_ref1 1k
C1 v_ref1 0 500p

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

    return build_and_run(67, SUITE, "dual_vref_trim", "Dual-channel programmable Vref trim", c_code, netlist, 3, verify)


def ex068_diff_instrumentation_mon() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=POS_DIFF, PA1=NEG_DIFF */
    dac_init_dual();
    adc1_init();

    for (;;) {
        int32_t vp = (int32_t)adc1_read(0U);
        int32_t vm = (int32_t)adc1_read(1U);
        int32_t diff = vp - vm;

        uint32_t flags = 0U;
        if (diff > 500)  flags |= (1UL << 0);
        if (diff < -500) flags |= (1UL << 1);
        GPIOA_ODR = flags;

        int32_t out = 2048 + (diff / 2);
        if (out < 0) out = 0;
        if (out > 4095) out = 4095;
        DAC_DHR12R1 = (uint32_t)out;
        delay_loops(15U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex068: 2-Channel Differential Instrumentation Monitor (ADC0 - ADC1)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pos d_neg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pos d_neg] [v_pos v_neg] d2a
Rp v_pos 0 100k
Rn v_neg 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_diff_out jit_dac0
Rd v_diff_out 0 100k

* 0..300u: diff=0; 350..650u: diff=+1.4V; 700..1000u: diff=-1.4V
Vp v_p 0 PWL(0 1.0  300u 1.0  350u 2.4  650u 2.4  700u 0.9  1m 0.9)
Vm v_m 0 PWL(0 1.0  300u 1.0  350u 1.0  650u 1.0  700u 2.3  1m 2.3)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_p] v_pm jit_adc0
a_adc1 [v_m] v_mm jit_adc1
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

    return build_and_run(68, SUITE, "diff_instrumentation_mon", "2-ch differential monitor (ADC0-ADC1)", c_code, netlist, 3, verify)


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
