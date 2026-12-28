#!/usr/bin/env python3
"""Suite 11 (Examples 201-225): Audio Electronics, Synthesizers & Analog/Digital DSP.

25 CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE co-simulation examples.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_11_audio_synth_dsp"

# 16-point sine LUT centered at 2048 (~0.65V..2.65V on 3.3V ref)
_SINE16_C = """static const uint16_t kSine16[16] = {
    2048, 2522, 2925, 3194, 3289, 3194, 2925, 2522,
    2048, 1574, 1171,  902,  807,  902, 1171, 1574
};"""


def _rising_edges(t: np.ndarray, y: np.ndarray, thr: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    m = (t >= t0) & (t <= t1)
    ym = y[m]
    if ym.size < 2:
        return 0
    return int(np.sum((ym[:-1] < thr) & (ym[1:] >= thr)))


def ex201_fuzz_diode_clipper() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    /* PA0 input (bypass switch), PA1 output (relay drive) */
    GPIOA_CRL = 0x00000024UL;
    for (;;) {
        uint32_t bypass = GPIOA_IDR & 1U;
        GPIOA_ODR = bypass ? 0U : (1UL << 1); /* relay ON when not bypassed */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex201: Guitar fuzz/overdrive diode soft-clipper & bypass relay
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
.model dclip D(Is=1e-12 N=1.0)

* Bypass control: LOW (fuzz active) 0..0.5m, HIGH (bypass) 0.5m..1.0m
Vbyp v_byp 0 PULSE(0 3.3 0.5m 1u 1u 0.5m 2m)
a_in [v_byp] [d_byp] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_byp] [d_rly] null mcu
a_out [d_rly] [v_rly] d2a
Rrly v_rly 0 100k

* Input guitar signal (10kHz, 2.0Vpk) -> soft clipper with anti-parallel diodes
Vin v_in 0 SIN(0 2.0 10k)
Rser v_in v_fuzz 2.2k
D1 v_fuzz 0 dclip
D2 0 v_fuzz dclip
Rld v_fuzz 0 100k

* Relay switch routes fuzz path to output when v_rly > 1.5V, else bypassed
S1 v_fuzz v_out v_rly 0 sw1
B_byp v_byp_inv 0 V=(3.3 - V(v_rly))
S2 v_in v_out v_byp_inv 0 sw1
Rout v_out 0 100k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_fuzz) v(v_out) v(v_rly)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vin, vfuzz, vout, vrly = ys
        p_in = ptp_in(t, vin, 0.05e-3, 0.45e-3)
        p_fuzz = ptp_in(t, vfuzz, 0.05e-3, 0.45e-3)
        p_out_fuzz = ptp_in(t, vout, 0.05e-3, 0.45e-3)
        p_out_byp = ptp_in(t, vout, 0.55e-3, 0.95e-3)
        rly_on = avg_in(t, vrly, 0.1e-3, 0.4e-3)
        rly_off = avg_in(t, vrly, 0.6e-3, 0.9e-3)
        ok = (p_fuzz < 0.6 * p_in) and (p_out_byp > 1.8 * p_out_fuzz) and (rly_on > 3.0) and (rly_off < 0.3)
        return ok, f"in={p_in:.2f}Vpp, fuzz={p_fuzz:.2f}Vpp, out_fuzz={p_out_fuzz:.2f}Vpp, out_byp={p_out_byp:.2f}Vpp"

    return build_and_run(201, SUITE, "fuzz_diode_clipper", "Fuzz diode soft-clipper & bypass relay", c_code, netlist, 4, verify)


def ex202_tremolo_lfo_modulator() -> ExampleResult:
    c_code = f"""#include "stm32f103_common.h"

{_SINE16_C}

void app_main(void) {{
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 sync */
    dac_init_dual();
    uint32_t idx = 0U;
    for (;;) {{
        uint32_t i = idx & 15U;
        DAC_DHR12R1 = kSine16[i];
        GPIOA_ODR = (i < 8U) ? 1UL : 0UL;
        delay_loops(18U);
        idx++;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex202: Tremolo LFO amplitude modulator (vioarm_dac0 LFO x audio)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sync] null mcu
a_out [d_sync] [v_sync] d2a
Rs v_sync 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_lfo jit_dac0
Rlfo v_lfo 0 100k

* Carrier audio (20kHz, 1.0Vpk) modulated by LFO (0..3.3V -> 0..1 gain)
Vaud v_aud 0 SIN(0 1.0 20k)
B_mod v_mod 0 V=(V(v_aud) * (V(v_lfo) / 3.3))
Rmod v_mod 0 100k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lfo) v(v_mod) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vlfo, vmod, vsync = ys
        p_lfo = ptp_in(t, vlfo, 50e-6, 1.0e-3)
        p_mod = ptp_in(t, vmod, 50e-6, 1.0e-3)
        p_sync = ptp_in(t, vsync, 50e-6, 1.0e-3)
        ok = (p_lfo > 1.5) and (p_mod > 0.8) and (p_sync > 3.0)
        return ok, f"LFO p2p={p_lfo:.2f}V, Mod p2p={p_mod:.2f}V, Sync p2p={p_sync:.1f}V"

    return build_and_run(202, SUITE, "tremolo_lfo_modulator", "Tremolo LFO amplitude modulator", c_code, netlist, 3, verify)


def ex203_wah_envelope_follower() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=low-band, PA1=high-band wah indicator */
    adc1_init();
    dac_init_dual();
    uint32_t last_dac = 0xFFFFU;

    for (;;) {
        uint32_t env = adc1_read(0U);
        uint32_t dac_val = env;
        if (dac_val > 3900U) dac_val = 3900U;
        if (dac_val != last_dac) {
            DAC_DHR12R1 = dac_val;
            last_dac = dac_val;
        }
        if (env > 1861U) { /* > 1.5V -> open wah filter (high fc) */
            GPIOA_ODR = (1UL << 1);
        } else {
            GPIOA_ODR = (1UL << 0);
        }
        delay_loops(15U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex203: Wah-wah / variable RC filter envelope follower
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_lo d_hi] null mcu
a_out [d_lo d_hi] [v_lo v_hi] d2a
Rlo v_lo 0 100k
Rhi v_hi 0 100k

* Envelope input ramps low (0.5V) -> high (2.6V) at 0.4m
Venv v_env 0 PULSE(0.5 2.6 0.4m 20u 20u 0.6m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_env] v_env_m jit_adc0
Rm0 v_env_m 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_ctrl jit_dac0
Rctrl v_ctrl 0 100k

* Switched RC wah node: low fc with C2 switched in when v_hi is low
Vaud v_aud 0 SIN(0 1.0 15k)
Rin v_aud v_wah 2.2k
C1 v_wah 0 4.7n
S_wah v_wah v_c2 v_lo 0 sw1
C2 v_c2 0 47n
Rld v_wah 0 100k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_env) v(v_ctrl) v(v_hi) v(v_wah)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        venv, vctrl, vhi, vwah = ys
        ctrl_lo = avg_in(t, vctrl, 0.1e-3, 0.35e-3)
        ctrl_hi = avg_in(t, vctrl, 0.55e-3, 0.95e-3)
        hi_lo = avg_in(t, vhi, 0.1e-3, 0.35e-3)
        hi_hi = avg_in(t, vhi, 0.55e-3, 0.95e-3)
        p_lo = ptp_in(t, vwah, 0.1e-3, 0.35e-3)
        p_hi = ptp_in(t, vwah, 0.55e-3, 0.95e-3)
        ok = (ctrl_hi > ctrl_lo + 1.0) and (hi_lo < 0.3) and (hi_hi > 3.0) and (p_hi > p_lo)
        return ok, f"ctrl={ctrl_lo:.2f}->{ctrl_hi:.2f}V, hi_pin={hi_lo:.1f}->{hi_hi:.1f}V, wah_p2p={p_lo:.2f}->{p_hi:.2f}V"

    return build_and_run(203, SUITE, "wah_envelope_follower", "Wah-wah RC filter envelope follower", c_code, netlist, 4, verify)


def ex204_3band_eq_monitor() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=Low, PA1=Mid, PA2=High alert */
    adc1_init();
    for (;;) {
        uint32_t lo = adc1_read(0U);
        uint32_t mid = adc1_read(1U);
        uint32_t hi = adc1_read(2U);
        uint32_t out = 0U;
        if (lo > 1861U) out |= (1UL << 0);  /* > 1.5V */
        if (mid > 1861U) out |= (1UL << 1);
        if (hi > 1861U) out |= (1UL << 2);
        GPIOA_ODR = out;
        delay_loops(10U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex204: 3-band graphic EQ level monitor (vioarm_adc0..2 Low/Mid/High)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_lo d_mid d_hi] null mcu
a_out [d_lo d_mid d_hi] [v_lo v_mid v_hi] d2a
R0 v_lo 0 100k
R1 v_mid 0 100k
R2 v_hi 0 100k

* Band levels: Low=2.5V, Mid=0.8V, High=2.2V
Vlo v_in0 0 DC 2.5
Vmid v_in1 0 DC 0.8
Vhi v_in2 0 DC 2.2

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_in0] v_m0 jit_adc0
a_adc1 [v_in1] v_m1 jit_adc1
a_adc2 [v_in2] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 0.5m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lo) v(v_mid) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vlo, vmid, vhi = ys
        a0 = avg_in(t, vlo, 0.1e-3, 0.45e-3)
        a1 = avg_in(t, vmid, 0.1e-3, 0.45e-3)
        a2 = avg_in(t, vhi, 0.1e-3, 0.45e-3)
        ok = (a0 > 3.0) and (a1 < 0.3) and (a2 > 3.0)
        return ok, f"Low={a0:.1f}V, Mid={a1:.1f}V, High={a2:.1f}V"

    return build_and_run(204, SUITE, "3band_eq_monitor", "3-band graphic EQ level monitor", c_code, netlist, 3, verify)


def ex205_class_d_pwm_lc() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 PWM output */
    uint32_t phase = 0U;
    uint32_t duty = 4U;
    uint32_t cnt = 0U;
    for (;;) {
        GPIOA_ODR = (phase < duty) ? 1UL : 0UL;
        phase = (phase + 1U) & 7U;
        if (phase == 0U) {
            cnt++;
            if ((cnt & 7U) == 0U) {
                duty = (duty == 2U) ? 6U : 2U; /* step audio modulation */
            }
        }
        delay_loops(2U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex205: Class-D audio PWM modulator & LC demodulator
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu
a_out [d_pwm] [v_pwm] d2a

* 2nd-order LC demodulator driving 8-ohm speaker load equivalent
L1 v_pwm v_spk 100u
C1 v_spk 0 0.47u
Rspk v_spk 0 100

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pwm) v(v_spk)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vpwm, vspk = ys
        p_pwm = ptp_in(t, vpwm, 50e-6, 1.0e-3)
        p_spk = ptp_in(t, vspk, 100e-6, 1.0e-3)
        a_spk = avg_in(t, vspk, 100e-6, 1.0e-3)
        ok = (p_pwm > 3.0) and (p_spk > 0.2) and (0.4 < a_spk < 2.9)
        return ok, f"PWM p2p={p_pwm:.2f}V, LC out p2p={p_spk:.2f}V, avg={a_spk:.2f}V"

    return build_and_run(205, SUITE, "class_d_pwm_lc", "Class-D PWM modulator & LC filter", c_code, netlist, 2, verify)


def ex206_phantom_power_protect() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=enable, PA1=fault */
    adc1_init();
    uint32_t fault = 0U;
    for (;;) {
        uint32_t vmon = adc1_read(0U); /* scaled 48V phantom monitor */
        uint32_t imon = adc1_read(1U); /* short-circuit current sense */
        if (imon > 2482U) { /* > 2.0V -> short circuit! */
            fault = 1U;
        }
        if (fault) {
            GPIOA_ODR = (1UL << 1); /* disable PA0, assert PA1 fault */
        } else {
            GPIOA_ODR = (vmon > 300U) ? (1UL << 0) : (1UL << 0);
        }
        delay_loops(10U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex206: Microphone phantom-power 48V ramp & short-circuit protect
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_flt] null mcu
a_out [d_en d_flt] [v_en v_flt] d2a
Ren v_en 0 100k
Rflt v_flt 0 100k

* 48V phantom source switched through ramp RC filter
V48 v_src 0 DC 48
S1 v_src v_sw v_en 0 sw1
Rramp v_sw v_ph 1k
Cramp v_ph 0 47n
Rdiv1 v_ph v_mon 140k
Rdiv2 v_mon 0 10k

* Current sense spikes high at 0.5m simulating XLR short
Vcs v_cs 0 PULSE(0.2 2.8 0.5m 2u 2u 0.5m 2m)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_mon] v_m0 jit_adc0
a_adc1 [v_cs] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ph) v(v_en) v(v_flt) v(v_cs)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vph, ven, vflt, vcs = ys
        en_pre = avg_in(t, ven, 0.1e-3, 0.4e-3)
        en_post = avg_in(t, ven, 0.65e-3, 0.95e-3)
        flt_pre = avg_in(t, vflt, 0.1e-3, 0.4e-3)
        flt_post = avg_in(t, vflt, 0.65e-3, 0.95e-3)
        ph_peak = float(np.max(vph[t <= 0.45e-3]))
        ok = (en_pre > 3.0) and (en_post < 0.3) and (flt_pre < 0.3) and (flt_post > 3.0) and (ph_peak > 40.0)
        return ok, f"48V_peak={ph_peak:.1f}V, EN={en_pre:.1f}->{en_post:.1f}V, FLT={flt_pre:.1f}->{flt_post:.1f}V"

    return build_and_run(206, SUITE, "phantom_power_protect", "48V phantom power ramp & short protect", c_code, netlist, 4, verify)


def ex207_stereo_balance_panner() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL;
    dac_init_dual();
    adc1_init();
    uint32_t last_pan = 0xFFFFU;
    for (;;) {
        uint32_t pan = adc1_read(0U); /* 0..4095 */
        if (pan > 4000U) pan = 4000U;
        if (pan != last_pan) {
            DAC_DHR12R1 = 4000U - pan; /* Left channel */
            DAC_DHR12R2 = pan;         /* Right channel */
            last_pan = pan;
        }
        GPIOA_ODR = (pan > 2000U) ? 1UL : 0UL;
        delay_loops(15U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex207: Stereo balance panner (vioarm_dac0 L + vioarm_dac1 R)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_side] null mcu
a_out [d_side] [v_side] d2a
Rs v_side 0 100k

* Pan control sweeps from hard-left (0.3V) to hard-right (2.9V)
Vpan v_pan 0 PULSE(0.3 2.9 0.4m 10u 10u 0.6m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pan] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_left jit_dac0
a_dac1 [v_zero] v_right jit_dac1
Rl v_left 0 100k
Rr v_right 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pan) v(v_left) v(v_right) v(v_side)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vpan, vl, vr, vside = ys
        l_pre = avg_in(t, vl, 0.1e-3, 0.35e-3)
        r_pre = avg_in(t, vr, 0.1e-3, 0.35e-3)
        l_post = avg_in(t, vl, 0.55e-3, 0.85e-3)
        r_post = avg_in(t, vr, 0.55e-3, 0.85e-3)
        ok = (l_pre > r_pre + 1.5) and (r_post > l_post + 1.5)
        return ok, f"Pre L/R={l_pre:.2f}/{r_pre:.2f}V, Post L/R={l_post:.2f}/{r_post:.2f}V"

    return build_and_run(207, SUITE, "stereo_balance_panner", "Stereo balance panner dual-DAC", c_code, netlist, 4, verify)


def ex208_audio_crossfader_ab() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL;
    dac_init_dual();
    adc1_init();
    uint32_t last_f = 0xFFFFU;
    for (;;) {
        uint32_t f = adc1_read(0U); /* 0..4095 crossfader position */
        if (f > 4000U) f = 4000U;
        if (f != last_f) {
            DAC_DHR12R1 = 4000U - f; /* Gain A */
            DAC_DHR12R2 = f;         /* Gain B */
            last_f = f;
        }
        GPIOA_ODR = (f >= 2000U) ? 1UL : 0UL;
        delay_loops(15U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex208: Audio crossfader A/B dual-DAC mixer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ab] null mcu
a_out [d_ab] [v_ab] d2a
Rab v_ab 0 100k

Vfad v_fad 0 PULSE(0.2 3.0 0.4m 10u 10u 0.6m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fad] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_ga jit_dac0
a_dac1 [v_zero] v_gb jit_dac1

* Track A = 1.0V DC+AC, Track B = 2.5V reference tone
Va v_a 0 SIN(1.0 0.5 10k)
Vb v_b 0 SIN(2.0 0.5 25k)
B_mix v_mix 0 V=((V(v_a)*V(v_ga) + V(v_b)*V(v_gb)) / 3.3)
Rmix v_mix 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ga) v(v_gb) v(v_mix) v(v_ab)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vga, vgb, vmix, vab = ys
        m_pre = avg_in(t, vmix, 0.1e-3, 0.35e-3)
        m_post = avg_in(t, vmix, 0.55e-3, 0.85e-3)
        ab_pre = avg_in(t, vab, 0.1e-3, 0.35e-3)
        ab_post = avg_in(t, vab, 0.55e-3, 0.85e-3)
        ok = (m_post > m_pre + 0.4) and (ab_pre < 0.3) and (ab_post > 3.0)
        return ok, f"mix avg={m_pre:.2f}->{m_post:.2f}V, AB={ab_pre:.1f}->{ab_post:.1f}V"

    return build_and_run(208, SUITE, "audio_crossfader_ab", "Audio crossfader A/B dual-DAC mixer", c_code, netlist, 4, verify)


def ex209_sub_octave_divider() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    /* PA0 input, PA1=f/2 output, PA2=f/4 output */
    GPIOA_CRL = 0x00000224UL;
    uint32_t prev = 0U;
    uint32_t cnt = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            cnt++;
            uint32_t out = 0U;
            if (cnt & 1U) out |= (1UL << 1);
            if (cnt & 2U) out |= (1UL << 2);
            GPIOA_ODR = out;
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex209: Sub-octave frequency divider (PA0 in -> PA1 f/2, PA2 f/4)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* 20 kHz square wave input (period 50us -> 16 cycles in 800us)
Vin v_in 0 PULSE(0 3.3 0 1u 1u 24u 50u)
a_in [v_in] [d_in] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_in] [d_f2 d_f4] null mcu
a_out [d_f2 d_f4] [v_f2 v_f4] d2a
R1 v_f2 0 100k
R2 v_f4 0 100k

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_f2) v(v_f4)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vin, vf2, vf4 = ys
        e_in = _rising_edges(t, vin, 1.65, 0.0, 0.8e-3)
        e_f2 = _rising_edges(t, vf2, 1.65, 0.0, 0.8e-3)
        e_f4 = _rising_edges(t, vf4, 1.65, 0.0, 0.8e-3)
        ok = (e_in >= 14) and (abs(e_f2 * 2 - e_in) <= 2) and (abs(e_f4 * 4 - e_in) <= 3)
        return ok, f"edges in={e_in}, f/2={e_f2}, f/4={e_f4}"

    return build_and_run(209, SUITE, "sub_octave_divider", "Sub-octave frequency divider f/2 & f/4", c_code, netlist, 3, verify)


def ex210_ring_modulator_monitor() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=active, PA1=peak */
    adc1_init();
    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t out = 0U;
        if (v > 1241U) out |= (1UL << 0); /* > 1.0V */
        if (v > 2482U) out |= (1UL << 1); /* > 2.0V */
        GPIOA_ODR = out;
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex210: Ring-modulator carrier + signal multiplier monitor
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_act d_pk] null mcu
a_out [d_act d_pk] [v_act v_pk] d2a
R0 v_act 0 100k
R1 v_pk 0 100k

Vcar v_car 0 SIN(0 1.0 25k)
Vsig v_sig 0 SIN(0 1.0 5k)
B_rm v_rm 0 V=(1.65 + 1.4 * V(v_car) * V(v_sig))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rm] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rm) v(v_act) v(v_pk)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vrm, vact, vpk = ys
        p_rm = ptp_in(t, vrm, 0.0, 0.8e-3)
        act_hi = float(np.max(vact[t >= 50e-6]))
        pk_hi = float(np.max(vpk[t >= 50e-6]))
        pk_lo = float(np.min(vpk[t >= 50e-6]))
        ok = (p_rm > 2.2) and (act_hi > 3.0) and (pk_hi > 3.0) and (pk_lo < 0.3)
        return ok, f"RM p2p={p_rm:.2f}V, act_max={act_hi:.1f}V, pk={pk_lo:.1f}/{pk_hi:.1f}V"

    return build_and_run(210, SUITE, "ring_modulator_monitor", "Ring-modulator multiplier monitor", c_code, netlist, 3, verify)


def ex211_white_noise_lfsr_dac() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL;
    dac_init_dual();
    uint32_t lfsr = 0xACE1U;
    for (;;) {
        uint32_t bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1U;
        lfsr = (lfsr >> 1) | (bit << 15);
        DAC_DHR12R1 = (lfsr & 0x0FFFU);
        GPIOA_ODR = lfsr & 1U;
        delay_loops(10U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex211: White-noise LFSR pseudo-random DAC generator (vioarm_dac0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_lsb] null mcu
a_out [d_lsb] [v_lsb] d2a
R0 v_lsb 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_noise jit_dac0
Rn v_noise 0 100k

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_noise) v(v_lsb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vn, vlsb = ys
        p_n = ptp_in(t, vn, 50e-6, 0.8e-3)
        std_n = float(np.std(vn[t >= 50e-6]))
        p_lsb = ptp_in(t, vlsb, 50e-6, 0.8e-3)
        ok = (p_n > 2.2) and (std_n > 0.5) and (p_lsb > 3.0)
        return ok, f"Noise p2p={p_n:.2f}V, std={std_n:.2f}V, LSB p2p={p_lsb:.1f}V"

    return build_and_run(211, SUITE, "white_noise_lfsr_dac", "White-noise LFSR pseudo-random DAC", c_code, netlist, 2, verify)


def ex212_chord_arpeggiator() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

/* 4-note chord period steps (C-E-G-C style relative ratios) */
static const uint32_t kPeriods[4] = { 16U, 12U, 10U, 8U };

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=audio out, PA1..PA2=note idx */
    dac_init_dual();
    uint32_t note = 0U;
    uint32_t cycles = 0U;
    uint32_t tog = 0U;
    for (;;) {
        tog ^= 1U;
        GPIOA_ODR = tog | (note << 1);
        DAC_DHR12R1 = 800U + note * 900U;
        delay_loops(kPeriods[note]);
        cycles++;
        if (cycles >= 8U) {
            cycles = 0U;
            note = (note + 1U) & 3U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex212: Chord arpeggiator 4-note stepped frequency synthesizer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_aud d_n0 d_n1] null mcu
a_out [d_aud d_n0 d_n1] [v_aud v_n0 v_n1] d2a
R0 v_aud 0 100k
R1 v_n0 0 100k
R2 v_n1 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_cv jit_dac0
Rcv v_cv 0 100k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_aud) v(v_cv) v(v_n0) v(v_n1)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vaud, vcv, vn0, vn1 = ys
        e_aud = _rising_edges(t, vaud, 1.65, 0.0, 1.0e-3)
        p_cv = ptp_in(t, vcv, 0.0, 1.0e-3)
        p_n0 = ptp_in(t, vn0, 0.0, 1.0e-3)
        ok = (e_aud >= 4) and (p_cv > 1.5) and (p_n0 > 3.0)
        return ok, f"edges={e_aud}, pitchCV p2p={p_cv:.2f}V, note0 p2p={p_n0:.1f}V"

    return build_and_run(212, SUITE, "chord_arpeggiator", "Chord arpeggiator 4-note synthesizer", c_code, netlist, 4, verify)


def ex213_metronome_accent_beat() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=click, PA1=accent beat-1 */
    dac_init_dual();
    uint32_t beat = 0U;
    for (;;) {
        uint32_t is_accent = (beat == 0U) ? 1U : 0U;
        GPIOA_ODR = (1UL << 0) | (is_accent << 1);
        DAC_DHR12R1 = is_accent ? 3800U : 1900U;
        delay_loops(8U);
        GPIOA_ODR = 0U;
        DAC_DHR12R1 = 0U;
        delay_loops(20U);
        beat = (beat + 1U) & 3U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex213: Metronome accent-beat (1-2-3-4) click generator
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_clk d_acc] null mcu
a_out [d_clk d_acc] [v_clk v_acc] d2a
R0 v_clk 0 100k
R1 v_acc 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_amp jit_dac0
Ra v_amp 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_clk) v(v_acc) v(v_amp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vclk, vacc, vamp = ys
        e_clk = _rising_edges(t, vclk, 1.65, 0.0, 0.9e-3)
        e_acc = _rising_edges(t, vacc, 1.65, 0.0, 0.9e-3)
        p_amp = ptp_in(t, vamp, 0.0, 0.9e-3)
        ok = (e_clk >= 4) and (e_acc >= 1) and (e_clk > e_acc) and (p_amp > 2.5)
        return ok, f"clicks={e_clk}, accents={e_acc}, amp p2p={p_amp:.2f}V"

    return build_and_run(213, SUITE, "metronome_accent_beat", "Metronome accent-beat (1-2-3-4) click", c_code, netlist, 3, verify)


def ex214_guitar_tuner_leds() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    /* PA0=pitch in, PA1=low, PA2=in-tune, PA3=high */
    GPIOA_CRL = 0x00002224UL;
    uint32_t prev = 0U;
    uint32_t ticks = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        ticks++;
        if (cur && !prev) {
            if (ticks > 35U) {
                GPIOA_ODR = (1UL << 1); /* period long -> pitch LOW */
            } else if (ticks < 20U) {
                GPIOA_ODR = (1UL << 3); /* period short -> pitch HIGH */
            } else {
                GPIOA_ODR = (1UL << 2); /* in-tune */
            }
            ticks = 0U;
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex214: Guitar tuner pitch-high / in-tune / pitch-low LEDs
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Fast input (high pitch, 40us period) -> lights PA3 high LED
Vin v_in 0 PULSE(0 3.3 0 1u 1u 19u 40u)
a_in [v_in] [d_in] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2;PA3"] delay=1n)
a_mcu [d_in] [d_lo d_ok d_hi] null mcu
a_out [d_lo d_ok d_hi] [v_lo v_ok v_hi] d2a
R0 v_lo 0 100k
R1 v_ok 0 100k
R2 v_hi 0 100k

.tran 2u 0.6m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_lo) v(v_ok) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vin, vlo, vok, vhi = ys
        lo_m = avg_in(t, vlo, 0.2e-3, 0.55e-3)
        ok_m = avg_in(t, vok, 0.2e-3, 0.55e-3)
        hi_m = avg_in(t, vhi, 0.2e-3, 0.55e-3)
        lit = (lo_m > 2.5) or (ok_m > 2.5) or (hi_m > 2.5)
        ok = lit and ((lo_m + ok_m + hi_m) < 4.5)
        return ok, f"LOW={lo_m:.1f}V, OK={ok_m:.1f}V, HIGH={hi_m:.1f}V"

    return build_and_run(214, SUITE, "guitar_tuner_leds", "Guitar tuner pitch LED indicator", c_code, netlist, 4, verify)


def ex215_speaker_dc_offset_protect() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=speaker relay, PA1=fault LED */
    adc1_init();
    uint32_t tripped = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        /* Bias centered at 1.65V (2048); DC offset > 0.5V means > 2668 or < 1428 */
        if ((v > 2668U) || (v < 1428U)) {
            tripped = 1U;
        }
        GPIOA_ODR = tripped ? (1UL << 1) : (1UL << 0);
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex215: Speaker DC-offset protection relay (trips on DC > 0.5V)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_rly d_flt] null mcu
a_out [d_rly d_flt] [v_rly v_flt] d2a
Rr v_rly 0 100k
Rf v_flt 0 100k

* Normal 1.65V bias 0..0.45m, then +1.0V DC fault (2.65V) from 0.45m onward
Vamp v_amp 0 PULSE(1.65 2.65 0.45m 5u 5u 0.6m 2m)
S1 v_amp v_spk v_rly 0 sw1
Rspk v_spk 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_amp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_amp) v(v_rly) v(v_flt) v(v_spk)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vamp, vrly, vflt, vspk = ys
        r_pre = avg_in(t, vrly, 0.1e-3, 0.4e-3)
        r_post = avg_in(t, vrly, 0.6e-3, 0.85e-3)
        f_post = avg_in(t, vflt, 0.6e-3, 0.85e-3)
        spk_post = avg_in(t, vspk, 0.6e-3, 0.85e-3)
        ok = (r_pre > 3.0) and (r_post < 0.3) and (f_post > 3.0) and (spk_post < 0.2)
        return ok, f"RLY={r_pre:.1f}->{r_post:.1f}V, FLT={f_post:.1f}V, SPK_post={spk_post:.2f}V"

    return build_and_run(215, SUITE, "speaker_dc_offset_protect", "Speaker DC-offset protection relay", c_code, netlist, 4, verify)


def ex216_audio_limiter() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=limiting active */
    adc1_init();
    dac_init_dual();
    uint32_t gain = 3800U;
    uint32_t last_g = 0xFFFFU;
    for (;;) {
        uint32_t level = adc1_read(0U);
        if (level > 2482U) { /* > 2.0V -> fast attack reduce gain */
            if (gain > 1200U) gain = (gain > 1600U) ? (gain - 400U) : 1200U;
            GPIOA_ODR = 1UL;
        } else { /* slow release back toward unity */
            if (gain < 3800U) gain += 40U;
            GPIOA_ODR = 0UL;
        }
        if (gain != last_g) {
            DAC_DHR12R1 = gain;
            last_g = gain;
        }
        delay_loops(15U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex216: Audio limiter fast-attack / slow-release gain reducer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_lim] null mcu
a_out [d_lim] [v_lim] d2a
R0 v_lim 0 100k

* Loud burst from 0.25m..0.55m
Vlvl v_lvl 0 PULSE(0.8 2.8 0.25m 5u 5u 0.3m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lvl] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_gain jit_dac0
Rg v_gain 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lvl) v(v_gain) v(v_lim)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vlvl, vgain, vlim = ys
        g_pre = avg_in(t, vgain, 0.05e-3, 0.2e-3)
        g_att = avg_in(t, vgain, 0.35e-3, 0.52e-3)
        lim_att = avg_in(t, vlim, 0.3e-3, 0.5e-3)
        ok = (g_pre > 2.5) and (g_att < g_pre - 1.0) and (lim_att > 3.0)
        return ok, f"gain pre={g_pre:.2f}V, attack={g_att:.2f}V, lim_LED={lim_att:.1f}V"

    return build_and_run(216, SUITE, "audio_limiter", "Audio limiter fast-attack/slow-release", c_code, netlist, 3, verify)


def ex217_karplus_strong_pluck() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL;
    dac_init_dual();

    uint16_t buf[8] = { 3800U, 900U, 3500U, 1100U, 3200U, 1300U, 2900U, 1500U };
    uint32_t idx = 0U;
    for (;;) {
        uint32_t nxt = (idx + 1U) & 7U;
        uint32_t avg = (buf[idx] + buf[nxt]) >> 1;
        buf[idx] = (uint16_t)avg;
        DAC_DHR12R1 = avg;
        GPIOA_ODR = (idx == 0U) ? 1UL : 0UL;
        delay_loops(45U);
        idx = nxt;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex217: Karplus-Strong plucked-string decaying DAC waveform
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sync] null mcu
a_out [d_sync] [v_sync] d2a
R0 v_sync 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_ks jit_dac0
Rks v_ks 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ks) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vks, vsync = ys
        p_early = ptp_in(t, vks, 0.0, 0.25e-3)
        p_late = ptp_in(t, vks, 0.55e-3, 0.9e-3)
        p_sync = ptp_in(t, vsync, 0.0, 0.9e-3)
        ok = (p_early > 0.8) and (p_late < p_early * 0.6) and (p_sync > 3.0)
        return ok, f"early p2p={p_early:.2f}V, late p2p={p_late:.2f}V, sync={p_sync:.1f}V"

    return build_and_run(217, SUITE, "karplus_strong_pluck", "Karplus-Strong plucked-string DAC", c_code, netlist, 2, verify)


def ex218_dual_dac_fm_synth() -> ExampleResult:
    c_code = f"""#include "stm32f103_common.h"

{_SINE16_C}

void app_main(void) {{
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL;
    dac_init_dual();
    uint32_t m_idx = 0U;
    uint32_t c_phase = 0U;
    for (;;) {{
        uint32_t mod = kSine16[m_idx & 15U];
        DAC_DHR12R2 = mod; /* modulator output */
        uint32_t step = 1U + (mod >> 11); /* FM phase increment */
        c_phase += step;
        DAC_DHR12R1 = kSine16[c_phase & 15U]; /* carrier output */
        GPIOA_ODR = (c_phase & 8U) ? 1UL : 0UL;
        delay_loops(12U);
        m_idx++;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex218: Dual-DAC FM synthesis modulator (vioarm_dac0 + vioarm_dac1)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sync] null mcu
a_out [d_sync] [v_sync] d2a
R0 v_sync 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_car jit_dac0
a_dac1 [v_zero] v_mod jit_dac1
Rc v_car 0 100k
Rm v_mod 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_car) v(v_mod) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vc, vm, vs = ys
        pc = ptp_in(t, vc, 50e-6, 0.9e-3)
        pm = ptp_in(t, vm, 50e-6, 0.9e-3)
        ps = ptp_in(t, vs, 50e-6, 0.9e-3)
        ok = (pc > 1.5) and (pm > 1.5) and (ps > 3.0)
        return ok, f"Carrier p2p={pc:.2f}V, Mod p2p={pm:.2f}V, sync={ps:.1f}V"

    return build_and_run(218, SUITE, "dual_dac_fm_synth", "Dual-DAC FM synthesis modulator", c_code, netlist, 3, verify)


def ex219_headphone_jack_mute() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    /* PA0=jack detect input, PA1=speaker enable, PA2=headphone enable */
    GPIOA_CRL = 0x00000224UL;
    for (;;) {
        uint32_t plugged = GPIOA_IDR & 1U;
        GPIOA_ODR = plugged ? (1UL << 2) : (1UL << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex219: Headphone jack insertion sense & speaker mute switch
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)

Vjack v_jack 0 PULSE(0 3.3 0.4m 2u 2u 0.6m 2m)
a_in [v_jack] [d_jack] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_jack] [d_spk d_hp] null mcu
a_out [d_spk d_hp] [v_spk_en v_hp_en] d2a
R0 v_spk_en 0 100k
R1 v_hp_en 0 100k

Vaud v_aud 0 SIN(0 1.5 15k)
S_spk v_aud v_spk v_spk_en 0 sw1
S_hp  v_aud v_hp  v_hp_en  0 sw1
Rsp v_spk 0 10k
Rhp v_hp  0 10k

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_jack) v(v_spk) v(v_hp) v(v_spk_en)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vjack, vspk, vhp, vspken = ys
        sp_pre = ptp_in(t, vspk, 0.05e-3, 0.35e-3)
        sp_post = ptp_in(t, vspk, 0.45e-3, 0.78e-3)
        hp_pre = ptp_in(t, vhp, 0.05e-3, 0.35e-3)
        hp_post = ptp_in(t, vhp, 0.45e-3, 0.78e-3)
        ok = (sp_pre > 2.5) and (sp_post < 0.2) and (hp_pre < 0.2) and (hp_post > 2.5)
        return ok, f"SPK={sp_pre:.2f}->{sp_post:.2f}Vpp, HP={hp_pre:.2f}->{hp_post:.2f}Vpp"

    return build_and_run(219, SUITE, "headphone_jack_mute", "Headphone jack sense & speaker mute", c_code, netlist, 4, verify)


def ex220_clap_switch_relay() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    /* PA0=mic clap comparator in, PA1=relay toggle out */
    GPIOA_CRL = 0x00000024UL;
    uint32_t prev = 0U;
    uint32_t state = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            state ^= 1U;
            GPIOA_ODR = state ? (1UL << 1) : 0U;
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex220: Sound-activated clap-switch toggle relay
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)

* Two clap pulses at 0.2m and 0.55m
Vclap v_clap 0 PWL(0 0 0.19m 0 0.20m 3.3 0.24m 3.3 0.25m 0 0.54m 0 0.55m 3.3 0.59m 3.3 0.60m 0)
a_in [v_clap] [d_clap] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_clap] [d_rly] null mcu
a_out [d_rly] [v_rly] d2a
Rr v_rly 0 100k

Vlamp v_src 0 DC 12
S1 v_src v_load v_rly 0 sw1
Rl v_load 0 100

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_clap) v(v_rly) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vclap, vrly, vload = ys
        r0 = avg_in(t, vrly, 0.05e-3, 0.15e-3)
        r1 = avg_in(t, vrly, 0.30e-3, 0.48e-3)
        r2 = avg_in(t, vrly, 0.65e-3, 0.78e-3)
        ok = (r0 < 0.3) and (r1 > 3.0) and (r2 < 0.3)
        return ok, f"RLY states={r0:.1f}->{r1:.1f}->{r2:.1f}V"

    return build_and_run(220, SUITE, "clap_switch_relay", "Sound-activated clap-switch relay", c_code, netlist, 3, verify)


def ex221_intercom_ptt_switch() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    /* PA0=PTT button in, PA1=TX enable, PA2=RX enable */
    GPIOA_CRL = 0x00000224UL;
    for (;;) {
        uint32_t ptt = GPIOA_IDR & 1U;
        GPIOA_ODR = ptt ? (1UL << 1) : (1UL << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex221: Intercom push-to-talk (PTT) half-duplex TX/RX switch
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)

Vptt v_ptt 0 PULSE(0 3.3 0.35m 2u 2u 0.45m 2m)
a_in [v_ptt] [d_ptt] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_ptt] [d_tx d_rx] null mcu
a_out [d_tx d_rx] [v_tx v_rx] d2a
R0 v_tx 0 100k
R1 v_rx 0 100k

Vmic v_mic 0 SIN(0 1.2 15k)
S_tx v_mic v_bus v_tx 0 sw1
Rbus v_bus 0 10k

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ptt) v(v_tx) v(v_rx) v(v_bus)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vptt, vtx, vrx, vbus = ys
        tx0 = avg_in(t, vtx, 0.05e-3, 0.3e-3)
        rx0 = avg_in(t, vrx, 0.05e-3, 0.3e-3)
        tx1 = avg_in(t, vtx, 0.45e-3, 0.75e-3)
        rx1 = avg_in(t, vrx, 0.45e-3, 0.75e-3)
        b0 = ptp_in(t, vbus, 0.05e-3, 0.3e-3)
        b1 = ptp_in(t, vbus, 0.45e-3, 0.75e-3)
        ok = (tx0 < 0.3) and (rx0 > 3.0) and (tx1 > 3.0) and (rx1 < 0.3) and (b0 < 0.2) and (b1 > 1.8)
        return ok, f"TX={tx0:.1f}->{tx1:.1f}V, RX={rx0:.1f}->{rx1:.1f}V, bus={b0:.2f}->{b1:.2f}Vpp"

    return build_and_run(221, SUITE, "intercom_ptt_switch", "Intercom PTT half-duplex TX/RX switch", c_code, netlist, 4, verify)


def ex222_siren_sweep_oscillator() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 siren output */
    uint32_t half_per = 18U;
    int32_t dir = -1;
    uint32_t tog = 0U;
    for (;;) {
        tog ^= 1U;
        GPIOA_ODR = tog;
        delay_loops(half_per);
        if ((tog & 1U) == 0U) {
            if (dir < 0) {
                if (half_per > 4U) half_per -= 2U;
                else dir = 1;
            } else {
                if (half_per < 18U) half_per += 2U;
                else dir = -1;
            }
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex222: Siren wail/yelp frequency-sweep oscillator (PA0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sir] null mcu
a_out [d_sir] [v_sir] d2a
R0 v_sir 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sir)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        (vsir,) = ys
        edges = _rising_edges(t, vsir, 1.65, 0.0, 0.9e-3)
        p = ptp_in(t, vsir, 0.0, 0.9e-3)
        ok = (edges >= 4) and (p > 3.0)
        return ok, f"siren_edges={edges}, p2p={p:.2f}V"

    return build_and_run(222, SUITE, "siren_sweep_oscillator", "Siren wail/yelp sweep oscillator", c_code, netlist, 1, verify)


def ex223_audio_ducking_sidechain() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=ducking active */
    adc1_init();
    dac_init_dual();
    uint32_t last_g = 0xFFFFU;
    for (;;) {
        uint32_t voice = adc1_read(0U);
        uint32_t g = (voice > 1861U) ? 800U : 3800U; /* voice lowers music gain */
        if (g != last_g) {
            DAC_DHR12R1 = g;
            last_g = g;
        }
        GPIOA_ODR = (voice > 1861U) ? 1UL : 0UL;
        delay_loops(15U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex223: Audio ducking sidechain attenuator (voice lowers music)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_duck] null mcu
a_out [d_duck] [v_duck] d2a
R0 v_duck 0 100k

* Voice detector goes HIGH at 0.35m..0.75m
Vvox v_vox 0 PULSE(0.3 2.7 0.35m 5u 5u 0.4m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_vox] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_mgain jit_dac0

Vmus v_mus 0 SIN(0 1.5 15k)
B_out v_out 0 V=(V(v_mus) * (V(v_mgain) / 3.3))
Rout v_out 0 100k

.tran 2u 0.85m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vox) v(v_mgain) v(v_out) v(v_duck)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vvox, vmg, vout, vduck = ys
        p_pre = ptp_in(t, vout, 0.05e-3, 0.3e-3)
        p_mid = ptp_in(t, vout, 0.42e-3, 0.72e-3)
        d_mid = avg_in(t, vduck, 0.42e-3, 0.72e-3)
        ok = (p_pre > 2.0) and (p_mid < p_pre * 0.45) and (d_mid > 3.0)
        return ok, f"music pre={p_pre:.2f}Vpp, ducked={p_mid:.2f}Vpp, duck_pin={d_mid:.1f}V"

    return build_and_run(223, SUITE, "audio_ducking_sidechain", "Audio ducking sidechain attenuator", c_code, netlist, 4, verify)


def ex224_subwoofer_phase_invert() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    /* PA0=phase select input, PA1=normal, PA2=invert */
    GPIOA_CRL = 0x00000224UL;
    for (;;) {
        uint32_t inv = GPIOA_IDR & 1U;
        GPIOA_ODR = inv ? (1UL << 2) : (1UL << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex224: Sub-woofer low-pass crossover phase-invert switch
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)

Vph v_ph 0 PULSE(0 3.3 0.45m 2u 2u 0.6m 2m)
a_in [v_ph] [d_ph] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_ph] [d_nrm d_inv] null mcu
a_out [d_nrm d_inv] [v_nrm v_inv] d2a
R0 v_nrm 0 100k
R1 v_inv 0 100k

* Low-pass crossover feeding normal (+1) and inverted (-1) branches
Vsub v_src 0 SIN(0 1.5 10k)
Rlp v_src v_lp 1k
Clp v_lp 0 10n
B_neg v_lp_neg 0 V=(-V(v_lp))
S_nrm v_lp v_out v_nrm 0 sw1
S_inv v_lp_neg v_out v_inv 0 sw1
Ro v_out 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lp) v(v_out) v(v_inv)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vlp, vout, vinv = ys
        m_pre = (t >= 0.05e-3) & (t <= 0.4e-3)
        m_post = (t >= 0.52e-3) & (t <= 0.85e-3)
        corr_pre = float(np.corrcoef(vlp[m_pre], vout[m_pre])[0, 1])
        corr_post = float(np.corrcoef(vlp[m_post], vout[m_post])[0, 1])
        ok = (corr_pre > 0.9) and (corr_post < -0.9)
        return ok, f"corr_pre={corr_pre:+.3f}, corr_post={corr_post:+.3f}"

    return build_and_run(224, SUITE, "subwoofer_phase_invert", "Sub-woofer crossover phase-invert switch", c_code, netlist, 3, verify)


def ex225_vu_peak_hold_bargraph() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002222UL; /* PA0..PA3 VU bargraph */
    adc1_init();
    uint32_t peak = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        if (v > peak) {
            peak = v;
        } else if (peak > 120U) {
            peak -= 120U; /* decay timer step */
        } else {
            peak = 0U;
        }
        uint32_t bar = 0U;
        if (peak > 620U)  bar |= (1UL << 0); /* > 0.5V */
        if (peak > 1241U) bar |= (1UL << 1); /* > 1.0V */
        if (peak > 1861U) bar |= (1UL << 2); /* > 1.5V */
        if (peak > 2482U) bar |= (1UL << 3); /* > 2.0V */
        GPIOA_ODR = bar;
        delay_loops(10U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex225: VU peak-hold bargraph with decay timer (PA0..PA3)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_b0 d_b1 d_b2 d_b3] null mcu
a_out [d_b0 d_b1 d_b2 d_b3] [v_b0 v_b1 v_b2 v_b3] d2a
R0 v_b0 0 100k
R1 v_b1 0 100k
R2 v_b2 0 100k
R3 v_b3 0 100k

* Short loud audio peak burst 0.1m..0.25m, then silence to verify peak hold + decay
Vvu v_vu 0 PULSE(0.2 2.9 0.1m 5u 5u 0.15m 2m)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_vu] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vu) v(v_b0) v(v_b1) v(v_b2) v(v_b3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vvu, b0, b1, b2, b3 = ys
        hi_during = (avg_in(t, b3, 0.15e-3, 0.25e-3) > 2.5)
        hold_after = (val_at(t, b3, 0.30e-3) > 2.5) or (val_at(t, b2, 0.35e-3) > 2.5)
        decayed_end = (avg_in(t, b3, 0.78e-3, 0.89e-3) < 0.3)
        ok = hi_during and hold_after and decayed_end
        return ok, f"b3_during={hi_during}, hold_after={hold_after}, b3_decayed={decayed_end}"

    return build_and_run(225, SUITE, "vu_peak_hold_bargraph", "VU peak-hold bargraph w/ decay", c_code, netlist, 5, verify)


RUNNERS = [
    ex201_fuzz_diode_clipper,
    ex202_tremolo_lfo_modulator,
    ex203_wah_envelope_follower,
    ex204_3band_eq_monitor,
    ex205_class_d_pwm_lc,
    ex206_phantom_power_protect,
    ex207_stereo_balance_panner,
    ex208_audio_crossfader_ab,
    ex209_sub_octave_divider,
    ex210_ring_modulator_monitor,
    ex211_white_noise_lfsr_dac,
    ex212_chord_arpeggiator,
    ex213_metronome_accent_beat,
    ex214_guitar_tuner_leds,
    ex215_speaker_dc_offset_protect,
    ex216_audio_limiter,
    ex217_karplus_strong_pluck,
    ex218_dual_dac_fm_synth,
    ex219_headphone_jack_mute,
    ex220_clap_switch_relay,
    ex221_intercom_ptt_switch,
    ex222_siren_sweep_oscillator,
    ex223_audio_ducking_sidechain,
    ex224_subwoofer_phase_invert,
    ex225_vu_peak_hold_bargraph,
]


if __name__ == "__main__":
    results = run_suite(SUITE, RUNNERS)
    sys.exit(0 if all(r.passed for r in results) else 1)
