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


# ---------------------------------------------------------------------------
# 018: Bidirectional H-bridge DC motor FWD/REV/Brake + overcurrent trip
# ---------------------------------------------------------------------------
def ex018() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    GPIOA_CRL = 0x00000244UL; /* PA0, PA1 input; PA2 output */
    GPIOB_CRL = 0x00000022UL; /* PB0, PB1 output */
    GPIOA_ODR = 0U;
    GPIOB_ODR = 0U;
    adc1_init();

    uint32_t fault = 0U;
    for (;;) {
        uint32_t isense = adc1_read(0U);
        if (isense > 2730U) { /* > 2.20 V overcurrent trip */
            fault = 1U;
        }
        uint32_t idr = GPIOA_IDR;
        uint32_t fwd = (idr >> 0) & 1U;
        uint32_t rev = (idr >> 1) & 1U;
        if (fault || (fwd && rev)) {
            GPIOB_ODR = 0U; /* Brake / safe coast */
        } else if (fwd) {
            GPIOB_ODR = (1UL << 0);
        } else if (rev) {
            GPIOB_ODR = (1UL << 1);
        } else {
            GPIOB_ODR = 0U;
        }
        GPIOA_ODR = (fault << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex018: Bidirectional H-Bridge DC Motor FWD/REV/Brake + OC Trip
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vfwd v_fwd 0 PWL(0 0  49u 0  50u 3.3  300u 3.3  301u 0  749u 0  750u 3.3  1m 3.3)
Vrev v_rev 0 PWL(0 0  399u 0 400u 3.3 650u 3.3  651u 0  1m 0)
a_in [v_fwd v_rev] [d_fwd d_rev] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1;PA2"] delay=1n)
a_mcu [d_fwd d_rev] [d_in1 d_in2 d_flt] null mcu
a_out [d_in1 d_in2 d_flt] [v_in1 v_in2 v_flt] d2a
R1 v_in1 0 100k
R2 v_in2 0 100k
R3 v_flt 0 100k

E_va v_a 0 VALUE={{12.0 * (V(v_in1) / 3.3)}}
E_vb v_b 0 VALUE={{12.0 * (V(v_in2) / 3.3)}}
Rmot v_a v_m1 6
Lmot v_m1 v_b 400u

Vis_stall v_stall 0 PWL(0 0  819u 0  820u 2.6  1m 2.6)
B_is v_isense 0 V=abs(V(v_a, v_m1))/6.0 + V(v_stall)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_isense] v_is_m jit_adc0
Rm0 v_is_m 0 1Meg

B_vmot v_mot 0 V=V(v_a) - V(v_b)

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mot) v(v_isense) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mot, _v_is, v_flt = ys
        fwd_v = val_at(t, v_mot, 200e-6)
        rev_v = val_at(t, v_mot, 550e-6)
        post_v = val_at(t, v_mot, 900e-6)
        flt_hi = val_at(t, v_flt, 900e-6)
        ok = (fwd_v > 10.0) and (rev_v < -10.0) and (abs(post_v) < 0.5) and (flt_hi > 3.0)
        return ok, f"FWD={fwd_v:+.1f}V REV={rev_v:+.1f}V Brake={post_v:.1f}V FLT={flt_hi:.1f}V"

    return build_and_run(
        18, SUITE_NAME, "hbridge_fwd_rev_brake",
        "H-bridge FWD/REV/Brake + OC trip",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 019: Soft-start DC motor PWM ramp limiter
# ---------------------------------------------------------------------------
def ex019() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 output */

    uint32_t duty = 4U;
    for (;;) {
        for (uint32_t s = 0U; s < 32U; s++) {
            GPIOA_ODR = (s < duty) ? 1U : 0U;
            __asm__ volatile("nop");
        }
        if (duty < 29U) {
            duty += 3U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex019: Soft-Start DC Motor PWM Ramp Limiter
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu
a_out [d_pwm] [v_pwm] d2a
Rp v_pwm 0 100k

* RC average filter of PWM gate
Rf v_pwm v_avg 10k
Cf v_avg 0 10n

* Low-side NMOS driving 12V DC motor RL load + flyback diode
V12 v_12 0 DC 12
Lmot v_12 v_mn 500u
Rmot v_mn v_md 10
Dfly v_md v_12 dmod
.model dmod D(Is=1e-9 N=1.5)
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)
Smot v_md 0 v_pwm 0 sw_nmos

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pwm) v(v_avg) v(v_md)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_pwm, v_avg, _v_md = ys
        early = avg_in(t, v_avg, 50e-6, 250e-6)
        mid = avg_in(t, v_avg, 450e-6, 650e-6)
        late = avg_in(t, v_avg, 900e-6, 1150e-6)
        ok = (mid > early + 0.1) and (late > mid + 0.1) and (late - early > 1.0)
        return ok, f"early={early:.2f}V mid={mid:.2f}V late={late:.2f}V"

    return build_and_run(
        19, SUITE_NAME, "soft_start_pwm",
        "Soft-start DC motor PWM ramp limiter",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 020: Closed-loop DC motor back-EMF speed governor
# ---------------------------------------------------------------------------
def ex020() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 PWM output */
    adc1_init();

    const int32_t setpoint = 2048; /* ~1.65 V target back-EMF */
    for (;;) {
        int32_t bemf = (int32_t)adc1_read(0U);
        int32_t err = setpoint - bemf;
        int32_t duty = 32 + (err >> 5);
        if (duty < 6) duty = 6;
        if (duty > 58) duty = 58;
        uint32_t ud = (uint32_t)duty;
        for (uint32_t s = 0U; s < 64U; s++) {
            GPIOA_ODR = (s < ud) ? 1U : 0U;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex020: Closed-Loop DC Motor Back-EMF Speed Governor
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu
a_out [d_pwm] [v_pwm] d2a
Rp v_pwm 0 100k

* Motor electrical/mechanical RC plant producing speed/BEMF voltage
Rm v_pwm v_spd 10k
Cm v_spd 0 10n

* Load disturbance dips observed back-EMF at 500..900us
Vload v_load 0 PWL(0 0  499u 0  500u 1.2  900u 1.2  901u 0  1.2m 0)
B_bemf v_bemf 0 V=max(0, V(v_spd) - V(v_load))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bemf] v_bemf_m jit_adc0
Rm0 v_bemf_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pwm) v(v_spd) v(v_bemf)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_pwm, v_spd, v_bemf = ys
        base_spd = avg_in(t, v_spd, 200e-6, 450e-6)
        load_spd = avg_in(t, v_spd, 600e-6, 850e-6)
        bemf_base = avg_in(t, v_bemf, 200e-6, 450e-6)
        ok = (load_spd > base_spd + 0.3) and (1.1 < bemf_base < 2.2)
        return ok, f"baseSpd={base_spd:.2f}V loadSpd={load_spd:.2f}V bemfBase={bemf_base:.2f}V"

    return build_and_run(
        20, SUITE_NAME, "bemf_governor",
        "Closed-loop back-EMF speed governor",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 021: Unipolar stepper motor 4-phase full-step sequencer (PB0..PB3 -> 4 RL coils)
# ---------------------------------------------------------------------------
def ex021() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

static const uint8_t FULL_STEP[4] = {0x03U, 0x06U, 0x0CU, 0x09U};

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3); /* GPIOB */
    GPIOB_CRL = 0x00002222UL;  /* PB0..PB3 push-pull output */
    uint32_t idx = 0U;
    for (;;) {
        GPIOB_ODR = FULL_STEP[idx & 3U];
        idx++;
        delay_loops(25U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex021: Unipolar Stepper 4-Phase Full-Step Sequencer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a
R0 v0 0 100k
R1 v1 0 100k
R2 v2 0 100k
R3 v3 0 100k

V12 v_12 0 DC 12
.model dmod D(Is=1e-9 N=1.5)
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)

La v_12 na 200u
Ra na da 10
Da da v_12 dmod
Sa da 0 v0 0 sw_nmos

Lb v_12 nb 200u
Rb nb db 10
Db db v_12 dmod
Sb db 0 v1 0 sw_nmos

Lc v_12 nc 200u
Rc nc dc 10
Dc dc v_12 dmod
Sc dc 0 v2 0 sw_nmos

Ld v_12 nd 200u
Rd nd dd 10
Dd dd v_12 dmod
Sd dd 0 v3 0 sw_nmos

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v0) v(v1) v(v2) v(v3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        ptps = [ptp_in(t, y, 0.0, 1.2e-3) for y in ys]
        avgs = [avg_in(t, y, 0.0, 1.2e-3) for y in ys]
        ok = all(p > 2.5 for p in ptps) and all(1.0 < a < 2.3 for a in avgs)
        return ok, " ".join(f"P{i}={avgs[i]:.2f}V" for i in range(4))

    return build_and_run(
        21, SUITE_NAME, "stepper_full_step",
        "Stepper 4-phase full-step sequencer",
        c_code, netlist, 4, verify,
    )


# ---------------------------------------------------------------------------
# 022: Unipolar stepper motor 8-step half-step sequencer (PB0..PB3)
# ---------------------------------------------------------------------------
def ex022() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

static const uint8_t HALF_STEP[8] = {
    0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x0CU, 0x08U, 0x09U
};

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3); /* GPIOB */
    GPIOB_CRL = 0x00002222UL;  /* PB0..PB3 push-pull output */
    uint32_t idx = 0U;
    for (;;) {
        GPIOB_ODR = HALF_STEP[idx & 7U];
        idx++;
        delay_loops(12U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex022: Unipolar Stepper 8-Step Half-Step Sequencer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a
R0 v0 0 100k
R1 v1 0 100k
R2 v2 0 100k
R3 v3 0 100k

V12 v_12 0 DC 12
.model dmod D(Is=1e-9 N=1.5)
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)

La v_12 na 200u
Ra na da 10
Da da v_12 dmod
Sa da 0 v0 0 sw_nmos

Lb v_12 nb 200u
Rb nb db 10
Db db v_12 dmod
Sb db 0 v1 0 sw_nmos

Lc v_12 nc 200u
Rc nc dc 10
Dc dc v_12 dmod
Sc dc 0 v2 0 sw_nmos

Ld v_12 nd 200u
Rd nd dd 10
Dd dd v_12 dmod
Sd dd 0 v3 0 sw_nmos

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v0) v(v1) v(v2) v(v3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        ptps = [ptp_in(t, y, 0.0, 1.2e-3) for y in ys]
        avgs = [avg_in(t, y, 0.0, 1.2e-3) for y in ys]
        # 3/8 * 3.3V = 1.24V expected average per phase
        ok = all(p > 2.5 for p in ptps) and all(0.7 < a < 1.9 for a in avgs)
        return ok, " ".join(f"P{i}={avgs[i]:.2f}V" for i in range(4))

    return build_and_run(
        22, SUITE_NAME, "stepper_half_step",
        "Stepper 8-step half-step sequencer",
        c_code, netlist, 4, verify,
    )


# ---------------------------------------------------------------------------
# 023: 3-phase BLDC 6-step trapezoidal commutation (PB0..PB5)
# ---------------------------------------------------------------------------
def ex023() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

/* PB0=AH, PB1=AL, PB2=BH, PB3=BL, PB4=CH, PB5=CL */
static const uint8_t BLDC_6STEP[6] = {
    0x09U, /* AH + BL */
    0x21U, /* AH + CL */
    0x24U, /* BH + CL */
    0x06U, /* BH + AL */
    0x12U, /* CH + AL */
    0x18U, /* CH + BL */
};

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3); /* GPIOB */
    GPIOB_CRL = 0x00222222UL;  /* PB0..PB5 push-pull output */
    uint32_t idx = 0U;
    for (;;) {
        GPIOB_ODR = BLDC_6STEP[idx];
        idx = (idx + 1U) % 6U;
        delay_loops(15U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex023: 3-Phase BLDC 6-Step Trapezoidal Commutation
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

* Behavioral 3-phase bridge driving star-connected RL windings
B_u v_u 0 V=6.0 + 6.0*(V(vah)/3.3) - 6.0*(V(val)/3.3)
B_v v_v 0 V=6.0 + 6.0*(V(vbh)/3.3) - 6.0*(V(vbl)/3.3)
B_w v_w 0 V=6.0 + 6.0*(V(vch)/3.3) - 6.0*(V(vcl)/3.3)
Ru v_u nu 10
Lu nu nstar 200u
Rv v_v nv 10
Lv nv nstar 200u
Rw v_w nw 10
Lw nw nstar 200u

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
        no_shoot = (shoot_a < 2.0) and (shoot_b < 2.0) and (shoot_c < 2.0)
        ok = all(p > 2.5 for p in ptps) and no_shoot
        return ok, f"all6Toggle={all(p > 2.5 for p in ptps)} maxShoot={max(shoot_a, shoot_b, shoot_c):.2f}"

    return build_and_run(
        23, SUITE_NAME, "bldc_6step",
        "3-phase BLDC 6-step commutation",
        c_code, netlist, 6, verify,
    )


# ---------------------------------------------------------------------------
# 024: 3-phase sine SPWM inverter bridge (PA0..PA2 filtered 3-phase waveforms)
# ---------------------------------------------------------------------------
def ex024() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

static const uint8_t SINE16[16] = {
    16U, 22U, 26U, 29U, 30U, 29U, 26U, 22U,
    16U, 10U,  6U,  3U,  2U,  3U,  6U, 10U
};

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0..PA2 push-pull output */
    uint32_t idx = 0U;
    for (;;) {
        uint32_t da = SINE16[idx & 15U];
        uint32_t db = SINE16[(idx + 5U) & 15U];
        uint32_t dc = SINE16[(idx + 11U) & 15U];
        for (uint32_t s = 0U; s < 32U; s++) {
            uint32_t odr = 0U;
            if (s < da) odr |= (1UL << 0);
            if (s < db) odr |= (1UL << 1);
            if (s < dc) odr |= (1UL << 2);
            GPIOA_ODR = odr;
            __asm__ volatile("nop");
        }
        idx++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex024: 3-Phase Sine SPWM Inverter Bridge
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
        ok = all(p > 0.8 for p in ptps)
        return ok, f"ptpA={ptps[0]:.2f}V ptpB={ptps[1]:.2f}V ptpC={ptps[2]:.2f}V"

    return build_and_run(
        24, SUITE_NAME, "spwm_3phase",
        "3-phase sine SPWM inverter bridge",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 025: Potentiometer-controlled proportional RC servo actuator
# ---------------------------------------------------------------------------
def ex025() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 push-pull output */
    adc1_init();

    for (;;) {
        uint32_t pot = adc1_read(0U);
        uint32_t duty = 6U + ((pot * 52U) >> 12);
        for (uint32_t s = 0U; s < 64U; s++) {
            GPIOA_ODR = (s < duty) ? 1U : 0U;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex025: Potentiometer-Controlled Proportional RC Servo Actuator
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu
a_out [d_pwm] [v_pwm] d2a

Vpot v_pot 0 PWL(0 0.3  150u 0.3  850u 3.0  1m 3.0)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pot] v_pot_m jit_adc0
Rm0 v_pot_m 0 1Meg

Rint v_pwm v_pos 10k
Cint v_pos 0 10n

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pot) v(v_pos)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_pot, v_pos = ys
        low = avg_in(t, v_pos, 80e-6, 200e-6)
        high = avg_in(t, v_pos, 820e-6, 980e-6)
        ok = (low < 0.9) and (high > 2.2) and (high - low > 1.3)
        return ok, f"low={low:.2f}V high={high:.2f}V"

    return build_and_run(
        25, SUITE_NAME, "rc_servo_pot",
        "Potentiometer RC servo actuator",
        c_code, netlist, 2, verify,
    )


# ---------------------------------------------------------------------------
# 026: Dual-axis pan/tilt proportional servo controller (vioarm_adc0, vioarm_adc1 -> PA0, PA1)
# ---------------------------------------------------------------------------
def ex026() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0, PA1 push-pull output */
    adc1_init();

    for (;;) {
        uint32_t pan = adc1_read(0U);
        uint32_t tilt = adc1_read(1U);
        uint32_t d_pan = 6U + ((pan * 52U) >> 12);
        uint32_t d_tilt = 6U + ((tilt * 52U) >> 12);
        for (uint32_t s = 0U; s < 64U; s++) {
            uint32_t odr = 0U;
            if (s < d_pan) odr |= (1UL << 0);
            if (s < d_tilt) odr |= (1UL << 1);
            GPIOA_ODR = odr;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex026: Dual-Axis Pan/Tilt Proportional Servo Controller
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pan d_tilt] null mcu
a_out [d_pan d_tilt] [v_pan_pwm v_tilt_pwm] d2a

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

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pan) v(v_tilt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pan, v_tilt = ys
        p0 = avg_in(t, v_pan, 80e-6, 200e-6)
        p1 = avg_in(t, v_pan, 820e-6, 980e-6)
        t0 = avg_in(t, v_tilt, 80e-6, 200e-6)
        t1 = avg_in(t, v_tilt, 820e-6, 980e-6)
        ok = (p1 > p0 + 1.0) and (t0 > t1 + 1.0)
        return ok, f"Pan {p0:.2f}->{p1:.2f}V Tilt {t0:.2f}->{t1:.2f}V"

    return build_and_run(
        26, SUITE_NAME, "dual_pan_tilt",
        "Dual-axis pan/tilt servo controller",
        c_code, netlist, 2, verify,
    )


# ---------------------------------------------------------------------------
# 027: Solenoid peak-and-hold driver (100% pull-in -> ~40% hold PWM)
# ---------------------------------------------------------------------------
def ex027() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 solenoid driver */

    /* Pull-in phase: 100% ON */
    GPIOA_ODR = 1U;
    delay_loops(350U);

    /* Hold phase: ~40% duty cycle PWM (26/64) */
    for (;;) {
        for (uint32_t s = 0U; s < 64U; s++) {
            GPIOA_ODR = (s < 26U) ? 1U : 0U;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex027: Solenoid Peak-and-Hold Driver
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sol] null mcu
a_out [d_sol] [v_sol] d2a
Rg v_sol 0 100k

Rf v_sol v_avg 10k
Cf v_avg 0 5n

V12 v_12 0 DC 12
Lsol v_12 ns 500u
Rsol ns nd 10
Dfly nd v_12 dmod
.model dmod D(Is=1e-9 N=1.5)
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)
Ssol nd 0 v_sol 0 sw_nmos

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sol) v(v_avg) v(nd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v_sol, v_avg, _v_nd = ys
        peak = avg_in(t, v_avg, 100e-6, 250e-6)
        hold = avg_in(t, v_avg, 650e-6, 950e-6)
        ok = (peak > 2.8) and (0.9 < hold < 1.9)
        return ok, f"peak={peak:.2f}V hold={hold:.2f}V"

    return build_and_run(
        27, SUITE_NAME, "solenoid_peak_hold",
        "Solenoid peak-and-hold driver",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 028: Relay coil driver with flyback diode clamp & input debounce
# ---------------------------------------------------------------------------
def ex028() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000024UL;  /* PA0 input, PA1 relay output */
    GPIOA_ODR = 0U;

    uint32_t stable = 0U;
    uint32_t cnt = 0U;
    for (;;) {
        uint32_t btn = GPIOA_IDR & 1U;
        if (btn != stable) {
            cnt++;
            if (cnt >= 25U) {
                stable = btn;
                cnt = 0U;
            }
        } else {
            cnt = 0U;
        }
        GPIOA_ODR = (stable << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex028: Relay Coil Driver with Flyback Diode Clamp & Debounce
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

* Glitch pulses before steady press at 300us, then release at 750us
Vbtn v_btn 0 PWL(0 0  49u 0  50u 3.3  65u 0  119u 0  120u 3.3  135u 0  299u 0  300u 3.3  750u 3.3  751u 0  1m 0)
a_in [v_btn] [d_btn] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_btn] [d_rly] null mcu
a_out [d_rly] [v_rly] d2a
Rg v_rly 0 100k

V12 v_12 0 DC 12
Lrly v_12 nr 1m
Rrly nr nd 20
Dfly nd v_12 dmod
.model dmod D(Is=1e-9 N=1.5)
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)
Srly nd 0 v_rly 0 sw_nmos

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
        max_nd = float(np.max(v_nd))
        ok = (glitch_off < 0.2) and (on_val > 3.0) and (off_val < 0.2) and (max_nd < 15.0)
        return ok, f"glitch={glitch_off:.1f}V on={on_val:.1f}V off={off_val:.1f}V clampMax={max_nd:.2f}V"

    return build_and_run(
        28, SUITE_NAME, "relay_flyback_debounce",
        "Relay driver + flyback clamp + debounce",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 029: Linear voice-coil actuator current controller (vioarm_dac0 ref)
# ---------------------------------------------------------------------------
def ex029() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 in-lock indicator */
    adc1_init();
    dac_init_dual();

    uint32_t last_dac = 0xFFFFFFFFUL;
    uint32_t step = 0U;
    for (;;) {
        uint32_t isense = adc1_read(0U);
        uint32_t target = 600U + ((step & 0x0FU) * 200U); /* ramp ~0.5..2.9 V */
        int32_t err = (int32_t)target - (int32_t)isense;
        int32_t cmd = (int32_t)target + (err >> 2);
        if (cmd < 0) cmd = 0;
        if (cmd > 4095) cmd = 4095;
        uint32_t ucmd = (uint32_t)cmd;
        if (ucmd != last_dac) {
            DAC_DHR12R1 = ucmd;
            last_dac = ucmd;
        }
        GPIOA_ODR = (isense > 1200U) ? 1U : 0U;
        step++;
        delay_loops(10U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex029: Linear Voice-Coil Actuator Current Controller (DAC0 ref)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu
a_out [d_ok] [v_ok] d2a
Rok v_ok 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* Voice-coil RL actuator driven by buffered DAC0 command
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
        "Voice-coil current controller (DAC0)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 030: Piezo buzzer 2-tone alarm modulator (RC acoustic filter)
# ---------------------------------------------------------------------------
def ex030() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 piezo output */

    /* Tone 1: high frequency */
    for (uint32_t i = 0U; i < 16U; i++) {
        GPIOA_ODR = 1U;
        delay_loops(4U);
        GPIOA_ODR = 0U;
        delay_loops(4U);
    }
    /* Tone 2: lower frequency */
    for (;;) {
        GPIOA_ODR = 1U;
        delay_loops(16U);
        GPIOA_ODR = 0U;
        delay_loops(16U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex030: Piezo Buzzer 2-Tone Alarm Modulator
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_bz] null mcu
a_out [d_bz] [v_bz] d2a

Rpiezo v_bz v_pz 1k
Cpiezo v_pz 0 10n

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bz) v(v_pz)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bz, v_pz = ys
        e1 = _rising_edges(t, v_bz, 50e-6, 400e-6)
        e2 = _rising_edges(t, v_bz, 650e-6, 1000e-6)
        p1 = ptp_in(t, v_pz, 50e-6, 400e-6)
        p2 = ptp_in(t, v_pz, 650e-6, 1000e-6)
        ok = (e1 > e2 + 2) and (e2 >= 2) and (p1 > 0.5) and (p2 > 1.0)
        return ok, f"tone1Edges={e1} tone2Edges={e2} pz1={p1:.2f}V pz2={p2:.2f}V"

    return build_and_run(
        30, SUITE_NAME, "piezo_2tone",
        "Piezo buzzer 2-tone alarm modulator",
        c_code, netlist, 2, verify,
    )


# ---------------------------------------------------------------------------
# 031: Haptic ERM vibration motor ramp-up/down envelope
# ---------------------------------------------------------------------------
def ex031() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 ERM PWM output */

    uint32_t duty = 3U;
    int32_t dir = 5;
    for (;;) {
        for (uint32_t s = 0U; s < 32U; s++) {
            GPIOA_ODR = (s < duty) ? 1U : 0U;
            __asm__ volatile("nop");
        }
        int32_t nd = (int32_t)duty + dir;
        if (nd >= 29) { nd = 29; dir = -5; }
        if (nd <= 3)  { nd = 3;  dir = 5; }
        duty = (uint32_t)nd;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex031: Haptic ERM Vibration Motor Ramp-Up/Down Envelope
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_erm] null mcu
a_out [d_erm] [v_erm] d2a
Rg v_erm 0 100k

Rf v_erm v_env 10k
Cf v_env 0 10n

V3 v_3 0 DC 3.3
Lerm v_3 ne 100u
Rerm ne nd 15
Dfly nd v_3 dmod
.model dmod D(Is=1e-9 N=1.5)
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)
Serm nd 0 v_erm 0 sw_nmos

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
        _v_erm, v_env, _v_nd = ys
        early = avg_in(t, v_env, 50e-6, 200e-6)
        peak = float(np.max(v_env[(t >= 200e-6) & (t <= 1.0e-3)]))
        trough = float(np.min(v_env[(t >= 200e-6) & (t <= 1.2e-3)]))
        ok = (peak > early + 0.5) and (peak - trough > 1.2)
        return ok, f"early={early:.2f}V peak={peak:.2f}V trough={trough:.2f}V"

    return build_and_run(
        31, SUITE_NAME, "haptic_erm_envelope",
        "Haptic ERM ramp-up/down envelope",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 032: Electronic throttle body dual redundant TPS plausibility monitor
# ---------------------------------------------------------------------------
def ex032() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 OK_EN, PA1 TPS_FAULT */
    GPIOA_ODR = 1U;
    adc1_init();

    uint32_t fault = 0U;
    for (;;) {
        uint32_t tps1 = adc1_read(0U);
        uint32_t tps2 = adc1_read(1U);
        int32_t sum_err = (int32_t)(tps1 + tps2) - 4095;
        if (sum_err < 0) sum_err = -sum_err;
        if (sum_err > 500) {
            fault = 1U;
        }
        GPIOA_ODR = fault ? (1UL << 1) : (1UL << 0);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex032: Electronic Throttle Body Dual Redundant TPS Monitor
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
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

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_t1) v(v_t2) v(v_ok) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _v1, _v2, v_ok, v_flt = ys
        ok_pre = val_at(t, v_ok, 300e-6)
        flt_pre = val_at(t, v_flt, 300e-6)
        ok_post = val_at(t, v_ok, 800e-6)
        flt_post = val_at(t, v_flt, 800e-6)
        ok = (ok_pre > 3.0) and (flt_pre < 0.2) and (ok_post < 0.2) and (flt_post > 3.0)
        return ok, f"pre(OK={ok_pre:.1f},FLT={flt_pre:.1f}) post(OK={ok_post:.1f},FLT={flt_post:.1f})"

    return build_and_run(
        32, SUITE_NAME, "etb_dual_tps",
        "ETB dual redundant TPS monitor",
        c_code, netlist, 4, verify,
    )


# ---------------------------------------------------------------------------
# 033: Stall-detect power window lift controller (auto-reverse on overcurrent)
# ---------------------------------------------------------------------------
def ex033() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    GPIOA_CRL = 0x00000024UL; /* PA0 UP_CMD input, PA1 STALL_IND output */
    GPIOB_CRL = 0x00000022UL; /* PB0 UP_DRV, PB1 DN_DRV */
    GPIOA_ODR = 0U;
    GPIOB_ODR = 0U;
    adc1_init();

    uint32_t reversing = 0U;
    for (;;) {
        uint32_t isense = adc1_read(0U);
        if (isense > 2730U) { /* > 2.2 V stall overcurrent */
            reversing = 1U;
        }
        uint32_t up = GPIOA_IDR & 1U;
        if (reversing) {
            GPIOB_ODR = (1UL << 1); /* auto-reverse DOWN */
            GPIOA_ODR = (1UL << 1); /* STALL_IND */
        } else if (up) {
            GPIOB_ODR = (1UL << 0); /* lift UP */
            GPIOA_ODR = 0U;
        } else {
            GPIOB_ODR = 0U;
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex033: Stall-Detect Power Window Lift Controller (Auto-Reverse)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vup v_up_cmd 0 PWL(0 0  49u 0  50u 3.3  1m 3.3)
a_in [v_up_cmd] [d_up_cmd] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PA1"] delay=1n)
a_mcu [d_up_cmd] [d_up d_dn d_st] null mcu
a_out [d_up d_dn d_st] [v_up v_dn v_st] d2a
R1 v_up 0 100k
R2 v_dn 0 100k
R3 v_st 0 100k

E_va v_a 0 VALUE={{12.0 * (V(v_up) / 3.3)}}
E_vb v_b 0 VALUE={{12.0 * (V(v_dn) / 3.3)}}
Rmot v_a n1 8
Lmot n1 v_b 300u
B_vmot v_mot 0 V=V(v_a) - V(v_b)

Vis v_isense 0 PWL(0 0.6  449u 0.6  450u 2.7  600u 2.7  601u 0.6  1m 0.6)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_isense] v_ism jit_adc0
Rm0 v_ism 0 1Meg

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mot) v(v_st) v(v_isense)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mot, v_st, _v_is = ys
        up_v = val_at(t, v_mot, 250e-6)
        st_pre = val_at(t, v_st, 250e-6)
        rev_v = val_at(t, v_mot, 750e-6)
        st_post = val_at(t, v_st, 750e-6)
        ok = (up_v > 10.0) and (st_pre < 0.2) and (rev_v < -10.0) and (st_post > 3.0)
        return ok, f"UP={up_v:+.1f}V STpre={st_pre:.1f}V REV={rev_v:+.1f}V STpost={st_post:.1f}V"

    return build_and_run(
        33, SUITE_NAME, "window_stall_autorev",
        "Power window stall auto-reverse",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 034: Regenerative braking bus-boost energy recovery monitor
# ---------------------------------------------------------------------------
def ex034() -> ExampleResult:
    c_code = """\
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 REGEN_EN, PA1 DUMP_CLAMP */
    GPIOA_ODR = 0U;
    adc1_init();

    for (;;) {
        uint32_t vbus = adc1_read(0U);
        uint32_t odr = 0U;
        if (vbus > 2360U) { /* > 1.9 V scaled -> regen boost active */
            odr |= (1UL << 0);
        }
        if (vbus > 3226U) { /* > 2.6 V scaled -> over-voltage clamp resistor */
            odr |= (1UL << 1);
        }
        GPIOA_ODR = odr;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex034: Regenerative Braking Bus-Boost Energy Recovery Monitor
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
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

* Dump brake resistor switch on 24V DC bus
V24 v_24 0 DC 24
Rbrk v_24 nb 10
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)
Sbrk nb 0 v_dmp 0 sw_nmos

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bus_s) v(v_reg) v(v_dmp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _vb, v_reg, v_dmp = ys
        r_norm = val_at(t, v_reg, 150e-6)
        d_norm = val_at(t, v_dmp, 150e-6)
        r_reg = val_at(t, v_reg, 500e-6)
        d_reg = val_at(t, v_dmp, 500e-6)
        r_ov = val_at(t, v_reg, 780e-6)
        d_ov = val_at(t, v_dmp, 780e-6)
        ok = (
            (r_norm < 0.2) and (d_norm < 0.2)
            and (r_reg > 3.0) and (d_reg < 0.2)
            and (r_ov > 3.0) and (d_ov > 3.0)
        )
        return ok, f"Norm({r_norm:.1f},{d_norm:.1f}) Regen({r_reg:.1f},{d_reg:.1f}) OV({r_ov:.1f},{d_ov:.1f})"

    return build_and_run(
        34, SUITE_NAME, "regen_bus_boost",
        "Regenerative braking bus-boost monitor",
        c_code, netlist, 3, verify,
    )


ALL_RUNNERS = [
    ex018, ex019, ex020, ex021, ex022, ex023, ex024, ex025, ex026,
    ex027, ex028, ex029, ex030, ex031, ex032, ex033, ex034,
]

if __name__ == "__main__":
    results = run_suite(SUITE_NAME, ALL_RUNNERS)
    raise SystemExit(0 if all(r.passed for r in results) else 1)
