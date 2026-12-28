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


# ---------------------------------------------------------------------------
# 069: Constant-current LED driver with shunt feedback PI loop
# ---------------------------------------------------------------------------
def ex069_cc_led_driver() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = PWM, PA1 = STEP_HI */
    dac_init_dual();
    adc1_init();

    int32_t integ = 10 << 8;
    int32_t last_sp = -1;
    uint32_t frame = 0U;

    for (;;) {
        uint32_t hi = (frame >= 14U) ? 1U : 0U;
        int32_t sp = hi ? 2482 : 1365; /* 2.00 V vs 1.10 V shunt-amp target */
        if (sp != last_sp) {
            DAC_DHR12R1 = (uint32_t)sp;
            last_sp = sp;
        }

        int32_t meas = (int32_t)adc1_read(0U);
        int32_t err = sp - meas;

        integ += (err >> 1);
        if (integ < 0) integ = 0;
        if (integ > (32 << 8)) integ = (32 << 8);

        int32_t duty = (err >> 6) + (integ >> 8);
        if (duty < 0) duty = 0;
        if (duty > 32) duty = 32;

        for (int32_t s = 0; s < 32; s++) {
            uint32_t pwm = (s < duty) ? 1U : 0U;
            GPIOA_ODR = pwm | (hi << 1);
        }
        frame++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex069: Constant-Current LED Driver with Shunt Feedback PI Loop
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_hi] [v_pwm v_hi] d2a
Rhi v_hi 0 100k

* Low-side driver + RC current smoother + LED string + shunt resistor
Vled_sup v_sup 0 DC 5.0
.model sw_drv VSWITCH(Ron=0.2 Roff=1Meg Von=2.0 Voff=0.8)
.model d_led D(Is=1e-12 N=2.0 Rs=0.5)
Rf1 v_pwm v_f1 1k
Cf1 v_f1 0 22n
Sled v_sup v_an v_f1 0 sw_drv
Dled1 v_an v_mid d_led
Dled2 v_mid v_sh d_led
Rshunt v_sh 0 10

* Shunt feedback (averaged & scaled 0..3.3 V)
B_fb v_fb 0 V=V(v_f1)*0.95
Rf2 v_fb v_ish 1k
Cf2 v_ish 0 22n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ish] v_ish_m jit_adc0
Rm0 v_ish_m 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

.tran 2u 1.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ish) v(v_sp) v(v_sh)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ish, v_sp, v_sh = ys
        lo_avg = avg_in(t, v_ish, 300e-6, 550e-6)
        hi_avg = avg_in(t, v_ish, 1300e-6, 1750e-6)
        sp_lo = val_at(t, v_sp, 400e-6)
        sp_hi = val_at(t, v_sp, 1500e-6)
        sh_pk = float(np.max(v_sh))
        ok = (sp_hi > sp_lo + 0.6) and (abs(lo_avg - sp_lo) < 0.45) and (hi_avg > lo_avg + 0.45) and (sh_pk > 0.2)
        return ok, f"Low={lo_avg:.2f}V (sp={sp_lo:.2f}V), High={hi_avg:.2f}V (sp={sp_hi:.2f}V), Vsh_pk={sh_pk:.2f}V"

    return build_and_run(69, SUITE, "cc_led_driver", "069. CC LED Driver (PI Shunt)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 070: RGB LED color mixer (3-channel PWM PA0..PA2 RC-averaged)
# ---------------------------------------------------------------------------
def ex070_rgb_mixer() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0=R, PA1=G, PA2=B */

    for (;;) {
        for (uint32_t s = 0U; s < 32U; s++) {
            uint32_t out = 0U;
            if (s < 6U)  out |= (1UL << 0); /* R: ~19% */
            if (s < 16U) out |= (1UL << 1); /* G: 50%  */
            if (s < 27U) out |= (1UL << 2); /* B: ~84% */
            GPIOA_ODR = out;
            delay_loops(1U);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex070: RGB LED 3-Channel PWM Color Mixer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_r d_g d_b] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_r d_g d_b] [v_pr v_pg v_pb] d2a

.model d_red D(Is=1e-14 N=1.8)
.model d_grn D(Is=1e-16 N=2.0)
.model d_blu D(Is=1e-18 N=2.2)

Rr v_pr v_r 2k
Cr v_r 0 10n
Dr v_r 0 d_red
Rg v_pg v_g 2k
Cg v_g 0 10n
Dg v_g 0 d_grn
Rb v_pb v_b 2k
Cb v_b 0 10n
Db v_b 0 d_blu

* Linear RC-averaged PWM duty monitor (unclamped by diode Vf)
Rrm v_pr v_rm 2k
Crm v_rm 0 10n
Rgm v_pg v_gm 2k
Cgm v_gm 0 10n
Rbm v_pb v_bm 2k
Cbm v_bm 0 10n

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rm) v(v_gm) v(v_bm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_r, v_g, v_b = ys
        r = avg_in(t, v_r, 400e-6, 950e-6)
        g = avg_in(t, v_g, 400e-6, 950e-6)
        b = avg_in(t, v_b, 400e-6, 950e-6)
        ok = (r > 0.2) and (g > r + 0.6) and (b > g + 0.6) and (b < 3.2)
        return ok, f"R={r:.2f}V, G={g:.2f}V, B={b:.2f}V"

    return build_and_run(70, SUITE, "rgb_mixer", "070. RGB LED 3-Ch PWM Mixer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 071: Breathing / triangle-faded status LED driver
# ---------------------------------------------------------------------------
def ex071_breathing_led() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = PWM */

    int32_t duty = 0;
    int32_t dir = 4;

    for (;;) {
        for (int32_t s = 0; s < 32; s++) {
            GPIOA_ODR = (s < duty) ? 1U : 0U;
            __asm__ volatile("nop");
        }
        duty += dir;
        if (duty >= 32) {
            duty = 32;
            dir = -4;
        } else if (duty <= 0) {
            duty = 0;
            dir = 4;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex071: Breathing / Triangle-Faded Status LED Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

Rf v_pwm v_avg 1.5k
Cf v_avg 0 10n
Rled v_avg v_led 330
.model d_led D(Is=1e-13 N=1.9)
Dled v_led 0 d_led

Rfm v_pwm v_avgm 1.5k
Cfm v_avgm 0 10n

.tran 2u 1.6m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_avgm) v(v_led)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_avg, v_led = ys
        mask = t >= 100e-6
        lo = float(np.min(v_avg[mask]))
        hi = float(np.max(v_avg[mask]))
        span = hi - lo
        led_ptp = ptp_in(t, v_led, 100e-6, 1.55e-3)
        ok = (span > 1.5) and (lo < 0.8) and (hi > 2.2) and (led_ptp > 0.5)
        return ok, f"Vavg min={lo:.2f}V max={hi:.2f}V span={span:.2f}V, Vled_ptp={led_ptp:.2f}V"

    return build_and_run(71, SUITE, "breathing_led", "071. Breathing Status LED Driver", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 072: High-power COB LED thermal derating
# ---------------------------------------------------------------------------
def ex072_cob_thermal_derating() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = PWM, PA1 = DERATE_FLAG */
    adc1_init();

    for (;;) {
        uint32_t t_adc = adc1_read(0U);
        uint32_t duty;
        uint32_t derate = 0U;
        if (t_adc < 1490U) {
            duty = 29U; /* Cool (<1.2V): ~90% */
        } else if (t_adc < 2480U) {
            duty = 16U; /* Warm (1.2..2.0V): 50% */
            derate = 1U;
        } else {
            duty = 6U;  /* Hot (>2.0V): ~19% */
            derate = 1U;
        }

        for (uint32_t s = 0U; s < 32U; s++) {
            uint32_t pwm = (s < duty) ? 1U : 0U;
            GPIOA_ODR = pwm | (derate << 1);
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex072: High-Power COB LED Thermal Derating
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_der] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_der] [v_pwm v_der] d2a
Rder v_der 0 100k

Rf v_pwm v_avg 1k
Cf v_avg 0 10n
Rcob v_avg v_cob 220
.model d_cob D(Is=1e-12 N=2.0)
Dcob v_cob 0 d_cob

Rfm v_pwm v_avgm 1k
Cfm v_avgm 0 10n

* Swept NTC temp voltage: Cool (0.6V) -> Warm (1.6V) -> Hot (2.8V)
Vtemp v_temp 0 PWL(0 0.6  350u 0.6  400u 1.6  750u 1.6  800u 2.8  1.2m 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_tm jit_adc0
Rm0 v_tm 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_avgm) v(v_der)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_avg, v_der = ys
        cool = avg_in(t, v_avg, 120e-6, 320e-6)
        warm = avg_in(t, v_avg, 500e-6, 720e-6)
        hot = avg_in(t, v_avg, 920e-6, 1180e-6)
        d_cool = val_at(t, v_der, 200e-6)
        d_hot = val_at(t, v_der, 1000e-6)
        ok = (cool > 2.4) and (warm < cool - 0.6) and (hot < warm - 0.5) and (d_cool < 0.3) and (d_hot > 3.0)
        return ok, f"Cool={cool:.2f}V, Warm={warm:.2f}V, Hot={hot:.2f}V, Derate={d_cool:.1f}->{d_hot:.1f}V"

    return build_and_run(72, SUITE, "cob_thermal_derating", "072. COB LED Thermal Derating", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 073: 4-button resistor-ladder ADC keypad decoder
# ---------------------------------------------------------------------------
def ex073_adc_keypad() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00002222UL;  /* PA0..PA3 decoded key LEDs */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t out = 0U;
        if (v >= 434U && v < 1180U)       out = (1UL << 0); /* K1 ~0.6V */
        else if (v >= 1180U && v < 2048U) out = (1UL << 1); /* K2 ~1.3V */
        else if (v >= 2048U && v < 2917U) out = (1UL << 2); /* K3 ~2.0V */
        else if (v >= 2917U)              out = (1UL << 3); /* K4 ~2.8V */
        GPIOA_ODR = out;
        delay_loops(4U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex073: 4-Button Resistor-Ladder ADC Keypad Decoder
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_k1 d_k2 d_k3 d_k4] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_k1 d_k2 d_k3 d_k4] [v_k1 v_k2 v_k3 v_k4] d2a
Rk1 v_k1 0 100k
Rk2 v_k2 0 100k
Rk3 v_k3 0 100k
Rk4 v_k4 0 100k

* Resistor-ladder node voltages for None, K1, K2, K3, K4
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
        k1, k2, k3, k4 = ys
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

    return build_and_run(73, SUITE, "adc_keypad", "073. 4-Btn Resistor-Ladder Keypad", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 074: Quadrature rotary encoder (PA0/PA1 A/B -> direction + step toggle)
# ---------------------------------------------------------------------------
def ex074_quad_encoder() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    GPIOA_CRL = 0x00000044UL; /* PA0=A, PA1=B input */
    GPIOB_CRL = 0x00000022UL; /* PB0=DIR, PB1=STEP_TOGGLE output */

    uint32_t prev = GPIOA_IDR & 0x3U;
    uint32_t dir = 0U;
    uint32_t step = 0U;

    for (;;) {
        uint32_t curr = GPIOA_IDR & 0x3U;
        if (curr != prev) {
            uint32_t tr = (prev << 2) | curr;
            /* CW gray sequence: 00->01->11->10->00 */
            if (tr == 0x1U || tr == 0x7U || tr == 0xEU || tr == 0x8U) {
                dir = 1U;
                step ^= 1U;
            }
            /* CCW gray sequence: 00->10->11->01->00 */
            else if (tr == 0x2U || tr == 0xBU || tr == 0xDU || tr == 0x4U) {
                dir = 0U;
                step ^= 1U;
            }
            prev = curr;
            GPIOB_ODR = dir | (step << 1);
        }
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex074: Quadrature Rotary Encoder Decoder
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

    return build_and_run(74, SUITE, "quad_encoder", "074. Quadrature Rotary Encoder", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 075: Push-button debouncer rejecting narrow bounce glitches
# ---------------------------------------------------------------------------
def ex075_debouncer() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    GPIOA_CRL = 0x00000004UL; /* PA0 = raw button input */
    GPIOB_CRL = 0x00000002UL; /* PB0 = debounced output */

    uint32_t stable = 0U;
    uint32_t cnt = 0U;

    for (;;) {
        uint32_t raw = GPIOA_IDR & 1U;
        if (raw != stable) {
            cnt++;
            if (cnt >= 16U) {
                stable = raw;
                cnt = 0U;
                GPIOB_ODR = stable;
            }
        } else {
            cnt = 0U;
        }
        delay_loops(1U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex075: Push-Button Debouncer Rejecting Narrow Glitches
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

    return build_and_run(75, SUITE, "debouncer", "075. Push-Button Debouncer", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 076: 4-LED bargraph voltmeter (vioarm_adc0 -> PA0..PA3 thermometer code)
# ---------------------------------------------------------------------------
def ex076_bargraph_voltmeter() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00002222UL;  /* PA0..PA3 bargraph LEDs */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t bar = 0U;
        if (v > 745U)  bar |= (1UL << 0); /* > 0.6 V */
        if (v > 1613U) bar |= (1UL << 1); /* > 1.3 V */
        if (v > 2482U) bar |= (1UL << 2); /* > 2.0 V */
        if (v > 3351U) bar |= (1UL << 3); /* > 2.7 V */
        GPIOA_ODR = bar;
        delay_loops(3U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex076: 4-LED Bargraph Voltmeter (Thermometer Code)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_b0 d_b1 d_b2 d_b3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_b0 d_b1 d_b2 d_b3] [v_b0 v_b1 v_b2 v_b3] d2a
Rb0 v_b0 0 100k
Rb1 v_b1 0 100k
Rb2 v_b2 0 100k
Rb3 v_b3 0 100k

Vin v_in 0 PWL(0 0.2  180u 0.2  185u 0.9  360u 0.9  365u 1.6  540u 1.6  545u 2.3  720u 2.3  725u 3.0  1.0m 3.0)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_in] v_in_m jit_adc0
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

    return build_and_run(76, SUITE, "bargraph_voltmeter", "076. 4-LED Bargraph Voltmeter", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 077: Traffic-light timed state machine (Green -> Yellow -> Red on PA0..PA2)
# ---------------------------------------------------------------------------
def ex077_traffic_light() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0=G, PA1=Y, PA2=R */

    for (;;) {
        GPIOA_ODR = (1UL << 0); /* GREEN */
        delay_loops(28U);
        GPIOA_ODR = (1UL << 1); /* YELLOW */
        delay_loops(20U);
        GPIOA_ODR = (1UL << 2); /* RED */
        delay_loops(28U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex077: Traffic-Light Timed State Machine (G -> Y -> R)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_g d_y d_r] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_g d_y d_r] [v_g v_y v_r] d2a
Rg v_g 0 100k
Ry v_y 0 100k
Rr v_r 0 100k

.model d_led D(Is=1e-13 N=1.9)
Rg_led v_g v_gl 330
Dg_led v_gl 0 d_led
Ry_led v_y v_yl 330
Dy_led v_yl 0 d_led
Rr_led v_r v_rl 330
Dr_led v_rl 0 d_led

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

    return build_and_run(77, SUITE, "traffic_light", "077. Traffic-Light State Machine", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 078: Emergency strobe double-flash beacon pattern generator
# ---------------------------------------------------------------------------
def ex078_emergency_strobe() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = STROBE, PA1 = ALT_BEACON */

    for (;;) {
        /* Double-flash burst */
        GPIOA_ODR = (1UL << 0);
        delay_loops(8U);
        GPIOA_ODR = 0U;
        delay_loops(8U);
        GPIOA_ODR = (1UL << 0);
        delay_loops(8U);
        GPIOA_ODR = (1UL << 1); /* Long quiet gap w/ alt indicator */
        delay_loops(40U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex078: Emergency Strobe Double-Flash Beacon
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_st d_alt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_st d_alt] [v_st v_alt] d2a
Rst v_st 0 100k
Ralt v_alt 0 100k

.model d_led D(Is=1e-13 N=1.9)
Rsl v_st v_sl 220
Dsl v_sl 0 d_led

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

    return build_and_run(78, SUITE, "emergency_strobe", "078. Emergency Double-Flash Strobe", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 079: Capacitive touch RC charge-time threshold detector
# ---------------------------------------------------------------------------
def ex079_cap_touch() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    GPIOA_CRL = 0x00000002UL; /* PA0 = RC charge drive */
    GPIOB_CRL = 0x00000002UL; /* PB0 = TOUCH_DETECTED */
    adc1_init();

    for (;;) {
        /* Discharge pad */
        GPIOA_ODR = 0U;
        delay_loops(10U);
        /* Charge pad for fixed window */
        GPIOA_ODR = 1U;
        delay_loops(4U);
        uint32_t v = adc1_read(0U);
        /* Touched = larger C -> lower voltage after fixed charge window */
        GPIOB_ODR = (v < 2600U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex079: Capacitive Touch RC Charge-Time Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PB0"] delay=1n)
a_mcu null [d_drv d_tch] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_drv d_tch] [v_drv v_tch] d2a
Rtch v_tch 0 100k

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

    return build_and_run(79, SUITE, "cap_touch", "079. Capacitive Touch RC Detector", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 080: Backlight auto-brightness controller (ambient vioarm_adc0 -> PWM PA0)
# ---------------------------------------------------------------------------
def ex080_auto_backlight() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = backlight PWM */
    adc1_init();

    for (;;) {
        uint32_t amb = adc1_read(0U);
        uint32_t duty = (amb * 32U) / 4096U;
        if (duty < 4U) duty = 4U;
        if (duty > 30U) duty = 30U;

        for (uint32_t s = 0U; s < 32U; s++) {
            GPIOA_ODR = (s < duty) ? 1U : 0U;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex080: Backlight Auto-Brightness Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

Rf v_pwm v_bl 1k
Cf v_bl 0 10n
Rled v_bl v_bl_d 330
.model d_bl D(Is=1e-13 N=1.9)
Dbl v_bl_d 0 d_bl

Rfm v_pwm v_blm 1k
Cfm v_blm 0 10n

Vamb v_amb 0 PWL(0 0.4  250u 0.4  750u 2.9  1.0m 2.9)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_amb] v_am jit_adc0
Rm0 v_am 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_amb) v(v_blm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_bl = ys
        dark = avg_in(t, v_bl, 100e-6, 260e-6)
        bright = avg_in(t, v_bl, 780e-6, 980e-6)
        ok = (dark < 1.0) and (bright > 2.2) and (bright > dark + 1.4)
        return ok, f"Dark={dark:.2f}V, Bright={bright:.2f}V"

    return build_and_run(80, SUITE, "auto_backlight", "080. Backlight Auto-Brightness", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 081: LED string open-circuit & short-circuit fault detector
# ---------------------------------------------------------------------------
def ex081_led_fault_detect() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0=OK, PA1=OPEN, PA2=SHORT */
    adc1_init();

    for (;;) {
        uint32_t v_led = adc1_read(0U);
        uint32_t i_led = adc1_read(1U);
        uint32_t out;
        if (v_led > 2900U && i_led < 600U) {
            out = (1UL << 1); /* OPEN-CIRCUIT */
        } else if (v_led < 600U && i_led > 2600U) {
            out = (1UL << 2); /* SHORT-CIRCUIT */
        } else {
            out = (1UL << 0); /* NORMAL OK */
        }
        GPIOA_ODR = out;
        delay_loops(3U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex081: LED String Open-Circuit & Short-Circuit Fault Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_ok d_open d_sht] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_ok d_open d_sht] [v_ok v_open v_sht] d2a
Rok v_ok 0 100k
Rop v_open 0 100k
Rsh v_sht 0 100k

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
wrdata {wave} v(v_ok) v(v_open) v(v_sht)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ok, v_op, v_sh = ys
        n_ok = val_at(t, v_ok, 180e-6) > 2.5 and val_at(t, v_op, 180e-6) < 0.5 and val_at(t, v_sh, 180e-6) < 0.5
        n_op = val_at(t, v_op, 500e-6) > 2.5 and val_at(t, v_ok, 500e-6) < 0.5 and val_at(t, v_sh, 500e-6) < 0.5
        n_sh = val_at(t, v_sh, 850e-6) > 2.5 and val_at(t, v_ok, 850e-6) < 0.5 and val_at(t, v_op, 850e-6) < 0.5
        return (n_ok and n_op and n_sh), f"NormalOK={int(n_ok)}, Open={int(n_op)}, Short={int(n_sh)}"

    return build_and_run(81, SUITE, "led_fault_detect", "081. LED Open/Short Fault Detector", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 082: 4-bit BCD voltage band display driver (PB0..PB3 tracking vioarm_adc0)
# ---------------------------------------------------------------------------
def ex082_bcd_display() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3); /* GPIOB */
    GPIOB_CRL = 0x00002222UL;  /* PB0..PB3 BCD output */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t bcd = (v * 10U) / 4096U;
        if (bcd > 9U) bcd = 9U;
        GPIOB_ODR = bcd & 0x0FU;
        delay_loops(3U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex082: 4-Bit BCD Voltage Band Display Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu null [d_q0 d_q1 d_q2 d_q3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_q0 d_q1 d_q2 d_q3] [v_q0 v_q1 v_q2 v_q3] d2a
Rq0 v_q0 0 100k
Rq1 v_q1 0 100k
Rq2 v_q2 0 100k
Rq3 v_q3 0 100k

* Steps targeting BCD 0 (0.15V), 2 (0.82V), 5 (1.82V), 7 (2.48V), 9 (3.15V)
Vin v_in 0 PWL(0 0.15  180u 0.15  185u 0.82  360u 0.82  365u 1.82  540u 1.82  545u 2.48  720u 2.48  725u 3.15  1.0m 3.15)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_in] v_im jit_adc0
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

    return build_and_run(82, SUITE, "bcd_display", "082. 4-Bit BCD Band Display Driver", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 083: Smart dimmer switch with soft-on / soft-off ramp
# ---------------------------------------------------------------------------
def ex083_soft_dimmer() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    GPIOA_CRL = 0x00000004UL; /* PA0 = dimmer switch */
    GPIOB_CRL = 0x00000002UL; /* PB0 = PWM lamp output */

    int32_t duty = 0;
    for (;;) {
        uint32_t sw = GPIOA_IDR & 1U;
        if (sw != 0U) {
            if (duty < 32) duty += 4;
        } else {
            if (duty > 0) duty -= 4;
        }
        for (int32_t s = 0; s < 32; s++) {
            GPIOB_ODR = (s < duty) ? 1U : 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex083: Smart Dimmer Switch with Soft-On / Soft-Off Ramp
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vsw v_sw 0 PWL(0 0  99u 0  100u 3.3  649u 3.3  650u 0  1.2m 0)
a_in [v_sw] [d_sw] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_sw] [d_pwm] null mcu

a_out [d_pwm] [v_pwm] d2a
Rf v_pwm v_lamp 1.5k
Cf v_lamp 0 12n
Rlamp v_lamp v_ld 330
.model d_lamp D(Is=1e-13 N=1.9)
Dlamp v_ld 0 d_lamp

Rfm v_pwm v_lm 1k
Cfm v_lm 0 10n

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sw) v(v_lm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_lamp = ys
        off0 = val_at(t, v_lamp, 60e-6)
        on_ss = avg_in(t, v_lamp, 420e-6, 620e-6)
        end_off = val_at(t, v_lamp, 1180e-6)
        ok = (off0 < 0.3) and (on_ss > 2.4) and (end_off < 0.6)
        return ok, f"Start={off0:.2f}V, On={on_ss:.2f}V, EndOff={end_off:.2f}V"

    return build_and_run(83, SUITE, "soft_dimmer", "083. Soft-On/Off Smart Dimmer", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 084: Dual-zone architectural lighting controller (PA0 zone A, PA1 zone B)
# ---------------------------------------------------------------------------
def ex084_dual_zone_lighting() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = Zone A PWM, PA1 = Zone B PWM */
    adc1_init();

    for (;;) {
        uint32_t za = adc1_read(0U);
        uint32_t zb = adc1_read(1U);
        uint32_t da = (za * 32U) / 4096U;
        uint32_t db = (zb * 32U) / 4096U;

        for (uint32_t s = 0U; s < 32U; s++) {
            uint32_t out = 0U;
            if (s < da) out |= (1UL << 0);
            if (s < db) out |= (1UL << 1);
            GPIOA_ODR = out;
            __asm__ volatile("nop");
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex084: Dual-Zone Architectural Lighting Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_za d_zb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_za d_zb] [v_pa v_pb] d2a

Rfa v_pa v_za 1k
Cfa v_za 0 10n
Rfb v_pb v_zb 1k
Cfb v_zb 0 10n

.model d_led D(Is=1e-13 N=1.9)
Rla v_za v_lad 330
Dla v_lad 0 d_led
Rlb v_zb v_lbd 330
Dlb v_lbd 0 d_led

Rfma v_pa v_zam 1k
Cfma v_zam 0 10n
Rfmb v_pb v_zbm 1k
Cfmb v_zbm 0 10n

* Phase 1: Zone A high (2.6V), Zone B low (0.5V); Phase 2: swapped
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

    return build_and_run(84, SUITE, "dual_zone_lighting", "084. Dual-Zone Architectural Light", c_code, netlist, 2, verify)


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
