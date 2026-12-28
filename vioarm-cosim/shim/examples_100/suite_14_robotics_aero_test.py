#!/usr/bin/env python3
"""Suite 14 (Examples 276-300): Robotics, Drones/Aerospace & Automated Test Equipment."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_14_robotics_aero_test"


def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


# ---------------------------------------------------------------------------
# 276: Line-following robot 3-sensor (vioarm_adc0..2) differential steering
# ---------------------------------------------------------------------------
def ex276() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=M_LEFT, PA1=M_RIGHT */
    adc1_init();

    for (;;) {
        uint32_t l = adc1_read(0U);
        uint32_t c = adc1_read(1U);
        uint32_t r = adc1_read(2U);
        uint32_t ml = 1U, mr = 1U;
        if (l > 2400U && c < 1500U) {
            ml = 0U; mr = 1U; /* steer left */
        } else if (r > 2400U && c < 1500U) {
            ml = 1U; mr = 0U; /* steer right */
        }
        GPIOA_ODR = (ml << 0) | (mr << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex276: Line-Following Robot 3-Sensor Differential Steering
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ml d_mr] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ml d_mr] [v_ml v_mr] d2a
R0 v_ml 0 100k
R1 v_mr 0 100k

* Line sensors: Center (0-200u), Left (200-400u), Right (400-600u)
Vl v_l 0 PWL(0 0.3 190u 0.3 200u 2.8 390u 2.8 400u 0.3 600u 0.3)
Vc v_c 0 PWL(0 2.8 190u 2.8 200u 0.3 600u 0.3)
Vr v_r 0 PWL(0 0.3 390u 0.3 400u 2.8 600u 2.8)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_l] v_m0 jit_adc0
a_adc1 [v_c] v_m1 jit_adc1
a_adc2 [v_r] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ml) v(v_mr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ml, v_mr = ys
        c_ok = (val_at(t, v_ml, 120e-6) > 3.0) and (val_at(t, v_mr, 120e-6) > 3.0)
        l_ok = (val_at(t, v_ml, 320e-6) < 0.2) and (val_at(t, v_mr, 320e-6) > 3.0)
        r_ok = (val_at(t, v_ml, 520e-6) > 3.0) and (val_at(t, v_mr, 520e-6) < 0.2)
        return c_ok and l_ok and r_ok, f"Ctr=({c_ok}), Left=({l_ok}), Right=({r_ok})"

    return build_and_run(276, SUITE, "line_follower_3s", "Line-Follower 3-Sensor Steering", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 277: Obstacle-avoidance rover left/right proximity arbitrator
# ---------------------------------------------------------------------------
def ex277() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=TURN_R, PA1=TURN_L, PA2=STOP_REV */
    adc1_init();

    for (;;) {
        uint32_t pl = adc1_read(0U);
        uint32_t pr = adc1_read(1U);
        uint32_t out = 0U;
        if (pl > 2400U && pr > 2400U) {
            out = (1UL << 2);
        } else if (pl > 2400U) {
            out = (1UL << 0);
        } else if (pr > 2400U) {
            out = (1UL << 1);
        }
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex277: Obstacle-Avoidance Rover Proximity Arbitrator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_tr d_tl d_sr] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_tr d_tl d_sr] [v_tr v_tl v_sr] d2a
R0 v_tr 0 100k
R1 v_tl 0 100k
R2 v_sr 0 100k

* Proximity: Clear (0-150u), Left blk (150-300u), Right blk (300-450u), Both (450-600u)
Vpl v_pl 0 PWL(0 0.4 140u 0.4 150u 2.8 290u 2.8 300u 0.4 440u 0.4 450u 2.8 600u 2.8)
Vpr v_pr 0 PWL(0 0.4 290u 0.4 300u 2.8 600u 2.8)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_pl] v_m0 jit_adc0
a_adc1 [v_pr] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tr) v(v_tl) v(v_sr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_tr, v_tl, v_sr = ys
        clr = (val_at(t, v_tr, 80e-6) < 0.2) and (val_at(t, v_tl, 80e-6) < 0.2) and (val_at(t, v_sr, 80e-6) < 0.2)
        lb = (val_at(t, v_tr, 230e-6) > 3.0) and (val_at(t, v_tl, 230e-6) < 0.2)
        rb = (val_at(t, v_tl, 380e-6) > 3.0) and (val_at(t, v_tr, 380e-6) < 0.2)
        bb = (val_at(t, v_sr, 530e-6) > 3.0)
        return clr and lb and rb and bb, f"Clr={clr}, Lblk={lb}, Rblk={rb}, Both={bb}"

    return build_and_run(277, SUITE, "obstacle_arb", "Obstacle-Avoidance Arbitrator", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 278: Self-balancing robot tilt-angle motor command (vioarm_adc0 -> PA0/PA1)
# ---------------------------------------------------------------------------
def ex278() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=FWD, PA1=REV */
    adc1_init();

    for (;;) {
        uint32_t tilt = adc1_read(0U);
        if (tilt > 2295U) {
            GPIOA_ODR = (1UL << 0);
        } else if (tilt < 1800U) {
            GPIOA_ODR = (1UL << 1);
        } else {
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex278: Self-Balancing Robot Tilt-Angle Motor Command
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_fwd d_rev] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_fwd d_rev] [v_fwd v_rev] d2a
R0 v_fwd 0 100k
R1 v_rev 0 100k

Vtilt v_tilt 0 PWL(0 1.65 180u 1.65 200u 2.3 380u 2.3 400u 1.0 600u 1.0)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_tilt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tilt) v(v_fwd) v(v_rev)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_fwd, v_rev = ys
        bal = (val_at(t, v_fwd, 100e-6) < 0.2) and (val_at(t, v_rev, 100e-6) < 0.2)
        fwd = (val_at(t, v_fwd, 300e-6) > 3.0) and (val_at(t, v_rev, 300e-6) < 0.2)
        rev = (val_at(t, v_fwd, 500e-6) < 0.2) and (val_at(t, v_rev, 500e-6) > 3.0)
        return bal and fwd and rev, f"Bal={bal}, Fwd={fwd}, Rev={rev}"

    return build_and_run(278, SUITE, "self_balance_tilt", "Self-Balancing Tilt Command", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 279: Quadcopter ESC 4-motor arming & throttle ramp (PA0..PA3)
# ---------------------------------------------------------------------------
def ex279() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002222UL; /* PA0..PA3 ESC PWM */
    GPIOA_ODR = 0U;
    delay_loops(30U); /* unarmed idle */

    /* Software PWM throttle ramp across all 4 motors */
    for (uint32_t step = 0; step < 8U; step++) {
        uint32_t on_t = 6U + (step * 4U);
        uint32_t off_t = 36U - (step * 4U);
        GPIOA_ODR = 0x0FU;
        delay_loops(on_t);
        GPIOA_ODR = 0x00U;
        delay_loops(off_t);
    }
    GPIOA_ODR = 0x0FU;
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex279: Quadcopter ESC 4-Motor Arming & Throttle Ramp
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a

R0 v0 f0 10k
C0 f0 0 10n
R1 v1 f1 10k
C1 f1 0 10n
R2 v2 f2 10k
C2 f2 0 10n
R3 v3 f3 10k
C3 f3 0 10n

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(f0) v(f1) v(f2) v(f3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        f0, f1, f2, f3 = ys
        low_init = all(val_at(t, f, 20e-6) < 0.2 for f in ys)
        high_end = [val_at(t, f, 750e-6) for f in ys]
        ok = low_init and all(v > 1.8 for v in high_end)
        return ok, f"InitLow={low_init}, End={high_end[0]:.2f}/{high_end[1]:.2f}/{high_end[2]:.2f}/{high_end[3]:.2f}V"

    return build_and_run(279, SUITE, "quad_esc_ramp", "Quadcopter ESC 4-Motor Ramp", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 280: Drone battery-low RTL failsafe trigger
# ---------------------------------------------------------------------------
def ex280() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=RTL_TRIG, PA1=MISSION_OK */
    adc1_init();

    for (;;) {
        uint32_t vb = adc1_read(0U);
        if (vb < 2295U) { /* < 1.85V scaled (11.1V 3S/4S low threshold) */
            GPIOA_ODR = (1UL << 0);
        } else {
            GPIOA_ODR = (1UL << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex280: Drone Battery-Low RTL Failsafe Trigger
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_rtl d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_rtl d_ok] [v_rtl v_ok] d2a
R0 v_rtl 0 100k
R1 v_ok 0 100k

Vbat v_bat 0 PWL(0 2.5 220u 2.5 250u 1.65 550u 1.65)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bat] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 550u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_rtl) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_rtl, v_ok = ys
        pre = (val_at(t, v_ok, 120e-6) > 3.0) and (val_at(t, v_rtl, 120e-6) < 0.2)
        post = (val_at(t, v_rtl, 420e-6) > 3.0) and (val_at(t, v_ok, 420e-6) < 0.2)
        return pre and post, f"PreOK={pre}, PostRTL={post}"

    return build_and_run(280, SUITE, "drone_bat_rtl", "Drone Battery-Low RTL Failsafe", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 281: Gimbal pitch stabilizer closed-loop servo (vioarm_adc0 IMU -> PA0)
# ---------------------------------------------------------------------------
def ex281() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=SERVO_PWM */
    adc1_init();

    for (;;) {
        uint32_t imu = adc1_read(0U);
        uint32_t on_t = 5U + (imu >> 6);  /* 5..68 loops */
        uint32_t off_t = 75U - on_t;
        if (off_t < 4U) off_t = 4U;
        GPIOA_ODR = 1U;
        delay_loops(on_t);
        GPIOA_ODR = 0U;
        delay_loops(off_t);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex281: Gimbal Pitch Stabilizer Closed-Loop Servo
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_srv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_srv] [v_srv] d2a
Rlp v_srv v_cmd 10k
Clp v_cmd 0 10n

Vimu v_imu 0 PWL(0 0.6 350u 0.6 370u 2.8 800u 2.8)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_imu] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_imu) v(v_cmd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_cmd = ys
        low_cmd = avg_in(t, v_cmd, 180e-6, 330e-6)
        hi_cmd = avg_in(t, v_cmd, 580e-6, 780e-6)
        ok = (hi_cmd > low_cmd + 0.6) and (low_cmd > 0.1)
        return ok, f"LowCmd={low_cmd:.2f}V, HighCmd={hi_cmd:.2f}V"

    return build_and_run(281, SUITE, "gimbal_pitch", "Gimbal Pitch Stabilizer Servo", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 282: Robotic gripper force-feedback pinch limiter (vioarm_adc0 FSR)
# ---------------------------------------------------------------------------
def ex282() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=CLOSE_EN, PA1=LIMIT_HIT */
    adc1_init();

    uint32_t latched = 0U;
    for (;;) {
        uint32_t fsr = adc1_read(0U);
        if (fsr > 2730U) { /* > 2.2V force limit */
            latched = 1U;
        }
        GPIOA_ODR = latched ? (1UL << 1) : (1UL << 0);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex282: Robotic Gripper Force-Feedback Pinch Limiter
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_lim] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_lim] [v_en v_lim] d2a
R0 v_en 0 100k
R1 v_lim 0 100k

* Native switch modeling motor power cutoff
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vmot v_mot 0 DC 3.3
S1 v_mot v_act v_en 0 sw1
Ract v_act 0 100

Vfsr v_fsr 0 PWL(0 0.2 280u 2.8 500u 2.8)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fsr] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_fsr) v(v_act) v(v_lim)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_act, v_lim = ys
        pre = (val_at(t, v_act, 100e-6) > 3.0) and (val_at(t, v_lim, 100e-6) < 0.2)
        post = (val_at(t, v_act, 400e-6) < 0.2) and (val_at(t, v_lim, 400e-6) > 3.0)
        return pre and post, f"PreClose={pre}, PostLimit={post}"

    return build_and_run(282, SUITE, "gripper_fsr_limit", "Robotic Gripper Pinch Limiter", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 283: Autonomous rover cliff/drop-off IR sensor emergency stop
# ---------------------------------------------------------------------------
def ex283() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=DRIVE_EN, PA1=E_STOP */
    adc1_init();

    uint32_t estop = 0U;
    for (;;) {
        uint32_t ir = adc1_read(0U);
        if (ir < 993U) { /* < 0.8V cliff drop-off */
            estop = 1U;
        }
        GPIOA_ODR = estop ? (1UL << 1) : (1UL << 0);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex283: Autonomous Rover Cliff/Drop-Off Emergency Stop
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_drv d_es] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_drv d_es] [v_drv v_es] d2a
R0 v_drv 0 100k
R1 v_es 0 100k

* Floor=2.6V, drop-off cliff=0.2V at 200u, then recovers at 350u (latch must hold)
Vir v_ir 0 PWL(0 2.6 190u 2.6 200u 0.2 340u 0.2 350u 2.6 500u 2.6)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ir] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ir) v(v_drv) v(v_es)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_drv, v_es = ys
        pre = (val_at(t, v_drv, 100e-6) > 3.0) and (val_at(t, v_es, 100e-6) < 0.2)
        cliff = (val_at(t, v_drv, 280e-6) < 0.2) and (val_at(t, v_es, 280e-6) > 3.0)
        latched = (val_at(t, v_drv, 450e-6) < 0.2) and (val_at(t, v_es, 450e-6) > 3.0)
        return pre and cliff and latched, f"Pre={pre}, Cliff={cliff}, Latched={latched}"

    return build_and_run(283, SUITE, "rover_cliff_estop", "Rover Cliff IR Emergency Stop", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 284: Solar-tracker dual-LDR (vioarm_adc0 East vs vioarm_adc1 West) pan actuator
# ---------------------------------------------------------------------------
def ex284() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=PAN_EAST, PA1=PAN_WEST */
    adc1_init();

    for (;;) {
        uint32_t e = adc1_read(0U);
        uint32_t w = adc1_read(1U);
        if (e > w + 250U) {
            GPIOA_ODR = (1UL << 0);
        } else if (w > e + 250U) {
            GPIOA_ODR = (1UL << 1);
        } else {
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex284: Solar-Tracker Dual-LDR Pan Actuator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_e d_w] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_e d_w] [v_pe v_pw] d2a
R0 v_pe 0 100k
R1 v_pw 0 100k

Ve v_e 0 PWL(0 2.6 190u 2.6 200u 1.6 390u 1.6 400u 0.9 600u 0.9)
Vw v_w 0 PWL(0 0.9 190u 0.9 200u 1.6 390u 1.6 400u 2.6 600u 2.6)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_e] v_m0 jit_adc0
a_adc1 [v_w] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pe) v(v_pw)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pe, v_pw = ys
        east = (val_at(t, v_pe, 120e-6) > 3.0) and (val_at(t, v_pw, 120e-6) < 0.2)
        bal = (val_at(t, v_pe, 310e-6) < 0.2) and (val_at(t, v_pw, 310e-6) < 0.2)
        west = (val_at(t, v_pe, 520e-6) < 0.2) and (val_at(t, v_pw, 520e-6) > 3.0)
        return east and bal and west, f"East={east}, Bal={bal}, West={west}"

    return build_and_run(284, SUITE, "solar_tracker_ldr", "Solar-Tracker Dual-LDR Actuator", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 285: Rocket/UAV barometric apogee deployment drogue trigger
# ---------------------------------------------------------------------------
def ex285() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=DROGUE_FIRE */
    adc1_init();

    uint32_t peak = 0U;
    uint32_t fired = 0U;
    for (;;) {
        uint32_t alt = adc1_read(0U);
        if (alt > peak) {
            peak = alt;
        } else if (peak > 2000U && (alt + 250U) < peak) {
            fired = 1U;
        }
        GPIOA_ODR = fired;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex285: Rocket/UAV Barometric Apogee Drogue Trigger
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_drg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_drg] [v_drg] d2a
R0 v_drg 0 100k

* Altitude curve: ascent to 2.6V at 250u, then descent to 1.2V at 500u
Valt v_alt 0 PWL(0 0.2 250u 2.6 500u 1.2)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_alt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_alt) v(v_drg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_drg = ys
        pre = val_at(t, v_drg, 200e-6) < 0.2
        post = val_at(t, v_drg, 420e-6) > 3.0
        return pre and post, f"AscentLow={pre}, PostApogeeFire={post}"

    return build_and_run(285, SUITE, "apogee_drogue", "Rocket Apogee Drogue Trigger", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 286: Parachute servo release with dual-arming safety pin
# ---------------------------------------------------------------------------
def ex286() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    /* PA0=ARM1 (in), PA1=ARM2 (in), PA2=RELEASE (out) */
    GPIOA_CRL = 0x00000244UL;

    for (;;) {
        uint32_t in = GPIOA_IDR & 0x03U;
        GPIOA_ODR = (in == 0x03U) ? (1UL << 2) : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex286: Parachute Servo Release w/ Dual-Arming Safety Pin
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PA2"] delay=1n)
a_mcu [d_a1 d_a2] [d_rel] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_in [v_a1 v_a2] [d_a1 d_a2] a2d
a_out [d_rel] [v_rel] d2a
R0 v_rel 0 100k

* Neither (0-150u), ARM1 only (150-300u), BOTH (300-450u), ARM2 only (450-600u)
Va1 v_a1 0 PWL(0 0 140u 0 150u 3.3 440u 3.3 450u 0 600u 0)
Va2 v_a2 0 PWL(0 0 290u 0 300u 3.3 600u 3.3)

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_a1) v(v_a2) v(v_rel)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_rel = ys
        s0 = val_at(t, v_rel, 80e-6) < 0.2
        s1 = val_at(t, v_rel, 230e-6) < 0.2
        s2 = val_at(t, v_rel, 380e-6) > 3.0
        s3 = val_at(t, v_rel, 530e-6) < 0.2
        return s0 and s1 and s2 and s3, f"None={s0}, A1={s1}, Both={s2}, A2={s3}"

    return build_and_run(286, SUITE, "chute_dual_arm", "Parachute Dual-Arm Release", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 287: Satellite reaction-wheel spin-up & desaturation monitor
# ---------------------------------------------------------------------------
def ex287() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=SPIN_EN, PA1=DESAT_MAG */
    adc1_init();

    for (;;) {
        uint32_t tach = adc1_read(0U);
        if (tach > 3102U) { /* > 2.5V saturation */
            GPIOA_ODR = (1UL << 1);
        } else {
            GPIOA_ODR = (1UL << 0);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex287: Satellite Reaction-Wheel Spin-Up & Desaturation Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_sp d_ds] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sp d_ds] [v_sp v_ds] d2a
R0 v_sp 0 100k
R1 v_ds 0 100k

Vtach v_tach 0 PWL(0 0.5 300u 3.0 420u 3.0 550u 1.8)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_tach] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 550u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tach) v(v_sp) v(v_ds)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_sp, v_ds = ys
        spin = (val_at(t, v_sp, 100e-6) > 3.0) and (val_at(t, v_ds, 100e-6) < 0.2)
        desat = (val_at(t, v_sp, 360e-6) < 0.2) and (val_at(t, v_ds, 360e-6) > 3.0)
        rec = (val_at(t, v_sp, 520e-6) > 3.0) and (val_at(t, v_ds, 520e-6) < 0.2)
        return spin and desat and rec, f"Spin={spin}, Desat={desat}, Recov={rec}"

    return build_and_run(287, SUITE, "sat_rw_desat", "Satellite RW Desaturation", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 288: ATE automated resistor tolerance tester (1k +/-5% pass/fail bin)
# ---------------------------------------------------------------------------
def ex288() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=PASS, PA1=FAIL */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* 1k +/-5% divider with 1k ref @ 3.3V -> 1.608V..1.690V (1995..2098) */
        if (v >= 1995U && v <= 2098U) {
            GPIOA_ODR = (1UL << 0);
        } else {
            GPIOA_ODR = (1UL << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex288: ATE Automated Resistor Tolerance Tester (1k +/-5%)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pass d_fail] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass d_fail] [v_pass v_fail] d2a
R0 v_pass 0 100k
R1 v_fail 0 100k

* Fixture: Vref=3.3V -> Rref=1k -> v_mid -> Rdut=1k (good), parallel 1k fault at 250u
Vref v_ref 0 DC 3.3
Rref v_ref v_mid 1k
Rdut v_mid 0 1k

.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vfault v_flt 0 PWL(0 0 240u 0 250u 3.3 500u 3.3)
S1 v_mid v_bad v_flt 0 sw1
Rbad v_bad 0 1k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_mid] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mid) v(v_pass) v(v_fail)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_pass, v_fail = ys
        good = (val_at(t, v_pass, 120e-6) > 3.0) and (val_at(t, v_fail, 120e-6) < 0.2)
        bad = (val_at(t, v_pass, 400e-6) < 0.2) and (val_at(t, v_fail, 400e-6) > 3.0)
        return good and bad, f"Good1kPass={good}, Bad500R_Fail={bad}"

    return build_and_run(288, SUITE, "ate_res_tol", "ATE Resistor 1k +/-5% Tester", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 289: ATE capacitor RC time-constant value checker
# ---------------------------------------------------------------------------
def ex289() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=CHG_DRV, PA1=CAP_PASS */
    adc1_init();

    GPIOA_ODR = (1UL << 0); /* charge RC */
    delay_loops(180U);
    uint32_t vc = adc1_read(0U);
    if (vc > 1000U && vc < 3950U) {
        GPIOA_ODR = (1UL << 0) | (1UL << 1);
    }
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex289: ATE Capacitor RC Time-Constant Value Checker
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_chg d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_chg d_pass] [v_chg v_pass] d2a
R1 v_pass 0 100k

Rrc v_chg v_cap 10k
Crc v_cap 0 10n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cap] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cap) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_cap, v_pass = ys
        cap_mid = val_at(t, v_cap, 200e-6)
        ok = (cap_mid > 0.5) and (val_at(t, v_pass, 550e-6) > 3.0)
        return ok, f"Vcap@200u={cap_mid:.2f}V, Pass={val_at(t, v_pass, 550e-6):.2f}V"

    return build_and_run(289, SUITE, "ate_cap_rc", "ATE Capacitor RC Checker", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 290: ATE diode forward-voltage (Vf) & polarity tester
# ---------------------------------------------------------------------------
def ex290() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=VF_PASS, PA1=VF_FAIL */
    adc1_init();

    for (;;) {
        uint32_t vf = adc1_read(0U);
        /* Si diode Vf ~0.55..0.85V (682..1055) */
        if (vf >= 600U && vf <= 1200U) {
            GPIOA_ODR = (1UL << 0);
        } else {
            GPIOA_ODR = (1UL << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex290: ATE Diode Forward-Voltage (Vf) & Polarity Tester
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pass d_fail] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass d_fail] [v_pass v_fail] d2a
R0 v_pass 0 100k
R1 v_fail 0 100k

Vsrc v_src 0 DC 3.3
Rlim v_src v_d 1k
.model dsi D(Is=1e-14 N=1.05 Rs=0.5)
D1 v_d 0 dsi

* Inject open/reversed fault (pull v_d to 3.3V) at 250u
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vflt v_flt 0 PWL(0 0 240u 0 250u 3.3 500u 3.3)
S1 v_src v_d v_flt 0 sw1

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_d] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_d) v(v_pass) v(v_fail)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_d, v_pass, v_fail = ys
        vf_ok = 0.45 < val_at(t, v_d, 100e-6) < 0.90
        good = (val_at(t, v_pass, 120e-6) > 3.0) and (val_at(t, v_fail, 120e-6) < 0.2)
        bad = (val_at(t, v_pass, 400e-6) < 0.2) and (val_at(t, v_fail, 400e-6) > 3.0)
        return vf_ok and good and bad, f"Vf={val_at(t, v_d, 100e-6):.2f}V, Pass={good}, FaultFail={bad}"

    return build_and_run(290, SUITE, "ate_diode_vf", "ATE Diode Vf & Polarity Tester", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 291: ATE Zener breakdown voltage verifier (vioarm_dac0 ramp -> vioarm_adc0)
# ---------------------------------------------------------------------------
def ex291() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=ZENER_OK */
    adc1_init();
    dac_init_dual();

    /* Step DAC only when changed: 0.8V then 3.1V */
    DAC_DHR12R1 = 1000U;
    delay_loops(80U);
    DAC_DHR12R1 = 3850U;
    delay_loops(80U);

    uint32_t vz = adc1_read(0U);
    /* Expect 2.0V Zener clamp in [1.7V, 2.3V] => [2110, 2855] */
    if (vz >= 2110U && vz <= 2855U) {
        GPIOA_ODR = 1U;
    }
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex291: ATE Zener Breakdown Voltage Verifier (DAC->ADC)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok] [v_ok] d2a
R0 v_ok 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

Rz v_dac0 v_z 1k
.model dzen D(Is=1e-9 N=1.1 Rs=0.5 BV=2.0 IBV=1m)
Dz 0 v_z dzen

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_z] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_z) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_z, v_ok = ys
        vz_hi = val_at(t, v_z, 400e-6)
        ok = (1.7 < vz_hi < 2.3) and (val_at(t, v_ok, 450e-6) > 3.0)
        return ok, f"Vz={vz_hi:.2f}V, OK={val_at(t, v_ok, 450e-6):.2f}V"

    return build_and_run(291, SUITE, "ate_zener_bv", "ATE Zener Breakdown Verifier", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 292: ATE op-amp gain & offset production tester
# ---------------------------------------------------------------------------
def ex292() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=OPAMP_PASS */
    adc1_init();
    dac_init_dual();

    /* Point 1: Vin=0.5V -> expected Vout=1.05V (G=2, Vos=0.05) */
    DAC_DHR12R1 = 620U;
    delay_loops(80U);
    uint32_t y1 = adc1_read(0U);

    /* Point 2: Vin=1.0V -> expected Vout=2.05V */
    DAC_DHR12R1 = 1241U;
    delay_loops(80U);
    uint32_t y2 = adc1_read(0U);

    uint32_t dy = (y2 > y1) ? (y2 - y1) : 0U;
    /* Expected dy ~ 1241 counts (+/- 15%) */
    if (dy >= 1050U && dy <= 1450U) {
        GPIOA_ODR = 1U;
    }
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex292: ATE Op-Amp Gain & Offset Production Tester
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass] [v_pass] d2a
R0 v_pass 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_in jit_dac0

Bamp v_out 0 V = min(3.3, max(0, 2.0 * v(v_in) + 0.05))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_out] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_out) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_out, v_pass = ys
        vo_hi = val_at(t, v_out, 400e-6)
        ok = (1.85 < vo_hi < 2.25) and (val_at(t, v_pass, 450e-6) > 3.0)
        return ok, f"Vout2={vo_hi:.2f}V, Pass={val_at(t, v_pass, 450e-6):.2f}V"

    return build_and_run(292, SUITE, "ate_opamp_test", "ATE Op-Amp Gain/Offset Tester", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 293: ATE LDO line-regulation & dropout verifier
# ---------------------------------------------------------------------------
def ex293() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=REG_OK, PA1=DROPOUT */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* 1/2 divider: 3.3V -> 1.65V (2048); OK if > 1.50V (1861) */
        if (v > 1861U) {
            GPIOA_ODR = (1UL << 0);
        } else {
            GPIOA_ODR = (1UL << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex293: ATE LDO Line-Regulation & Dropout Verifier
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ok d_do] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok d_do] [v_ok v_do] d2a
R0 v_ok 0 100k
R1 v_do 0 100k

Vin v_in 0 PWL(0 4.5 220u 4.5 280u 2.8 500u 2.8)
Bldo v_ldo 0 V = min(3.3, max(0, v(v_in) - 0.3))
Rdiv1 v_ldo v_sns 10k
Rdiv2 v_sns 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sns] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ldo) v(v_ok) v(v_do)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_ok, v_do = ys
        pre = (val_at(t, v_ok, 120e-6) > 3.0) and (val_at(t, v_do, 120e-6) < 0.2)
        drop = (val_at(t, v_ok, 420e-6) < 0.2) and (val_at(t, v_do, 420e-6) > 3.0)
        return pre and drop, f"RegOK={pre}, DropoutFlag={drop}"

    return build_and_run(293, SUITE, "ate_ldo_drop", "ATE LDO Reg & Dropout Verifier", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 294: ATE logic-gate truth-table automated verifier (2-in AND/XOR)
# ---------------------------------------------------------------------------
def ex294() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=A, PA1=B, PA2=TT_PASS */
    adc1_init();

    uint32_t pass = 1U;
    for (uint32_t vec = 0U; vec < 4U; vec++) {
        uint32_t a = vec & 1U;
        uint32_t b = (vec >> 1) & 1U;
        GPIOA_ODR = (a << 0) | (b << 1);
        delay_loops(40U);
        uint32_t and_hi = (adc1_read(0U) > 2000U) ? 1U : 0U;
        uint32_t xor_hi = (adc1_read(1U) > 2000U) ? 1U : 0U;
        if (and_hi != (a & b) || xor_hi != (a ^ b)) {
            pass = 0U;
        }
    }
    GPIOA_ODR = pass ? (1UL << 2) : 0U;
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex294: ATE Logic-Gate Truth-Table Verifier (AND/XOR)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_a d_b d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_a d_b d_pass] [v_a v_b v_pass] d2a
R0 v_pass 0 100k

Band v_and 0 V = 3.3 * u(v(v_a) - 1.65) * u(v(v_b) - 1.65)
Bxor v_xor 0 V = 3.3 * abs(u(v(v_a) - 1.65) - u(v(v_b) - 1.65))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_and] v_m0 jit_adc0
a_adc1 [v_xor] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_and) v(v_xor) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_pass = ys
        ok = val_at(t, v_pass, 450e-6) > 3.0
        return ok, f"TT_Pass={val_at(t, v_pass, 450e-6):.2f}V"

    return build_and_run(294, SUITE, "ate_logic_tt", "ATE Logic-Gate Truth-Table", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 295: ATE cable continuity & short-circuit 3-wire harness tester
# ---------------------------------------------------------------------------
def ex295() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002222UL; /* PA0=DRV, PA1=CONT_OK, PA2=FAULT */
    adc1_init();

    GPIOA_ODR = (1UL << 0);
    for (;;) {
        uint32_t w1 = adc1_read(0U);
        uint32_t w2 = adc1_read(1U);
        if (w1 > 2800U && w2 < 500U) {
            GPIOA_ODR = (1UL << 0) | (1UL << 1);
        } else {
            GPIOA_ODR = (1UL << 0) | (1UL << 2);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex295: ATE Cable Continuity & Short-Circuit 3-Wire Tester
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_drv d_ok d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_drv d_ok d_flt] [v_drv v_ok v_flt] d2a
R0 v_ok 0 100k
R1 v_flt 0 100k

* Wire 1 continuity, Wire 2 nominal low (shorted to Wire 1 at 250u)
Rw1 v_drv v_w1 10
Rpd1 v_w1 0 10k
Rpd2 v_w2 0 10k

.model sw1 SW(Ron=1 Roff=1Meg Vt=1.5 Vh=0.2)
Vsh v_sh 0 PWL(0 0 240u 0 250u 3.3 500u 3.3)
S1 v_w1 v_w2 v_sh 0 sw1

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_w1] v_m0 jit_adc0
a_adc1 [v_w2] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_w2) v(v_ok) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_ok, v_flt = ys
        pre = (val_at(t, v_ok, 120e-6) > 3.0) and (val_at(t, v_flt, 120e-6) < 0.2)
        shorted = (val_at(t, v_ok, 400e-6) < 0.2) and (val_at(t, v_flt, 400e-6) > 3.0)
        return pre and shorted, f"ContOK={pre}, ShortDetected={shorted}"

    return build_and_run(295, SUITE, "ate_cable_test", "ATE 3-Wire Cable Harness Tester", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 296: ATE current-sink electronic load (vioarm_dac0 Iset -> vioarm_adc0 Ishunt)
# ---------------------------------------------------------------------------
def ex296() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=TRACK_OK */
    adc1_init();
    dac_init_dual();

    /* Iset = 1.5V (1861) -> Ishunt = 1.5V / 10 = 150mA -> Rshunt=10 ohm -> 1.5V */
    DAC_DHR12R1 = 1861U;
    delay_loops(80U);
    uint32_t vs = adc1_read(0U);
    if (vs >= 1650U && vs <= 2100U) {
        GPIOA_ODR = 1U;
    }
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex296: ATE Current-Sink Electronic Load (DAC->ADC)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok] [v_ok] d2a
R0 v_ok 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_iset jit_dac0

Bshunt v_shunt 0 V = min(3.3, max(0, v(v_iset)))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_shunt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_iset) v(v_shunt) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_iset, v_shunt, v_ok = ys
        vs = val_at(t, v_shunt, 400e-6)
        ok = (1.35 < vs < 1.65) and (val_at(t, v_ok, 450e-6) > 3.0)
        return ok, f"Iset={val_at(t, v_iset, 400e-6):.2f}V, Vshunt={vs:.2f}V, OK={val_at(t, v_ok, 450e-6):.2f}V"

    return build_and_run(296, SUITE, "ate_eload_sink", "ATE Current-Sink Electronic Load", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 297: ATE frequency-response 2-tone filter pass/fail checker
# ---------------------------------------------------------------------------
def ex297() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=FLT_PASS */
    adc1_init();

    /* Low-freq in-band check (0..150u) */
    delay_loops(20U);
    uint32_t v_lo = adc1_read(0U);

    /* Wait for high-freq attenuation */
    delay_loops(120U);
    uint32_t v_hi_max = 0U, v_hi_min = 4095U;
    for (uint32_t i = 0; i < 8U; i++) {
        uint32_t v = adc1_read(0U);
        if (v > v_hi_max) v_hi_max = v;
        if (v < v_hi_min) v_hi_min = v;
    }
    if (v_lo > 1500U && (v_hi_max - v_hi_min) < 1200U) {
        GPIOA_ODR = 1U;
    }
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex297: ATE Frequency-Response 2-Tone Filter Checker
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass] [v_pass] d2a
R0 v_pass 0 100k

* DC+in-band 1.65V -> switch to 1.65 + 1.0*sin(2*pi*50k*t)
Bin v_in 0 V = (time < 200u) ? 1.65 : (1.65 + 1.0 * sin(2 * 3.14159 * 50000 * time))
R1 v_in v_flt 10k
C1 v_flt 0 2.2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_flt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_flt) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_flt, v_pass = ys
        ptp_hf = ptp_in(t, v_flt, 350e-6, 550e-6)
        ok = (ptp_hf < 1.0) and (val_at(t, v_pass, 550e-6) > 3.0)
        return ok, f"HF_Ptp={ptp_hf:.2f}V, Pass={val_at(t, v_pass, 550e-6):.2f}V"

    return build_and_run(297, SUITE, "ate_2tone_filter", "ATE 2-Tone Filter Checker", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 298: ATE brownout-reset threshold sweep verifier (vioarm_vdd)
# ---------------------------------------------------------------------------
def ex298() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=BOOT_PULSE, PA1=ALIVE */
    GPIOA_ODR = 0x03U;
    delay_loops(25U);
    GPIOA_ODR = 0x02U;
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex298: ATE Brownout-Reset Threshold Sweep Verifier (vioarm_vdd)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_p d_a] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_p d_a] [v_p v_a] d2a
R0 v_p 0 100k
R1 v_a 0 100k

Vvdd v_vdd 0 PWL(0 3.3 180u 3.3 220u 1.2 320u 1.2 360u 3.3 600u 3.3)
.model jit_vdd viospice_jit(jit_id="vioarm_vdd")
a_vdd [v_vdd] v_vm jit_vdd
Rmv v_vm 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vdd) v(v_p) v(v_a)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_p, v_a = ys
        edges = _rising_edges(t, v_p, 1.65, 0.0, 580e-6)
        alive_pre = val_at(t, v_a, 140e-6) > 3.0
        alive_post = val_at(t, v_a, 540e-6) > 3.0
        ok = (edges >= 2) and alive_pre and alive_post
        return ok, f"BootPulses={edges}, AlivePre={alive_pre}, AlivePost={alive_post}"

    return build_and_run(298, SUITE, "ate_bor_sweep", "ATE Brownout-Reset Sweep", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 299: ATE dual-DAC + quad-ADC loopback board self-test
# ---------------------------------------------------------------------------
def ex299() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=BIST_PASS */
    adc1_init();
    dac_init_dual();

    /* Write each DAC once */
    DAC_DHR12R1 = 2482U; /* ~2.00V */
    DAC_DHR12R2 = 1489U; /* ~1.20V */
    delay_loops(80U);

    uint32_t a0 = adc1_read(0U); /* ~2482 */
    uint32_t a1 = adc1_read(1U); /* ~1241 */
    uint32_t a2 = adc1_read(2U); /* ~1489 */
    uint32_t a3 = adc1_read(3U); /* ~744 */

    uint32_t ok = (a0 > 2200U && a0 < 2750U) &&
                  (a1 > 1050U && a1 < 1450U) &&
                  (a2 > 1300U && a2 < 1700U) &&
                  (a3 > 600U && a3 < 900U);
    GPIOA_ODR = ok ? 1U : 0U;
    for (;;) { __asm__ volatile("nop"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex299: ATE Dual-DAC + Quad-ADC Loopback Self-Test
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok] [v_ok] d2a
R0 v_ok 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_d0 jit_dac0
a_dac1 [v_zero] v_d1 jit_dac1

R0a v_d0 v_d0h 10k
R0b v_d0h 0 10k
R1a v_d1 v_d1h 10k
R1b v_d1h 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
a_adc0 [v_d0] v_m0 jit_adc0
a_adc1 [v_d0h] v_m1 jit_adc1
a_adc2 [v_d1] v_m2 jit_adc2
a_adc3 [v_d1h] v_m3 jit_adc3
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_d0) v(v_d1) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_d0, v_d1, v_ok = ys
        ok = (1.8 < val_at(t, v_d0, 400e-6) < 2.2) and (1.0 < val_at(t, v_d1, 400e-6) < 1.4) and (val_at(t, v_ok, 450e-6) > 3.0)
        return ok, f"D0={val_at(t, v_d0, 400e-6):.2f}V, D1={val_at(t, v_d1, 400e-6):.2f}V, BIST={val_at(t, v_ok, 450e-6):.2f}V"

    return build_and_run(299, SUITE, "ate_bist_2d4a", "ATE Dual-DAC Quad-ADC BIST", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 300: Grand Finale - Spacecraft EPS (MPPT + BMS + BOR + Telemetry DAC + 4-Rail)
# ---------------------------------------------------------------------------
def ex300() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002222UL; /* PA0=MPPT, PA1=LOAD_SHED, PA2=EPS_OK, PA3=BOOT_PULSE */
    adc1_init();
    dac_init_dual();

    /* Emit boot pulse for BOR verification */
    GPIOA_ODR = (1UL << 3);
    delay_loops(20U);

    uint32_t last_tlm = 0xFFFFU;
    for (;;) {
        uint32_t solar = adc1_read(0U);
        uint32_t bat   = adc1_read(1U);
        uint32_t r3v3  = adc1_read(2U);
        uint32_t r5v   = adc1_read(3U);

        uint32_t mppt = (solar >= 1800U && solar <= 3100U) ? 1U : 0U;
        uint32_t shed = (bat < 2200U) ? 1U : 0U;
        uint32_t rails_ok = (r3v3 > 1800U && r5v > 2200U && !shed) ? 1U : 0U;

        uint32_t tlm = rails_ok ? 3000U : 1200U;
        if (tlm != last_tlm) {
            DAC_DHR12R1 = tlm;
            last_tlm = tlm;
        }
        GPIOA_ODR = (mppt << 0) | (shed << 1) | (rails_ok << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex300: Grand Finale Spacecraft EPS (MPPT+BMS+BOR+DAC+4-Rail)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_mppt d_shed d_ok d_bp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_mppt d_shed d_ok d_bp] [v_mppt v_shed v_ok v_bp] d2a
R0 v_mppt 0 100k
R1 v_shed 0 100k
R2 v_ok 0 100k
R3 v_bp 0 100k

* Solar array V (MPPT active), Battery V (sags at 450u), 3.3V & 5V/2 rails
Vsol v_sol 0 DC 2.1
Vbat v_bat 0 PWL(0 2.5 420u 2.5 440u 1.5 700u 1.5)
Vr33 v_r33 0 DC 2.0
Vr5v v_r5v 0 DC 2.5

* Hardware BOR dip & recovery
Vvdd v_vdd 0 PWL(0 3.3 180u 3.3 210u 1.2 280u 1.2 310u 3.3 700u 3.3)

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_tlm jit_dac0
Rtlm v_tlm 0 100k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_sol] v_m0 jit_adc0
a_adc1 [v_bat] v_m1 jit_adc1
a_adc2 [v_r33] v_m2 jit_adc2
a_adc3 [v_r5v] v_m3 jit_adc3
a_vdd  [v_vdd] v_vm jit_vdd
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg
Rmv v_vm 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mppt) v(v_shed) v(v_ok) v(v_bp) v(v_tlm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mppt, v_shed, v_ok, v_bp, v_tlm = ys
        boots = _rising_edges(t, v_bp, 1.65, 0.0, 680e-6)
        nom = (val_at(t, v_mppt, 120e-6) > 3.0) and (val_at(t, v_ok, 120e-6) > 3.0) and (val_at(t, v_tlm, 120e-6) > 2.0)
        sag = (val_at(t, v_shed, 600e-6) > 3.0) and (val_at(t, v_ok, 600e-6) < 0.2) and (val_at(t, v_tlm, 600e-6) < 1.5)
        ok = (boots >= 2) and nom and sag
        return ok, f"Boots={boots}, NomOK={nom}, SagShed={sag}, Tlm={val_at(t, v_tlm, 120e-6):.2f}->{val_at(t, v_tlm, 600e-6):.2f}V"

    return build_and_run(300, SUITE, "spacecraft_eps_finale", "300th Grand Finale Spacecraft EPS", c_code, netlist, 5, verify)


ALL_RUNNERS = [
    ex276, ex277, ex278, ex279, ex280,
    ex281, ex282, ex283, ex284, ex285,
    ex286, ex287, ex288, ex289, ex290,
    ex291, ex292, ex293, ex294, ex295,
    ex296, ex297, ex298, ex299, ex300,
]

if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
