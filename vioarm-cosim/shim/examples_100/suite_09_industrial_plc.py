#!/usr/bin/env python3
"""Suite 9 (Examples 151-175): Industrial PLC, Process Control & Factory Automation."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_09_industrial_plc"


# ---------------------------------------------------------------------------
# 151: PLC 24V opto-isolated digital input bank (4-ch PA0..PA3 -> PB0..PB3)
# ---------------------------------------------------------------------------
def ex151_plc_24v_opto_in() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    GPIOB_CRL = 0x00002222UL; /* PB0..PB3 push-pull output */

    for (;;) {
        uint32_t in = GPIOA_IDR & 0x0FU;
        GPIOB_ODR = in;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex151: PLC 24V Opto-Isolated Digital Input Bank (4-ch)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2;PA3" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu [d_in0 d_in1 d_in2 d_in3] [d_out0 d_out1 d_out2 d_out3] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_ch0 v_ch1 v_ch2 v_ch3] [d_in0 d_in1 d_in2 d_in3] a2d
a_out [d_out0 d_out1 d_out2 d_out3] [v_out0 v_out1 v_out2 v_out3] d2a
Ro0 v_out0 0 100k
Ro1 v_out1 0 100k
Ro2 v_out2 0 100k
Ro3 v_out3 0 100k

* 24V PLC field inputs stepped across 4 time slots
V24_0 v_f0 0 PWL(0 0 90u 0 100u 24 450u 24 460u 0 800u 0)
V24_1 v_f1 0 PWL(0 0 240u 0 250u 24 600u 24 610u 0 800u 0)
V24_2 v_f2 0 PWL(0 0 390u 0 400u 24 720u 24 730u 0 800u 0)
V24_3 v_f3 0 PWL(0 0 540u 0 550u 24 780u 24 790u 0 800u 0)

* Opto-isolator front-end: 24V -> resistor divider + zener clamp to 3.3V logic
.model d_cl D(Is=1e-9 N=1.05 Rs=0.5 BV=3.3 IBV=1m)
R0a v_f0 v_ch0 22k
R0b v_ch0 0 3.3k
D0 0 v_ch0 d_cl
R1a v_f1 v_ch1 22k
R1b v_ch1 0 3.3k
D1 0 v_ch1 d_cl
R2a v_f2 v_ch2 22k
R2b v_ch2 0 3.3k
D2 0 v_ch2 d_cl
R3a v_f3 v_ch3 22k
R3b v_ch3 0 3.3k
D3 0 v_ch3 d_cl

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_out0) v(v_out1) v(v_out2) v(v_out3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        o0, o1, o2, o3 = ys
        t_init = [val_at(t, o, 50e-6) for o in ys]
        t_1 = val_at(t, o0, 180e-6)
        t_2 = val_at(t, o1, 320e-6)
        t_3 = val_at(t, o2, 480e-6)
        t_4 = val_at(t, o3, 660e-6)
        t_end = val_at(t, o0, 760e-6)
        ok = (
            all(v < 0.3 for v in t_init)
            and t_1 > 3.0
            and t_2 > 3.0
            and t_3 > 3.0
            and t_4 > 3.0
            and t_end < 0.3
        )
        return ok, f"init_max={max(t_init):.2f}V, CH0={t_1:.2f}V, CH1={t_2:.2f}V, CH2={t_3:.2f}V, CH3={t_4:.2f}V, CH0_end={t_end:.2f}V"

    return build_and_run(151, SUITE, "plc_24v_opto_in", "PLC 24V Opto Input Bank (4-ch)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 152: Emergency-Stop (E-Stop) dual-channel safety relay interlock
# ---------------------------------------------------------------------------
def ex152_estop_dual_relay() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    GPIOB_CRL = 0x00000022UL; /* PB0=COIL, PB1=FAULT */

    uint32_t fault = 0U;
    for (;;) {
        uint32_t idr = GPIOA_IDR;
        uint32_t ch1 = (idr >> 0) & 1U;
        uint32_t ch2 = (idr >> 1) & 1U;
        uint32_t rst = (idr >> 2) & 1U;

        if (!ch1 || !ch2) {
            fault = 1U;
        } else if (rst) {
            fault = 0U;
        }

        if (!fault && ch1 && ch2) {
            GPIOB_ODR = 0x01U; /* COIL=1, FAULT=0 */
        } else {
            GPIOB_ODR = 0x02U; /* COIL=0, FAULT=1 */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex152: E-Stop Dual-Channel Safety Relay Interlock
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PB0;PB1"] delay=1n)
a_mcu [d_ch1 d_ch2 d_rst] [d_coil d_flt] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_ch1 v_ch2 v_rst] [d_ch1 d_ch2 d_rst] a2d
a_out [d_coil d_flt] [v_coil v_flt] d2a
Rc v_coil 0 100k
Rf v_flt 0 100k

* CH1 drops at 200u..420u (E-Stop pressed), returns HIGH at 420u (latched!), RESET pulse at 620u..700u
Vch1 v_ch1 0 PWL(0 3.3 190u 3.3 200u 0 410u 0 420u 3.3 900u 3.3)
Vch2 v_ch2 0 DC 3.3
Vrst v_rst 0 PWL(0 0 610u 0 620u 3.3 700u 3.3 710u 0 900u 0)

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ch1) v(v_coil) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_coil, v_flt = ys
        c_ok = val_at(t, v_coil, 120e-6)
        c_trip = val_at(t, v_coil, 300e-6)
        f_trip = val_at(t, v_flt, 300e-6)
        c_latch = val_at(t, v_coil, 520e-6)
        c_rst = val_at(t, v_coil, 800e-6)
        f_rst = val_at(t, v_flt, 800e-6)
        ok = (c_ok > 3.0) and (c_trip < 0.3) and (f_trip > 3.0) and (c_latch < 0.3) and (c_rst > 3.0) and (f_rst < 0.3)
        return ok, f"ok={c_ok:.2f}V, trip={c_trip:.2f}V/flt={f_trip:.2f}V, latch={c_latch:.2f}V, rst={c_rst:.2f}V/flt={f_rst:.2f}V"

    return build_and_run(152, SUITE, "estop_dual_relay", "E-Stop Dual-Channel Safety Relay", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 153: Light-curtain safety mute & trip latch
# ---------------------------------------------------------------------------
def ex153_light_curtain_mute() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=RUN, PB1=TRIP */

    uint32_t trip = 0U;
    for (;;) {
        uint32_t idr = GPIOA_IDR;
        uint32_t beam_clear = (idr >> 0) & 1U;
        uint32_t mute = (idr >> 1) & 1U;

        if (!beam_clear && !mute) {
            trip = 1U;
        }
        if (trip) {
            GPIOB_ODR = 0x02U; /* RUN=0, TRIP=1 */
        } else {
            GPIOB_ODR = 0x01U; /* RUN=1, TRIP=0 */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex153: Light-Curtain Safety Mute & Trip Latch
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_beam d_mute] [d_run d_trip] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_beam v_mute] [d_beam d_mute] a2d
a_out [d_run d_trip] [v_run v_trip] d2a
Rr v_run 0 100k
Rt v_trip 0 100k

* 150..350u: beam blocked WHILE MUTED (safe, no trip)
* 500..650u: beam blocked UNMUTED (trip latch!)
* 650..900u: beam cleared (stays latched!)
Vbeam v_beam 0 PWL(0 3.3 140u 3.3 150u 0 340u 0 350u 3.3 490u 3.3 500u 0 640u 0 650u 3.3 900u 3.3)
Vmute v_mute 0 PWL(0 0 100u 0 110u 3.3 390u 3.3 400u 0 900u 0)

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_beam) v(v_mute) v(v_run) v(v_trip)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_run, v_trip = ys
        r_muted = val_at(t, v_run, 250e-6)
        t_muted = val_at(t, v_trip, 250e-6)
        r_trip = val_at(t, v_run, 580e-6)
        t_trip = val_at(t, v_trip, 580e-6)
        r_latch = val_at(t, v_run, 820e-6)
        t_latch = val_at(t, v_trip, 820e-6)
        ok = (r_muted > 3.0) and (t_muted < 0.3) and (r_trip < 0.3) and (t_trip > 3.0) and (r_latch < 0.3) and (t_latch > 3.0)
        return ok, f"muted:R={r_muted:.2f}/T={t_muted:.2f}, trip:R={r_trip:.2f}/T={t_trip:.2f}, latch:R={r_latch:.2f}/T={t_latch:.2f}"

    return build_and_run(153, SUITE, "light_curtain_mute", "Light-Curtain Safety Mute & Trip", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 154: Conveyor belt VFD soft-ramp speed controller (vioarm_dac0)
# ---------------------------------------------------------------------------
def ex154_vfd_soft_ramp() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=RUN_ACTIVE */
    dac_init_dual();
    adc1_init();

    uint32_t speed = 0U;
    uint32_t last = 99999U;
    for (;;) {
        uint32_t run_cmd = (adc1_read(0U) > 1861U) ? 1U : 0U;
        if (run_cmd) {
            if (speed < 3400U) {
                speed += 120U;
            }
        } else {
            speed = 0U;
        }
        if (speed != last) {
            DAC_DHR12R1 = speed;
            last = speed;
        }
        GPIOA_ODR = run_cmd;
        delay_loops(18U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex154: Conveyor Belt VFD Soft-Ramp Speed Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_act] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_act] [v_act] d2a
Ract v_act 0 100k

Vrun v_run 0 PWL(0 0 110u 0 120u 3.3 1200u 3.3)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_run] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0
Rlp v_dac0 v_vfd 1k
Clp v_vfd 0 22n

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_run) v(v_dac0) v(v_vfd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_vfd = ys
        v0 = val_at(t, v_vfd, 80e-6)
        vmid = val_at(t, v_vfd, 450e-6)
        vend = val_at(t, v_vfd, 1.15e-3)
        ok = (v0 < 0.2) and (0.3 < vmid < vend) and (vend > 2.2)
        return ok, f"V0={v0:.2f}V, Vmid={vmid:.2f}V, Vend={vend:.2f}V"

    return build_and_run(154, SUITE, "vfd_soft_ramp", "Conveyor VFD Soft-Ramp (DAC0)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 155: Pneumatic cylinder extend/retract limit-switch sequencer
# ---------------------------------------------------------------------------
def ex155_pneumatic_cyl_seq() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=SOL_EXT, PB1=SOL_RET */

    /* 0=IDLE, 1=EXTENDING, 2=RETRACTING, 3=DONE */
    uint32_t st = 0U;
    for (;;) {
        uint32_t idr = GPIOA_IDR;
        uint32_t start = (idr >> 0) & 1U;
        uint32_t ls_ret = (idr >> 1) & 1U;
        uint32_t ls_ext = (idr >> 2) & 1U;

        if (st == 0U && start && ls_ret) {
            st = 1U;
        } else if (st == 1U && ls_ext) {
            st = 2U;
        } else if (st == 2U && ls_ret) {
            st = 3U;
        }

        if (st == 1U) {
            GPIOB_ODR = 0x01U; /* SOL_EXT */
        } else if (st == 2U) {
            GPIOB_ODR = 0x02U; /* SOL_RET */
        } else {
            GPIOB_ODR = 0x00U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex155: Pneumatic Cylinder Extend/Retract Limit-Switch Sequencer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PB0;PB1"] delay=1n)
a_mcu [d_start d_lsret d_lsext] [d_ext d_ret] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_start v_lsret v_lsext] [d_start d_lsret d_lsext] a2d
a_out [d_ext d_ret] [v_ext v_ret] d2a
Re v_ext 0 100k
Rr v_ret 0 100k

* Start pulse at 100u; LS_RET clears at 160u; LS_EXT hits at 380u; LS_RET hits again at 680u
Vstart v_start 0 PWL(0 0 90u 0 100u 3.3 180u 3.3 190u 0 900u 0)
Vlsret v_lsret 0 PWL(0 3.3 150u 3.3 160u 0 670u 0 680u 3.3 900u 3.3)
Vlsext v_lsext 0 PWL(0 0 370u 0 380u 3.3 460u 3.3 470u 0 900u 0)

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ext) v(v_ret)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ext, v_ret = ys
        e0 = val_at(t, v_ext, 50e-6)
        e1 = val_at(t, v_ext, 260e-6)
        r1 = val_at(t, v_ret, 260e-6)
        e2 = val_at(t, v_ext, 540e-6)
        r2 = val_at(t, v_ret, 540e-6)
        r3 = val_at(t, v_ret, 820e-6)
        ok = (e0 < 0.3) and (e1 > 3.0) and (r1 < 0.3) and (e2 < 0.3) and (r2 > 3.0) and (r3 < 0.3)
        return ok, f"idle={e0:.2f}, ext={e1:.2f}/{r1:.2f}, ret={e2:.2f}/{r2:.2f}, done_ret={r3:.2f}"

    return build_and_run(155, SUITE, "pneumatic_cyl_seq", "Pneumatic Cylinder Sequencer", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 156: Tank level 2-float pump fill/drain hysteresis controller
# ---------------------------------------------------------------------------
def ex156_tank_level_hysteresis() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000002UL; /* PB0=PUMP */

    uint32_t pump = 0U;
    for (;;) {
        uint32_t idr = GPIOA_IDR;
        uint32_t fl_low = (idr >> 0) & 1U;
        uint32_t fl_high = (idr >> 1) & 1U;

        if (!fl_low) {
            pump = 1U;
        } else if (fl_high) {
            pump = 0U;
        }
        GPIOB_ODR = pump;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex156: Tank Level 2-Float Pump Hysteresis Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0"] delay=1n)
a_mcu [d_low d_high] [d_pump] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_low v_high] [d_low d_high] a2d
a_out [d_pump] [v_pump] d2a
Rp v_pump 0 100k

* 0..150u: empty (LOW=0, HIGH=0) -> PUMP=1
* 150..350u: filling mid (LOW=1, HIGH=0) -> PUMP stays 1
* 350..500u: full (LOW=1, HIGH=1) -> PUMP=0
* 500..700u: draining mid (LOW=1, HIGH=0) -> PUMP stays 0
* 700..900u: empty (LOW=0, HIGH=0) -> PUMP=1 again
Vlow v_low 0 PWL(0 0 140u 0 150u 3.3 690u 3.3 700u 0 900u 0)
Vhigh v_high 0 PWL(0 0 340u 0 350u 3.3 490u 3.3 500u 0 900u 0)

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_low) v(v_high) v(v_pump)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_pump = ys
        p1 = val_at(t, v_pump, 80e-6)
        p2 = val_at(t, v_pump, 250e-6)
        p3 = val_at(t, v_pump, 430e-6)
        p4 = val_at(t, v_pump, 600e-6)
        p5 = val_at(t, v_pump, 820e-6)
        ok = (p1 > 3.0) and (p2 > 3.0) and (p3 < 0.3) and (p4 < 0.3) and (p5 > 3.0)
        return ok, f"empty={p1:.1f}, fill={p2:.1f}, full={p3:.1f}, drain={p4:.1f}, empty2={p5:.1f}"

    return build_and_run(156, SUITE, "tank_level_hysteresis", "Tank Level 2-Float Hysteresis", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 157: Boiler pressure PI proportional valve controller
# ---------------------------------------------------------------------------
def ex157_boiler_pressure_pi() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=VALVE_HI */
    dac_init_dual();
    adc1_init();

    int32_t integ = 0;
    uint32_t last = 99999U;
    for (;;) {
        int32_t pv = (int32_t)adc1_read(0U);
        int32_t err = 2048 - pv; /* setpoint 1.65V */
        integ += err / 32;
        if (integ > 1000) integ = 1000;
        if (integ < -1000) integ = -1000;

        int32_t out = 2048 + err + integ;
        if (out < 100) out = 100;
        if (out > 4000) out = 4000;
        uint32_t uout = (uint32_t)out;
        if (uout != last) {
            DAC_DHR12R1 = uout;
            last = uout;
        }
        GPIOA_ODR = (uout > 2048U) ? 1U : 0U;
        delay_loops(10U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex157: Boiler Pressure PI Proportional Valve Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

Vpress v_press 0 PWL(0 0.8 350u 0.8 450u 2.6 900u 2.6)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_press] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_valve jit_dac0
Rv v_valve 0 100k

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_press) v(v_valve)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_valve = ys
        v_low_p = avg_in(t, v_valve, 150e-6, 320e-6)
        v_high_p = avg_in(t, v_valve, 600e-6, 850e-6)
        ok = (v_low_p > 2.4) and (v_high_p < 1.1)
        return ok, f"valve@lowP={v_low_p:.2f}V, valve@highP={v_high_p:.2f}V"

    return build_and_run(157, SUITE, "boiler_pressure_pi", "Boiler Pressure PI Valve (ADC+DAC)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 158: Batch weight hopper filler (fast fill -> dribble -> cutoff)
# ---------------------------------------------------------------------------
def ex158_batch_weight_hopper() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000222UL; /* PB0=FAST, PB1=DRIBBLE, PB2=DONE */
    adc1_init();

    for (;;) {
        uint32_t w = adc1_read(0U);
        if (w < 1861U) {
            GPIOB_ODR = 0x03U; /* FAST + DRIBBLE */
        } else if (w < 3103U) {
            GPIOB_ODR = 0x02U; /* DRIBBLE only */
        } else {
            GPIOB_ODR = 0x04U; /* DONE */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex158: Batch Weight Hopper Filler (Fast -> Dribble -> Cutoff)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2"] delay=1n)
a_mcu null [d_fast d_drib d_done] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_fast d_drib d_done] [v_fast v_drib v_done] d2a
Rf v_fast 0 100k
Rd v_drib 0 100k
Rn v_done 0 100k

* Load cell weight ramp 0.2V -> 3.0V
Vwt v_wt 0 PWL(0 0.2 900u 3.0)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_wt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_wt) v(v_fast) v(v_drib) v(v_done)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vf, vd, vn = ys
        ok1 = val_at(t, vf, 200e-6) > 3.0 and val_at(t, vd, 200e-6) > 3.0 and val_at(t, vn, 200e-6) < 0.3
        ok2 = val_at(t, vf, 580e-6) < 0.3 and val_at(t, vd, 580e-6) > 3.0 and val_at(t, vn, 580e-6) < 0.3
        ok3 = val_at(t, vf, 850e-6) < 0.3 and val_at(t, vd, 850e-6) < 0.3 and val_at(t, vn, 850e-6) > 3.0
        return (ok1 and ok2 and ok3), f"fast={ok1}, dribble={ok2}, cutoff={ok3}"

    return build_and_run(158, SUITE, "batch_weight_hopper", "Batch Weight Hopper Filler", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 159: Turbidity optical sensor water-quality alarm
# ---------------------------------------------------------------------------
def ex159_turbidity_alarm() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=WARN, PB1=ALARM */
    adc1_init();

    for (;;) {
        uint32_t t = adc1_read(0U);
        uint32_t o = 0U;
        if (t > 1489U) o |= 0x01U; /* > 1.2V */
        if (t > 2730U) o |= 0x02U; /* > 2.2V */
        GPIOB_ODR = o;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex159: Turbidity Optical Sensor Water-Quality Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_warn d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_warn d_alm] [v_warn v_alm] d2a
Rw v_warn 0 100k
Ra v_alm 0 100k

Vturb v_turb 0 PWL(0 0.5 250u 0.5 300u 1.7 550u 1.7 600u 2.8 850u 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_turb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_turb) v(v_warn) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vw, va = ys
        ok1 = val_at(t, vw, 150e-6) < 0.3 and val_at(t, va, 150e-6) < 0.3
        ok2 = val_at(t, vw, 450e-6) > 3.0 and val_at(t, va, 450e-6) < 0.3
        ok3 = val_at(t, vw, 750e-6) > 3.0 and val_at(t, va, 750e-6) > 3.0
        return (ok1 and ok2 and ok3), f"clean={ok1}, warn={ok2}, alarm={ok3}"

    return build_and_run(159, SUITE, "turbidity_alarm", "Turbidity Water-Quality Alarm", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 160: Flow-meter paddlewheel pulse rate threshold alarm
# ---------------------------------------------------------------------------
def ex160_flow_pulse_alarm() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000002UL; /* PB0=LOW_FLOW_ALARM */

    uint32_t prev = 0U;
    uint32_t miss = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            miss = 0U;
        } else {
            if (miss < 1000U) miss++;
        }
        prev = cur;
        GPIOB_ODR = (miss > 35U) ? 1U : 0U;
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex160: Flow-Meter Paddlewheel Pulse Rate Threshold Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_flw] [d_alm] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_flw] [d_flw] a2d
a_out [d_alm] [v_alm] d2a
Ra v_alm 0 100k

* Paddlewheel pulses 0..420u (40u period), then flow stops
Vflw v_flw 0 PWL(0 0 20u 3.3 40u 0 60u 3.3 80u 0 100u 3.3 120u 0 140u 3.3 160u 0 180u 3.3 200u 0 220u 3.3 240u 0 260u 3.3 280u 0 300u 3.3 320u 0 340u 3.3 360u 0 380u 3.3 400u 0 1.2m 0)

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_flw) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_alm = ys
        a_flow = val_at(t, v_alm, 250e-6)
        a_stop = val_at(t, v_alm, 1.15e-3)
        ok = (a_flow < 0.3) and (a_stop > 3.0)
        return ok, f"alm_flowing={a_flow:.2f}V, alm_stopped={a_stop:.2f}V"

    return build_and_run(160, SUITE, "flow_pulse_alarm", "Flow-Meter Pulse Rate Alarm", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 161: Industrial 0-10V analog output (vioarm_dac0 x 3.03 amp) calibrator
# ---------------------------------------------------------------------------
def ex161_analog_0_10v_cal() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=HIGH_RANGE */
    dac_init_dual();
    adc1_init();
    uint32_t last = 99999U;

    for (;;) {
        uint32_t cmd = adc1_read(0U);
        uint32_t code = 0U;
        if (cmd > 2700U)      code = 4095U; /* 3.30V -> 10.0V */
        else if (cmd > 1200U) code = 2048U; /* 1.65V -> 5.0V */
        if (code != last) {
            DAC_DHR12R1 = code;
            last = code;
        }
        GPIOA_ODR = (code >= 2048U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex161: Industrial 0-10V Analog Output Calibrator (DAC0 x 3.03)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

* 0..250u: 0.4V (0%), 250..550u: 1.65V (50%), 550..850u: 2.8V (100%)
Vcmd v_cmd 0 PWL(0 0.4 240u 0.4 250u 1.65 540u 1.65 550u 2.8 850u 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cmd] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* Non-inverting precision gain stage x 3.03 -> 0..10V output
Eamp v_10v 0 v_dac0 0 3.03
Rload v_10v 0 10k

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_10v)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v10 = ys
        c0 = val_at(t, v10, 150e-6)
        c5 = val_at(t, v10, 420e-6)
        c10 = val_at(t, v10, 720e-6)
        ok = (c0 < 0.3) and (4.7 < c5 < 5.3) and (9.6 < c10 < 10.3)
        return ok, f"0%={c0:.2f}V, 50%={c5:.2f}V, 100%={c10:.2f}V"

    return build_and_run(161, SUITE, "analog_0_10v_cal", "0-10V Analog Output Calibrator", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 162: 3-phase mains under-voltage monitor (vioarm_adc0..2)
# ---------------------------------------------------------------------------
def ex162_three_phase_uv() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=UV_FAULT, PB1=PHB_FAULT */
    adc1_init();

    for (;;) {
        uint32_t va = adc1_read(0U);
        uint32_t vb = adc1_read(1U);
        uint32_t vc = adc1_read(2U);
        uint32_t o = 0U;
        if (va < 1861U || vb < 1861U || vc < 1861U) o |= 0x01U;
        if (vb < 1861U) o |= 0x02U;
        GPIOB_ODR = o;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex162: 3-Phase Mains Under-Voltage Monitor (ADC0..2)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_uv d_phb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_uv d_phb] [v_uv v_phb] d2a
Ru v_uv 0 100k
Rb v_phb 0 100k

Vpha v_pha 0 DC 2.2
Vphb v_phb_in 0 PWL(0 2.2 280u 2.2 300u 0.9 580u 0.9 600u 2.2 850u 2.2)
Vphc v_phc 0 DC 2.2

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_pha] v_m0 jit_adc0
a_adc1 [v_phb_in] v_m1 jit_adc1
a_adc2 [v_phc] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_phb_in) v(v_uv) v(v_phb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_uv, v_phb = ys
        ok1 = val_at(t, v_uv, 150e-6) < 0.3 and val_at(t, v_phb, 150e-6) < 0.3
        ok2 = val_at(t, v_uv, 450e-6) > 3.0 and val_at(t, v_phb, 450e-6) > 3.0
        ok3 = val_at(t, v_uv, 750e-6) < 0.3 and val_at(t, v_phb, 750e-6) < 0.3
        return (ok1 and ok2 and ok3), f"norm={ok1}, sag={ok2}, recover={ok3}"

    return build_and_run(162, SUITE, "three_phase_uv", "3-Phase Under-Voltage Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 163: Motor soft-starter SCR phase-angle delay ramp
# ---------------------------------------------------------------------------
def ex163_soft_starter_scr() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000002UL; /* PB0=RUN_LED */
    dac_init_dual();
    adc1_init();

    uint32_t firing = 0U;
    uint32_t last = 99999U;
    for (;;) {
        uint32_t start = (adc1_read(0U) > 1861U) ? 1U : 0U;
        if (start) {
            GPIOB_ODR = 1U;
            if (firing < 3600U) {
                firing += 130U;
            }
        } else {
            GPIOB_ODR = 0U;
            firing = 0U;
        }
        if (firing != last) {
            DAC_DHR12R1 = firing;
            last = firing;
        }
        delay_loops(18U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex163: Motor Soft-Starter SCR Phase-Angle Delay Ramp
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0"] delay=1n)
a_mcu null [d_run] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_run] [v_run] d2a
Rr v_run 0 100k

Vstart v_start 0 PWL(0 0 100u 0 110u 3.3 1.2m 3.3)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_start] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_scr jit_dac0
Rlp v_scr v_mtr 1k
Clp v_mtr 0 22n

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_run) v(v_mtr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_run, v_mtr = ys
        m0 = val_at(t, v_mtr, 60e-6)
        mmid = val_at(t, v_mtr, 450e-6)
        mend = val_at(t, v_mtr, 1.15e-3)
        r_end = val_at(t, v_run, 1.15e-3)
        ok = (m0 < 0.2) and (0.3 < mmid < mend) and (mend > 2.3) and (r_end > 3.0)
        return ok, f"M0={m0:.2f}V, Mmid={mmid:.2f}V, Mend={mend:.2f}V, RUN={r_end:.2f}V"

    return build_and_run(163, SUITE, "soft_starter_scr", "Motor Soft-Starter SCR Ramp", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 164: Compressor pressure cut-in/cut-out hysteresis controller
# ---------------------------------------------------------------------------
def ex164_compressor_hysteresis() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000002UL; /* PB0=COMP_ON */
    adc1_init();

    uint32_t on = 0U;
    for (;;) {
        uint32_t p = adc1_read(0U);
        if (p < 1489U) {        /* < 1.2V cut-in */
            on = 1U;
        } else if (p > 2979U) { /* > 2.4V cut-out */
            on = 0U;
        }
        GPIOB_ODR = on;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex164: Compressor Pressure Cut-In/Cut-Out Hysteresis
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0"] delay=1n)
a_mcu null [d_comp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_comp] [v_comp] d2a
Rc v_comp 0 100k

* Pressure rises 0.9V -> 2.7V -> falls back to 0.9V
Vp v_p 0 PWL(0 0.9 450u 2.7 900u 0.9)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_p) v(v_comp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc = ys
        c_low = val_at(t, vc, 50e-6)
        c_mid_up = val_at(t, vc, 230e-6)
        c_high = val_at(t, vc, 450e-6)
        c_mid_dn = val_at(t, vc, 670e-6)
        c_low2 = val_at(t, vc, 860e-6)
        ok = (c_low > 3.0) and (c_mid_up > 3.0) and (c_high < 0.3) and (c_mid_dn < 0.3) and (c_low2 > 3.0)
        return ok, f"low={c_low:.1f}, midUp={c_mid_up:.1f}, hi={c_high:.1f}, midDn={c_mid_dn:.1f}, low2={c_low2:.1f}"

    return build_and_run(164, SUITE, "compressor_hysteresis", "Compressor Pressure Hysteresis", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 165: Vibration accelerometer bearing-wear RMS alarm
# ---------------------------------------------------------------------------
def ex165_vibration_rms_alarm() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000002UL; /* PB0=VIB_ALARM */
    adc1_init();

    uint32_t env = 0U;
    for (;;) {
        int32_t s = (int32_t)adc1_read(0U) - 2048;
        uint32_t mag = (uint32_t)((s < 0) ? -s : s);
        env = (env * 7U + mag) >> 3;
        GPIOB_ODR = (env > 450U) ? 1U : 0U;
        delay_loops(4U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex165: Vibration Accelerometer Bearing-Wear RMS Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0"] delay=1n)
a_mcu null [d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_alm] [v_alm] d2a
Ra v_alm 0 100k

* Quiet baseline 0..350u (1.65V DC), then strong bearing vibration (1.65V +/- 1.0V at 15kHz)
Vbase v_b 0 DC 1.65
Vvib v_acc v_b SIN(0 1.0 15k 350u)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_acc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 1.0m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_acc) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_alm = ys
        a_quiet = val_at(t, v_alm, 250e-6)
        a_vib = avg_in(t, v_alm, 650e-6, 980e-6)
        ok = (a_quiet < 0.3) and (a_vib > 2.2)
        return ok, f"quiet={a_quiet:.2f}V, vib_avg={a_vib:.2f}V"

    return build_and_run(165, SUITE, "vibration_rms_alarm", "Vibration Bearing-Wear RMS Alarm", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 166: Ultrasonic tank-level 4-zone bargraph indicator
# ---------------------------------------------------------------------------
def ex166_ultrasonic_bargraph() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00002222UL; /* PB0..PB3 bargraph */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t bar = 0U;
        if (v > 744U)  bar |= 0x01U; /* > 0.6V */
        if (v > 1613U) bar |= 0x02U; /* > 1.3V */
        if (v > 2482U) bar |= 0x04U; /* > 2.0V */
        if (v > 3226U) bar |= 0x08U; /* > 2.6V */
        GPIOB_ODR = bar;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex166: Ultrasonic Tank-Level 4-Zone Bargraph Indicator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu null [d_b0 d_b1 d_b2 d_b3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_b0 d_b1 d_b2 d_b3] [v_b0 v_b1 v_b2 v_b3] d2a
Rb0 v_b0 0 100k
Rb1 v_b1 0 100k
Rb2 v_b2 0 100k
Rb3 v_b3 0 100k

Vlvl v_lvl 0 PWL(0 0.2 900u 3.0)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lvl] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_b0) v(v_b1) v(v_b2) v(v_b3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        def count_at(ts: float) -> int:
            return sum(1 for y in ys if val_at(t, y, ts) > 2.0)

        c0 = count_at(60e-6)
        c1 = count_at(260e-6)
        c2 = count_at(480e-6)
        c3 = count_at(700e-6)
        c4 = count_at(860e-6)
        ok = (c0 == 0) and (c1 == 1) and (c2 == 2) and (c3 == 3) and (c4 == 4)
        return ok, f"bars=[{c0},{c1},{c2},{c3},{c4}]"

    return build_and_run(166, SUITE, "ultrasonic_bargraph", "Ultrasonic 4-Zone Bargraph", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 167: Inductive proximity metal-part counter (batch-of-4 trigger)
# ---------------------------------------------------------------------------
def ex167_inductive_batch_cnt() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=BATCH_FULL, PB1=DIVERT */

    uint32_t prev = 0U;
    uint32_t cnt = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            cnt++;
        }
        prev = cur;
        GPIOB_ODR = (cnt >= 4U) ? 0x03U : 0x00U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex167: Inductive Proximity Metal-Part Counter (Batch-of-4)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_prox] [d_full d_div] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_prox] [d_prox] a2d
a_out [d_full d_div] [v_full v_div] d2a
Rf v_full 0 100k
Rd v_div 0 100k

* 5 part pulses: 100u, 220u, 340u, 460u (batch!), 580u
Vprox v_prox 0 PWL(0 0 90u 0 100u 3.3 140u 3.3 150u 0 210u 0 220u 3.3 260u 3.3 270u 0 330u 0 340u 3.3 380u 3.3 390u 0 450u 0 460u 3.3 500u 3.3 510u 0 570u 0 580u 3.3 620u 3.3 630u 0 800u 0)

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_prox) v(v_full) v(v_div)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_full, v_div = ys
        b3 = val_at(t, v_full, 410e-6)
        b4 = val_at(t, v_full, 540e-6)
        d4 = val_at(t, v_div, 540e-6)
        ok = (b3 < 0.3) and (b4 > 3.0) and (d4 > 3.0)
        return ok, f"after3={b3:.2f}V, after4={b4:.2f}V, divert={d4:.2f}V"

    return build_and_run(167, SUITE, "inductive_batch_cnt", "Inductive Batch-of-4 Counter", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 168: Optical encoder conveyor jam detector (missing-pulse timeout)
# ---------------------------------------------------------------------------
def ex168_encoder_jam_detect() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000002UL; /* PB0=JAM_ALARM */

    uint32_t prev = 0U;
    uint32_t miss = 0U;
    uint32_t jam = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur != prev) {
            miss = 0U;
            prev = cur;
        } else {
            if (miss < 1000U) miss++;
        }
        if (miss > 40U) {
            jam = 1U;
        }
        GPIOB_ODR = jam;
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex168: Optical Encoder Conveyor Jam Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_enc] [d_jam] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_enc] [d_enc] a2d
a_out [d_jam] [v_jam] d2a
Rj v_jam 0 100k

* Encoder spins 0..400u, then jams (stays low)
Venc v_enc 0 PWL(0 0 20u 3.3 40u 0 60u 3.3 80u 0 100u 3.3 120u 0 140u 3.3 160u 0 180u 3.3 200u 0 220u 3.3 240u 0 260u 3.3 280u 0 300u 3.3 320u 0 340u 3.3 360u 0 380u 3.3 400u 0 1.2m 0)

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_enc) v(v_jam)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_jam = ys
        j_run = val_at(t, v_jam, 250e-6)
        j_end = val_at(t, v_jam, 1.15e-3)
        ok = (j_run < 0.3) and (j_end > 3.0)
        return ok, f"jam_running={j_run:.2f}V, jam_stalled={j_end:.2f}V"

    return build_and_run(168, SUITE, "encoder_jam_detect", "Optical Encoder Jam Detector", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 169: Heat-exchanger differential temp (Tin - Tout, vioarm_adc0..1) controller
# ---------------------------------------------------------------------------
def ex169_hx_diff_temp() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000002UL; /* PB0=COOL_VALVE */
    adc1_init();

    for (;;) {
        int32_t tin = (int32_t)adc1_read(0U);
        int32_t tout = (int32_t)adc1_read(1U);
        int32_t dt = tin - tout;
        GPIOB_ODR = (dt > 620) ? 1U : 0U; /* > 0.5V delta */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex169: Heat-Exchanger Differential Temp Controller (Tin - Tout)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0"] delay=1n)
a_mcu null [d_cool] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_cool] [v_cool] d2a
Rc v_cool 0 100k

Vtin v_tin 0 PWL(0 1.5 240u 1.5 260u 2.5 540u 2.5 560u 1.6 850u 1.6)
Vtout v_tout 0 DC 1.3

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_tin] v_m0 jit_adc0
a_adc1 [v_tout] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_tin) v(v_tout) v(v_cool)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vc = ys
        c1 = val_at(t, vc, 120e-6)
        c2 = val_at(t, vc, 400e-6)
        c3 = val_at(t, vc, 720e-6)
        ok = (c1 < 0.3) and (c2 > 3.0) and (c3 < 0.3)
        return ok, f"low_dT={c1:.2f}V, high_dT={c2:.2f}V, recover={c3:.2f}V"

    return build_and_run(169, SUITE, "hx_diff_temp", "Heat-Exchanger dT Controller", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 170: Chemical dosing peristaltic pump timed pulse controller
# ---------------------------------------------------------------------------
def ex170_dosing_pump_pulse() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000002UL; /* PB0=PUMP_PULSE */

    uint32_t prev = 0U;
    uint32_t rem = 0U;
    for (;;) {
        uint32_t trig = GPIOA_IDR & 1U;
        if (trig && !prev && rem == 0U) {
            rem = 35U;
        }
        prev = trig;
        if (rem > 0U) {
            GPIOB_ODR = 1U;
            rem--;
        } else {
            GPIOB_ODR = 0U;
        }
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex170: Chemical Dosing Peristaltic Pump Timed Pulse
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_trig] [d_pump] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_trig] [d_trig] a2d
a_out [d_pump] [v_pump] d2a
Rp v_pump 0 100k

Vtrig v_trig 0 PWL(0 0 110u 0 120u 3.3 170u 3.3 180u 0 1.2m 0)

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_trig) v(v_pump)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vp = ys
        p_pre = val_at(t, vp, 60e-6)
        p_peak = float(np.max(vp[(t >= 110e-6) & (t <= 600e-6)]))
        p_post = val_at(t, vp, 1.15e-3)
        ok = (p_pre < 0.3) and (p_peak > 3.0) and (p_post < 0.3)
        return ok, f"pre={p_pre:.2f}V, peak={p_peak:.2f}V, post={p_post:.2f}V"

    return build_and_run(170, SUITE, "dosing_pump_pulse", "Chemical Dosing Pump Pulse", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 171: Welding arc-current over-duty thermal protection
# ---------------------------------------------------------------------------
def ex171_welding_overduty() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=THERMAL_TRIP, PB1=ARC_EN */
    adc1_init();

    uint32_t heat = 0U;
    uint32_t trip = 0U;
    for (;;) {
        uint32_t i_w = adc1_read(0U);
        if (!trip) {
            if (i_w > 1861U) { /* > 1.5V welding arc */
                heat += 4U;
            } else if (heat > 0U) {
                heat--;
            }
            if (heat >= 80U) {
                trip = 1U;
            }
        }
        GPIOB_ODR = trip ? 0x01U : 0x02U;
        delay_loops(4U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex171: Welding Arc-Current Over-Duty Thermal Protection
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_trip d_en] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_trip d_en] [v_trip v_en] d2a
Rt v_trip 0 100k
Re v_en 0 100k

* Arc idle 0..150u, high current weld 150u..1.1m
Viw v_iw 0 PWL(0 0.2 140u 0.2 150u 2.8 1.1m 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_iw] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 1.1m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_iw) v(v_trip) v(v_en)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vt, ve = ys
        ok1 = val_at(t, vt, 100e-6) < 0.3 and val_at(t, ve, 100e-6) > 3.0
        ok2 = val_at(t, vt, 1.05e-3) > 3.0 and val_at(t, ve, 1.05e-3) < 0.3
        return (ok1 and ok2), f"idle_ok={ok1}, thermal_trip={ok2}"

    return build_and_run(171, SUITE, "welding_overduty", "Welding Over-Duty Thermal Protect", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 172: Kiln 2-zone independent temperature controllers (vioarm_adc0..1)
# ---------------------------------------------------------------------------
def ex172_kiln_2zone_ctrl() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=HTR1, PB1=HTR2 */
    adc1_init();

    uint32_t h1 = 0U, h2 = 0U;
    for (;;) {
        uint32_t t1 = adc1_read(0U);
        uint32_t t2 = adc1_read(1U);
        if (t1 < 1737U) h1 = 1U;
        else if (t1 > 2110U) h1 = 0U;
        if (t2 < 1737U) h2 = 1U;
        else if (t2 > 2110U) h2 = 0U;
        GPIOB_ODR = (h2 << 1) | h1;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex172: Kiln 2-Zone Independent Temperature Controllers
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_h1 d_h2] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_h1 d_h2] [v_h1 v_h2] d2a
R1 v_h1 0 100k
R2 v_h2 0 100k

* Zone 1: cold->hot; Zone 2: hot->cold (independent!)
Vt1 v_t1 0 PWL(0 1.0 380u 1.0 420u 2.4 850u 2.4)
Vt2 v_t2 0 PWL(0 2.4 380u 2.4 420u 1.0 850u 1.0)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_t1] v_m0 jit_adc0
a_adc1 [v_t2] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_h1) v(v_h2)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vh1, vh2 = ys
        ok1 = val_at(t, vh1, 200e-6) > 3.0 and val_at(t, vh2, 200e-6) < 0.3
        ok2 = val_at(t, vh1, 650e-6) < 0.3 and val_at(t, vh2, 650e-6) > 3.0
        return (ok1 and ok2), f"phase1(H1=1,H2=0)={ok1}, phase2(H1=0,H2=1)={ok2}"

    return build_and_run(172, SUITE, "kiln_2zone_ctrl", "Kiln 2-Zone Temp Controllers", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 173: Vacuum chamber pump-down & vent valve sequencer
# ---------------------------------------------------------------------------
def ex173_vacuum_chamber_seq() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000222UL; /* PB0=PUMP, PB1=VENT, PB2=VAC_OK */
    adc1_init();

    for (;;) {
        uint32_t req = GPIOA_IDR & 1U;
        uint32_t p = adc1_read(0U);
        if (req) {
            if (p > 1241U) { /* > 1.0V still high pressure */
                GPIOB_ODR = 0x01U; /* PUMP=1, VENT=0, VAC_OK=0 */
            } else {
                GPIOB_ODR = 0x04U; /* PUMP=0, VENT=0, VAC_OK=1 */
            }
        } else {
            GPIOB_ODR = 0x02U; /* VENT=1 */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex173: Vacuum Chamber Pump-Down & Vent Valve Sequencer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PB2"] delay=1n)
a_mcu [d_req] [d_pump d_vent d_ok] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_req] [d_req] a2d
a_out [d_pump d_vent d_ok] [v_pump v_vent v_ok] d2a
Rp v_pump 0 100k
Rv v_vent 0 100k
Ro v_ok 0 100k

Vreq v_req 0 PWL(0 0 90u 0 100u 3.3 640u 3.3 650u 0 900u 0)
Vp v_p 0 PWL(0 2.8 100u 2.8 360u 0.5 640u 0.5 850u 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_pump) v(v_vent) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vp, vv, vo = ys
        ok1 = val_at(t, vv, 50e-6) > 3.0 and val_at(t, vp, 50e-6) < 0.3
        ok2 = val_at(t, vp, 180e-6) > 3.0 and val_at(t, vv, 180e-6) < 0.3
        ok3 = val_at(t, vo, 500e-6) > 3.0 and val_at(t, vp, 500e-6) < 0.3
        ok4 = val_at(t, vv, 800e-6) > 3.0 and val_at(t, vo, 800e-6) < 0.3
        return (ok1 and ok2 and ok3 and ok4), f"vent0={ok1}, pump={ok2}, vacOK={ok3}, vent1={ok4}"

    return build_and_run(173, SUITE, "vacuum_chamber_seq", "Vacuum Chamber Sequencer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 174: Cleanroom differential-pressure positive-seal alarm
# ---------------------------------------------------------------------------
def ex174_cleanroom_dp_alarm() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=SEAL_OK, PB1=SEAL_ALARM */
    adc1_init();

    for (;;) {
        int32_t room = (int32_t)adc1_read(0U);
        int32_t corr = (int32_t)adc1_read(1U);
        if ((room - corr) > 372) { /* > 0.3V positive pressure */
            GPIOB_ODR = 0x01U;
        } else {
            GPIOB_ODR = 0x02U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex174: Cleanroom Differential-Pressure Positive-Seal Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_ok d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_ok d_alm] [v_ok v_alm] d2a
Ro v_ok 0 100k
Ra v_alm 0 100k

Vroom v_room 0 PWL(0 1.8 340u 1.8 360u 1.3 640u 1.3 660u 1.9 850u 1.9)
Vcorr v_corr 0 DC 1.2

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_room] v_m0 jit_adc0
a_adc1 [v_corr] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_ok) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vo, va = ys
        ok1 = val_at(t, vo, 200e-6) > 3.0 and val_at(t, va, 200e-6) < 0.3
        ok2 = val_at(t, vo, 500e-6) < 0.3 and val_at(t, va, 500e-6) > 3.0
        ok3 = val_at(t, vo, 760e-6) > 3.0 and val_at(t, va, 760e-6) < 0.3
        return (ok1 and ok2 and ok3), f"sealed={ok1}, breach={ok2}, restored={ok3}"

    return build_and_run(174, SUITE, "cleanroom_dp_alarm", "Cleanroom dP Positive-Seal Alarm", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 175: Industrial stack-light (Red/Amber/Green) priority controller
# ---------------------------------------------------------------------------
def ex175_stack_light_priority() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000222UL; /* PB0=RED, PB1=AMBER, PB2=GREEN */

    for (;;) {
        uint32_t idr = GPIOA_IDR;
        if (idr & 0x01U)      GPIOB_ODR = 0x01U; /* FAULT -> RED */
        else if (idr & 0x02U) GPIOB_ODR = 0x02U; /* WARN  -> AMBER */
        else if (idr & 0x04U) GPIOB_ODR = 0x04U; /* RUN   -> GREEN */
        else                  GPIOB_ODR = 0x00U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex175: Industrial Stack-Light (Red/Amber/Green) Priority Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PB0;PB1;PB2"] delay=1n)
a_mcu [d_flt d_wrn d_run] [d_red d_amb d_grn] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_flt v_wrn v_run] [d_flt d_wrn d_run] a2d
a_out [d_red d_amb d_grn] [v_red v_amb v_grn] d2a
Rr v_red 0 100k
Ra v_amb 0 100k
Rg v_grn 0 100k

* 0..150u: idle, 150..350u: RUN, 350..550u: WARN+RUN, 550..750u: FAULT+WARN+RUN, 750..900u: RUN
Vflt v_flt 0 PWL(0 0 540u 0 550u 3.3 740u 3.3 750u 0 900u 0)
Vwrn v_wrn 0 PWL(0 0 340u 0 350u 3.3 740u 3.3 750u 0 900u 0)
Vrun v_run 0 PWL(0 0 140u 0 150u 3.3 900u 3.3)

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_red) v(v_amb) v(v_grn)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vr, va, vg = ys
        ok0 = val_at(t, vr, 80e-6) < 0.3 and val_at(t, va, 80e-6) < 0.3 and val_at(t, vg, 80e-6) < 0.3
        ok1 = val_at(t, vr, 250e-6) < 0.3 and val_at(t, va, 250e-6) < 0.3 and val_at(t, vg, 250e-6) > 3.0
        ok2 = val_at(t, vr, 450e-6) < 0.3 and val_at(t, va, 450e-6) > 3.0 and val_at(t, vg, 450e-6) < 0.3
        ok3 = val_at(t, vr, 650e-6) > 3.0 and val_at(t, va, 650e-6) < 0.3 and val_at(t, vg, 650e-6) < 0.3
        ok4 = val_at(t, vr, 830e-6) < 0.3 and val_at(t, va, 830e-6) < 0.3 and val_at(t, vg, 830e-6) > 3.0
        return (ok0 and ok1 and ok2 and ok3 and ok4), f"idle={ok0}, G={ok1}, A={ok2}, R={ok3}, G2={ok4}"

    return build_and_run(175, SUITE, "stack_light_priority", "Industrial Stack-Light Priority", c_code, netlist, 3, verify)


ALL_RUNNERS = [
    ex151_plc_24v_opto_in,
    ex152_estop_dual_relay,
    ex153_light_curtain_mute,
    ex154_vfd_soft_ramp,
    ex155_pneumatic_cyl_seq,
    ex156_tank_level_hysteresis,
    ex157_boiler_pressure_pi,
    ex158_batch_weight_hopper,
    ex159_turbidity_alarm,
    ex160_flow_pulse_alarm,
    ex161_analog_0_10v_cal,
    ex162_three_phase_uv,
    ex163_soft_starter_scr,
    ex164_compressor_hysteresis,
    ex165_vibration_rms_alarm,
    ex166_ultrasonic_bargraph,
    ex167_inductive_batch_cnt,
    ex168_encoder_jam_detect,
    ex169_hx_diff_temp,
    ex170_dosing_pump_pulse,
    ex171_welding_overduty,
    ex172_kiln_2zone_ctrl,
    ex173_vacuum_chamber_seq,
    ex174_cleanroom_dp_alarm,
    ex175_stack_light_priority,
]

if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
