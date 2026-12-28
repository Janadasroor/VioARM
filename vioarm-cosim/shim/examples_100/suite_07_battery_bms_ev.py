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
# 101: 4-cell LiFePO4 pack over-voltage monitor (vioarm_adc0..3)
# ---------------------------------------------------------------------------
def ex101() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=OV_FAULT, PA1=CHG_EN */
    adc1_init();
    GPIOA_ODR = (1U << 1);

    for (;;) {
        uint32_t c0 = adc1_read(0U);
        uint32_t c1 = adc1_read(1U);
        uint32_t c2 = adc1_read(2U);
        uint32_t c3 = adc1_read(3U);
        /* 0.5x divider: 3.30V->1.65V(2048), 3.65V->1.825V(2265), 3.80V->1.90V(2358) */
        uint32_t ov = (c0 > 2265U) || (c1 > 2265U) || (c2 > 2265U) || (c3 > 2265U);
        GPIOA_ODR = ov ? 1U : (1U << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex101: 4-Cell LiFePO4 Pack Over-Voltage Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ov d_chg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ov d_chg] [v_ov v_chg] d2a
Rov v_ov 0 100k
Rchg v_chg 0 100k

* 4 cell tap voltages through 0.5x scaling (cell 2 surges above 3.65V at 250us)
Vc0 v_c0 0 DC 1.65
Vc1 v_c1 0 DC 1.65
Vc2 v_c2 0 PWL(0 1.65  220u 1.65  260u 1.92  500u 1.92  540u 1.65  750u 1.65)
Vc3 v_c3 0 DC 1.65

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
wrdata {wave} v(v_c2) v(v_ov) v(v_chg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_ov, v_chg = ys
        ok = (
            val_at(t, v_ov, 120e-6) < 0.2
            and val_at(t, v_chg, 120e-6) > 3.0
            and val_at(t, v_ov, 380e-6) > 3.0
            and val_at(t, v_chg, 380e-6) < 0.2
            and val_at(t, v_ov, 680e-6) < 0.2
            and val_at(t, v_chg, 680e-6) > 3.0
        )
        return ok, f"OV={val_at(t,v_ov,120e-6):.1f}/{val_at(t,v_ov,380e-6):.1f}/{val_at(t,v_ov,680e-6):.1f}V, CHG={val_at(t,v_chg,380e-6):.1f}V"

    return build_and_run(101, SUITE, "lifepo4_ov_mon", "4-Cell LiFePO4 Over-Voltage Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 102: 4-cell Li-Ion under-voltage cutoff (vioarm_adc0..3)
# ---------------------------------------------------------------------------
def ex102() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=UV_FAULT, PA1=DSG_EN */
    adc1_init();
    GPIOA_ODR = (1U << 1);

    for (;;) {
        uint32_t c0 = adc1_read(0U);
        uint32_t c1 = adc1_read(1U);
        uint32_t c2 = adc1_read(2U);
        uint32_t c3 = adc1_read(3U);
        /* 0.5x divider: 3.70V->1.85V(2296), 2.90V->1.45V(1800), 2.60V->1.30V(1613) */
        uint32_t uv = (c0 < 1800U) || (c1 < 1800U) || (c2 < 1800U) || (c3 < 1800U);
        GPIOA_ODR = uv ? 1U : (1U << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex102: 4-Cell Li-Ion Under-Voltage Cutoff
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_uv d_dsg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_uv d_dsg] [v_uv v_dsg] d2a
Ruv v_uv 0 100k
Rdsg v_dsg 0 100k

Vc0 v_c0 0 DC 1.85
Vc1 v_c1 0 DC 1.85
Vc2 v_c2 0 DC 1.85
Vc3 v_c3 0 PWL(0 1.85  220u 1.85  260u 1.30  520u 1.30  560u 1.85  750u 1.85)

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
wrdata {wave} v(v_c3) v(v_uv) v(v_dsg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_uv, v_dsg = ys
        ok = (
            val_at(t, v_uv, 120e-6) < 0.2
            and val_at(t, v_dsg, 120e-6) > 3.0
            and val_at(t, v_uv, 400e-6) > 3.0
            and val_at(t, v_dsg, 400e-6) < 0.2
            and val_at(t, v_uv, 680e-6) < 0.2
            and val_at(t, v_dsg, 680e-6) > 3.0
        )
        return ok, f"UV={val_at(t,v_uv,120e-6):.1f}/{val_at(t,v_uv,400e-6):.1f}/{val_at(t,v_uv,680e-6):.1f}V, DSG={val_at(t,v_dsg,400e-6):.1f}V"

    return build_and_run(102, SUITE, "liion_uv_cutoff", "4-Cell Li-Ion Under-Voltage Cutoff", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 103: Passive cell-bleed resistor balancer (bleeds highest cell)
# ---------------------------------------------------------------------------
def ex103() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=BLEED0, PA1=BLEED1, PA2=BLEED2 */
    adc1_init();

    for (;;) {
        uint32_t c0 = adc1_read(0U);
        uint32_t c1 = adc1_read(1U);
        uint32_t c2 = adc1_read(2U);
        /* 0.5x divider: 3.90V -> 1.95V (2420) */
        uint32_t max_v = c0;
        uint32_t idx = 0U;
        if (c1 > max_v) { max_v = c1; idx = 1U; }
        if (c2 > max_v) { max_v = c2; idx = 2U; }
        GPIOA_ODR = (max_v > 2420U) ? (1U << idx) : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex103: Passive Cell-Bleed Resistor Balancer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_b0 d_b1 d_b2] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_b0 d_b1 d_b2] [v_b0 v_b1 v_b2] d2a
Rb0 v_b0 0 100k
Rb1 v_b1 0 100k
Rb2 v_b2 0 100k

* 0.5x scaled cell voltages: C1 is highest (4.18V->2.09V)
Vc0 v_c0 0 DC 1.80
Vc1 v_c1 0 DC 2.09
Vc2 v_c2 0 DC 1.85

* Bleed resistor switched across C1 sense node indicator
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vsrc_b v_ind 0 DC 3.3
Rload_b v_ind v_sw1 100
S1 v_sw1 0 v_b1 0 sw1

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
wrdata {wave} v(v_b0) v(v_b1) v(v_b2) v(v_sw1)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_b0, v_b1, v_b2, v_sw1 = ys
        ok = (
            val_at(t, v_b0, 350e-6) < 0.2
            and val_at(t, v_b1, 350e-6) > 3.0
            and val_at(t, v_b2, 350e-6) < 0.2
            and val_at(t, v_sw1, 350e-6) < 0.2
        )
        return ok, f"B0={val_at(t,v_b0,350e-6):.1f}V, B1={val_at(t,v_b1,350e-6):.1f}V, B2={val_at(t,v_b2,350e-6):.1f}V, SW1={val_at(t,v_sw1,350e-6):.2f}V"

    return build_and_run(103, SUITE, "passive_cell_balancer", "Passive Cell-Bleed Balancer", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 104: Battery pack NTC over-temperature charge inhibit
# ---------------------------------------------------------------------------
def ex104() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=CHG_EN, PA1=OT_FLT */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* NTC divider: 25C->1.65V(2048), 60C->0.66V(819); trip < 1.00V(1241) */
        if (v < 1241U) {
            GPIOA_ODR = (1U << 1);
        } else {
            GPIOA_ODR = 1U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex104: Battery Pack NTC Over-Temperature Charge Inhibit
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_chg d_ot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_chg d_ot] [v_chg v_ot] d2a
Rchg v_chg 0 100k
Rot v_ot 0 100k

* Simulated NTC divider voltage drops as pack overheats (200..450us)
Vntc v_ntc 0 PWL(0 1.65  180u 1.65  220u 0.66  440u 0.66  480u 1.65  650u 1.65)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ntc) v(v_chg) v(v_ot)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_chg, v_ot = ys
        ok = (
            val_at(t, v_chg, 100e-6) > 3.0
            and val_at(t, v_ot, 100e-6) < 0.2
            and val_at(t, v_chg, 330e-6) < 0.2
            and val_at(t, v_ot, 330e-6) > 3.0
            and val_at(t, v_chg, 600e-6) > 3.0
        )
        return ok, f"CHG={val_at(t,v_chg,100e-6):.1f}/{val_at(t,v_chg,330e-6):.1f}/{val_at(t,v_chg,600e-6):.1f}V, OT={val_at(t,v_ot,330e-6):.1f}V"

    return build_and_run(104, SUITE, "ntc_overtemp_inhibit", "NTC Over-Temp Charge Inhibit", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 105: Battery cold-temperature (<0C) charge lockout
# ---------------------------------------------------------------------------
def ex105() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=CHG_EN, PA1=COLD_FLT */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* NTC rises when cold: 25C->1.65V(2048), <0C-> >2.45V(3040) */
        if (v > 3040U) {
            GPIOA_ODR = (1U << 1);
        } else {
            GPIOA_ODR = 1U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex105: Battery Cold-Temperature (<0C) Charge Lockout
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_chg d_cold] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_chg d_cold] [v_chg v_cold] d2a
Rchg v_chg 0 100k
Rcold v_cold 0 100k

* Cold ambient pulls NTC divider above 2.45V during 200..450us
Vntc v_ntc 0 PWL(0 1.65  180u 1.65  220u 2.65  440u 2.65  480u 1.65  650u 1.65)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ntc) v(v_chg) v(v_cold)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_chg, v_cold = ys
        ok = (
            val_at(t, v_chg, 100e-6) > 3.0
            and val_at(t, v_cold, 100e-6) < 0.2
            and val_at(t, v_chg, 330e-6) < 0.2
            and val_at(t, v_cold, 330e-6) > 3.0
            and val_at(t, v_chg, 600e-6) > 3.0
        )
        return ok, f"CHG={val_at(t,v_chg,100e-6):.1f}/{val_at(t,v_chg,330e-6):.1f}/{val_at(t,v_chg,600e-6):.1f}V, COLD={val_at(t,v_cold,330e-6):.1f}V"

    return build_and_run(105, SUITE, "cold_temp_lockout", "Cold-Temp (<0C) Charge Lockout", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 106: High-side coulomb-counter shunt current integrator
# ---------------------------------------------------------------------------
def ex106() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=HIGH_Q */
    adc1_init();
    dac_init_dual();

    uint32_t acc = 0U;
    uint32_t last_dac = 0xFFFFU;
    for (;;) {
        uint32_t i_raw = adc1_read(0U);
        if (i_raw > 500U) {
            acc += (i_raw >> 4);
            if (acc > 4095U) { acc = 4095U; }
        }
        uint32_t dac_v = acc & 0x0FF0U;
        if (dac_v != last_dac) {
            DAC_DHR12R1 = dac_v;
            last_dac = dac_v;
        }
        GPIOA_ODR = (acc > 2048U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex106: High-Side Coulomb-Counter Shunt Current Integrator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_q] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_q] [v_q] d2a
Rq v_q 0 100k

* Amplified shunt current sense voltage
Vish v_ish 0 PWL(0 0.1  100u 0.1  120u 2.2  550u 2.2  600u 0.1)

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
        _, v_soc, v_q = ys
        soc_early = val_at(t, v_soc, 80e-6)
        soc_late = val_at(t, v_soc, 520e-6)
        q_late = val_at(t, v_q, 520e-6)
        ok = (soc_early < 0.2) and (soc_late > 2.0) and (q_late > 3.0)
        return ok, f"SoC={soc_early:.2f}V->{soc_late:.2f}V, HIGH_Q={q_late:.1f}V"

    return build_and_run(106, SUITE, "coulomb_counter", "Coulomb-Counter Current Integrator", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 107: State-of-Charge (SoC) 4-LED fuel gauge (PA0..PA3)
# ---------------------------------------------------------------------------
def ex107() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002222UL; /* PA0..PA3 LEDs */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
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
        return f"""* Ex107: State-of-Charge (SoC) 4-LED Fuel Gauge
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a
R0 v0 0 100k
R1 v1 0 100k
R2 v2 0 100k
R3 v3 0 100k

* Ramp voltage 0.4V -> 2.9V (0% -> 100% SoC)
Vsoc v_soc 0 PWL(0 0.4  600u 2.9  700u 2.9)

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
# 108: Pre-charge contactor sequencer (pre-charge R -> main contactor)
# ---------------------------------------------------------------------------
def ex108() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=PRE_SW, PA1=MAIN_SW */
    adc1_init();
    GPIOA_ODR = 1U; /* Start pre-charge */

    uint32_t main_closed = 0U;
    for (;;) {
        uint32_t vbus = adc1_read(0U);
        /* Target 3.0V -> 90% = 2.70V (3351) */
        if (!main_closed && vbus >= 3200U) {
            main_closed = 1U;
            GPIOA_ODR = (1U << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex108: Pre-Charge Contactor Sequencer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pre d_main] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pre d_main] [v_pre v_main] d2a
Rpre_pd v_pre 0 100k
Rmain_pd v_main 0 100k

* Pre-charge RC bus: 3.0V source -> sw_pre -> 100ohm -> 1uF (tau=100us)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vbat v_bat 0 DC 3.0
Spre v_bat v_p1 v_pre 0 sw1
Rpre v_p1 v_bus 100
Smain v_bat v_bus v_main 0 sw1
Cbus v_bus 0 1u ic=0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bus] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_bus) v(v_pre) v(v_main)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bus, v_pre, v_main = ys
        ok = (
            val_at(t, v_pre, 60e-6) > 3.0
            and val_at(t, v_main, 60e-6) < 0.2
            and val_at(t, v_bus, 500e-6) > 2.7
            and val_at(t, v_main, 500e-6) > 3.0
            and val_at(t, v_pre, 500e-6) < 0.2
        )
        return ok, f"Pre60u={val_at(t,v_pre,60e-6):.1f}V, Bus500u={val_at(t,v_bus,500e-6):.2f}V, Main500u={val_at(t,v_main,500e-6):.1f}V"

    return build_and_run(108, SUITE, "precharge_sequencer", "Pre-Charge Contactor Sequencer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 109: EV J1772 pilot PWM duty-cycle current limit reader (PA0 pilot)
# ---------------------------------------------------------------------------
def ex109() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000024UL; /* PA0=input floating, PA1=HIGH_CURR */

    for (;;) {
        uint32_t hi = 0U;
        for (uint32_t i = 0U; i < 64U; i++) {
            if (GPIOA_IDR & 1U) { hi++; }
            delay_loops(1U);
        }
        /* >35% duty sets HIGH_CURR */
        GPIOA_ODR = (hi > 24U) ? (1U << 1) : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex109: EV J1772 Pilot PWM Duty-Cycle Reader
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* 20kHz pilot PWM (50us period): 15us high (30%) -> wait, test 60% high (30us)
Vpil v_pil 0 PULSE(0 3.3 0 50n 50n 30u 50u)
a_in [v_pil] [d_pil] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_pil] [d_hc] null mcu

a_out [d_hc] [v_hc] d2a
Rhc v_hc 0 100k

.tran 2u 800u 0 2u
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
        hc_end = val_at(t, v_hc, 700e-6)
        ok = hc_end > 3.0
        return ok, f"HIGH_CURR={hc_end:.1f}V (60% pilot duty)"

    return build_and_run(109, SUITE, "j1772_pilot_pwm", "EV J1772 Pilot PWM Reader", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 110: EV proximity pilot (PP) resistor-coded cable rating detector
# ---------------------------------------------------------------------------
def ex110() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0..PA1=code, PA2=PLUGGED */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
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
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex110: EV Proximity Pilot (PP) Cable Rating Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d0 d1 d_plg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d0 d1 d_plg] [v0 v1 v_plg] d2a
R0 v0 0 100k
R1 v1 0 100k
Rp v_plg 0 100k

* PP stepped: unplugged (3.3V) -> 16A (1.98V) -> 32A (1.34V) -> 63A (0.60V)
Vpp v_pp 0 PWL(0 3.3  150u 3.3  170u 1.98  330u 1.98  350u 1.34  510u 1.34  530u 0.60  700u 0.60)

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
# 111: Lead-acid 12V 3-stage Bulk/Absorption/Float charger
# ---------------------------------------------------------------------------
def ex111() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=BULK, PA1=ABS, PA2=FLOAT */
    adc1_init();

    uint32_t stage = 0U;
    uint32_t abs_cnt = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        /* 1/6 divider: 14.2V -> 2.367V (2937) */
        if (stage == 0U && v >= 2937U) {
            stage = 1U;
        } else if (stage == 1U) {
            abs_cnt++;
            if (abs_cnt > 12U) { stage = 2U; }
        }
        GPIOA_ODR = (1U << stage);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex111: Lead-Acid 12V 3-Stage Bulk/Absorption/Float Charger
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_bk d_ab d_fl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_bk d_ab d_fl] [v_bk v_ab v_fl] d2a
Rbk v_bk 0 100k
Rab v_ab 0 100k
Rfl v_fl 0 100k

Vbat v_bat 0 PWL(0 1.95  220u 2.40  700u 2.40)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bat] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_bk) v(v_ab) v(v_fl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_bk, v_ab, v_fl = ys
        ok = (
            val_at(t, v_bk, 80e-6) > 3.0
            and float(np.max(v_ab)) > 3.0
            and val_at(t, v_fl, 650e-6) > 3.0
        )
        return ok, f"Bulk80u={val_at(t,v_bk,80e-6):.1f}V, AbsPeak={np.max(v_ab):.1f}V, Float650u={val_at(t,v_fl,650e-6):.1f}V"

    return build_and_run(111, SUITE, "lead_acid_3stage", "Lead-Acid 3-Stage Charger", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 112: NiMH delta-V peak termination charger monitor
# ---------------------------------------------------------------------------
def ex112() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=DONE, PA1=CHG_EN */
    adc1_init();

    uint32_t peak = 0U;
    uint32_t done = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        if (v > peak) { peak = v; }
        /* Terminate on >150mV drop from peak (~186 counts) */
        if (!done && peak > 2500U && (peak - v) > 180U) {
            done = 1U;
        }
        GPIOA_ODR = done ? 1U : (1U << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex112: NiMH Delta-V Peak Termination Charger Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_done d_chg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_done d_chg] [v_done v_chg] d2a
Rdn v_done 0 100k
Rch v_chg 0 100k

* Scaled cell voltage rises to 2.96V peak then dips -0.26V
Vcell v_cell 0 PWL(0 2.40  260u 2.96  420u 2.70  650u 2.70)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cell] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cell) v(v_done) v(v_chg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_done, v_chg = ys
        ok = (
            val_at(t, v_done, 150e-6) < 0.2
            and val_at(t, v_chg, 150e-6) > 3.0
            and val_at(t, v_done, 580e-6) > 3.0
            and val_at(t, v_chg, 580e-6) < 0.2
        )
        return ok, f"DONE={val_at(t,v_done,150e-6):.1f}->{val_at(t,v_done,580e-6):.1f}V, CHG={val_at(t,v_chg,580e-6):.1f}V"

    return build_and_run(112, SUITE, "nimh_deltav_term", "NiMH Delta-V Termination Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 113: Solar MPPT dual-panel shading detector (vioarm_adc0 + vioarm_adc1)
# ---------------------------------------------------------------------------
def ex113() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=SHADE_FLT, PA1=BYPASS_B */
    adc1_init();

    for (;;) {
        uint32_t a = adc1_read(0U);
        uint32_t b = adc1_read(1U);
        uint32_t diff = (a > b) ? (a - b) : (b - a);
        /* >0.5V mismatch (~620 counts) */
        if (diff > 620U) {
            GPIOA_ODR = (a > b) ? 3U : 1U;
        } else {
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex113: Solar MPPT Dual-Panel Shading Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_shd d_byp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_shd d_byp] [v_shd v_byp] d2a
Rsh v_shd 0 100k
Rbp v_byp 0 100k

Vpa v_pa 0 DC 2.40
Vpb v_pb 0 PWL(0 2.40  180u 2.40  220u 0.90  460u 0.90  500u 2.40  650u 2.40)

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
wrdata {wave} v(v_pb) v(v_shd) v(v_byp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_shd, v_byp = ys
        ok = (
            val_at(t, v_shd, 100e-6) < 0.2
            and val_at(t, v_shd, 350e-6) > 3.0
            and val_at(t, v_byp, 350e-6) > 3.0
            and val_at(t, v_shd, 600e-6) < 0.2
        )
        return ok, f"SHADE={val_at(t,v_shd,100e-6):.1f}/{val_at(t,v_shd,350e-6):.1f}/{val_at(t,v_shd,600e-6):.1f}V, BYP_B={val_at(t,v_byp,350e-6):.1f}V"

    return build_and_run(113, SUITE, "solar_mppt_shading", "Solar MPPT Shading Detector", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 114: Dual-battery OR-ing ideal diode failover controller
# ---------------------------------------------------------------------------
def ex114() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=SW_A, PA1=SW_B */
    adc1_init();

    for (;;) {
        uint32_t a = adc1_read(0U);
        uint32_t b = adc1_read(1U);
        GPIOA_ODR = (a >= b) ? 1U : 2U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex114: Dual-Battery OR-ing Ideal Diode Failover Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_sa d_sb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sa d_sb] [v_sa v_sb] d2a
Rsa v_sa 0 100k
Rsb v_sb 0 100k

* Bat A starts at 12.2V (2.44V), sags to 8.0V (1.60V); Bat B steady at 12.0V (2.40V)
Vba v_ba 0 PWL(0 2.44  180u 2.44  220u 1.60  600u 1.60)
Vbb v_bb 0 DC 2.40

.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
VloadA v_la 0 DC 12.0
VloadB v_lb 0 DC 11.8
S_a v_la v_bus v_sa 0 sw1
S_b v_lb v_bus v_sb 0 sw1
Rbus v_bus 0 100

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
            and val_at(t, v_bus, 100e-6) > 11.5
            and val_at(t, v_bus, 450e-6) > 11.5
        )
        return ok, f"Pre:SA={val_at(t,v_sa,100e-6):.1f}/bus={val_at(t,v_bus,100e-6):.1f}V, Fail:SB={val_at(t,v_sb,450e-6):.1f}/bus={val_at(t,v_bus,450e-6):.1f}V"

    return build_and_run(114, SUITE, "dual_bat_oring", "Dual-Battery OR-ing Failover", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 115: Battery internal resistance (ESR) load-pulse estimator
# ---------------------------------------------------------------------------
def ex115() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=LOAD_ON, PA1=HIGH_ESR */
    adc1_init();

    GPIOA_ODR = 0U;
    delay_loops(10U);
    uint32_t voc = adc1_read(0U);

    GPIOA_ODR = 1U;
    delay_loops(20U);
    uint32_t vload = adc1_read(0U);

    uint32_t dv = (voc > vload) ? (voc - vload) : 0U;
    /* Drop > 0.35V (~434 counts) flags high ESR */
    uint32_t flt = (dv > 434U) ? (1U << 1) : 0U;
    GPIOA_ODR = flt;
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex115: Battery Internal Resistance (ESR) Load-Pulse Estimator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ld d_esr] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ld d_esr] [v_ld v_esr] d2a
Rld v_ld 0 100k
Resr_pd v_esr 0 100k

* Degraded cell: 3.0V Voc with 2.0 ohm ESR and 8 ohm test load -> drops to 2.4V (dv=0.6V)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vbat v_bat 0 DC 3.0
Resr v_bat v_term 2.0
Sload v_term v_sl v_ld 0 sw1
Rtest v_sl 0 8.0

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
# 116: Supercap active voltage balancing midpoint regulator
# ---------------------------------------------------------------------------
def ex116() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=SHUNT_LO, PA1=SHUNT_HI */
    adc1_init();

    for (;;) {
        uint32_t vmid = adc1_read(0U);
        /* Ideal mid = 1.50V (1862); >1.60V (1986) shunt lower, <1.40V (1738) shunt upper */
        if (vmid > 1986U) {
            GPIOA_ODR = 1U;
        } else if (vmid < 1738U) {
            GPIOA_ODR = (1U << 1);
        } else {
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex116: Supercap Active Voltage Balancing Midpoint Regulator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_lo d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lo d_hi] [v_lo v_hi] d2a
Rlo v_lo 0 100k
Rhi v_hi 0 100k

* Midpoint drifts low -> ideal -> high
Vmid v_mid 0 PWL(0 1.25  200u 1.25  230u 1.50  420u 1.50  450u 1.80  650u 1.80)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_mid] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mid) v(v_lo) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_lo, v_hi = ys
        ok = (
            val_at(t, v_hi, 100e-6) > 3.0 and val_at(t, v_lo, 100e-6) < 0.2
            and val_at(t, v_hi, 320e-6) < 0.2 and val_at(t, v_lo, 320e-6) < 0.2
            and val_at(t, v_lo, 580e-6) > 3.0 and val_at(t, v_hi, 580e-6) < 0.2
        )
        return ok, f"HI={val_at(t,v_hi,100e-6):.1f}V, MID=({val_at(t,v_hi,320e-6):.1f}/{val_at(t,v_lo,320e-6):.1f})V, LO={val_at(t,v_lo,580e-6):.1f}V"

    return build_and_run(116, SUITE, "supercap_midpoint_bal", "Supercap Midpoint Balancer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 117: Deep-discharge sleep latch with wake button (PA0)
# ---------------------------------------------------------------------------
def ex117() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000224UL; /* PA0=WAKE in, PA1=SLEEP, PA2=SYS_EN */
    adc1_init();

    uint32_t sleeping = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        if (v < 1800U) {
            sleeping = 1U;
        } else if (sleeping && (GPIOA_IDR & 1U)) {
            sleeping = 0U;
        }
        GPIOA_ODR = sleeping ? (1U << 1) : (1U << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex117: Deep-Discharge Sleep Latch with Wake Button
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vwake v_wake 0 PWL(0 0  480u 0  500u 3.3  560u 3.3  580u 0  700u 0)
a_in [v_wake] [d_wake] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_wake] [d_slp d_en] null mcu

a_out [d_slp d_en] [v_slp v_en] d2a
Rslp v_slp 0 100k
Ren v_en 0 100k

* Drops below UV (1.45V) at 150us, recovers to 2.0V at 300us (stays latched until wake at 500us)
Vbat v_bat 0 PWL(0 2.0  140u 2.0  160u 1.2  280u 1.2  300u 2.0  700u 2.0)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bat] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_slp) v(v_en)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_slp, v_en = ys
        ok = (
            val_at(t, v_en, 80e-6) > 3.0
            and val_at(t, v_slp, 220e-6) > 3.0
            and val_at(t, v_slp, 420e-6) > 3.0  # stays latched after Vbat recovers
            and val_at(t, v_en, 650e-6) > 3.0   # wakes after button
            and val_at(t, v_slp, 650e-6) < 0.2
        )
        return ok, f"SLP={val_at(t,v_slp,80e-6):.1f}/{val_at(t,v_slp,420e-6):.1f}/{val_at(t,v_slp,650e-6):.1f}V, EN650u={val_at(t,v_en,650e-6):.1f}V"

    return build_and_run(117, SUITE, "deep_discharge_latch", "Deep-Discharge Sleep Latch", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 118: BMS short-circuit fast trip latch
# ---------------------------------------------------------------------------
def ex118() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=SC_TRIP, PA1=CONTACTOR */
    adc1_init();

    uint32_t tripped = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        if (v > 3200U) { tripped = 1U; }
        GPIOA_ODR = tripped ? 1U : (1U << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex118: BMS Short-Circuit Fast Trip Latch
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_trip d_con] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_trip d_con] [v_trip v_con] d2a
Rtr v_trip 0 100k
Rcn v_con 0 100k

* Short-circuit current spike 200..280us
Vish v_ish 0 PWL(0 0.4  190u 0.4  200u 2.9  280u 2.9  290u 0.4  600u 0.4)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ish] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ish) v(v_trip) v(v_con)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_trip, v_con = ys
        ok = (
            val_at(t, v_con, 100e-6) > 3.0
            and val_at(t, v_trip, 100e-6) < 0.2
            and val_at(t, v_trip, 520e-6) > 3.0
            and val_at(t, v_con, 520e-6) < 0.2
        )
        return ok, f"TRIP={val_at(t,v_trip,100e-6):.1f}->{val_at(t,v_trip,520e-6):.1f}V, CON={val_at(t,v_con,520e-6):.1f}V"

    return build_and_run(118, SUITE, "bms_sc_trip_latch", "BMS Short-Circuit Trip Latch", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 119: Bidirectional V2L inverter enable interlock
# ---------------------------------------------------------------------------
def ex119() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000244UL; /* PA0=HV_OK in, PA1=GND_OK in, PA2=INV_EN */
    adc1_init();

    for (;;) {
        uint32_t idr = GPIOA_IDR;
        uint32_t hv_ok = idr & 1U;
        uint32_t gnd_ok = (idr >> 1) & 1U;
        uint32_t soc = adc1_read(0U);
        uint32_t en = (hv_ok && gnd_ok && soc > 820U) ? (1U << 2) : 0U;
        GPIOA_ODR = en;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex119: Bidirectional V2L Inverter Enable Interlock
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vhv v_hv 0 DC 3.3
Vgnd v_gnd 0 PWL(0 0  200u 0  220u 3.3  600u 3.3)
a_in [v_hv v_gnd] [d_hv d_gnd] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PA2"] delay=1n)
a_mcu [d_hv d_gnd] [d_inv] null mcu

a_out [d_inv] [v_inv] d2a
Rinv v_inv 0 100k

* SoC starts high (2.0V), drops below 20% (0.5V) at 420us
Vsoc v_soc 0 PWL(0 2.0  400u 2.0  420u 0.5  600u 0.5)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_soc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_gnd) v(v_soc) v(v_inv)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_inv = ys
        ok = (
            val_at(t, v_inv, 100e-6) < 0.2
            and val_at(t, v_inv, 320e-6) > 3.0
            and val_at(t, v_inv, 540e-6) < 0.2
        )
        return ok, f"INV_EN={val_at(t,v_inv,100e-6):.1f}/{val_at(t,v_inv,320e-6):.1f}/{val_at(t,v_inv,540e-6):.1f}V"

    return build_and_run(119, SUITE, "v2l_inverter_interlock", "V2L Inverter Interlock", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 120: Pack isolation resistance (IMD) fault monitor
# ---------------------------------------------------------------------------
def ex120() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=IMD_FLT, PA1=RELAY_OK */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* Healthy midpoint 1.65V; fault outside [1.0V(1241), 2.3V(2854)] */
        uint32_t flt = (v < 1241U || v > 2854U);
        GPIOA_ODR = flt ? 1U : (1U << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex120: Pack Isolation Resistance (IMD) Fault Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_flt d_rly] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_flt d_rly] [v_flt v_rly] d2a
Rflt v_flt 0 100k
Rrly v_rly 0 100k

* Leakage pulls IMD sense voltage below 1.0V at 200..420us
Vimd v_imd 0 PWL(0 1.65  180u 1.65  210u 0.70  420u 0.70  450u 1.65  650u 1.65)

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
# 121: Charge-pump high-side MOSFET gate supply monitor
# ---------------------------------------------------------------------------
def ex121() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=CP_CLK, PA1=GATE_RDY */
    adc1_init();

    uint32_t clk = 0U;
    uint32_t rdy = 0U;
    for (;;) {
        clk ^= 1U;
        uint32_t v = adc1_read(0U);
        /* 0.5x divider: Vcp >= 3.8V -> 1.9V (2358) */
        if (v > 2358U) { rdy = 1U; }
        GPIOA_ODR = clk | (rdy << 1);
        delay_loops(8U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex121: Charge-Pump High-Side MOSFET Gate Supply Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_clk d_rdy] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_clk d_rdy] [v_clk v_rdy] d2a
Rclk v_clk 0 100k
Rrdy v_rdy 0 100k

* Schottky voltage doubler charge pump fed by 3.3V clock
.model dsch D(Is=1e-6 N=1.05 Rs=0.05)
Vsup v_sup 0 DC 3.3
Cp v_clk v_cp 10n
D1 v_sup v_cp dsch
D2 v_cp v_boost dsch
Cb v_boost 0 22n ic=2.8
Rdiv1 v_boost v_sense 10k
Rdiv2 v_sense 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sense] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.2m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_boost) v(v_rdy)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_boost, v_rdy = ys
        ok = (val_at(t, v_boost, 1.1e-3) > 4.2) and (val_at(t, v_rdy, 1.1e-3) > 3.0)
        return ok, f"Vboost={val_at(t,v_boost,1.1e-3):.2f}V, GATE_RDY={val_at(t,v_rdy,1.1e-3):.1f}V"

    return build_and_run(121, SUITE, "charge_pump_gate_mon", "Charge-Pump Gate Supply Monitor", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 122: USB-PD 5V/9V/12V/20V rail negotiator monitor (vioarm_adc0)
# ---------------------------------------------------------------------------
def ex122() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0..PA1 = tier code */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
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
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex122: USB-PD 5V/9V/12V/20V Rail Negotiator Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d0 d1] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d0 d1] [v0 v1] d2a
R0 v0 0 100k
R1 v1 0 100k

* USB-PD bus steps 5V -> 9V -> 12V -> 20V (1/10 divider = 0.5, 0.9, 1.2, 2.0V)
Vpd v_pd 0 PWL(0 0.5  160u 0.5  180u 0.9  340u 0.9  360u 1.2  520u 1.2  540u 2.0  700u 2.0)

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
# 123: Wireless Qi coil rectifier voltage regulator monitor
# ---------------------------------------------------------------------------
def ex123() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=QI_VALID, PA1=QI_OV */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* Valid in [1.2V(1489), 2.5V(3103)], OV > 2.5V */
        if (v > 3103U) {
            GPIOA_ODR = (1U << 1);
        } else if (v >= 1489U) {
            GPIOA_ODR = 1U;
        } else {
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex123: Wireless Qi Coil Rectifier Voltage Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_val d_ov] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_val d_ov] [v_val v_ov] d2a
Rval v_val 0 100k
Rov v_ov 0 100k

* Coil AC signal rectified by Schottky diode into RC filter (scaled 0.5x)
.model dsch D(Is=1e-6 N=1.05 Rs=0.05)
Vcoil v_coil 0 SIN(0 4.5 100k)
Drect v_coil v_dc dsch
Cfilt v_dc 0 100n
Rload v_dc 0 1k
Rdiv1 v_dc v_sense 10k
Rdiv2 v_sense 0 10k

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
# 124: Coin-cell backup battery health tester (switched test load)
# ---------------------------------------------------------------------------
def ex124() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=TEST_EN, PA1=BATT_OK, PA2=BATT_LOW */
    adc1_init();

    GPIOA_ODR = 1U; /* Turn on test load */
    delay_loops(20U);
    uint32_t v = adc1_read(0U);
    /* Healthy > 2.5V(3103), Weak < 2.2V(2730) */
    uint32_t status = (v > 3103U) ? (1U << 1) : (1U << 2);
    GPIOA_ODR = status;
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex124: Coin-Cell Backup Battery Health Tester
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_en d_ok d_low] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_ok d_low] [v_en v_ok v_low] d2a
Ren v_en 0 100k
Rok v_ok 0 100k
Rlw v_low 0 100k

* Weak CR2032 cell (3.0V Voc, 50 ohm ESR) with 100 ohm test load -> drops to 2.0V
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vcoin v_coin 0 DC 3.0
Resr v_coin v_term 50
Sload v_term v_sl v_en 0 sw1
Rtest v_sl 0 100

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
# 125: 12V AGM automotive cranking-dip ride-through supervisor
# ---------------------------------------------------------------------------
def ex125() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=SYS_EN, PA1=CRANK_WARN */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* 1/6 divider: 12V->2.0V(2482), 7.2V crank->1.2V(1489), 6.0V drop->1.0V(1241) */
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
        return f"""* Ex125: 12V AGM Automotive Cranking-Dip Ride-Through Supervisor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_wrn] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_wrn] [v_en v_wrn] d2a
Ren v_en 0 100k
Rwrn v_wrn 0 100k

* Normal 12.6V (2.1V) -> crank dip 7.2V (1.2V) -> severe drop 4.8V (0.8V) -> recover 12.6V (2.1V)
Vagm v_agm 0 PWL(0 2.1  140u 2.1  160u 1.2  320u 1.2  340u 0.8  480u 0.8  500u 2.1  700u 2.1)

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
