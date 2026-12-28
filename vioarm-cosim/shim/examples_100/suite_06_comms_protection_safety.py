#!/usr/bin/env python3
"""Suite 6 (Examples 085-100): Safety, Automotive, Protection & Mixed-Signal Logic."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_06_comms_protection_safety"


def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


# ---------------------------------------------------------------------------
# 085: Watchdog heartbeat monitor (diode-RC charge pump)
# ---------------------------------------------------------------------------
def ex085() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 output push-pull */
    uint32_t out = 0U;
    for (uint32_t i = 0; i < 12U; i++) {
        out ^= 1U;
        GPIOA_ODR = out;
        delay_loops(18U);
    }
    /* Simulate firmware hang: stop toggling */
    GPIOA_ODR = 0U;
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex085: Watchdog Heartbeat Monitor (2-diode RC charge pump)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_hb] [v_hb] d2a
R_pd v_hb 0 100k

* AC-coupled diode charge pump: only toggling holds v_wdg high
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)
Cpump v_hb v_cp 10n
D1 0 v_cp dsch
D2 v_cp v_wdg dsch
Chold v_wdg 0 10n
Rbleed v_wdg 0 22k

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_hb) v(v_wdg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_hb, v_wdg = ys
        edges_early = _rising_edges(t, v_hb, 1.65, 0.0, 0.45e-3)
        wdg_active = float(np.max(v_wdg[(t >= 0.05e-3) & (t <= 0.45e-3)]))
        wdg_hang = val_at(t, v_wdg, 1.15e-3)
        ok = (edges_early >= 3) and (wdg_active > 1.8) and (wdg_hang < 1.2)
        return ok, f"edges={edges_early}, WDG_peak={wdg_active:.2f}V, WDG_hang={wdg_hang:.2f}V"

    return build_and_run(85, SUITE, "wdg_heartbeat", "Watchdog Heartbeat Charge Pump", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 086: Automotive 12V load-dump surge clamp & fault flag (vioarm_adc0)
# ---------------------------------------------------------------------------
def ex086() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = OV_FAULT */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* Divider 1/11: 12V -> 1.09V (1353), 18V -> 1.64V (2031); trip > 1.40V (1737) */
        GPIOA_ODR = (v > 1737U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex086: Automotive 12V Load-Dump Surge Clamp & Fault Flag
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_flt] [v_flt] d2a
Rflt v_flt 0 100k

* 12V nominal surging to 42V load-dump (200..450us)
Vraw v_raw 0 PWL(0 12  190u 12  220u 42  420u 42  460u 12  600u 12)
Rsrc v_raw v_bus 10

* TVS / Zener clamp at 18V
.model d_tvs D(Is=1e-9 N=1.1 Rs=0.2 BV=18 IBV=1m)
Dtvs 0 v_bus d_tvs

* 1/11 voltage divider to vioarm_adc0
Rdiv1 v_bus v_sense 100k
Rdiv2 v_sense 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sense] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_raw) v(v_bus) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_raw, v_bus, v_flt = ys
        bus_pre = val_at(t, v_bus, 100e-6)
        flt_pre = val_at(t, v_flt, 100e-6)
        bus_surge = val_at(t, v_bus, 320e-6)
        flt_surge = val_at(t, v_flt, 320e-6)
        flt_post = val_at(t, v_flt, 560e-6)
        ok = (11.0 < bus_pre < 13.0) and (flt_pre < 0.2) and (bus_surge < 20.0) and (flt_surge > 3.0) and (flt_post < 0.2)
        return ok, f"Pre={bus_pre:.1f}V/flt={flt_pre:.1f}V, Surge={bus_surge:.1f}V/flt={flt_surge:.1f}V, Post={flt_post:.1f}V"

    return build_and_run(86, SUITE, "auto_load_dump", "Automotive 12V Load-Dump Clamp", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 087: 3-cell Li-Ion battery balancer monitor (vioarm_adc0..2)
# ---------------------------------------------------------------------------
def ex087() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0=BAL_ALARM, PA1=BAL_EN_C2 */
    adc1_init();

    for (;;) {
        uint32_t c0 = adc1_read(0U);
        uint32_t c1 = adc1_read(1U);
        uint32_t c2 = adc1_read(2U);
        uint32_t mx = c0, mn = c0;
        if (c1 > mx) mx = c1;
        if (c2 > mx) mx = c2;
        if (c1 < mn) mn = c1;
        if (c2 < mn) mn = c2;
        uint32_t diff = mx - mn;
        uint32_t out = 0U;
        if (diff > 200U) { /* > ~0.16V scaled (> ~0.32V cell diff) */
            out |= (1UL << 0);
            if (c2 == mx) out |= (1UL << 1);
        }
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex087: 3-Cell Li-Ion Battery Balancer Monitor (vioarm_adc0..2)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_alm d_bal] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alm d_bal] [v_alm v_bal] d2a
R0 v_alm 0 100k
R1 v_bal 0 100k

* Scaled 1:2 cell voltages (3.7V -> 1.85V, 4.2V -> 2.10V)
Vc0 v_c0 0 DC 1.85
Vc1 v_c1 0 DC 1.85
Vc2 v_c2 0 PWL(0 1.85  150u 1.85  170u 2.12  420u 2.12  440u 1.85  600u 1.85)

* Bleed resistor switched by PA1 (BAL_EN_C2)
.model sw_bal VSWITCH(Ron=1 Roff=1Meg Von=2.0 Voff=0.8)
Sbal v_c2 v_bl v_bal 0 sw_bal
Rbleed v_bl 0 10

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_c0] v_m0 jit_adc0
a_adc1 [v_c1] v_m1 jit_adc1
a_adc2 [v_c2] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_c2) v(v_alm) v(v_bal)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_c2, v_alm, v_bal = ys
        alm_pre = val_at(t, v_alm, 80e-6)
        alm_mid = val_at(t, v_alm, 300e-6)
        bal_mid = val_at(t, v_bal, 300e-6)
        alm_end = val_at(t, v_alm, 540e-6)
        ok = (alm_pre < 0.2) and (alm_mid > 3.0) and (bal_mid > 3.0) and (alm_end < 0.2)
        return ok, f"BalPre={alm_pre:.1f}V, Imbal={alm_mid:.1f}V/En={bal_mid:.1f}V, End={alm_end:.1f}V"

    return build_and_run(87, SUITE, "liion_balancer", "3-Cell Li-Ion Balancer Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 088: Ground-fault / leakage current trip detector (GFCI style)
# ---------------------------------------------------------------------------
def ex088() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0=GFCI_TRIP, PA1=RELAY_EN */
    adc1_init();

    uint32_t latched = 0U;
    for (;;) {
        uint32_t diff = adc1_read(0U);
        if (diff > 620U) { /* > ~0.5V leakage fault */
            latched = 1U;
        }
        GPIOA_ODR = latched ? (1UL << 0) : (1UL << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex088: Ground-Fault / Leakage Current Trip Detector (GFCI)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_trip d_rly] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_trip d_rly] [v_trip v_rly] d2a
R0 v_trip 0 100k
R1 v_rly 0 100k

* Differential current sensor: balanced until t=200us, leakage pulse 200..350us
Vlive v_live 0 DC 1.5
Vneut v_neut 0 PWL(0 1.5  195u 1.5  205u 0.3  350u 0.3  360u 1.5  600u 1.5)
B_diff v_diff 0 V=abs(V(v_live) - V(v_neut))

* Safety relay controlled by PA1
Vbus v_bus 0 DC 12
.model sw_rly SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Srly v_bus v_load v_rly 0 sw_rly
Rload v_load 0 100

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_diff] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_diff) v(v_trip) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_diff, v_trip, v_load = ys
        pre_load = val_at(t, v_load, 100e-6)
        pre_trip = val_at(t, v_trip, 100e-6)
        flt_load = val_at(t, v_load, 300e-6)
        flt_trip = val_at(t, v_trip, 300e-6)
        latch_trip = val_at(t, v_trip, 500e-6)
        latch_load = val_at(t, v_load, 500e-6)
        ok = (pre_load > 10.0) and (pre_trip < 0.2) and (flt_trip > 3.0) and (flt_load < 0.5) and (latch_trip > 3.0) and (latch_load < 0.5)
        return ok, f"Pre={pre_load:.1f}V, Trip={flt_trip:.1f}V/Load={flt_load:.1f}V, Latch={latch_trip:.1f}V/Load={latch_load:.1f}V"

    return build_and_run(88, SUITE, "gfci_trip", "GFCI Leakage Trip & Latch", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 089: Reverse-polarity / under-voltage safety interlock
# ---------------------------------------------------------------------------
def ex089() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0=SYS_EN, PA1=FAULT */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* Divider 1/6: 9V -> 1.50V (1861), 12V -> 2.00V (2482) */
        if (v >= 1800U) {
            GPIOA_ODR = (1UL << 0); /* SYS_EN=1, FAULT=0 */
        } else {
            GPIOA_ODR = (1UL << 1); /* SYS_EN=0, FAULT=1 */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex089: Reverse-Polarity / Under-Voltage Safety Interlock
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_flt] [v_en v_flt] d2a
R0 v_en 0 100k
R1 v_flt 0 100k

* Supply sweeps: -12V (revpol) -> +5V (UV) -> +12V (normal)
Vin v_in 0 PWL(0 -12  150u -12  160u 5  320u 5  330u 12  600u 12)
.model d_rev D(Is=1e-6 N=1.05 Rs=0.2)
Drev v_in v_prot d_rev
Rprot v_prot 0 10k

* 1/6 voltage divider to vioarm_adc0
Rd1 v_prot v_sense 50k
Rd2 v_sense 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sense] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_prot) v(v_en) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_prot, v_en, v_flt = ys
        rp_prot = val_at(t, v_prot, 80e-6)
        rp_en = val_at(t, v_en, 80e-6)
        rp_flt = val_at(t, v_flt, 80e-6)
        uv_en = val_at(t, v_en, 240e-6)
        uv_flt = val_at(t, v_flt, 240e-6)
        ok_en = val_at(t, v_en, 500e-6)
        ok_flt = val_at(t, v_flt, 500e-6)
        ok = (rp_prot > -0.2) and (rp_en < 0.2) and (rp_flt > 3.0) and (uv_en < 0.2) and (uv_flt > 3.0) and (ok_en > 3.0) and (ok_flt < 0.2)
        return ok, f"RevProt={rp_prot:.2f}V/EN={rp_en:.1f}V, UV_EN={uv_en:.1f}V, Norm_EN={ok_en:.1f}V/FLT={ok_flt:.1f}V"

    return build_and_run(89, SUITE, "revpol_uv_interlock", "Reverse-Polarity & UV Interlock", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 090: AC mains zero-crossing pulse detector & delayed triac trigger
# ---------------------------------------------------------------------------
def ex090() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000024UL;  /* PA0=input(ZC), PA1=output(GATE) */
    uint32_t prev = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            delay_loops(18U);
            GPIOA_ODR = (1UL << 1);
            delay_loops(10U);
            GPIOA_ODR = 0U;
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex090: AC Zero-Crossing Detector & Delayed Triac Trigger
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Scaled AC sine (2.5 kHz -> 200us half-cycle) + zero-cross pulse generator
Vac v_ac 0 SIN(0 3.3 2.5k)
B_zc v_zc 0 V=(abs(V(v_ac)) < 0.7 ? 3.3 : 0.0)
a_in [v_zc] [d_zc] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_zc] [d_gate] null mcu
a_out [d_gate] [v_gate] d2a
Rg v_gate 0 100k

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_zc) v(v_gate)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_zc, v_gate = ys
        zc_edges = _rising_edges(t, v_zc, 1.65, 0.0, 800e-6)
        gate_edges = _rising_edges(t, v_gate, 1.65, 0.0, 800e-6)
        gate_ptp = ptp_in(t, v_gate, 0.0, 800e-6)
        ok = (zc_edges >= 2) and (gate_edges >= 2) and (gate_ptp > 3.0)
        return ok, f"ZC_edges={zc_edges}, Gate_edges={gate_edges}, Gate_ptp={gate_ptp:.2f}V"

    return build_and_run(90, SUITE, "zc_triac_trigger", "Zero-Cross & Delayed Triac Gate", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 091: Digital Schmitt-trigger glitch filter
# ---------------------------------------------------------------------------
def ex091() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000024UL;  /* PA0=input(noisy), PA1=output(clean) */
    uint32_t cnt = 0U;
    uint32_t state = 0U;
    for (;;) {
        if (GPIOA_IDR & 1U) {
            if (cnt < 6U) cnt++;
        } else {
            if (cnt > 0U) cnt--;
        }
        if (cnt >= 5U) state = 1U;
        else if (cnt <= 1U) state = 0U;
        GPIOA_ODR = state << 1;
        delay_loops(4U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex091: Digital Schmitt-Trigger Glitch Filter
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Low with 2us glitch at 80us, clean high 220..440us, then low with 2us glitch at 520us
Vin v_in 0 PWL(0 0  79u 0  80u 3.3  82u 3.3  83u 0  219u 0  220u 3.3  440u 3.3  441u 0  519u 0  520u 3.3  522u 3.3  523u 0  600u 0)
a_in [v_in] [d_in] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_in] [d_out] null mcu
a_out [d_out] [v_out] d2a
Ro v_out 0 100k

.tran 1u 600u 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_out)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_in, v_out = ys
        glitch1_max = float(np.max(v_out[(t >= 0.0) & (t <= 180e-6)]))
        pulse_mid = val_at(t, v_out, 360e-6)
        glitch2_max = float(np.max(v_out[(t >= 500e-6) & (t <= 600e-6)]))
        ok = (glitch1_max < 0.5) and (pulse_mid > 3.0) and (glitch2_max < 0.5)
        return ok, f"Glitch1_max={glitch1_max:.2f}V, Pulse={pulse_mid:.2f}V, Glitch2_max={glitch2_max:.2f}V"

    return build_and_run(91, SUITE, "schmitt_glitch_filter", "Digital Schmitt Glitch Filter", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 092: Frequency-to-voltage converter & overspeed alarm
# ---------------------------------------------------------------------------
def ex092() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000024UL;  /* PA0=tach in, PA1=OVERSPEED */
    uint32_t prev = 0U;
    uint32_t win = 0U;
    uint32_t edges = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) edges++;
        prev = cur;
        win++;
        if (win >= 30U) {
            GPIOA_ODR = (edges >= 3U) ? (1UL << 1) : 0U;
            edges = 0U;
            win = 0U;
        }
        delay_loops(3U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex092: Frequency-to-Voltage Converter & Overspeed Alarm
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Low-speed tach (5 kHz) 0..350us, high-speed tach (33 kHz) 350..800us
Vlow v_lo 0 PULSE(0 3.3 0 1u 1u 100u 200u)
Vhi  v_hi 0 PULSE(0 3.3 0 1u 1u 15u 30u)
B_tach v_tach 0 V=(time < 350u ? V(v_lo) : V(v_hi))
a_in [v_tach] [d_tach] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_tach] [d_ovr] null mcu
a_out [d_ovr] [v_ovr] d2a
Ro v_ovr 0 100k

* Analog F2V charge pump
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)
Cf v_tach v_cp 1n
Df1 0 v_cp dsch
Df2 v_cp v_f2v dsch
Chold v_f2v 0 4.7n
Rbl v_f2v 0 100k

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_f2v) v(v_ovr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_f2v, v_ovr = ys
        ovr_lo = val_at(t, v_ovr, 250e-6)
        ovr_hi = float(np.max(v_ovr[(t >= 450e-6) & (t <= 800e-6)]))
        f2v_lo = avg_in(t, v_f2v, 100e-6, 300e-6)
        f2v_hi = avg_in(t, v_f2v, 550e-6, 800e-6)
        ok = (ovr_lo < 0.2) and (ovr_hi > 3.0) and (f2v_hi > f2v_lo)
        return ok, f"F2V_lo={f2v_lo:.2f}V, F2V_hi={f2v_hi:.2f}V, OVR_lo={ovr_lo:.1f}V, OVR_hi={ovr_hi:.1f}V"

    return build_and_run(92, SUITE, "f2v_overspeed", "F2V Converter & Overspeed Alarm", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 093: PWM duty-cycle meter
# ---------------------------------------------------------------------------
def ex093() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000024UL;  /* PA0=PWM in, PA1=HIGH_DUTY flag */
    uint32_t hi = 0U;
    uint32_t tot = 0U;
    for (;;) {
        if (GPIOA_IDR & 1U) hi++;
        tot++;
        if (tot >= 40U) {
            GPIOA_ODR = (hi > 20U) ? (1UL << 1) : 0U;
            hi = 0U;
            tot = 0U;
        }
        delay_loops(2U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex093: PWM Duty-Cycle Meter (25% -> 75%)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

V25 v_25 0 PULSE(0 3.3 0 0.5u 0.5u 12u 50u)
V75 v_75 0 PULSE(0 3.3 0 0.5u 0.5u 37u 50u)
B_pwm v_pwm 0 V=(time < 300u ? V(v_25) : V(v_75))
a_in [v_pwm] [d_pwm] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_pwm] [d_hd] null mcu
a_out [d_hd] [v_hd] d2a
Ro v_hd 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pwm) v(v_hd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pwm, v_hd = ys
        hd_25 = avg_in(t, v_hd, 120e-6, 280e-6)
        hd_75 = avg_in(t, v_hd, 500e-6, 700e-6)
        ok = (hd_25 < 0.5) and (hd_75 > 2.5)
        return ok, f"Duty25_flag={hd_25:.2f}V, Duty75_flag={hd_75:.2f}V"

    return build_and_run(93, SUITE, "pwm_duty_meter", "PWM Duty-Cycle Meter", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 094: Dead-time complementary half-bridge gate driver
# ---------------------------------------------------------------------------
def ex094() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0=HI, PA1=LO */
    for (;;) {
        GPIOA_ODR = 0U;          /* dead-time */
        delay_loops(8U);
        GPIOA_ODR = (1UL << 0);  /* HI on */
        delay_loops(30U);
        GPIOA_ODR = 0U;          /* dead-time */
        delay_loops(8U);
        GPIOA_ODR = (1UL << 1);  /* LO on */
        delay_loops(30U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex094: Dead-Time Complementary Half-Bridge Gate Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_hi d_lo] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_hi d_lo] [v_hi v_lo] d2a
R0 v_hi 0 100k
R1 v_lo 0 100k

.tran 1u 600u 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_hi) v(v_lo)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_hi, v_lo = ys
        hi_ptp = ptp_in(t, v_hi, 0.0, 600e-6)
        lo_ptp = ptp_in(t, v_lo, 0.0, 600e-6)
        overlap = float(np.max(np.minimum(v_hi, v_lo)))
        ok = (hi_ptp > 3.0) and (lo_ptp > 3.0) and (overlap < 0.5)
        return ok, f"HI_ptp={hi_ptp:.2f}V, LO_ptp={lo_ptp:.2f}V, max_overlap={overlap:.2f}V"

    return build_and_run(94, SUITE, "deadtime_halfbridge", "Dead-Time Half-Bridge Driver", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 095: 4-bit binary ripple counter / clock divider (PA0 clk -> PB0..PB3)
# ---------------------------------------------------------------------------
def ex095() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    GPIOA_CRL = 0x00000004UL;  /* PA0 input */
    GPIOB_CRL = 0x00002222UL;  /* PB0..PB3 output */
    uint32_t prev = 0U;
    uint32_t cnt = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            cnt = (cnt + 1U) & 0x0FU;
            GPIOB_ODR = cnt;
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex095: 4-Bit Binary Ripple Counter (PA0 clk -> PB0..PB3)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vclk v_clk 0 PULSE(0 3.3 10u 1u 1u 20u 40u)
a_in [v_clk] [d_clk] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu [d_clk] [d_q0 d_q1 d_q2 d_q3] null mcu
a_out [d_q0 d_q1 d_q2 d_q3] [v_q0 v_q1 v_q2 v_q3] d2a
R0 v_q0 0 100k
R1 v_q1 0 100k
R2 v_q2 0 100k
R3 v_q3 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_q0) v(v_q1) v(v_q2) v(v_q3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        q0, q1, q2, q3 = ys
        e0 = _rising_edges(t, q0, 1.65, 0.0, 700e-6)
        e1 = _rising_edges(t, q1, 1.65, 0.0, 700e-6)
        e2 = _rising_edges(t, q2, 1.65, 0.0, 700e-6)
        e3 = _rising_edges(t, q3, 1.65, 0.0, 700e-6)
        ok = (e0 >= 6) and (e1 >= 3) and (e2 >= 1) and (e3 >= 1)
        return ok, f"edges q0={e0}, q1={e1}, q2={e2}, q3={e3}"

    return build_and_run(95, SUITE, "ripple_counter_4bit", "4-Bit Binary Ripple Counter", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 096: 4-line priority fault encoder (PA0..PA3 -> PB0..PB1)
# ---------------------------------------------------------------------------
def ex096() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    GPIOA_CRL = 0x00004444UL;  /* PA0..PA3 input */
    GPIOB_CRL = 0x00000022UL;  /* PB0..PB1 output */
    for (;;) {
        uint32_t in = GPIOA_IDR & 0x0FU;
        uint32_t code = 0U;
        if (in & 8U) code = 3U;
        else if (in & 4U) code = 2U;
        else if (in & 2U) code = 1U;
        else if (in & 1U) code = 0U;
        GPIOB_ODR = code;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex096: 4-Line Priority Fault Encoder (PA0..PA3 -> PB0..PB1)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Overlapping assertions: PA0 always on; PA1 @ 120u; PA2 @ 240u; PA3 @ 360u
Vf0 v_f0 0 DC 3.3
Vf1 v_f1 0 PWL(0 0  119u 0  120u 3.3  500u 3.3)
Vf2 v_f2 0 PWL(0 0  239u 0  240u 3.3  500u 3.3)
Vf3 v_f3 0 PWL(0 0  359u 0  360u 3.3  500u 3.3)
a_in [v_f0 v_f1 v_f2 v_f3] [d_f0 d_f1 d_f2 d_f3] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2;PA3" "PB0;PB1"] delay=1n)
a_mcu [d_f0 d_f1 d_f2 d_f3] [d_c0 d_c1] null mcu
a_out [d_c0 d_c1] [v_c0 v_c1] d2a
R0 v_c0 0 100k
R1 v_c1 0 100k

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_c0) v(v_c1)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        c0, c1 = ys
        def code_at(ts: float) -> int:
            b0 = 1 if val_at(t, c0, ts) > 1.65 else 0
            b1 = 1 if val_at(t, c1, ts) > 1.65 else 0
            return b0 + 2 * b1
        p0, p1, p2, p3 = code_at(60e-6), code_at(180e-6), code_at(300e-6), code_at(440e-6)
        ok = (p0 == 0) and (p1 == 1) and (p2 == 2) and (p3 == 3)
        return ok, f"codes=[{p0},{p1},{p2},{p3}]"

    return build_and_run(96, SUITE, "priority_encoder_4line", "4-Line Priority Fault Encoder", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 097: Voltage-controlled oscillator / VCO (vioarm_adc0 -> PA0 freq)
# ---------------------------------------------------------------------------
def ex097() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 output */
    adc1_init();
    uint32_t out = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t dly = (v > 2000U) ? 8U : 45U;
        out ^= 1U;
        GPIOA_ODR = out;
        delay_loops(dly);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex097: Voltage-Controlled Oscillator / VCO (vioarm_adc0 -> PA0)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_vco] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_vco] [v_vco] d2a
Ro v_vco 0 100k

Vctrl v_ctrl 0 PWL(0 0.5  300u 0.5  310u 2.8  600u 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ctrl] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ctrl) v(v_vco)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ctrl, v_vco = ys
        e_lo = _rising_edges(t, v_vco, 1.65, 0.0, 300e-6)
        e_hi = _rising_edges(t, v_vco, 1.65, 310e-6, 600e-6)
        ok = (e_lo >= 1) and (e_hi >= 2 * e_lo)
        return ok, f"edges_lo={e_lo}, edges_hi={e_hi}"

    return build_and_run(97, SUITE, "vco_adc_to_freq", "ADC Voltage-Controlled Oscillator", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 098: Windowed brownout + overvoltage rail supervisor (vioarm_vdd + vioarm_adc0)
# ---------------------------------------------------------------------------
def ex098() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0=RAIL_OK, PA1=OV_FLAG */
    adc1_init();
    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t ov = (v > 2850U) ? 1U : 0U;   /* > ~2.3V */
        uint32_t ok = ((v >= 1365U) && !ov) ? 1U : 0U; /* 1.1..2.3V */
        GPIOA_ODR = ok | (ov << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex098: Windowed Brownout + Overvoltage Rail Supervisor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ok d_ov] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok d_ov] [v_ok v_ov] d2a
R0 v_ok 0 100k
R1 v_ov 0 100k

Vvdd v_vdd 0 PWL(0 3.3  150u 3.3  170u 1.2  260u 1.2  280u 3.3  600u 3.3)
Vmon v_mon 0 PWL(0 1.65 370u 1.65 385u 2.8  500u 2.8  515u 1.65 600u 1.65)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_mon] v_m0 jit_adc0
a_vdd  [v_vdd] v_vm jit_vdd
Rm0 v_m0 0 1Meg
Rmv v_vm 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vdd) v(v_ok) v(v_ov)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_vdd, v_ok, v_ov = ys
        ok_pre = val_at(t, v_ok, 80e-6)
        ok_bor = val_at(t, v_ok, 215e-6)
        ok_rec = val_at(t, v_ok, 330e-6)
        ok_ov = val_at(t, v_ok, 440e-6)
        fl_ov = val_at(t, v_ov, 440e-6)
        ok_end = val_at(t, v_ok, 560e-6)
        fl_end = val_at(t, v_ov, 560e-6)
        passed = (ok_pre > 3.0) and (ok_bor < 0.2) and (ok_rec > 3.0) and (ok_ov < 0.2) and (fl_ov > 3.0) and (ok_end > 3.0) and (fl_end < 0.2)
        return passed, f"Pre={ok_pre:.1f}V, BOR={ok_bor:.1f}V, Rec={ok_rec:.1f}V, OV={ok_ov:.1f}/{fl_ov:.1f}V, End={ok_end:.1f}/{fl_end:.1f}V"

    return build_and_run(98, SUITE, "windowed_supervisor", "Windowed BOR + OV Supervisor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 099: Analog peak-hold & reset controller (PA0 discharge + vioarm_adc0)
# ---------------------------------------------------------------------------
def ex099() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 = RST_SW */
    adc1_init();
    for (;;) {
        uint32_t v = adc1_read(0U);
        if (v > 2234U) { /* > 1.8V */
            GPIOA_ODR = 1U;
            delay_loops(20U);
            GPIOA_ODR = 0U;
        } else {
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex099: Analog Peak-Hold & Reset Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_rst] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_rst] [v_rst] d2a
R0 v_rst 0 100k

* Input pulse charges hold cap through diode to ~2.4V
Vin v_in 0 PWL(0 0.2  50u 0.2  100u 2.9  160u 2.9  180u 0.2  600u 0.2)
.model d_pk D(Is=1e-6 N=1.05 Rs=1)
Dpk v_in v_pk d_pk
Chold v_pk 0 10n
Rleak v_pk 0 1Meg

* MCU-controlled discharge switch
.model sw_rst VSWITCH(Ron=5 Roff=1Meg Von=2.0 Voff=0.8)
Srst v_pk 0 v_rst 0 sw_rst

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pk] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pk) v(v_rst)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pk, v_rst = ys
        pk_max = float(np.max(v_pk))
        rst_max = float(np.max(v_rst))
        pk_end = val_at(t, v_pk, 560e-6)
        ok = (pk_max > 1.8) and (rst_max > 3.0) and (pk_end < 1.0)
        return ok, f"PK_max={pk_max:.2f}V, RST_max={rst_max:.1f}V, PK_end={pk_end:.2f}V"

    return build_and_run(99, SUITE, "peak_hold_reset", "Analog Peak-Hold & Reset Ctrl", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 100: Full CubeIDE system-on-board demo
# ---------------------------------------------------------------------------
def ex100() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00002222UL;  /* PA0..PA3 outputs */
    dac_init_dual();
    adc1_init();

    /* Rule 4: write DAC registers ONCE so ADC reads stay undisturbed */
    DAC_DHR12R1 = 2730U; /* ~2.20 V */
    DAC_DHR12R2 = 1365U; /* ~1.10 V */

    for (;;) {
        uint32_t d0 = adc1_read(0U);
        uint32_t d1 = adc1_read(1U);
        uint32_t s2 = adc1_read(2U);
        uint32_t f3 = adc1_read(3U);

        uint32_t out = (1UL << 0); /* PA0 = SYS_ALIVE */
        if (d0 > d1) out |= (1UL << 1);     /* PA1 = DAC_OK */
        if (s2 > 2234U) out |= (1UL << 2);  /* PA2 = SENSOR_HI (>1.8V) */
        if (f3 > 2482U) out |= (1UL << 3);  /* PA3 = FAULT (>2.0V) */
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex100: Full CubeIDE System-on-Board Demo (2 DAC + 4 ADC + VDD + 4 GPIO)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_alive d_dacok d_shi d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alive d_dacok d_shi d_flt] [v_alive v_dacok v_shi v_flt] d2a
R0 v_alive 0 100k
R1 v_dacok 0 100k
R2 v_shi   0 100k
R3 v_flt   0 100k

Vref0 v_zero 0 DC 0
Vsens v_sens 0 PWL(0 0.5  250u 0.5  270u 2.6  600u 2.6)
Vflt_in v_fin 0 PWL(0 0.2  380u 0.2  395u 2.8  600u 2.8)
Vvdd v_vdd 0 DC 3.3

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")

a_dac0 [v_zero] v_d0 jit_dac0
a_dac1 [v_zero] v_d1 jit_dac1
a_adc0 [v_d0]    v_m0 jit_adc0
a_adc1 [v_d1]    v_m1 jit_adc1
a_adc2 [v_sens]  v_m2 jit_adc2
a_adc3 [v_fin]   v_m3 jit_adc3
a_vdd  [v_vdd]   v_mv jit_vdd
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg
Rmv v_mv 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_d0) v(v_d1) v(v_alive) v(v_dacok) v(v_shi) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_d0, v_d1, v_alive, v_dacok, v_shi, v_flt = ys
        d0_mid = val_at(t, v_d0, 300e-6)
        d1_mid = val_at(t, v_d1, 300e-6)
        alive = val_at(t, v_alive, 300e-6)
        dacok = val_at(t, v_dacok, 300e-6)
        shi_pre = val_at(t, v_shi, 150e-6)
        shi_hi = val_at(t, v_shi, 340e-6)
        flt_pre = val_at(t, v_flt, 300e-6)
        flt_hi = val_at(t, v_flt, 500e-6)
        ok = (
            (1.9 < d0_mid < 2.5)
            and (0.8 < d1_mid < 1.4)
            and (alive > 3.0)
            and (dacok > 3.0)
            and (shi_pre < 0.2)
            and (shi_hi > 3.0)
            and (flt_pre < 0.2)
            and (flt_hi > 3.0)
        )
        return ok, f"D0={d0_mid:.2f}V, D1={d1_mid:.2f}V, OK={dacok:.1f}V, Sens={shi_pre:.1f}->{shi_hi:.1f}V, Flt={flt_pre:.1f}->{flt_hi:.1f}V"

    return build_and_run(100, SUITE, "full_sys_demo", "Full CubeIDE System-on-Board Demo", c_code, netlist, 6, verify)


RUNNERS = [
    ex085, ex086, ex087, ex088, ex089, ex090, ex091, ex092,
    ex093, ex094, ex095, ex096, ex097, ex098, ex099, ex100,
]


if __name__ == "__main__":
    results = run_suite(SUITE, RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
