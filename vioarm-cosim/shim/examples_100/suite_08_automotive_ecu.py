#!/usr/bin/env python3
"""Suite 8 (Examples 126-150): Automotive ECU, Powertrain & Body Electronics."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_08_automotive_ecu"


def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


# ---------------------------------------------------------------------------
# 126: Crankshaft tooth-wheel (CKP) pulse detector & RPM-ok flag
# ---------------------------------------------------------------------------
def ex126() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 = input floating (CKP), PA1 = output push-pull (RPM_OK) */
    GPIOA_CRL = 0x00000024UL;
    GPIOA_ODR = 0U;

    uint32_t prev = 0U;
    uint32_t teeth = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            teeth++;
            if (teeth >= 4U) {
                GPIOA_ODR = (1UL << 1);
            }
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex126: Crankshaft Tooth-Wheel (CKP) Pulse Detector & RPM-ok Flag
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vckp v_ckp 0 PULSE(0 3.3 50u 1u 1u 25u 60u)
a_in [v_ckp] [d_ckp] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_ckp] [d_rpm_ok] null mcu

a_out [d_rpm_ok] [v_rpm_ok] d2a
R_pd v_rpm_ok 0 100k

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ckp) v(v_rpm_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ckp, v_ok = ys
        edges = _rising_edges(t, v_ckp, 1.65, 0.0, 500e-6)
        ok_early = val_at(t, v_ok, 100e-6)
        ok_late = val_at(t, v_ok, 500e-6)
        ok = (edges >= 5) and (ok_early < 0.2) and (ok_late > 3.0)
        return ok, f"edges={edges}, early={ok_early:.2f}V, late={ok_late:.2f}V"

    return build_and_run(126, SUITE, "ckp_rpm_ok", "CKP Tooth-Wheel & RPM-OK Flag", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 127: Camshaft/Crankshaft phase sync detector (PA0/PA1)
# ---------------------------------------------------------------------------
def ex127() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    GPIOA_CRL = 0x00000044UL; /* PA0=CKP, PA1=CMP inputs */
    GPIOB_CRL = 0x00000002UL; /* PB0=SYNC_OK output */
    GPIOB_ODR = 0U;

    uint32_t prev_cmp = 0U;
    for (;;) {
        uint32_t ckp = GPIOA_IDR & 1U;
        uint32_t cmp = (GPIOA_IDR >> 1) & 1U;
        if (cmp && !prev_cmp) {
            GPIOB_ODR = ckp ? 1U : 0U;
        }
        prev_cmp = cmp;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex127: Camshaft/Crankshaft Phase Sync Detector (PA0/PA1)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* CKP high during 100..250us and 400..550us
Vckp v_ckp 0 PWL(0 0 99u 0 100u 3.3 250u 3.3 251u 0 399u 0 400u 3.3 550u 3.3 551u 0 700u 0)
* CMP rises at 150us (in-phase -> SYNC=1), then at 320us (out-of-phase -> SYNC=0), then 450us (in-phase -> SYNC=1)
Vcmp v_cmp 0 PWL(0 0 149u 0 150u 3.3 190u 3.3 191u 0 319u 0 320u 3.3 360u 3.3 361u 0 449u 0 450u 3.3 490u 3.3 491u 0 700u 0)

a_in [v_ckp v_cmp] [d_ckp d_cmp] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0"] delay=1n)
a_mcu [d_ckp d_cmp] [d_sync] null mcu

a_out [d_sync] [v_sync] d2a
R_pd v_sync 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ckp) v(v_cmp) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_sync = ys
        s_in1 = val_at(t, v_sync, 200e-6)
        s_out = val_at(t, v_sync, 370e-6)
        s_in2 = val_at(t, v_sync, 520e-6)
        ok = (s_in1 > 3.0) and (s_out < 0.2) and (s_in2 > 3.0)
        return ok, f"in1={s_in1:.2f}V, out={s_out:.2f}V, in2={s_in2:.2f}V"

    return build_and_run(127, SUITE, "cam_crank_sync", "Cam/Crank Phase Sync Detector", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 128: Fuel injector peak-and-hold solenoid driver
# ---------------------------------------------------------------------------
def ex128() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000004UL; /* PA0 = INJ_CMD input */
    GPIOB_CRL = 0x00000022UL; /* PB0 = PEAK, PB1 = HOLD */
    GPIOB_ODR = 0U;

    uint32_t active_ticks = 0U;
    for (;;) {
        if (GPIOA_IDR & 1U) {
            if (active_ticks < 20U) {
                GPIOB_ODR = 0x3U; /* peak + hold on */
            } else {
                GPIOB_ODR = (active_ticks & 1U) ? 0x2U : 0x0U; /* hold PWM */
            }
            active_ticks++;
        } else {
            active_ticks = 0U;
            GPIOB_ODR = 0U;
        }
        delay_loops(2U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex128: Fuel Injector Peak-and-Hold Solenoid Driver
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)

Vcmd v_cmd 0 PWL(0 0 49u 0 50u 3.3 550u 3.3 551u 0 700u 0)
a_in [v_cmd] [d_cmd] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_cmd] [d_pk d_hd] null mcu

a_out [d_pk d_hd] [v_pk v_hd] d2a
Rpk v_pk 0 100k
Rhd v_hd 0 100k

* Solenoid coil driven from 12V via peak/hold switch
V12 v_bat 0 DC 12
Rinj v_bat v_coil 2
Linj v_coil v_sw 1m
Dfly v_sw v_bat dfly
S_pk v_sw 0 v_pk 0 sw1
S_hd v_sw v_mid v_hd 0 sw1
R_hd v_mid 0 4

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cmd) v(v_pk) v(v_hd) v(v_sw)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_pk, v_hd, v_sw = ys
        pk_early = float(np.max(v_pk[(t >= 50e-6) & (t <= 200e-6)]))
        pk_late = avg_in(t, v_pk, 300e-6, 520e-6)
        hd_mid = avg_in(t, v_hd, 250e-6, 520e-6)
        sw_off = val_at(t, v_sw, 650e-6)
        ok = (pk_early > 3.0) and (pk_late < 0.3) and (0.5 < hd_mid < 2.8) and (sw_off > 10.0)
        return ok, f"pk_early={pk_early:.2f}V, pk_late={pk_late:.2f}V, hd_mid={hd_mid:.2f}V, sw_off={sw_off:.2f}V"

    return build_and_run(128, SUITE, "fuel_injector_pnh", "Fuel Injector Peak-and-Hold", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 129: Ignition coil dwell timer & spark trigger (PA0 -> PA1)
# ---------------------------------------------------------------------------
def ex129() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000024UL; /* PA0=TRIG in, PA1=DWELL out */
    GPIOA_ODR = 0U;

    uint32_t prev = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            GPIOA_ODR = (1UL << 1);  /* start dwell */
            delay_loops(35U);
            GPIOA_ODR = 0U;          /* cut current -> spark flyback */
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex129: Ignition Coil Dwell Timer & Spark Trigger
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)

Vtrig v_trig 0 PULSE(0 3.3 50u 1u 1u 20u 300u)
a_in [v_trig] [d_trig] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_trig] [d_dwell] null mcu

a_out [d_dwell] [v_dwell] d2a
Rdw v_dwell 0 100k

* Primary coil with clamp zener for visible flyback peak
V12 v_bat 0 DC 12
Rpri v_bat v_c1 1
Lpri v_c1 v_spark 2m
S_ign v_spark 0 v_dwell 0 sw1
.model dz D(Is=1e-9 N=1.1 Rs=1 BV=40 IBV=1m)
Dz 0 v_spark dz

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_trig) v(v_dwell) v(v_spark)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_dw, v_sp = ys
        edges = _rising_edges(t, v_dw, 1.65, 0.0, 600e-6)
        v_max = float(np.max(v_sp))
        ok = (edges >= 2) and (v_max > 25.0)
        return ok, f"dwell_edges={edges}, spark_peak={v_max:.1f}V"

    return build_and_run(129, SUITE, "ign_coil_dwell", "Ignition Coil Dwell & Spark", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 130: MAP (Manifold Absolute Pressure) boost-cut controller
# ---------------------------------------------------------------------------
def ex130() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 = BOOST_CUT */
    adc1_init();
    uint32_t cut = 0U;

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* >2.3V (2855) cut ON, <2.0V (2482) cut OFF */
        if (v > 2855U) cut = 1U;
        else if (v < 2482U) cut = 0U;
        GPIOA_ODR = cut;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex130: MAP Boost-Cut Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_cut] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_cut] [v_cut] d2a
Rcut v_cut 0 100k

Vmap v_map 0 PWL(0 0.8 150u 1.8 250u 2.8 400u 2.8 450u 2.15 550u 1.6 700u 1.6)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_map] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_map) v(v_cut)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_cut = ys
        c_norm = val_at(t, v_cut, 100e-6)
        c_boost = val_at(t, v_cut, 350e-6)
        c_hyst = val_at(t, v_cut, 460e-6)
        c_rec = val_at(t, v_cut, 650e-6)
        ok = (c_norm < 0.2) and (c_boost > 3.0) and (c_hyst > 3.0) and (c_rec < 0.2)
        return ok, f"norm={c_norm:.2f}V, boost={c_boost:.2f}V, hyst={c_hyst:.2f}V, rec={c_rec:.2f}V"

    return build_and_run(130, SUITE, "map_boost_cut", "MAP Boost-Cut Controller", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 131: MAF (Mass Air Flow) hot-wire sensor linearization monitor
# ---------------------------------------------------------------------------
def ex131() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 = HIGH_LOAD */
    adc1_init();
    dac_init_dual();

    uint32_t last_dac = 0xFFFFFFFFUL;
    for (;;) {
        uint32_t raw = adc1_read(0U);
        /* Approximate King's Law linearization: quadratic boost on low end */
        uint32_t lin = (raw * raw) >> 12;
        if (lin > 4095U) lin = 4095U;
        if (lin != last_dac) {
            DAC_DHR12R1 = lin;
            last_dac = lin;
        }
        GPIOA_ODR = (raw > 2600U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex131: MAF Hot-Wire Sensor Linearization Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

Vmaf v_maf 0 PWL(0 0.8 250u 1.65 500u 2.7 700u 2.7)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_maf] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_lin jit_dac0
Rlin v_lin 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_maf) v(v_lin) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_lin, v_hi = ys
        l_low = val_at(t, v_lin, 80e-6)
        l_mid = val_at(t, v_lin, 260e-6)
        l_high = val_at(t, v_lin, 600e-6)
        hi_low = val_at(t, v_hi, 80e-6)
        hi_high = val_at(t, v_hi, 600e-6)
        ok = (l_low < l_mid < l_high) and (hi_low < 0.2) and (hi_high > 3.0)
        return ok, f"lin={l_low:.2f}->{l_mid:.2f}->{l_high:.2f}V, hi={hi_low:.1f}/{hi_high:.1f}V"

    return build_and_run(131, SUITE, "maf_linearize", "MAF Hot-Wire Linearization", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 132: Narrowband O2 lambda sensor rich/lean closed-loop toggle
# ---------------------------------------------------------------------------
def ex132() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 = FUEL_TRIM_ADD */
    adc1_init();

    for (;;) {
        uint32_t o2 = adc1_read(0U);
        /* Stoich threshold 0.45V -> 559 counts */
        GPIOA_ODR = (o2 < 559U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex132: Narrowband O2 Lambda Sensor Closed-Loop Toggle
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_trim] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_trim] [v_trim] d2a

* O2 swings lean (0.15V) -> rich (0.85V) -> lean (0.20V)
Vo2 v_o2 0 PWL(0 0.15 200u 0.15 210u 0.85 450u 0.85 460u 0.20 700u 0.20)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_o2] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Rint v_trim v_int 10k
Cint v_int 0 10n

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_o2) v(v_trim) v(v_int)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_trim, v_int = ys
        t_lean1 = val_at(t, v_trim, 120e-6)
        t_rich = val_at(t, v_trim, 350e-6)
        t_lean2 = val_at(t, v_trim, 600e-6)
        i_lean = val_at(t, v_int, 190e-6)
        ok = (t_lean1 > 3.0) and (t_rich < 0.2) and (t_lean2 > 3.0) and (i_lean > 1.5)
        return ok, f"lean1={t_lean1:.2f}V, rich={t_rich:.2f}V, lean2={t_lean2:.2f}V, int={i_lean:.2f}V"

    return build_and_run(132, SUITE, "o2_lambda_toggle", "O2 Lambda Rich/Lean Toggle", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 133: Coolant temperature gauge & radiator fan 2-speed controller
# ---------------------------------------------------------------------------
def ex133() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=FAN_LO, PA1=FAN_HI */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t out = 0U;
        if (v < 2234U) out |= 1U; /* <1.8V: low speed */
        if (v < 1365U) out |= 2U; /* <1.1V: high speed */
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex133: Coolant Temp Gauge & Radiator Fan 2-Speed Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_lo d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_lo d_hi] [v_lo v_hi] d2a
Rlo v_lo 0 100k
Rhi v_hi 0 100k

* NTC voltage drops as coolant heats: cold (2.4V) -> warm (1.5V) -> hot (0.8V)
Vntc v_ntc 0 PWL(0 2.4 200u 2.4 220u 1.5 450u 1.5 470u 0.8 700u 0.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ntc) v(v_lo) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_lo, v_hi = ys
        c_lo, c_hi = val_at(t, v_lo, 120e-6), val_at(t, v_hi, 120e-6)
        w_lo, w_hi = val_at(t, v_lo, 350e-6), val_at(t, v_hi, 350e-6)
        h_lo, h_hi = val_at(t, v_lo, 600e-6), val_at(t, v_hi, 600e-6)
        ok = (c_lo < 0.2 and c_hi < 0.2) and (w_lo > 3.0 and w_hi < 0.2) and (h_lo > 3.0 and h_hi > 3.0)
        return ok, f"cold={c_lo:.1f}/{c_hi:.1f} warm={w_lo:.1f}/{w_hi:.1f} hot={h_lo:.1f}/{h_hi:.1f}"

    return build_and_run(133, SUITE, "coolant_fan_2spd", "Coolant Temp & 2-Speed Fan", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 134: Oil pressure low-warning & engine-protect interlock
# ---------------------------------------------------------------------------
def ex134() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=WARN, PA1=PROTECT_CUT */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* <1.0V (1241) low warning; <0.7V (869) protect cut */
        uint32_t out = 0U;
        if (v < 1241U) out |= 1U;
        if (v < 869U) out |= 2U;
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex134: Oil Pressure Low-Warning & Engine-Protect Interlock
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_warn d_cut] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_warn d_cut] [v_warn v_cut] d2a
Rwarn v_warn 0 100k
Rcut v_cut 0 100k

Voil v_oil 0 PWL(0 1.8 200u 1.8 210u 0.85 400u 0.85 410u 0.45 650u 0.45)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_oil] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_oil) v(v_warn) v(v_cut)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_w, v_c = ys
        ok1 = (val_at(t, v_w, 100e-6) < 0.2) and (val_at(t, v_c, 100e-6) < 0.2)
        ok2 = (val_at(t, v_w, 300e-6) > 3.0) and (val_at(t, v_c, 300e-6) < 0.2)
        ok3 = (val_at(t, v_w, 550e-6) > 3.0) and (val_at(t, v_c, 550e-6) > 3.0)
        ok = ok1 and ok2 and ok3
        return ok, f"ok1={ok1}, ok2={ok2}, ok3={ok3}"

    return build_and_run(134, SUITE, "oil_pressure_interlock", "Oil Pressure Warning & Interlock", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 135: ABS wheel-speed pulse comparator (front vs rear slip detect)
# ---------------------------------------------------------------------------
def ex135() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000044UL; /* PA0=FL, PA1=RL */
    GPIOB_CRL = 0x00000002UL; /* PB0=ABS_SLIP */
    GPIOB_ODR = 0U;

    uint32_t prev_fl = 0U, prev_rl = 0U;
    uint32_t fl_cnt = 0U, rl_cnt = 0U;
    for (;;) {
        uint32_t fl = GPIOA_IDR & 1U;
        uint32_t rl = (GPIOA_IDR >> 1) & 1U;
        if (fl && !prev_fl) fl_cnt++;
        if (rl && !prev_rl) rl_cnt++;
        prev_fl = fl;
        prev_rl = rl;
        if (fl_cnt >= rl_cnt + 3U) {
            GPIOB_ODR = 1U;
        } else {
            GPIOB_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex135: ABS Wheel-Speed Pulse Comparator (Front vs Rear Slip)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Front wheel spins continuously (50us period)
Vfl v_fl 0 PULSE(0 3.3 10u 1u 1u 20u 50u)
* Rear wheel matches until 250us then locks up
Vrl_src v_rl_s 0 PULSE(0 3.3 10u 1u 1u 20u 50u)
Brl v_rl 0 V=(time < 250u ? V(v_rl_s) : 0)

a_in [v_fl v_rl] [d_fl d_rl] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0"] delay=1n)
a_mcu [d_fl d_rl] [d_slip] null mcu

a_out [d_slip] [v_slip] d2a
Rsl v_slip 0 100k

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_fl) v(v_rl) v(v_slip)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_slip = ys
        s_early = val_at(t, v_slip, 180e-6)
        s_late = val_at(t, v_slip, 580e-6)
        ok = (s_early < 0.2) and (s_late > 3.0)
        return ok, f"slip_early={s_early:.2f}V, slip_late={s_late:.2f}V"

    return build_and_run(135, SUITE, "abs_slip_detect", "ABS Wheel-Speed Slip Detect", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 136: Brake-light switch + redundant pressure-sensor plausibility
# ---------------------------------------------------------------------------
def ex136() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000004UL; /* PA0=BRAKE_SW */
    GPIOB_CRL = 0x00000022UL; /* PB0=LAMP, PB1=PLAUS_FAULT */
    adc1_init();

    for (;;) {
        uint32_t sw = GPIOA_IDR & 1U;
        uint32_t p = adc1_read(0U);
        uint32_t p_hi = (p > 1500U) ? 1U : 0U; /* ~1.2V */
        uint32_t fault = (sw != p_hi) ? 1U : 0U;
        uint32_t lamp = (sw | p_hi) ? 1U : 0U;
        GPIOB_ODR = (fault << 1) | lamp;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex136: Brake-Light Switch + Redundant Pressure Plausibility
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* 0..200u: off/low; 200..450u: on/high (valid); 450..700u: sw=off, p=high (fault!)
Vsw v_sw 0 PWL(0 0 199u 0 200u 3.3 450u 3.3 451u 0 700u 0)
a_in [v_sw] [d_sw] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_sw] [d_lamp d_flt] null mcu

a_out [d_lamp d_flt] [v_lamp v_flt] d2a
Rlp v_lamp 0 100k
Rfl v_flt 0 100k

Vpres v_pres 0 PWL(0 0.3 199u 0.3 200u 2.2 700u 2.2)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pres] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sw) v(v_pres) v(v_lamp) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_lamp, v_flt = ys
        ok1 = val_at(t, v_lamp, 100e-6) < 0.2 and val_at(t, v_flt, 100e-6) < 0.2
        ok2 = val_at(t, v_lamp, 320e-6) > 3.0 and val_at(t, v_flt, 320e-6) < 0.2
        ok3 = val_at(t, v_lamp, 580e-6) > 3.0 and val_at(t, v_flt, 580e-6) > 3.0
        ok = ok1 and ok2 and ok3
        return ok, f"idle={ok1}, valid_brk={ok2}, fault={ok3}"

    return build_and_run(136, SUITE, "brake_plausibility", "Brake Switch & Pressure Plaus.", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 137: Turn-signal flasher with bulb-out hyperflash detector
# ---------------------------------------------------------------------------
def ex137() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=FLASH_OUT */
    adc1_init();

    uint32_t out = 0U;
    for (;;) {
        uint32_t isense = adc1_read(0U);
        out ^= 1U;
        GPIOA_ODR = out;
        /* Normal bulb (~1.6V -> ~1985): slower toggle; bulb-out (<0.6V): hyperflash */
        delay_loops((isense < 745U) ? 8U : 28U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex137: Turn-Signal Flasher with Bulb-Out Hyperflash Detector
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_fl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_fl] [v_fl] d2a
Rfl v_fl 0 100k

Vis v_is 0 PWL(0 1.6 400u 1.6 410u 0.2 800u 0.2)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_fl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_fl = ys
        e_norm = _rising_edges(t, v_fl, 1.65, 0.0, 380e-6)
        e_hyp = _rising_edges(t, v_fl, 1.65, 420e-6, 800e-6)
        ok = (e_norm >= 1) and (e_hyp > e_norm * 1.5)
        return ok, f"normal_edges={e_norm}, hyper_edges={e_hyp}"

    return build_and_run(137, SUITE, "turn_hyperflash", "Turn-Signal Hyperflash Detector", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 138: Automatic headlamp twilight sensor with tunnel hysteresis
# ---------------------------------------------------------------------------
def ex138() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=HEADLAMP */
    adc1_init();
    uint32_t on = 0U;

    for (;;) {
        uint32_t lux = adc1_read(0U);
        if (lux < 1241U) on = 1U;       /* <1.0V dark -> ON */
        else if (lux > 2234U) on = 0U;  /* >1.8V bright -> OFF */
        GPIOA_ODR = on;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex138: Automatic Headlamp Twilight Sensor with Tunnel Hysteresis
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_hl] [v_hl] d2a
Rhl v_hl 0 100k

Vlux v_lux 0 PWL(0 2.5 150u 2.5 170u 0.7 350u 0.7 370u 1.4 550u 1.4 570u 2.5 700u 2.5)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lux] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lux) v(v_hl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_hl = ys
        h_day1 = val_at(t, v_hl, 100e-6)
        h_tun = val_at(t, v_hl, 280e-6)
        h_dusk = val_at(t, v_hl, 480e-6)
        h_day2 = val_at(t, v_hl, 660e-6)
        ok = (h_day1 < 0.2) and (h_tun > 3.0) and (h_dusk > 3.0) and (h_day2 < 0.2)
        return ok, f"day1={h_day1:.1f}V, tun={h_tun:.1f}V, dusk={h_dusk:.1f}V, day2={h_day2:.1f}V"

    return build_and_run(138, SUITE, "auto_headlamp_hyst", "Auto Headlamp Tunnel Hysteresis", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 139: Rain-sensor wiper intermittent speed controller
# ---------------------------------------------------------------------------
def ex139() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=WIPER_DRV */
    adc1_init();

    uint32_t out = 0U;
    for (;;) {
        uint32_t r = adc1_read(0U);
        if (r < 993U) { /* <0.8V dry */
            out = 0U;
            GPIOA_ODR = 0U;
            delay_loops(8U);
        } else if (r < 2482U) { /* light rain */
            out ^= 1U;
            GPIOA_ODR = out;
            delay_loops(26U);
        } else { /* heavy rain */
            out ^= 1U;
            GPIOA_ODR = out;
            delay_loops(7U);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex139: Rain-Sensor Wiper Intermittent Speed Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_wp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_wp] [v_wp] d2a
Rwp v_wp 0 100k

Vrain v_rain 0 PWL(0 0.3 180u 0.3 190u 1.4 550u 1.4 560u 2.6 900u 2.6)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rain] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rain) v(v_wp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_wp = ys
        e_dry = _rising_edges(t, v_wp, 1.65, 0.0, 170e-6)
        e_lt = _rising_edges(t, v_wp, 1.65, 200e-6, 540e-6)
        e_hv = _rising_edges(t, v_wp, 1.65, 570e-6, 900e-6)
        ok = (e_dry == 0) and (e_lt >= 1) and (e_hv > e_lt)
        return ok, f"dry={e_dry}, light={e_lt}, heavy={e_hv}"

    return build_and_run(139, SUITE, "rain_wiper_ctrl", "Rain-Sensor Wiper Controller", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 140: Heated-seat 3-level PWM controller (Low/Med/High)
# ---------------------------------------------------------------------------
def ex140() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=SEAT_PWM */
    adc1_init();

    uint32_t phase = 0U;
    for (;;) {
        uint32_t sel = adc1_read(0U);
        uint32_t duty = (sel < 1241U) ? 2U : ((sel < 2482U) ? 5U : 9U);
        GPIOA_ODR = (phase < duty) ? 1U : 0U;
        phase = (phase + 1U) % 10U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex140: Heated-Seat 3-Level PWM Controller (Low/Med/High)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

Vsel v_sel 0 PWL(0 0.5 300u 0.5 310u 1.65 600u 1.65 610u 2.8 900u 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sel] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Rth v_pwm v_temp 2k
Cth v_temp 0 20n

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sel) v(v_temp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_temp = ys
        t_lo = avg_in(t, v_temp, 180e-6, 290e-6)
        t_md = avg_in(t, v_temp, 480e-6, 590e-6)
        t_hi = avg_in(t, v_temp, 780e-6, 890e-6)
        ok = (t_lo < t_md < t_hi) and (t_lo < 1.2) and (t_hi > 2.2)
        return ok, f"low={t_lo:.2f}V, med={t_md:.2f}V, high={t_hi:.2f}V"

    return build_and_run(140, SUITE, "heated_seat_pwm", "Heated-Seat 3-Level PWM", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 141: Power-mirror dual-direction H-bridge controller
# ---------------------------------------------------------------------------
def ex141() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000044UL; /* PA0=LEFT, PA1=RIGHT */
    GPIOB_CRL = 0x00000022UL; /* PB0=FWD, PB1=REV */
    GPIOB_ODR = 0U;

    for (;;) {
        uint32_t l = GPIOA_IDR & 1U;
        uint32_t r = (GPIOA_IDR >> 1) & 1U;
        /* Mutual exclusion / shoot-through interlock */
        if (l && !r) GPIOB_ODR = 1U;
        else if (r && !l) GPIOB_ODR = 2U;
        else GPIOB_ODR = 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex141: Power-Mirror Dual-Direction H-Bridge Controller
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)

Vleft  v_l 0 PWL(0 3.3 200u 3.3 201u 0 400u 0 401u 3.3 600u 3.3)
Vright v_r 0 PWL(0 0 200u 0 201u 3.3 600u 3.3)
a_in [v_l v_r] [d_l d_r] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_l d_r] [d_fwd d_rev] null mcu

a_out [d_fwd d_rev] [v_fwd v_rev] d2a
Rfwd v_fwd 0 100k
Rrev v_rev 0 100k

V12 v_bus 0 DC 12
S_hl v_bus v_mp v_fwd 0 sw1
S_ll v_mp 0 v_rev 0 sw1
S_hr v_bus v_mn v_rev 0 sw1
S_lr v_mn 0 v_fwd 0 sw1
Rmot v_mp v_mn 20

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mp) v(v_mn) v(v_fwd) v(v_rev)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mp, v_mn, v_fwd, v_rev = ys
        dm_fwd = val_at(t, v_mp, 100e-6) - val_at(t, v_mn, 100e-6)
        dm_rev = val_at(t, v_mp, 300e-6) - val_at(t, v_mn, 300e-6)
        both_off = (val_at(t, v_fwd, 520e-6) < 0.2) and (val_at(t, v_rev, 520e-6) < 0.2)
        ok = (dm_fwd > 8.0) and (dm_rev < -8.0) and both_off
        return ok, f"fwd={dm_fwd:.1f}V, rev={dm_rev:.1f}V, interlock_off={both_off}"

    return build_and_run(141, SUITE, "power_mirror_hbridge", "Power-Mirror H-Bridge", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 142: Keyless-entry door-lock actuator pulse driver (lock/unlock)
# ---------------------------------------------------------------------------
def ex142() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000044UL; /* PA0=LOCK_REQ, PA1=UNLOCK_REQ */
    GPIOB_CRL = 0x00000022UL; /* PB0=LOCK_PULSE, PB1=UNLOCK_PULSE */
    GPIOB_ODR = 0U;

    uint32_t pl = 0U, pu = 0U;
    for (;;) {
        uint32_t lr = GPIOA_IDR & 1U;
        uint32_t ur = (GPIOA_IDR >> 1) & 1U;
        if (lr && !pl) {
            GPIOB_ODR = 1U;
            delay_loops(30U);
            GPIOB_ODR = 0U;
        }
        if (ur && !pu) {
            GPIOB_ODR = 2U;
            delay_loops(30U);
            GPIOB_ODR = 0U;
        }
        pl = lr;
        pu = ur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex142: Keyless-Entry Door-Lock Actuator Pulse Driver
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vlr v_lr 0 PWL(0 0 50u 0 51u 3.3 250u 3.3 251u 0 600u 0)
Vur v_ur 0 PWL(0 0 320u 0 321u 3.3 520u 3.3 521u 0 600u 0)
a_in [v_lr v_ur] [d_lr d_ur] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_lr d_ur] [d_lk d_ul] null mcu

a_out [d_lk d_ul] [v_lk v_ul] d2a
Rlk v_lk 0 100k
Rul v_ul 0 100k

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lr) v(v_ur) v(v_lk) v(v_ul)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_lk, v_ul = ys
        lk_e = _rising_edges(t, v_lk, 1.65, 0.0, 300e-6)
        ul_e = _rising_edges(t, v_ul, 1.65, 300e-6, 600e-6)
        lk_end = val_at(t, v_lk, 280e-6)
        ul_end = val_at(t, v_ul, 580e-6)
        ok = (lk_e == 1) and (ul_e == 1) and (lk_end < 0.2) and (ul_end < 0.2)
        return ok, f"lk_edges={lk_e}/end={lk_end:.1f}V, ul_edges={ul_e}/end={ul_end:.1f}V"

    return build_and_run(142, SUITE, "door_lock_pulse", "Keyless Door-Lock Pulse Driver", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 143: Alternator field excitation voltage regulator (14.2V target)
# ---------------------------------------------------------------------------
def ex143() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=FIELD_DRV */
    adc1_init();

    for (;;) {
        uint32_t v = adc1_read(0U);
        /* Divider 1/6: 14.2V -> 2.367V -> 2937 counts */
        GPIOA_ODR = (v < 2937U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex143: Alternator Field Excitation Voltage Regulator (14.2V Target)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_fld] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_fld] [v_fld] d2a
Rfld v_fld 0 100k

* Bus ramps 12.6V (low) -> 14.0V (just below) -> 15.0V (high)
Vbat v_bat 0 PWL(0 12.6 250u 12.6 270u 14.0 420u 14.0 440u 15.0 650u 15.0)
R1 v_bat v_div 50k
R2 v_div 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_div] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_fld)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_fld = ys
        f_lo = val_at(t, v_fld, 150e-6)
        f_mid = val_at(t, v_fld, 350e-6)
        f_hi = val_at(t, v_fld, 580e-6)
        ok = (f_lo > 3.0) and (f_mid > 3.0) and (f_hi < 0.2)
        return ok, f"12.6V={f_lo:.1f}V, 14.0V={f_mid:.1f}V, 15.0V={f_hi:.1f}V"

    return build_and_run(143, SUITE, "alt_field_reg", "Alternator Field Regulator", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 144: Glow-plug preheat timed relay controller (temp-dependent)
# ---------------------------------------------------------------------------
def ex144() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=GLOW_RLY */
    adc1_init();

    uint32_t temp = adc1_read(0U);
    /* Cold (<1.2V / 1489): long preheat; Warm: short preheat */
    uint32_t dur = (temp < 1489U) ? 80U : 25U;
    GPIOA_ODR = 1U;
    delay_loops(dur);
    GPIOA_ODR = 0U;
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex144: Glow-Plug Preheat Timed Relay Controller (Cold Start)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_gp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
a_out [d_gp] [v_gp] d2a
Rgp_pd v_gp 0 100k

* Cold engine coolant sensor (0.6V)
Vtemp v_temp 0 DC 0.6
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

V12 v_bat 0 DC 12
S_rly v_bat v_plug v_gp 0 sw1
Rplug v_plug 0 1.2

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_gp) v(v_plug)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_plug = ys
        hi_t = t[v_plug > 8.0]
        on_time = float(hi_t[-1] - hi_t[0]) if len(hi_t) > 1 else 0.0
        v_end = val_at(t, v_plug, 580e-6)
        ok = (on_time > 80e-6) and (v_end < 0.5)
        return ok, f"on_time={on_time*1e6:.0f}us, v_end={v_end:.2f}V"

    return build_and_run(144, SUITE, "glow_plug_relay", "Glow-Plug Timed Relay", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 145: Exhaust EGT high-temp derating controller
# ---------------------------------------------------------------------------
def ex145() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=DERATE_EN */
    adc1_init();
    dac_init_dual();

    uint32_t last_dac = 0xFFFFFFFFUL;
    for (;;) {
        uint32_t egt = adc1_read(0U);
        uint32_t derate = (egt > 2482U) ? 1U : 0U; /* >2.0V */
        GPIOA_ODR = derate;
        uint32_t trq = derate ? 1861U : 3723U; /* 1.5V derated vs 3.0V full */
        if (trq != last_dac) {
            DAC_DHR12R1 = trq;
            last_dac = trq;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex145: Exhaust EGT High-Temp Derating Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_der] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_der] [v_der] d2a
Rder v_der 0 100k

Vegt v_egt 0 PWL(0 0.8 250u 0.8 270u 2.5 550u 2.5 570u 1.2 700u 1.2)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_egt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_trq jit_dac0
Rtrq v_trq 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_egt) v(v_der) v(v_trq)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_der, v_trq = ys
        d_norm, t_norm = val_at(t, v_der, 150e-6), val_at(t, v_trq, 150e-6)
        d_hot, t_hot = val_at(t, v_der, 450e-6), val_at(t, v_trq, 450e-6)
        ok = (d_norm < 0.2) and (t_norm > 2.7) and (d_hot > 3.0) and (1.2 < t_hot < 1.8)
        return ok, f"norm={d_norm:.1f}/{t_norm:.2f}V, hot={d_hot:.1f}/{t_hot:.2f}V"

    return build_and_run(145, SUITE, "egt_derate", "Exhaust EGT Derating Controller", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 146: Steering-angle dual-sine/cosine sensor monitor (vioarm_adc0..1)
# ---------------------------------------------------------------------------
def ex146() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=VALID, PA1=QUAD */
    adc1_init();

    for (;;) {
        int32_t s = (int32_t)adc1_read(0U) - 2048;
        int32_t c = (int32_t)adc1_read(1U) - 2048;
        int32_t r2 = s * s + c * c;
        /* Nominal amplitude ~1.0V -> 1241 counts -> r2 ~ 1.54e6; accept 0.7e6..2.8e6 */
        uint32_t valid = (r2 > 700000 && r2 < 2800000) ? 1U : 0U;
        uint32_t quad = (s >= 0) ? 1U : 0U;
        GPIOA_ODR = (quad << 1) | valid;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex146: Steering-Angle Dual Sine/Cosine Sensor Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_val d_quad] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_val d_quad] [v_val v_quad] d2a
Rval v_val 0 100k
Rq v_quad 0 100k

* Valid quadrature for 0..450us, then sin drops to 1.65 (fault) while cos=1.65
Vsin_s v_sin_s 0 SIN(1.65 1.0 2.5k 0 0 0)
Vcos_s v_cos_s 0 SIN(1.65 1.0 2.5k 0 0 90)
Bsin v_sin 0 V=(time < 450u ? V(v_sin_s) : 1.65)
Bcos v_cos 0 V=(time < 450u ? V(v_cos_s) : 1.65)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_sin] v_m0 jit_adc0
a_adc1 [v_cos] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sin) v(v_cos) v(v_val) v(v_quad)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_val, v_quad = ys
        ok_run = avg_in(t, v_val, 80e-6, 400e-6)
        ok_flt = val_at(t, v_val, 580e-6)
        q_ptp = ptp_in(t, v_quad, 20e-6, 440e-6)
        ok = (ok_run > 2.8) and (ok_flt < 0.2) and (q_ptp > 2.5)
        return ok, f"val_run={ok_run:.2f}V, val_flt={ok_flt:.2f}V, quad_ptp={q_ptp:.1f}V"

    return build_and_run(146, SUITE, "steering_sin_cos", "Steering-Angle Sin/Cos Monitor", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 147: Tire-pressure (TPMS) low-pressure threshold alarm
# ---------------------------------------------------------------------------
def ex147() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=TPMS_WARN */
    adc1_init();
    uint32_t warn = 0U;

    for (;;) {
        uint32_t p = adc1_read(0U);
        if (p < 2110U) warn = 1U;       /* <1.7V low */
        else if (p > 2358U) warn = 0U;  /* >1.9V restored */
        GPIOA_ODR = warn;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex147: Tire-Pressure (TPMS) Low-Pressure Threshold Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_warn] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_warn] [v_warn] d2a
Rw v_warn 0 100k

Vp v_p 0 PWL(0 2.4 180u 2.4 200u 1.3 400u 1.3 420u 1.8 520u 1.8 540u 2.3 700u 2.3)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_p) v(v_warn)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_w = ys
        w_ok = val_at(t, v_w, 120e-6)
        w_low = val_at(t, v_w, 320e-6)
        w_hyst = val_at(t, v_w, 480e-6)
        w_rest = val_at(t, v_w, 650e-6)
        ok = (w_ok < 0.2) and (w_low > 3.0) and (w_hyst > 3.0) and (w_rest < 0.2)
        return ok, f"ok={w_ok:.1f}V, low={w_low:.1f}V, hyst={w_hyst:.1f}V, rest={w_rest:.1f}V"

    return build_and_run(147, SUITE, "tpms_low_alarm", "TPMS Low-Pressure Alarm", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 148: Cabin HVAC blend-door potentiometer position servo
# ---------------------------------------------------------------------------
def ex148() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOB_CRL = 0x00000022UL; /* PB0=OPEN, PB1=CLOSE */
    adc1_init();

    for (;;) {
        int32_t sp = (int32_t)adc1_read(0U);
        int32_t fb = (int32_t)adc1_read(1U);
        int32_t err = sp - fb;
        if (err > 120) GPIOB_ODR = 1U;
        else if (err < -120) GPIOB_ODR = 2U;
        else GPIOB_ODR = 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex148: Cabin HVAC Blend-Door Potentiometer Position Servo
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_op d_cl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_op d_cl] [v_op v_cl] d2a
Rop v_op 0 100k
Rcl v_cl 0 100k

* Setpoint steps 0.8V -> 2.4V -> 1.0V
Vsp v_sp 0 PWL(0 2.4 500u 2.4 510u 1.0 950u 1.0)
* Door feedback integrates drive commands (open raises v_fb, close lowers v_fb)
Cpos v_fb 0 50n IC=0.8
Bdrv v_fb 0 I=(V(v_op) > 1.5 ? -250u : (V(v_cl) > 1.5 ? 250u : 0))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_sp] v_m0 jit_adc0
a_adc1 [v_fb] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 950u 0 2u UIC
.control
set wr_vecnames
run
wrdata {wave} v(v_sp) v(v_fb) v(v_op) v(v_cl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_fb, _, _ = ys
        fb_hi = val_at(t, v_fb, 460e-6)
        fb_lo = val_at(t, v_fb, 920e-6)
        ok = (2.1 < fb_hi < 2.7) and (0.7 < fb_lo < 1.3)
        return ok, f"fb_hi={fb_hi:.2f}V (target 2.4V), fb_lo={fb_lo:.2f}V (target 1.0V)"

    return build_and_run(148, SUITE, "hvac_blend_servo", "HVAC Blend-Door Position Servo", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 149: Trailer brake-controller proportional PWM driver
# ---------------------------------------------------------------------------
def ex149() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=BRK_PWM */
    adc1_init();

    uint32_t phase = 0U;
    for (;;) {
        uint32_t decel = adc1_read(0U);
        uint32_t duty = (decel * 10U) >> 12;
        if (duty > 10U) duty = 10U;
        GPIOA_ODR = (phase < duty) ? 1U : 0U;
        phase = (phase + 1U) % 10U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex149: Trailer Brake-Controller Proportional PWM Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

Vdec v_dec 0 PWL(0 0.5 300u 0.5 310u 1.8 600u 1.8 610u 3.0 900u 3.0)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_dec] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Rflt v_pwm v_avg 2k
Cflt v_avg 0 20n

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dec) v(v_avg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_avg = ys
        a1 = avg_in(t, v_avg, 180e-6, 290e-6)
        a2 = avg_in(t, v_avg, 480e-6, 590e-6)
        a3 = avg_in(t, v_avg, 780e-6, 890e-6)
        ok = (a1 < a2 < a3) and (a1 < 1.0) and (a3 > 2.2)
        return ok, f"light={a1:.2f}V, med={a2:.2f}V, hard={a3:.2f}V"

    return build_and_run(149, SUITE, "trailer_brake_pwm", "Trailer Brake Proportional PWM", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 150: Automotive wake-on-CAN activity rail enabler
# ---------------------------------------------------------------------------
def ex150() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000004UL; /* PA0=CAN_RX */
    GPIOB_CRL = 0x00000002UL; /* PB0=RAIL_EN */
    GPIOB_ODR = 0U;

    uint32_t dom_edges = 0U;
    uint32_t prev = 1U;
    for (;;) {
        uint32_t rx = GPIOA_IDR & 1U;
        if (!rx && prev) {
            dom_edges++;
            if (dom_edges >= 2U) {
                GPIOB_ODR = 1U; /* latch ECU power rail ON */
            }
        }
        prev = rx;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex150: Automotive Wake-on-CAN Activity Rail Enabler
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)

* Recessive high (3.3V) until 200us, then dominant-low CAN wake pulses
Vcan v_can 0 PWL(0 3.3 200u 3.3 205u 0 225u 0 230u 3.3 260u 3.3 265u 0 285u 0 290u 3.3 600u 3.3)
a_in [v_can] [d_can] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_can] [d_en] null mcu

a_out [d_en] [v_en] d2a
Ren v_en 0 100k

* Switched 5V ECU rail
V5 v_sup 0 DC 5.0
S_rail v_sup v_rail v_en 0 sw1
Rrail v_rail 0 100
Crail v_rail 0 10n

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_can) v(v_en) v(v_rail)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_en, v_rail = ys
        r_pre = val_at(t, v_rail, 150e-6)
        e_post = val_at(t, v_en, 500e-6)
        r_post = val_at(t, v_rail, 500e-6)
        ok = (r_pre < 0.2) and (e_post > 3.0) and (r_post > 4.5)
        return ok, f"rail_pre={r_pre:.2f}V, en_post={e_post:.2f}V, rail_post={r_post:.2f}V"

    return build_and_run(150, SUITE, "wake_on_can_rail", "Wake-on-CAN Rail Enabler", c_code, netlist, 3, verify)


ALL_RUNNERS = [
    ex126, ex127, ex128, ex129, ex130,
    ex131, ex132, ex133, ex134, ex135,
    ex136, ex137, ex138, ex139, ex140,
    ex141, ex142, ex143, ex144, ex145,
    ex146, ex147, ex148, ex149, ex150,
]


if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
