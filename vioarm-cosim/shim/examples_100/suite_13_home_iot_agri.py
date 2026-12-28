#!/usr/bin/env python3
"""Suite 13 (Examples 251-275): Smart Home, IoT, Appliances & Precision Agriculture.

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

SUITE = "suite_13_home_iot_agri"


def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


def _first_high(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0) -> float:
    mask = (t >= t0) & (y >= thresh)
    if not np.any(mask):
        return float("inf")
    return float(t[mask][0])


# ---------------------------------------------------------------------------
# 251: Smart thermostat Heat/Off/Cool 2-stage deadband controller
# ---------------------------------------------------------------------------
def ex251() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0=HEAT, PA1=COOL */
    adc1_init();

    uint32_t heat = 0U, cool = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        /* Heat: ON < 1.35V (1675), OFF > 1.55V (1923) */
        if (v < 1675U) heat = 1U;
        else if (v > 1923U) heat = 0U;
        /* Cool: ON > 2.00V (2482), OFF < 1.80V (2234) */
        if (v > 2482U) cool = 1U;
        else if (v < 2234U) cool = 0U;

        if (heat) cool = 0U;
        GPIOA_ODR = (heat ? 1UL : 0UL) | (cool ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex251: Smart Thermostat Heat/Off/Cool 2-Stage Deadband
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_heat d_cool] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_heat d_cool] [v_heat v_cool] d2a
Rh_pd v_heat 0 100k
Rc_pd v_cool 0 100k

* Ambient temperature sensor: cold -> deadband -> hot -> deadband
Vtemp v_temp 0 PWL(0 0.8  200u 0.8  240u 1.65  400u 1.65  440u 2.5  650u 2.5  690u 1.65  850u 1.65)

.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vsup v_sup 0 DC 12
Sh v_sup v_hl v_heat 0 sw1
Rh_load v_hl 0 24
Sc v_sup v_cl v_cool 0 sw1
Rc_load v_cl 0 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_heat) v(v_cool) v(v_hl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vh, vc, vhl = ys
        h_cold, c_cold = val_at(t, vh, 120e-6), val_at(t, vc, 120e-6)
        h_mid, c_mid = val_at(t, vh, 330e-6), val_at(t, vc, 330e-6)
        h_hot, c_hot = val_at(t, vh, 560e-6), val_at(t, vc, 560e-6)
        hl_cold = val_at(t, vhl, 120e-6)
        ok = (h_cold > 3.0 and c_cold < 0.2 and hl_cold > 11.0
              and h_mid < 0.2 and c_mid < 0.2
              and h_hot < 0.2 and c_hot > 3.0)
        return ok, f"Cold=H:{h_cold:.1f}V/C:{c_cold:.1f}V, Mid={h_mid:.1f}/{c_mid:.1f}V, Hot={h_hot:.1f}/{c_hot:.1f}V"

    return build_and_run(251, SUITE, "smart_thermostat", "Smart Thermostat Heat/Off/Cool Deadband", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 252: Greenhouse humidity & misting relay controller
# ---------------------------------------------------------------------------
def ex252() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=MIST, PA1=VENT */
    adc1_init();

    uint32_t mist = 0U, vent = 0U;
    for (;;) {
        uint32_t rh = adc1_read(0U);
        if (rh < 1490U) mist = 1U;       /* < 1.2V dry -> mist ON */
        else if (rh > 2110U) mist = 0U;  /* > 1.7V -> mist OFF */

        if (rh > 2730U) vent = 1U;       /* > 2.2V humid -> vent ON */
        else if (rh < 2358U) vent = 0U;  /* < 1.9V -> vent OFF */

        GPIOA_ODR = (mist ? 1UL : 0UL) | (vent ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex252: Greenhouse Humidity & Misting Relay Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_mist d_vent] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_mist d_vent] [v_mist v_vent] d2a
Rm_pd v_mist 0 100k
Rv_pd v_vent 0 100k

Vrh v_rh 0 PWL(0 0.8  200u 0.8  240u 1.85  420u 1.85  460u 2.6  680u 2.6  720u 0.8  900u 0.8)

.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vsup v_sup 0 DC 12
Sm v_sup v_ml v_mist 0 sw1
Rm_load v_ml 0 20
Sv v_sup v_vl v_vent 0 sw1
Rv_load v_vl 0 20

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rh] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rh) v(v_mist) v(v_vent)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vm, vv = ys
        ok = (val_at(t, vm, 120e-6) > 3.0 and val_at(t, vv, 120e-6) < 0.2
              and val_at(t, vm, 340e-6) < 0.2 and val_at(t, vv, 340e-6) < 0.2
              and val_at(t, vm, 580e-6) < 0.2 and val_at(t, vv, 580e-6) > 3.0
              and val_at(t, vm, 840e-6) > 3.0)
        return ok, f"Dry=M:{val_at(t,vm,120e-6):.1f}V, Mid=M:{val_at(t,vm,340e-6):.1f}/V:{val_at(t,vv,340e-6):.1f}V, Humid=V:{val_at(t,vv,580e-6):.1f}V"

    return build_and_run(252, SUITE, "greenhouse_mist", "Greenhouse Humidity & Misting Relay", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 253: Hydroponic EC/nutrient dosing pump sequencer
# ---------------------------------------------------------------------------
def ex253() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=PUMP_A, PA1=PUMP_B */
    adc1_init();

    uint32_t state = 0U, ticks = 0U;
    for (;;) {
        uint32_t ec = adc1_read(0U);
        if (state == 0U) {
            if (ec < 1490U) { /* < 1.2V low EC -> start dosing A */
                state = 1U;
                ticks = 0U;
            }
        } else if (state == 1U) {
            ticks++;
            if (ticks >= 10U) {
                state = 2U;
                ticks = 0U;
            }
        } else if (state == 2U) {
            ticks++;
            if (ticks >= 10U) {
                state = 3U;
            }
        } else {
            if (ec > 1985U) state = 0U; /* > 1.6V recovered */
        }

        if (state == 1U) GPIOA_ODR = 1UL;
        else if (state == 2U) GPIOA_ODR = 2UL;
        else GPIOA_ODR = 0UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex253: Hydroponic EC/Nutrient Dosing Pump Sequencer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pa d_pb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pa d_pb] [v_pa v_pb] d2a
Ra_pd v_pa 0 100k
Rb_pd v_pb 0 100k

Vec v_ec 0 PWL(0 1.9  80u 1.9  100u 0.7  550u 0.7  600u 2.0  800u 2.0)

.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vsup v_sup 0 DC 12
Sa v_sup v_la v_pa 0 sw1
Ra_l v_la 0 12
Sb v_sup v_lb v_pb 0 sw1
Rb_l v_lb 0 12

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ec] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ec) v(v_pa) v(v_pb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vpa, vpb = ys
        ta = _first_high(t, vpa, 1.65, 50e-6)
        tb = _first_high(t, vpb, 1.65, 50e-6)
        end_a = val_at(t, vpa, 760e-6)
        end_b = val_at(t, vpb, 760e-6)
        ok = (ta < tb < 700e-6) and (end_a < 0.2) and (end_b < 0.2)
        return ok, f"tA={ta*1e6:.0f}us, tB={tb*1e6:.0f}us, end={end_a:.1f}/{end_b:.1f}V"

    return build_and_run(253, SUITE, "hydroponic_dosing", "Hydroponic EC Dosing Sequencer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 254: Solar garden light dusk-to-dawn + battery-low cutoff (vioarm_adc0..1)
# ---------------------------------------------------------------------------
def ex254() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=LED_EN, PA1=LOW_BATT */
    adc1_init();

    uint32_t low_batt = 0U;
    for (;;) {
        uint32_t lux = adc1_read(0U);
        uint32_t bat = adc1_read(1U);

        if (bat < 1613U) low_batt = 1U;      /* < 1.3V cutoff */
        else if (bat > 1985U) low_batt = 0U; /* > 1.6V recovered */

        uint32_t dark = (lux < 993U) ? 1U : 0U; /* < 0.8V dusk */
        uint32_t led = (dark && !low_batt) ? 1U : 0U;
        GPIOA_ODR = led | (low_batt ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex254: Solar Garden Light Dusk-to-Dawn + Battery-Low Cutoff
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_led d_lowb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_led d_lowb] [v_led v_lowb] d2a
R0 v_led 0 100k
R1 v_lowb 0 100k

* Day(2.5V) -> Dusk(0.3V) -> Dawn(2.5V)
Vlux v_lux 0 PWL(0 2.5  180u 2.5  200u 0.3  700u 0.3  720u 2.5  900u 2.5)
* Battery healthy(2.4V) -> low(1.0V) -> recovered(2.2V)
Vbat v_bat 0 PWL(0 2.4  420u 2.4  450u 1.0  600u 1.0  630u 2.2  900u 2.2)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_lux] v_m0 jit_adc0
a_adc1 [v_bat] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lux) v(v_bat) v(v_led) v(v_lowb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vled, vlb = ys
        led_day = val_at(t, vled, 100e-6)
        led_dusk = val_at(t, vled, 320e-6)
        led_low = val_at(t, vled, 530e-6)
        lb_low = val_at(t, vlb, 530e-6)
        led_dawn = val_at(t, vled, 820e-6)
        ok = (led_day < 0.2 and led_dusk > 3.0 and led_low < 0.2 and lb_low > 3.0 and led_dawn < 0.2)
        return ok, f"Day={led_day:.1f}V, Dusk={led_dusk:.1f}V, LowBat={led_low:.1f}V/Warn={lb_low:.1f}V, Dawn={led_dawn:.1f}V"

    return build_and_run(254, SUITE, "solar_garden_light", "Solar Light Dusk-to-Dawn + Low-Batt", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 255: Smart kettle boil-detect & keep-warm PWM controller
# ---------------------------------------------------------------------------
def ex255() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=HEATER_PWM, PA1=BOIL_LED */
    adc1_init();

    uint32_t boiled = 0U, pwm_cnt = 0U;
    for (;;) {
        uint32_t temp = adc1_read(0U);
        if (temp > 3040U) { /* > 2.45V boil detect */
            boiled = 1U;
        }
        uint32_t htr = 0U;
        if (!boiled) {
            htr = 1U;
        } else {
            /* Keep-warm low duty (~25%) */
            pwm_cnt = (pwm_cnt + 1U) & 3U;
            htr = (pwm_cnt == 0U) ? 1U : 0U;
        }
        GPIOA_ODR = htr | (boiled ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex255: Smart Kettle Boil-Detect & Keep-Warm PWM
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_htr d_boil] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_htr d_boil] [v_htr v_boil] d2a
R0 v_htr 0 100k
R1 v_boil 0 100k

* Temp sensor rising past boil threshold (2.45V) at ~300us
Vt v_temp 0 PWL(0 1.0  260u 2.2  340u 2.7  500u 2.6  800u 2.0)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_htr) v(v_boil)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vh, vb = ys
        htr_early = avg_in(t, vh, 40e-6, 200e-6)
        boil_early = val_at(t, vb, 150e-6)
        htr_warm = avg_in(t, vh, 450e-6, 780e-6)
        boil_late = val_at(t, vb, 600e-6)
        ok = (htr_early > 3.0 and boil_early < 0.2 and boil_late > 3.0 and 0.2 < htr_warm < 2.0)
        return ok, f"HeatAvg={htr_early:.2f}V, Boil={boil_late:.1f}V, KeepWarmAvg={htr_warm:.2f}V"

    return build_and_run(255, SUITE, "smart_kettle", "Smart Kettle Boil-Detect & Keep-Warm", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 256: Coffee-maker PI brew-temperature controller (DAC + ADC closed-loop)
# ---------------------------------------------------------------------------
def ex256() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=READY_LED */
    dac_init_dual();
    adc1_init();

    const int32_t sp = 2482; /* ~2.0V brew target */
    int32_t integ = 0;
    uint32_t last_dac = 0xFFFFU;
    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = sp - fb;
        integ += err / 8;
        if (integ > 4095) integ = 4095;
        if (integ < 0) integ = 0;
        int32_t u = (err * 2) + integ;
        if (u > 4095) u = 4095;
        if (u < 0) u = 0;
        uint32_t dac_val = (uint32_t)u;
        if (dac_val != last_dac) {
            DAC_DHR12R1 = dac_val;
            last_dac = dac_val;
        }
        int32_t aerr = (err < 0) ? -err : err;
        GPIOA_ODR = (aerr < 250) ? 1UL : 0UL;
        delay_loops(4U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex256: Coffee-Maker PI Brew-Temperature Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_rdy] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_rdy] [v_rdy] d2a
Rrdy v_rdy 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_htr jit_dac0

* First-order thermal RC plant (tau ~ 100us)
Rth v_htr v_brew 1k
Cth v_brew 0 100n
Rloss v_brew 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_brew] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_htr) v(v_brew) v(v_rdy)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vbrew, vrdy = ys
        b_start = val_at(t, vbrew, 20e-6)
        b_end = avg_in(t, vbrew, 0.9e-3, 1.18e-3)
        rdy_end = val_at(t, vrdy, 1.1e-3)
        ok = (b_start < 0.8 and 1.6 < b_end < 2.4 and rdy_end > 3.0)
        return ok, f"Start={b_start:.2f}V, BrewSS={b_end:.2f}V (target 2.0V), Ready={rdy_end:.1f}V"

    return build_and_run(256, SUITE, "coffee_pi_temp", "Coffee-Maker PI Brew-Temp Controller", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 257: Induction-cooktop pan-presence & power-level monitor
# ---------------------------------------------------------------------------
def ex257() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=COIL_EN, PA1=HIGH_PWR */
    adc1_init();

    for (;;) {
        uint32_t i = adc1_read(0U);
        uint32_t out = 0U;
        if (i > 1117U) { /* > 0.9V pan detected */
            out |= 1UL;
            if (i > 2730U) out |= 2UL; /* > 2.2V high power */
        }
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex257: Induction-Cooktop Pan-Presence & Power-Level Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_hi] [v_en v_hi] d2a
R0 v_en 0 100k
R1 v_hi 0 100k

* No pan -> medium pan -> high power -> pan removed
Visense v_is 0 PWL(0 0.3  150u 0.3  170u 1.6  380u 1.6  400u 2.7  600u 2.7  620u 0.2  800u 0.2)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_en) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, ven, vhi = ys
        ok = (val_at(t, ven, 80e-6) < 0.2
              and val_at(t, ven, 280e-6) > 3.0 and val_at(t, vhi, 280e-6) < 0.2
              and val_at(t, ven, 500e-6) > 3.0 and val_at(t, vhi, 500e-6) > 3.0
              and val_at(t, ven, 720e-6) < 0.2)
        return ok, f"NoPan={val_at(t,ven,80e-6):.1f}V, Med={val_at(t,ven,280e-6):.1f}/{val_at(t,vhi,280e-6):.1f}V, Hi={val_at(t,vhi,500e-6):.1f}V, Rem={val_at(t,ven,720e-6):.1f}V"

    return build_and_run(257, SUITE, "induction_pan", "Induction Pan-Presence & Power Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 258: Washing-machine fill/agitate/drain cycle sequencer
# ---------------------------------------------------------------------------
def ex258() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    GPIOA_CRL = 0x00000004UL; /* PA0=START input */
    GPIOB_CRL = 0x00000222UL; /* PB0=FILL, PB1=AGITATE, PB2=DRAIN */

    while ((GPIOA_IDR & 1UL) == 0U) {
        __asm__ volatile("nop");
    }
    GPIOB_ODR = (1UL << 0); /* Fill */
    delay_loops(28U);
    GPIOB_ODR = (1UL << 1); /* Agitate */
    delay_loops(28U);
    GPIOB_ODR = (1UL << 2); /* Drain */
    delay_loops(28U);
    GPIOB_ODR = 0U;         /* Done */
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex258: Washing-Machine Fill/Agitate/Drain Cycle Sequencer
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vstart v_start 0 PWL(0 0  49u 0  50u 3.3  120u 3.3  121u 0  900u 0)
a_in [v_start] [d_start] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PB2"] delay=1n)
a_mcu [d_start] [d_fill d_agit d_drain] null mcu
a_out [d_fill d_agit d_drain] [v_fill v_agit v_drain] d2a
R0 v_fill 0 100k
R1 v_agit 0 100k
R2 v_drain 0 100k

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_fill) v(v_agit) v(v_drain)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vf, va, vd = ys
        tf = _first_high(t, vf, 1.65)
        ta = _first_high(t, va, 1.65)
        td = _first_high(t, vd, 1.65)
        ok = (tf < ta < td < 850e-6)
        return ok, f"tFill={tf*1e6:.0f}us, tAgit={ta*1e6:.0f}us, tDrain={td*1e6:.0f}us"

    return build_and_run(258, SUITE, "washing_machine", "Washing-Machine Cycle Sequencer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 259: Fridge compressor anti-short-cycle lockout timer
# ---------------------------------------------------------------------------
def ex259() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=COMP, PA1=LOCKOUT */
    adc1_init();

    uint32_t comp = 0U, lockout = 0U;
    for (;;) {
        uint32_t temp = adc1_read(0U);
        if (lockout > 0U) {
            lockout--;
            comp = 0U;
        } else if (comp) {
            if (temp < 1490U) { /* < 1.2V satisfied -> turn off + lockout */
                comp = 0U;
                lockout = 55U;
            }
        } else {
            if (temp > 2234U) { /* > 1.8V warm -> turn on */
                comp = 1U;
            }
        }
        GPIOA_ODR = (comp ? 1UL : 0UL) | ((lockout > 0U) ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex259: Fridge Compressor Anti-Short-Cycle Lockout Timer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_comp d_lock] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_comp d_lock] [v_comp v_lock] d2a
R0 v_comp 0 100k
R1 v_lock 0 100k

* Warm(2.3V) -> Cold(0.9V) -> Immediate warm spike(2.4V) while locked out
Vtemp v_temp 0 PWL(0 2.3  200u 2.3  220u 0.9  300u 0.9  320u 2.4  1.0m 2.4)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_comp) v(v_lock)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vl = ys
        c_init = val_at(t, vc, 120e-6)
        # During lockout (right after 220u), lock should be high and comp low
        l_peak = float(np.max(vl[(t >= 220e-6) & (t <= 600e-6)]))
        c_locked = val_at(t, vc, 350e-6)
        c_after = val_at(t, vc, 950e-6)
        ok = (c_init > 3.0 and l_peak > 3.0 and c_locked < 0.2 and c_after > 3.0)
        return ok, f"Init={c_init:.1f}V, LockPeak={l_peak:.1f}V, At350u={c_locked:.1f}V, Restart={c_after:.1f}V"

    return build_and_run(259, SUITE, "fridge_lockout", "Fridge Anti-Short-Cycle Lockout", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 260: Microwave door-interlock safety cutoff (PA0/PA1 dual switch)
# ---------------------------------------------------------------------------
def ex260() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000044UL; /* PA0=SW1, PA1=SW2 */
    GPIOB_CRL = 0x00000022UL; /* PB0=MAGNETRON, PB1=FAULT */

    for (;;) {
        uint32_t s = GPIOA_IDR & 3UL;
        if (s == 3UL) {
            GPIOB_ODR = 1UL; /* Both closed -> run */
        } else if (s == 0UL) {
            GPIOB_ODR = 0UL; /* Both open -> safe off */
        } else {
            GPIOB_ODR = 2UL; /* Mismatch -> fault & cutoff */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex260: Microwave Door-Interlock Safety Cutoff (Dual Switch)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vsw1 v_sw1 0 PWL(0 3.3  240u 3.3  250u 0  500u 0  510u 3.3  700u 3.3)
Vsw2 v_sw2 0 PWL(0 3.3  380u 3.3  390u 0  500u 0  510u 3.3  700u 3.3)
a_in [v_sw1 v_sw2] [d_sw1 d_sw2] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_sw1 d_sw2] [d_mag d_flt] null mcu
a_out [d_mag d_flt] [v_mag v_flt] d2a
R0 v_mag 0 100k
R1 v_flt 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sw1) v(v_sw2) v(v_mag) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vm, vf = ys
        ok = (val_at(t, vm, 120e-6) > 3.0 and val_at(t, vf, 120e-6) < 0.2
              and val_at(t, vm, 320e-6) < 0.2 and val_at(t, vf, 320e-6) > 3.0
              and val_at(t, vm, 450e-6) < 0.2 and val_at(t, vf, 450e-6) < 0.2
              and val_at(t, vm, 620e-6) > 3.0)
        return ok, f"Closed={val_at(t,vm,120e-6):.1f}V, Mismatch=M:{val_at(t,vm,320e-6):.1f}/F:{val_at(t,vf,320e-6):.1f}V, Open={val_at(t,vm,450e-6):.1f}V"

    return build_and_run(260, SUITE, "microwave_interlock", "Microwave Dual-Switch Interlock", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 261: Garage-door opener obstacle-sensor auto-reverse
# ---------------------------------------------------------------------------
def ex261() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000044UL; /* PA0=CLOSE_CMD, PA1=OBSTACLE */
    GPIOB_CRL = 0x00000022UL; /* PB0=MTR_CLOSE, PB1=MTR_OPEN */

    uint32_t rev_latch = 0U;
    for (;;) {
        uint32_t in = GPIOA_IDR & 3UL;
        uint32_t cmd = in & 1UL;
        uint32_t obs = (in >> 1) & 1UL;
        if (obs) rev_latch = 1U;
        if (!cmd && !obs) rev_latch = 0U;

        if (rev_latch) GPIOB_ODR = 2UL;      /* Auto-reverse open */
        else if (cmd)  GPIOB_ODR = 1UL;      /* Close */
        else           GPIOB_ODR = 0UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex261: Garage-Door Opener Obstacle-Sensor Auto-Reverse
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vcmd v_cmd 0 PWL(0 0  49u 0  50u 3.3  700u 3.3)
Vobs v_obs 0 PWL(0 0  299u 0  300u 3.3  400u 3.3  401u 0  700u 0)
a_in [v_cmd v_obs] [d_cmd d_obs] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_cmd d_obs] [d_cls d_opn] null mcu
a_out [d_cls d_opn] [v_cls v_opn] d2a
R0 v_cls 0 100k
R1 v_opn 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cmd) v(v_obs) v(v_cls) v(v_opn)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vc, vo = ys
        ok = (val_at(t, vc, 180e-6) > 3.0 and val_at(t, vo, 180e-6) < 0.2
              and val_at(t, vc, 350e-6) < 0.2 and val_at(t, vo, 350e-6) > 3.0
              and val_at(t, vc, 600e-6) < 0.2 and val_at(t, vo, 600e-6) > 3.0)
        return ok, f"Pre={val_at(t,vc,180e-6):.1f}/{val_at(t,vo,180e-6):.1f}V, Hit={val_at(t,vc,350e-6):.1f}/{val_at(t,vo,350e-6):.1f}V, Latch={val_at(t,vo,600e-6):.1f}V"

    return build_and_run(261, SUITE, "garage_autorev", "Garage-Door Obstacle Auto-Reverse", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 262: Smart curtain motor end-stop limit controller
# ---------------------------------------------------------------------------
def ex262() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000444UL; /* PA0=DIR_OPEN, PA1=LIM_OPEN, PA2=LIM_CLOSE */
    GPIOB_CRL = 0x00000022UL; /* PB0=MTR_OPEN, PB1=MTR_CLOSE */

    for (;;) {
        uint32_t in = GPIOA_IDR & 7UL;
        uint32_t req_open = in & 1UL;
        uint32_t lim_open = (in >> 1) & 1UL;
        uint32_t lim_close = (in >> 2) & 1UL;
        if (req_open) {
            GPIOB_ODR = lim_open ? 0UL : 1UL;
        } else {
            GPIOB_ODR = lim_close ? 0UL : 2UL;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex262: Smart Curtain Motor End-Stop Limit Controller
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vdir v_dir 0 PWL(0 3.3  350u 3.3  360u 0  750u 0)
Vlo v_lo 0 PWL(0 0  199u 0  200u 3.3  350u 3.3  360u 0  750u 0)
Vlc v_lc 0 PWL(0 0  549u 0  550u 3.3  750u 3.3)
a_in [v_dir v_lo v_lc] [d_dir d_lo d_lc] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PB0;PB1"] delay=1n)
a_mcu [d_dir d_lo d_lc] [d_mo d_mc] null mcu
a_out [d_mo d_mc] [v_mo v_mc] d2a
R0 v_mo 0 100k
R1 v_mc 0 100k

.tran 2u 750u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mo) v(v_mc)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vmo, vmc = ys
        ok = (val_at(t, vmo, 100e-6) > 3.0 and val_at(t, vmo, 280e-6) < 0.2
              and val_at(t, vmc, 450e-6) > 3.0 and val_at(t, vmc, 650e-6) < 0.2)
        return ok, f"OpenRun={val_at(t,vmo,100e-6):.1f}V/Stop={val_at(t,vmo,280e-6):.1f}V, CloseRun={val_at(t,vmc,450e-6):.1f}V/Stop={val_at(t,vmc,650e-6):.1f}V"

    return build_and_run(262, SUITE, "curtain_limit", "Smart Curtain End-Stop Limit", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 263: Aquarium heater + chiller dual-output thermal band controller
# ---------------------------------------------------------------------------
def ex263() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=HEATER, PA1=CHILLER */
    adc1_init();

    for (;;) {
        uint32_t t = adc1_read(0U);
        if (t < 1675U) GPIOA_ODR = 1UL;      /* < 1.35V heat */
        else if (t > 2420U) GPIOA_ODR = 2UL; /* > 1.95V chill */
        else GPIOA_ODR = 0UL;                /* optimal band */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex263: Aquarium Heater + Chiller Dual-Output Thermal Band
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ht d_ch] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ht d_ch] [v_ht v_ch] d2a
R0 v_ht 0 100k
R1 v_ch 0 100k

Vt v_temp 0 PWL(0 0.9  200u 0.9  240u 1.65  440u 1.65  480u 2.4  700u 2.4)

.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vsup v_sup 0 DC 12
Sh v_sup v_hl v_ht 0 sw1
Rh v_hl 0 24
Sc v_sup v_cl v_ch 0 sw1
Rc v_cl 0 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_ht) v(v_ch)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vh, vc = ys
        ok = (val_at(t, vh, 120e-6) > 3.0 and val_at(t, vc, 120e-6) < 0.2
              and val_at(t, vh, 340e-6) < 0.2 and val_at(t, vc, 340e-6) < 0.2
              and val_at(t, vh, 600e-6) < 0.2 and val_at(t, vc, 600e-6) > 3.0)
        return ok, f"Cold={val_at(t,vh,120e-6):.1f}V, Band={val_at(t,vh,340e-6):.1f}/{val_at(t,vc,340e-6):.1f}V, Warm={val_at(t,vc,600e-6):.1f}V"

    return build_and_run(263, SUITE, "aquarium_thermal", "Aquarium Heater + Chiller Thermal Band", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 264: Pet-feeder timed auger motor + jam-current reverse
# ---------------------------------------------------------------------------
def ex264() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=FWD, PA1=REV, PA2=JAM_LED */
    adc1_init();

    uint32_t jammed = 0U, rev_cnt = 0U;
    for (;;) {
        uint32_t cur = adc1_read(0U);
        if (!jammed && cur > 2482U) { /* > 2.0V jam */
            jammed = 1U;
            rev_cnt = 12U;
        }
        if (jammed) {
            if (rev_cnt > 0U) {
                rev_cnt--;
                GPIOA_ODR = (1UL << 1) | (1UL << 2); /* REV + JAM */
            } else {
                GPIOA_ODR = (1UL << 2); /* Hold stopped with JAM LED */
            }
        } else {
            GPIOA_ODR = (1UL << 0); /* FWD */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex264: Pet-Feeder Timed Auger Motor + Jam-Current Reverse
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_fwd d_rev d_jam] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_fwd d_rev d_jam] [v_fwd v_rev v_jam] d2a
R0 v_fwd 0 100k
R1 v_rev 0 100k
R2 v_jam 0 100k

Vi v_is 0 PWL(0 0.6  200u 0.6  220u 2.6  320u 2.6  340u 0.5  750u 0.5)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 750u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_fwd) v(v_rev) v(v_jam)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vf, vr, vj = ys
        rev_peak = float(np.max(vr[(t >= 200e-6) & (t <= 600e-6)]))
        ok = (val_at(t, vf, 120e-6) > 3.0 and val_at(t, vj, 120e-6) < 0.2
              and rev_peak > 3.0 and val_at(t, vj, 650e-6) > 3.0 and val_at(t, vf, 650e-6) < 0.2)
        return ok, f"FwdInit={val_at(t,vf,120e-6):.1f}V, RevPeak={rev_peak:.1f}V, JamEnd={val_at(t,vj,650e-6):.1f}V"

    return build_and_run(264, SUITE, "pet_feeder_auger", "Pet-Feeder Auger + Jam Reverse", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 265: Water-leak floor-probe conductivity alarm & shutoff valve
# ---------------------------------------------------------------------------
def ex265() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=VALVE_OPEN, PA1=ALARM */
    adc1_init();

    uint32_t tripped = 0U;
    for (;;) {
        uint32_t w = adc1_read(0U);
        if (w > 1861U) tripped = 1U; /* > 1.5V wet leak latches shutoff */
        GPIOA_ODR = tripped ? (1UL << 1) : (1UL << 0);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex265: Water-Leak Floor-Probe Conductivity Alarm & Shutoff Valve
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_vlv d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_vlv d_alm] [v_vlv v_alm] d2a
R0 v_vlv 0 100k
R1 v_alm 0 100k

Vleak v_probe 0 PWL(0 0.2  220u 0.2  240u 2.4  420u 2.4  440u 0.2  700u 0.2)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_probe] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_probe) v(v_vlv) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vv, va = ys
        ok = (val_at(t, vv, 120e-6) > 3.0 and val_at(t, va, 120e-6) < 0.2
              and val_at(t, vv, 340e-6) < 0.2 and val_at(t, va, 340e-6) > 3.0
              and val_at(t, vv, 600e-6) < 0.2 and val_at(t, va, 600e-6) > 3.0)
        return ok, f"Dry=Vlv:{val_at(t,vv,120e-6):.1f}V, Leak=Alm:{val_at(t,va,340e-6):.1f}V, Latched={val_at(t,va,600e-6):.1f}V"

    return build_and_run(265, SUITE, "water_leak_shutoff", "Water-Leak Alarm & Shutoff Valve", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 266: Sump-pump high-water primary + backup alarm controller
# ---------------------------------------------------------------------------
def ex266() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=PRIMARY, PA1=BACKUP_ALM */
    adc1_init();

    uint32_t pump = 0U, alm = 0U;
    for (;;) {
        uint32_t lvl = adc1_read(0U);
        if (lvl > 1861U) pump = 1U;       /* > 1.5V */
        else if (lvl < 1241U) pump = 0U;  /* < 1.0V */

        if (lvl > 2854U) alm = 1U;        /* > 2.3V critical */
        else if (lvl < 2358U) alm = 0U;   /* < 1.9V */

        GPIOA_ODR = (pump ? 1UL : 0UL) | (alm ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex266: Sump-Pump High-Water Primary + Backup Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pump d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pump d_alm] [v_pump v_alm] d2a
R0 v_pump 0 100k
R1 v_alm 0 100k

Vlvl v_lvl 0 PWL(0 0.5  160u 0.5  180u 1.85  380u 1.85  400u 2.7  580u 2.7  600u 0.5  800u 0.5)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lvl] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lvl) v(v_pump) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vp, va = ys
        ok = (val_at(t, vp, 80e-6) < 0.2 and val_at(t, vp, 280e-6) > 3.0 and val_at(t, va, 280e-6) < 0.2
              and val_at(t, vp, 480e-6) > 3.0 and val_at(t, va, 480e-6) > 3.0
              and val_at(t, vp, 720e-6) < 0.2 and val_at(t, va, 720e-6) < 0.2)
        return ok, f"Low={val_at(t,vp,80e-6):.1f}V, High={val_at(t,vp,280e-6):.1f}V, Crit={val_at(t,va,480e-6):.1f}V, Drain={val_at(t,vp,720e-6):.1f}V"

    return build_and_run(266, SUITE, "sump_pump_backup", "Sump-Pump Primary + Backup Alarm", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 267: Air-purifier PM2.5 dust sensor 3-speed fan controller
# ---------------------------------------------------------------------------
def ex267() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=LOW, PA1=MED, PA2=HIGH */
    adc1_init();

    for (;;) {
        uint32_t pm = adc1_read(0U);
        if (pm < 1241U) GPIOA_ODR = 1UL;      /* < 1.0V clean -> LOW */
        else if (pm < 2482U) GPIOA_ODR = 2UL; /* 1.0..2.0V mod -> MED */
        else GPIOA_ODR = 4UL;                 /* > 2.0V poor -> HIGH */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex267: Air-Purifier PM2.5 Dust Sensor 3-Speed Fan Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_l d_m d_h] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_l d_m d_h] [v_l v_m v_h] d2a
R0 v_l 0 100k
R1 v_m 0 100k
R2 v_h 0 100k

Vpm v_pm 0 PWL(0 0.5  200u 0.5  220u 1.5  440u 1.5  460u 2.5  700u 2.5)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pm] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_l) v(v_m) v(v_h)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vl, vm, vh = ys
        ok = (val_at(t, vl, 100e-6) > 3.0 and val_at(t, vm, 100e-6) < 0.2 and val_at(t, vh, 100e-6) < 0.2
              and val_at(t, vm, 340e-6) > 3.0 and val_at(t, vl, 340e-6) < 0.2
              and val_at(t, vh, 580e-6) > 3.0 and val_at(t, vm, 580e-6) < 0.2)
        return ok, f"Low={val_at(t,vl,100e-6):.1f}V, Med={val_at(t,vm,340e-6):.1f}V, High={val_at(t,vh,580e-6):.1f}V"

    return build_and_run(267, SUITE, "air_purifier_pm25", "Air-Purifier PM2.5 3-Speed Fan", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 268: Smart doorbell button + chime pulse + porch light timer
# ---------------------------------------------------------------------------
def ex268() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000004UL; /* PA0=BELL_BTN */
    GPIOB_CRL = 0x00000022UL; /* PB0=CHIME, PB1=PORCH_LIGHT */

    while ((GPIOA_IDR & 1UL) == 0U) {
        __asm__ volatile("nop");
    }
    GPIOB_ODR = 3UL; /* Chime + Porch ON */
    delay_loops(18U);
    GPIOB_ODR = 2UL; /* Chime OFF, Porch stays ON */
    delay_loops(45U);
    GPIOB_ODR = 0UL; /* Porch OFF */
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex268: Smart Doorbell Chime Pulse + Porch Light Timer
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vbtn v_btn 0 PWL(0 0  79u 0  80u 3.3  150u 3.3  151u 0  900u 0)
a_in [v_btn] [d_btn] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_btn] [d_chime d_porch] null mcu
a_out [d_chime d_porch] [v_chime v_porch] d2a
R0 v_chime 0 100k
R1 v_porch 0 100k

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_btn) v(v_chime) v(v_porch)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vp = ys
        chime_on = float(np.sum(vc > 1.65))
        porch_on = float(np.sum(vp > 1.65))
        ok = (chime_on > 3 and porch_on > chime_on * 1.5 and val_at(t, vc, 850e-6) < 0.2)
        return ok, f"chime_samples={int(chime_on)}, porch_samples={int(porch_on)}"

    return build_and_run(268, SUITE, "smart_doorbell", "Smart Doorbell Chime + Porch Timer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 269: Motion-activated stair-light sequential 3-step LED chase
# ---------------------------------------------------------------------------
def ex269() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000004UL; /* PA0=PIR */
    GPIOB_CRL = 0x00000222UL; /* PB0=S1, PB1=S2, PB2=S3 */

    while ((GPIOA_IDR & 1UL) == 0U) {
        __asm__ volatile("nop");
    }
    GPIOB_ODR = 0x01UL;
    delay_loops(20U);
    GPIOB_ODR = 0x03UL;
    delay_loops(20U);
    GPIOB_ODR = 0x07UL;
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex269: Motion-Activated Stair-Light Sequential 3-Step LED Chase
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vpir v_pir 0 PWL(0 0  79u 0  80u 3.3  200u 3.3  201u 0  800u 0)
a_in [v_pir] [d_pir] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PB2"] delay=1n)
a_mcu [d_pir] [d_s1 d_s2 d_s3] null mcu
a_out [d_s1 d_s2 d_s3] [v_s1 v_s2 v_s3] d2a
R0 v_s1 0 100k
R1 v_s2 0 100k
R2 v_s3 0 100k

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_s1) v(v_s2) v(v_s3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        s1, s2, s3 = ys
        t1 = _first_high(t, s1, 1.65)
        t2 = _first_high(t, s2, 1.65)
        t3 = _first_high(t, s3, 1.65)
        ok = (t1 < t2 < t3 < 750e-6) and (val_at(t, s3, 750e-6) > 3.0)
        return ok, f"t1={t1*1e6:.0f}us, t2={t2*1e6:.0f}us, t3={t3*1e6:.0f}us"

    return build_and_run(269, SUITE, "stair_light_chase", "Stair-Light 3-Step Sequential Chase", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 270: Energy-meter active-power (VxI) high-load shed relay (vioarm_adc0..1)
# ---------------------------------------------------------------------------
def ex270() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=SHED, PA1=NORMAL */
    adc1_init();

    uint32_t shed = 0U;
    for (;;) {
        uint32_t v = adc1_read(0U);
        uint32_t i = adc1_read(1U);
        uint32_t p = (v * i) >> 10; /* scaled active power */
        if (p > 4200U) shed = 1U;
        else if (p < 3200U) shed = 0U;
        GPIOA_ODR = shed ? 1UL : 2UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex270: Energy-Meter Active-Power (VxI) High-Load Shed Relay
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_shed d_norm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_shed d_norm] [v_shed v_norm] d2a
R0 v_shed 0 100k
R1 v_norm 0 100k

* Constant voltage sense (~2.2V -> 2730), current ramps from 0.8V(993) to 2.0V(2482)
Vvs v_vs 0 DC 2.2
Vis v_is 0 PWL(0 0.8  220u 0.8  260u 2.0  520u 2.0  560u 0.8  800u 0.8)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vs] v_m0 jit_adc0
a_adc1 [v_is] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_shed) v(v_norm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vs, vn = ys
        ok = (val_at(t, vs, 120e-6) < 0.2 and val_at(t, vn, 120e-6) > 3.0
              and val_at(t, vs, 400e-6) > 3.0 and val_at(t, vn, 400e-6) < 0.2
              and val_at(t, vs, 700e-6) < 0.2 and val_at(t, vn, 700e-6) > 3.0)
        return ok, f"Low={val_at(t,vs,120e-6):.1f}V, High={val_at(t,vs,400e-6):.1f}V, Recov={val_at(t,vn,700e-6):.1f}V"

    return build_and_run(270, SUITE, "energy_load_shed", "Energy-Meter VxI Load-Shed Relay", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 271: Drip-irrigation rain-sensor override & zone valve
# ---------------------------------------------------------------------------
def ex271() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    GPIOA_CRL = 0x00000004UL; /* PA0=SCHED_EN */
    GPIOB_CRL = 0x00000022UL; /* PB0=VALVE, PB1=RAIN_HOLD */
    adc1_init();

    for (;;) {
        uint32_t sched = GPIOA_IDR & 1UL;
        uint32_t rain = adc1_read(0U);
        if (rain > 1861U) { /* > 1.5V raining -> override */
            GPIOB_ODR = 2UL;
        } else if (sched) {
            GPIOB_ODR = 1UL;
        } else {
            GPIOB_ODR = 0UL;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex271: Drip-Irrigation Rain-Sensor Override & Zone Valve
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vsch v_sch 0 DC 3.3
a_in [v_sch] [d_sch] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_sch] [d_vlv d_hold] null mcu
a_out [d_vlv d_hold] [v_vlv v_hold] d2a
R0 v_vlv 0 100k
R1 v_hold 0 100k

Vrain v_rain 0 PWL(0 0.3  200u 0.3  220u 2.4  500u 2.4  520u 0.3  750u 0.3)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rain] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 750u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rain) v(v_vlv) v(v_hold)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vv, vh = ys
        ok = (val_at(t, vv, 100e-6) > 3.0 and val_at(t, vh, 100e-6) < 0.2
              and val_at(t, vv, 360e-6) < 0.2 and val_at(t, vh, 360e-6) > 3.0
              and val_at(t, vv, 660e-6) > 3.0 and val_at(t, vh, 660e-6) < 0.2)
        return ok, f"Dry={val_at(t,vv,100e-6):.1f}V, RainHold={val_at(t,vh,360e-6):.1f}V, Dry2={val_at(t,vv,660e-6):.1f}V"

    return build_and_run(271, SUITE, "drip_rain_override", "Drip-Irrigation Rain Override", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 272: Chicken-coop dawn/dusk motorized door controller
# ---------------------------------------------------------------------------
def ex272() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=OPEN_MTR, PA1=CLOSE_MTR */
    adc1_init();

    uint32_t is_open = 0U, pulse = 0U, dir = 0U;
    for (;;) {
        uint32_t lux = adc1_read(0U);
        if (!is_open && lux > 2110U) { /* dawn */
            is_open = 1U;
            dir = 1U;
            pulse = 10U;
        } else if (is_open && lux < 993U) { /* dusk */
            is_open = 0U;
            dir = 2U;
            pulse = 10U;
        }
        if (pulse > 0U) {
            pulse--;
            GPIOA_ODR = dir;
        } else {
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex272: Chicken-Coop Dawn/Dusk Motorized Door Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_opn d_cls] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_opn d_cls] [v_opn v_cls] d2a
R0 v_opn 0 100k
R1 v_cls 0 100k

Vlux v_lux 0 PWL(0 0.4  160u 0.4  180u 2.5  480u 2.5  500u 0.4  850u 0.4)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lux] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lux) v(v_opn) v(v_cls)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vo, vc = ys
        to = _first_high(t, vo, 1.65)
        tc = _first_high(t, vc, 1.65)
        ok = (150e-6 < to < 450e-6) and (480e-6 < tc < 800e-6)
        return ok, f"tOpen={to*1e6:.0f}us, tClose={tc*1e6:.0f}us"

    return build_and_run(272, SUITE, "coop_door", "Chicken-Coop Dawn/Dusk Door", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 273: Wine-cooler Peltier low-ripple temperature stabilizer (DAC+ADC)
# ---------------------------------------------------------------------------
def ex273() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=LOCK_OK */
    dac_init_dual();
    adc1_init();

    const int32_t sp = 2048; /* 1.65V wine cellar target */
    uint32_t last_dac = 0xFFFFU;
    for (;;) {
        int32_t fb = (int32_t)adc1_read(0U);
        int32_t err = sp - fb;
        int32_t u = 2048 + err * 2;
        if (u > 4095) u = 4095;
        if (u < 0) u = 0;
        uint32_t dac_val = (uint32_t)u;
        if (dac_val != last_dac) {
            DAC_DHR12R1 = dac_val;
            last_dac = dac_val;
        }
        int32_t aerr = (err < 0) ? -err : err;
        GPIOA_ODR = (aerr < 250) ? 1UL : 0UL;
        delay_loops(4U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex273: Wine-Cooler Peltier Low-Ripple Temperature Stabilizer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_lok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lok] [v_lok] d2a
R0 v_lok 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_pelt jit_dac0

Rp v_pelt v_cellar 1k
Cp v_cellar 0 100n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cellar] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 1.0m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_pelt) v(v_cellar) v(v_lok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vl = ys
        ss = avg_in(t, vc, 0.7e-3, 0.98e-3)
        rip = ptp_in(t, vc, 0.7e-3, 0.98e-3)
        lok = val_at(t, vl, 0.9e-3)
        ok = (1.35 < ss < 1.95) and (rip < 0.35) and (lok > 3.0)
        return ok, f"CellarSS={ss:.2f}V, Ripple={rip:.2f}Vpp, Lock={lok:.1f}V"

    return build_and_run(273, SUITE, "wine_cooler_peltier", "Wine-Cooler Peltier Stabilizer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 274: Dehumidifier frost-defrost cycle controller
# ---------------------------------------------------------------------------
def ex274() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=COMP, PA1=DEFROST */
    adc1_init();

    uint32_t defrost = 0U;
    for (;;) {
        uint32_t coil = adc1_read(0U);
        if (coil < 1117U) defrost = 1U;       /* < 0.9V frost */
        else if (coil > 2234U) defrost = 0U;  /* > 1.8V thawed */

        GPIOA_ODR = defrost ? 2UL : 1UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex274: Dehumidifier Frost-Defrost Cycle Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_comp d_def] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_comp d_def] [v_comp v_def] d2a
R0 v_comp 0 100k
R1 v_def 0 100k

Vcoil v_coil 0 PWL(0 2.0  200u 2.0  220u 0.6  480u 0.6  520u 2.1  750u 2.1)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_coil] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 750u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_coil) v(v_comp) v(v_def)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vd = ys
        ok = (val_at(t, vc, 100e-6) > 3.0 and val_at(t, vd, 100e-6) < 0.2
              and val_at(t, vc, 350e-6) < 0.2 and val_at(t, vd, 350e-6) > 3.0
              and val_at(t, vc, 680e-6) > 3.0 and val_at(t, vd, 680e-6) < 0.2)
        return ok, f"Norm={val_at(t,vc,100e-6):.1f}V, Frost={val_at(t,vd,350e-6):.1f}V, Thaw={val_at(t,vc,680e-6):.1f}V"

    return build_and_run(274, SUITE, "dehumidifier_defrost", "Dehumidifier Frost-Defrost Cycle", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 275: Smart plug zero-cross relay + overload circuit breaker
# ---------------------------------------------------------------------------
def ex275() -> ExampleResult:
    c_code = """#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=RELAY, PA1=TRIP_LED */
    adc1_init();

    uint32_t on = 0U, tripped = 0U;
    for (;;) {
        uint32_t vac = adc1_read(0U);
        uint32_t iload = adc1_read(1U);

        if (iload > 2730U) { /* > 2.2V overload breaker trip */
            tripped = 1U;
            on = 0U;
        }
        if (!tripped && !on && vac < 400U) { /* close near zero-cross */
            on = 1U;
        }
        GPIOA_ODR = (on ? 1UL : 0UL) | (tripped ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex275: Smart Plug Zero-Cross Relay + Overload Circuit Breaker
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_rly d_trip] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_rly d_trip] [v_rly v_trip] d2a
R0 v_rly 0 100k
R1 v_trip 0 100k

* AC envelope starting high, dipping to zero-cross at 150us
Vvac v_vac 0 PWL(0 2.0  130u 2.0  150u 0.1  170u 0.1  200u 2.0  800u 2.0)
* Load current normal(0.8V) -> overload spike(2.8V) at 450us -> returns to 0.5V
Viload v_il 0 PWL(0 0.8  440u 0.8  460u 2.8  560u 2.8  580u 0.5  800u 0.5)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vac] v_m0 jit_adc0
a_adc1 [v_il] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vac) v(v_il) v(v_rly) v(v_trip)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vr, vt = ys
        r_pre = val_at(t, vr, 60e-6)
        r_on = val_at(t, vr, 300e-6)
        r_trip = val_at(t, vr, 650e-6)
        t_trip = val_at(t, vt, 650e-6)
        ok = (r_pre < 0.2 and r_on > 3.0 and r_trip < 0.2 and t_trip > 3.0)
        return ok, f"PreZC={r_pre:.1f}V, On={r_on:.1f}V, Trip={r_trip:.1f}V/LED={t_trip:.1f}V"

    return build_and_run(275, SUITE, "smart_plug_breaker", "Smart Plug Zero-Cross + Breaker", c_code, netlist, 4, verify)


ALL_RUNNERS = [
    ex251, ex252, ex253, ex254, ex255,
    ex256, ex257, ex258, ex259, ex260,
    ex261, ex262, ex263, ex264, ex265,
    ex266, ex267, ex268, ex269, ex270,
    ex271, ex272, ex273, ex274, ex275,
]


if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    failed = sum(1 for r in results if not r.passed)
    sys.exit(1 if failed else 0)
