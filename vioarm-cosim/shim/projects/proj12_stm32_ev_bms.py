#!/usr/bin/env python3
"""Project 12: 72 MHz STM32F103 EV 4-Cell Active-Balancing BMS + SPICE Power Plant.

Compiles `fw/stm32f103_ev_bms.c` to a CubeIDE 0x0800_0000 `.hex` image and
co-simulates it live in VioMATRIXC SPICE wired to a complete EV battery pack plant:
  - 4-cell RC Thevenin Li-Ion pack (Cell 1 = 3.70 V, Cell 2 = 4.05 V [high], Cell 3 = 3.70 V, Cell 4 = 3.70 V)
  - 4x IRLZ44N VDMOS cell-bleed FETs with 47 ohm bleed resistors (~85 mA on Cell 2)
  - Precharge VSWITCH + 100 ohm resistor -> main IRFZ44N VDMOS pack contactor -> 2.2 uF DC bus
  - 10 mOhm shunt + Current Sense Amplifier (CSA) + analog short-circuit comparator -> EXTI0 (PA0)
  - Short-circuit fault injected at t = 1.60 ms -> < 5 us EXTI0 disconnect (Vbus -> 0 V)
  - DAC1 (vioarm_dac0) live SoC telemetry output
"""
from __future__ import annotations

import os
import subprocess
import time
from pathlib import Path

import numpy as np

PROJ_DIR = Path(__file__).resolve().parent
SHIM_DIR = PROJ_DIR.parent
FW_DIR = SHIM_DIR / "fw"
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[3]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
WORK = Path("/tmp/vioarm_proj12_ev_bms")


def build_hex() -> Path:
    WORK.mkdir(parents=True, exist_ok=True)
    elf = WORK / "stm32f103_ev_bms.elf"
    hex_path = WORK / "stm32f103_ev_bms.hex"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m3",
            "-mthumb",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            f"-T{FW_DIR / 'stm32f103_0800.ld'}",
            str(FW_DIR / "stm32f103_ev_bms.c"),
            "-o",
            str(elf),
        ],
        check=True,
    )
    subprocess.run(["arm-none-eabi-objcopy", "-O", "ihex", str(elf), str(hex_path)], check=True)
    header = hex_path.read_text().splitlines()[0].strip()
    assert header == ":020000040800F2", f"Unexpected HEX header: {header!r}"
    return hex_path


def run_sim(hex_path: Path) -> tuple[Path, float]:
    (WORK / "spinit").write_text(
        "* VioMATRIXC local spinit\n"
        "if $?xspice_enabled\n"
        f" codemodel {ANALOG_CM}\n"
        f" codemodel {DIGITAL_CM}\n"
        "end\n"
    )
    shim_link = WORK / "libvioarm_xspice_shim.so"
    if not shim_link.exists():
        shim_link.symlink_to(SHIM_SO)

    wave = WORK / "ev_bms.dat"
    cir = WORK / "proj12_ev_bms.cir"
    cir.write_text(f"""* Project 12: 72 MHz STM32F103 EV 4-Cell Active-Balancing BMS
.model mcu d_cosim(simulation="{shim_link}"
+ lib_args=["stm32f103" "{hex_path}" "PA0" "PA1;PA2;PA3;PA4;PA5;PA6;PA7"] delay=1n)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=20n t_fall=20n)
.model sw_pre SW(Ron=0.2 Roff=10Meg Vt=1.65 Vh=0.1)
.model sw_sc  SW(Ron=0.15 Roff=10Meg Vt=1.65 Vh=0.1)
.model irlz44n VDMOS(Rg=3 Vto=1.6 Rd=12m Rs=5m Rb=10m Kp=35 Cgdmax=1.5n Cgdmin=0.1n Cgs=1.8n Cjo=1.2n Is=1e-11)
.model irfz44n VDMOS(Rg=3 Vto=3.0 Rd=10m Rs=4m Rb=8m  Kp=40 Cgdmax=1.6n Cgdmin=0.1n Cgs=1.5n Cjo=1.1n Is=1e-11)

* 1) MCU digital co-sim block (MUST precede viospice_jit)
a_in  [v_sc_comp] [d_pa0] a2d
a_mcu [d_pa0] [d_pre d_main d_b1 d_b2 d_b3 d_b4 d_flt] null mcu
a_out [d_pre d_main d_b1 d_b2 d_b3 d_b4 d_flt] [v_pre v_main v_b1 v_b2 v_b3 v_b4 v_flt] d2a
Rpa1 v_pre  0 100k
Rpa2 v_main 0 100k
Rpa3 v_b1   0 100k
Rpa4 v_b2   0 100k
Rpa5 v_b3   0 100k
Rpa6 v_b4   0 100k
Rpa7 v_flt  0 100k

* 2) 4-Cell RC Thevenin Li-Ion Pack (Cell 2 imbalanced high at 4.05 V)
* Cell 1: 3.70 V (0 -> n1)
V_ocv1 n1_ocv 0 DC 3.70
R0_1   n1_ocv n1_rc 0.025
R1_1   n1_rc  n1    0.020
C1_1   n1_rc  n1    100u

* Cell 2: 4.05 V (n1 -> n2) [IMBALANCED HIGH]
V_ocv2 n2_ocv n1 DC 4.05
R0_2   n2_ocv n2_rc 0.025
R1_2   n2_rc  n2    0.020
C1_2   n2_rc  n2    100u

* Cell 3: 3.70 V (n2 -> n3)
V_ocv3 n3_ocv n2 DC 3.70
R0_3   n3_ocv n3_rc 0.025
R1_3   n3_rc  n3    0.020
C1_3   n3_rc  n3    100u

* Cell 4: 3.70 V (n3 -> n4)
V_ocv4 n4_ocv n3 DC 3.70
R0_4   n4_ocv n4_rc 0.025
R1_4   n4_rc  n4    0.020
C1_4   n4_rc  n4    100u

* 3) 4x IRLZ44N VDMOS Cell-Bleed Balancing Branches (47 ohm -> ~85 mA on Cell 2)
* Cell 1 bleed
R_b1   n1 d_b1_node 47
M_b1   d_b1_node v_b1 0 0 irlz44n
* Cell 2 bleed (isolated gate drive referenced to cell source n1)
B_gb2  g_b2_node 0 V = V(n1) + V(v_b2)
R_b2   n2 d_b2_node 47
M_b2   d_b2_node g_b2_node n1 n1 irlz44n
* Cell 3 bleed
B_gb3  g_b3_node 0 V = V(n2) + V(v_b3)
R_b3   n3 d_b3_node 47
M_b3   d_b3_node g_b3_node n2 n2 irlz44n
* Cell 4 bleed
B_gb4  g_b4_node 0 V = V(n3) + V(v_b4)
R_b4   n4 d_b4_node 47
M_b4   d_b4_node g_b4_node n3 n3 irlz44n

* 4) Precharge Path (VSWITCH + 100 ohm) in parallel with Main IRFZ44N Contactor
S_pre  n4 n_pre_r v_pre 0 sw_pre
R_pre  n_pre_r n_sw_out 100
B_gm   g_main 0 V = V(n_sw_out) + (V(v_main) / 3.3) * 10.0
M_main n4 g_main n_sw_out n_sw_out irfz44n

* 5) 10 mOhm Shunt Resistor + DC Bus Capacitor + Idle Bus Bleed/Load
R_shunt n_sw_out v_bus 0.01
C_bus   v_bus 0 2.2u
R_load  v_bus 0 10k

* 6) Short-Circuit Fault Injection at t = 1.60 ms (0.15 ohm across v_bus)
V_sc_ctrl v_sc_ctrl 0 PWL(0 0  1.5999m 0  1.6000m 3.3  2.0m 3.3)
S_sc      v_bus 0 v_sc_ctrl 0 sw_sc

* 7) Current Sense Amplifier (CSA, gain = 20 V/V) + Analog Short-Circuit Comparator -> EXTI0 (PA0)
B_csa  v_csa 0 V = 20.0 * (V(n_sw_out) - V(v_bus))
R_csa  v_csa 0 100k
B_comp v_sc_comp 0 V = 3.3 * (0.5 + 0.5 * tanh(40.0 * (V(v_csa) - 3.0)))
R_cmp  v_sc_comp 0 100k

* 8) Scaled Cell & Bus Sensing -> VioARM ADC1 CH0..CH4
B_sc1 v_s1 0 V = V(n1) / 2.0
B_sc2 v_s2 0 V = (V(n2) - V(n1)) / 2.0
B_sc3 v_s3 0 V = (V(n3) - V(n2)) / 2.0
B_sc4 v_s4 0 V = (V(n4) - V(n3)) / 2.0
B_sbus v_sb 0 V = V(v_bus) / 6.0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
.model jit_adc4 viospice_jit(jit_id="vioarm_adc4")
a_adc0 [v_s1]   m_s1 jit_adc0
a_adc1 [v_s2]   m_s2 jit_adc1
a_adc2 [v_s3]   m_s3 jit_adc2
a_adc3 [v_s4]   m_s4 jit_adc3
a_adc4 [v_sb]   m_sb jit_adc4
Rm0 m_s1 0 1Meg
Rm1 m_s2 0 1Meg
Rm2 m_s3 0 1Meg
Rm3 m_s4 0 1Meg
Rm4 m_sb 0 1Meg

* 9) DAC1 Live SoC Telemetry
Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_soc_dac jit_dac0
Rdac v_soc_dac 0 100k

.tran 1u 2.0m 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_bus) v(v_pre) v(v_main) v(v_b1) v(v_b2) v(v_b3) v(v_b4) v(v_flt) v(v_csa) v(v_soc_dac) v(n2) v(d_b2_node)
quit
.endc
.end
""")

    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(WORK)
    env["LD_LIBRARY_PATH"] = f"{_VIOARM_ROOT / 'target' / 'release'}:" + env.get("LD_LIBRARY_PATH", "")
    t0 = time.perf_counter()
    res = subprocess.run([str(NGSPICE), "-b", str(cir)], capture_output=True, text=True, env=env, timeout=60)
    dt = time.perf_counter() - t0
    if res.returncode != 0:
        raise RuntimeError(f"ngspice failed (rc={res.returncode}):\n{res.stderr[:800]}")
    return wave, dt


def main() -> None:
    hex_path = build_hex()
    wave, elapsed = run_sim(hex_path)
    arr = np.loadtxt(wave, skiprows=1)
    t = arr[:, 0]
    (
        v_bus,
        v_pre,
        v_main,
        v_b1,
        v_b2,
        v_b3,
        v_b4,
        v_flt,
        v_csa,
        v_soc_dac,
        v_n2,
        v_db2,
    ) = [arr[:, 2 * i + 1] for i in range(12)]

    i_bleed2_ma = ((v_n2 - v_db2) / 47.0) * 1e3

    # Precharge check (t = 0.15..0.35 ms, after 72 MHz HSE+PLL lock)
    m_pre = (t >= 0.15e-3) & (t <= 0.35e-3)
    pre_v_pre = float(np.mean(v_pre[m_pre]))
    pre_v_main = float(np.mean(v_main[m_pre]))
    pre_vbus_start = float(v_bus[np.searchsorted(t, 0.15e-3)])
    pre_vbus_mid = float(v_bus[np.searchsorted(t, 0.35e-3)])

    # Run phase check (t = 1.0..1.5 ms)
    m_run = (t >= 1.0e-3) & (t <= 1.5e-3)
    run_v_pre = float(np.mean(v_pre[m_run]))
    run_v_main = float(np.mean(v_main[m_run]))
    run_vbus = float(np.mean(v_bus[m_run]))
    run_b1 = float(np.mean(v_b1[m_run]))
    run_b2 = float(np.mean(v_b2[m_run]))
    run_b3 = float(np.mean(v_b3[m_run]))
    run_b4 = float(np.mean(v_b4[m_run]))
    run_ibleed2_ma = float(np.mean(i_bleed2_ma[m_run]))
    run_soc_dac = float(np.mean(v_soc_dac[m_run]))

    # Short-circuit disconnect latency check (t_sc = 1.60 ms)
    t_sc = 1.6000e-3
    post_sc = t >= t_sc
    idx_flt = np.where(post_sc & (v_flt >= 1.65))[0]
    if len(idx_flt) == 0:
        raise AssertionError("EXTI0 short-circuit FAULT_LED did not assert!")
    t_flt = float(t[idx_flt[0]])
    trip_latency_us = (t_flt - t_sc) * 1e6

    idx_open = np.where(post_sc & (v_main <= 0.5))[0]
    if len(idx_open) == 0:
        raise AssertionError("Main IRFZ44N contactor did not open on short circuit!")
    t_open = float(t[idx_open[0]])
    open_latency_us = (t_open - t_sc) * 1e6

    post_fault_vbus = float(np.mean(v_bus[t >= 1.80e-3]))
    peak_csa_v = float(np.max(v_csa[post_sc]))

    print(
        f"\n=== Project 12: 72 MHz STM32F103 EV 4-Cell Active-Balancing BMS "
        f"({hex_path.stat().st_size} B .hex, {elapsed:.2f} s) ==="
    )
    print(f"  Precharge (0.15..0.35 ms) : PRE_EN={pre_v_pre:.2f} V, MAIN_EN={pre_v_main:.2f} V, Vbus={pre_vbus_start:.2f} -> {pre_vbus_mid:.2f} V")
    print(f"  Run Phase (1.00..1.50 ms) : PRE_EN={run_v_pre:.2f} V, MAIN_EN={run_v_main:.2f} V, Vbus={run_vbus:.2f} V")
    print(f"  Cell Bleed Gates (Run)    : B1={run_b1:.2f} V, B2={run_b2:.2f} V, B3={run_b3:.2f} V, B4={run_b4:.2f} V")
    print(f"  Cell 2 Bleed Current      : {run_ibleed2_ma:.2f} mA (expected > 30 mA)")
    print(f"  DAC1 SoC Telemetry        : {run_soc_dac:.3f} V (expected ~2.16 V for ~65.6% avg SoC)")
    print(f"  SC Fault @ 1.600 ms       : peak V_csa={peak_csa_v:.2f} V, EXTI0 FAULT_LED={trip_latency_us:.2f} us, MAIN_EN open={open_latency_us:.2f} us")
    print(f"  Post-Fault Vbus (>1.8 ms) : {post_fault_vbus:.4f} V (expected ~0 V)")

    assert elapsed < 5.0, f"Wall time exceeded 5 s limit: {elapsed:.2f} s"
    assert pre_v_pre > 3.0 and pre_v_main < 0.3, f"Precharge gating failed: pre={pre_v_pre}, main={pre_v_main}"
    assert pre_vbus_mid > pre_vbus_start + 5.0, f"Precharge ramp failed: {pre_vbus_start} -> {pre_vbus_mid}"
    assert run_v_main > 3.0 and run_v_pre < 0.3, f"Main contactor did not close cleanly: main={run_v_main}, pre={run_v_pre}"
    assert run_vbus > 14.0, f"Run Vbus too low: {run_vbus}"
    assert run_b2 > 3.0 and run_b1 < 0.3 and run_b3 < 0.3 and run_b4 < 0.3, (
        f"Selective Cell 2 bleed failed: [{run_b1:.2f}, {run_b2:.2f}, {run_b3:.2f}, {run_b4:.2f}]"
    )
    assert run_ibleed2_ma > 30.0, f"Cell 2 bleed current too low: {run_ibleed2_ma:.2f} mA"
    assert 1.80 <= run_soc_dac <= 2.50, f"DAC1 SoC telemetry out of range: {run_soc_dac:.3f} V"
    assert trip_latency_us < 5.0 and open_latency_us < 5.0, (
        f"Short-circuit disconnect too slow: fault={trip_latency_us:.2f} us, open={open_latency_us:.2f} us"
    )
    assert post_fault_vbus < 0.2, f"Vbus did not collapse to 0 V after trip: {post_fault_vbus:.4f} V"
    print("\nPROJECT 12 STM32F103 EV 4-CELL BMS PASSED ALL ASSERTIONS!")


if __name__ == "__main__":
    main()
