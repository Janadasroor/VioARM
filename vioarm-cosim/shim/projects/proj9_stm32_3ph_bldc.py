#!/usr/bin/env python3
"""Project 9: Real 72 MHz STM32F103 3-Phase Brushless Motor / SVPWM Inverter.

Compiles `fw/stm32f103_3ph_bldc.c` to a CubeIDE 0x0800_0000 `.hex` image and
co-simulates it live in VioMATRIXC SPICE wired to a 6-switch IRFZ44N VDMOS
3-phase inverter + isolated high-side drivers + freewheeling diodes + star R-L
motor load + DC bus shunt overcurrent fault injection:
  - Phase 1 (0.00 - 2.60 ms): Balanced 3-phase 10 kHz SVPWM (833.33 Hz electrical,
      12 carriers/cycle, 2 us firmware dead-time blanking per leg transition).
  - Phase 2 (2.60 ms): Overcurrent fault injected across DC bus shunt (R_shunt = 50 mOhm);
      comparator drives PB0 HIGH -> EXTI0 (IRQ 6) shuts down PA0..PA5 in < 5 us
      and latches FAULT_LED (PA6) HIGH through end of run (3.20 ms).
"""
from __future__ import annotations

import math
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
WORK = Path("/tmp/vioarm_proj9_3ph_bldc")

F_ELEC_HZ = 1000.0 / 1.2  # 12 x 100 us carriers = 1.200 ms electrical period = 833.33 Hz


def build_hex() -> Path:
    WORK.mkdir(parents=True, exist_ok=True)
    elf = WORK / "stm32f103_3ph_bldc.elf"
    hex_path = WORK / "stm32f103_3ph_bldc.hex"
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
            str(FW_DIR / "stm32f103_3ph_bldc.c"),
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
        "* VioMATRIXC local spinit (Project 9)\n"
        "if $?xspice_enabled\n"
        f" codemodel {ANALOG_CM}\n"
        f" codemodel {DIGITAL_CM}\n"
        "end\n"
    )
    shim_link = WORK / "libvioarm_xspice_shim.so"
    if not shim_link.exists():
        shim_link.symlink_to(SHIM_SO)

    wave = WORK / "bldc_svpwm.dat"
    cir = WORK / "proj9_3ph_bldc.cir"
    cir.write_text(f"""* Project 9: Real 72 MHz STM32F103 3-Phase SVPWM Inverter + EXTI0 Overcurrent Trip
* 1) MCU digital co-sim block
.model mcu d_cosim(simulation="{shim_link}"
+ lib_args=["stm32f103" "{hex_path}" "PA0" "PA1;PA2;PA3;PA4;PA5;PA6;PA7"] delay=1n)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=20n t_fall=20n)

* Real IRFZ44N-class N-channel Power VDMOS MOSFET + fast freewheeling diodes
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
.model D_FW D(Is=1e-7 N=1.1 Rs=0.05)
.model sw_fault SW(Ron=0.05 Roff=10Meg Vt=1.65 Vh=0.1)
.options method=gear reltol=3e-3

* 1) MCU digital co-sim block
a_in  [v_ocp] [d_pa0] a2d
a_mcu [d_pa0] [d_ah d_al d_bh d_bl d_ch d_cl d_flt] null mcu
a_out [d_ah d_al d_bh d_bl d_ch d_cl d_flt] [cmd_ah cmd_al cmd_bh cmd_bl cmd_ch cmd_cl v_fault_led] d2a
R_ah  cmd_ah      0 100k
R_al  cmd_al      0 100k
R_bh  cmd_bh      0 100k
R_bl  cmd_bl      0 100k
R_ch  cmd_ch      0 100k
R_cl  cmd_cl      0 100k
R_flt v_fault_led 0 100k

* 2) Isolated 12 V half-bridge gate drivers (smooth tanh for fast Newton convergence) + 10 Ohm Rg
B_gah g_ah_drv v_a     V = 6 * (1 + tanh(5 * (V(cmd_ah) - 1.65)))
Rg_ah g_ah_drv g_ah    10
B_gal g_al_drv v_shunt V = 6 * (1 + tanh(5 * (V(cmd_al) - 1.65)))
Rg_al g_al_drv g_al    10

B_gbh g_bh_drv v_b     V = 6 * (1 + tanh(5 * (V(cmd_bh) - 1.65)))
Rg_bh g_bh_drv g_bh    10
B_gbl g_bl_drv v_shunt V = 6 * (1 + tanh(5 * (V(cmd_bl) - 1.65)))
Rg_bl g_bl_drv g_bl    10

B_gch g_ch_drv v_c     V = 6 * (1 + tanh(5 * (V(cmd_ch) - 1.65)))
Rg_ch g_ch_drv g_ch    10
B_gcl g_cl_drv v_shunt V = 6 * (1 + tanh(5 * (V(cmd_cl) - 1.65)))
Rg_cl g_cl_drv g_cl    10

* 3) 24 V DC Bus + 6x IRFZ44N VDMOS 3-phase inverter + freewheeling diodes + 50 mOhm shunt
V_dc v_dc 0 DC 24.0
M_ah v_dc g_ah v_a     v_a     IRFZ44N
D_ah v_a  v_dc D_FW
M_al v_a  g_al v_shunt v_shunt IRFZ44N
D_al v_shunt v_a D_FW

M_bh v_dc g_bh v_b     v_b     IRFZ44N
D_bh v_b  v_dc D_FW
M_bl v_b  g_bl v_shunt v_shunt IRFZ44N
D_bl v_shunt v_b D_FW

M_ch v_dc g_ch v_c     v_c     IRFZ44N
D_ch v_c  v_dc D_FW
M_cl v_c  g_cl v_shunt v_shunt IRFZ44N
D_cl v_shunt v_c D_FW

R_shunt v_shunt 0 0.05

* 4) Balanced 3-phase Star R-L BLDC motor load (R=10 Ohm, L=1.0 mH per phase)
R_ma v_a v_la 10.0
L_ma v_la v_n 1.0m
R_mb v_b v_lb 10.0
L_mb v_lb v_n 1.0m
R_mc v_c v_lc 10.0
L_mc v_lc v_n 1.0m
R_ng v_n 0 1Meg

* 5) DC Bus Overcurrent Fault Injection at t = 2.60 ms (0.5 Ohm fault pulse for 200 us)
V_flt_ctrl v_flt_ctrl 0 PWL(0 0  2.599m 0  2.600m 3.3  2.800m 3.3  2.801m 0  3.20m 0)
S_fault v_dc v_flt_mid v_flt_ctrl 0 sw_fault
R_fault v_flt_mid v_shunt 0.50

* 6) Fast hardware shunt overcurrent comparator (trip at V_shunt > 0.80 V = 16 A -> PB0)
B_ocp v_ocp 0 V = 3.3 * (0.5 + 0.5 * tanh(40 * (V(v_shunt) - 0.80)))
R_ocp v_ocp 0 100k

* Node voltages for line-to-line measurements
B_vab v_ab 0 V = V(v_a) - V(v_b)
B_vbc v_bc 0 V = V(v_b) - V(v_c)
B_vca v_ca 0 V = V(v_c) - V(v_a)

.tran 1u 3.2m 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(cmd_ah) v(cmd_al) v(cmd_bh) v(cmd_bl) v(cmd_ch) v(cmd_cl) v(v_fault_led) v(v_ocp) v(v_shunt) v(v_ab) v(v_bc) v(v_ca)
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
        raise RuntimeError(f"ngspice failed (rc={res.returncode}):\n{res.stderr[:800]}\n{res.stdout[:800]}")
    return wave, dt


def fundamental_phasor(t: np.ndarray, sig: np.ndarray, freq_hz: float) -> tuple[float, float]:
    """Return (magnitude_peak, phase_deg) of the fundamental component."""
    w = 2.0 * np.pi * freq_hz
    period = t[-1] - t[0]
    a_cos = 2.0 * np.trapezoid(sig * np.cos(w * t), t) / period
    a_sin = 2.0 * np.trapezoid(sig * np.sin(w * t), t) / period
    return math.hypot(a_cos, a_sin), math.degrees(math.atan2(a_cos, a_sin))


def wrap_deg_120(delta_deg: float) -> float:
    return (delta_deg + 180.0) % 360.0 - 180.0


def main() -> None:
    hex_path = build_hex()
    wave, elapsed = run_sim(hex_path)
    arr = np.loadtxt(wave, skiprows=1)
    t = arr[:, 0]
    (
        cmd_ah, cmd_al, cmd_bh, cmd_bl, cmd_ch, cmd_cl,
        v_fault_led, v_ocp, v_shunt, v_ab, v_bc, v_ca,
    ) = [arr[:, 2 * i + 1] for i in range(12)]

    # 1) Shoot-through overlap check across ALL 3 legs (MCU gate command level > 1.65 V)
    ov_a = int(np.sum((cmd_ah > 1.65) & (cmd_al > 1.65)))
    ov_b = int(np.sum((cmd_bh > 1.65) & (cmd_bl > 1.65)))
    ov_c = int(np.sum((cmd_ch > 1.65) & (cmd_cl > 1.65)))

    # 2) Measure minimum firmware dead-time blanking gap (both hi and lo < 1.0 V) on leg A
    pre = (t >= 0.2e-3) & (t <= 2.55e-3)
    tp = t[pre]
    both_off_a = (cmd_ah[pre] < 1.0) & (cmd_al[pre] < 1.0)
    dt_gaps_us = []
    in_gap = False
    gap_start = 0.0
    for idx in range(len(tp)):
        if both_off_a[idx] and not in_gap:
            in_gap = True
            gap_start = tp[idx]
        elif not both_off_a[idx] and in_gap:
            in_gap = False
            dur_us = (tp[idx] - gap_start) * 1e6
            if dur_us > 0.2:
                dt_gaps_us.append(dur_us)
    min_dt_us = min(dt_gaps_us) if dt_gaps_us else 0.0
    med_dt_us = float(np.median(dt_gaps_us)) if dt_gaps_us else 0.0

    # 3) Balanced 3-phase line-to-line voltages over steady-state window (0.20 .. 2.58 ms)
    ss = (t >= 0.20e-3) & (t <= 2.58e-3)
    t_ss = t[ss]
    vab_rms = float(np.sqrt(np.trapezoid(v_ab[ss] ** 2, t_ss) / (t_ss[-1] - t_ss[0])))
    vbc_rms = float(np.sqrt(np.trapezoid(v_bc[ss] ** 2, t_ss) / (t_ss[-1] - t_ss[0])))
    vca_rms = float(np.sqrt(np.trapezoid(v_ca[ss] ** 2, t_ss) / (t_ss[-1] - t_ss[0])))
    rms_mean = (vab_rms + vbc_rms + vca_rms) / 3.0
    rms_imbal_pct = 100.0 * max(abs(vab_rms - rms_mean), abs(vbc_rms - rms_mean), abs(vca_rms - rms_mean)) / rms_mean

    # Detect actual SVPWM electrical fundamental frequency in [500, 6000] Hz via FFT
    tu = np.arange(t_ss[0], t_ss[-1], 1e-6)
    vu = np.interp(tu, t_ss, v_ab[ss])
    spec = np.abs(np.fft.rfft(vu - vu.mean()))
    freqs = np.fft.rfftfreq(len(tu), 1e-6)
    band = (freqs >= 500.0) & (freqs <= 6000.0)
    f_fund = float(freqs[band][int(np.argmax(spec[band]))])

    m_ab, p_ab = fundamental_phasor(t_ss, v_ab[ss], f_fund)
    m_bc, p_bc = fundamental_phasor(t_ss, v_bc[ss], f_fund)
    m_ca, p_ca = fundamental_phasor(t_ss, v_ca[ss], f_fund)
    d_ab_bc = abs(wrap_deg_120(p_ab - p_bc))
    d_bc_ca = abs(wrap_deg_120(p_bc - p_ca))
    d_ca_ab = abs(wrap_deg_120(p_ca - p_ab))

    # 4) EXTI0 hardware overcurrent trip latency
    trip_mask = (t >= 2.59e-3) & (v_ocp >= 1.65)
    assert np.any(trip_mask), "Overcurrent comparator PA0 never tripped!"
    t_trip = float(t[trip_mask][0])
    i_peak_fault = float(np.max(v_shunt[(t >= 2.59e-3) & (t <= 2.85e-3)]) / 0.05)

    all_gates_max = np.maximum.reduce([cmd_ah, cmd_al, cmd_bh, cmd_bl, cmd_ch, cmd_cl])
    post_trip = t >= t_trip
    off_after_trip = post_trip & (all_gates_max < 0.2)
    assert np.any(off_after_trip), "Gates never turned OFF after EXTI0 trip!"
    t_all_off = float(t[off_after_trip][0])
    shutdown_us = (t_all_off - t_trip) * 1e6

    # 5) Fault latch check after shutdown (t >= 2.65 ms through 3.20 ms)
    latch_mask = t >= 2.65e-3
    post_gates_max = float(np.max(all_gates_max[latch_mask]))
    fault_led_peak = float(np.max(v_fault_led[t >= t_trip]))

    print(
        f"\n=== Project 9: Real 72 MHz STM32F103 3-Phase SVPWM BLDC Inverter "
        f"({hex_path.stat().st_size} B .hex, {elapsed:.2f} s) ==="
    )
    print(f"  Shoot-through overlaps    : A={ov_a}, B={ov_b}, C={ov_c} (expected 0/0/0)")
    print(f"  Dead-time blanking (Leg A): {len(dt_gaps_us)} gaps, min={min_dt_us:.2f} us, median={med_dt_us:.2f} us")
    print(f"  Line-to-line RMS          : Vab={vab_rms:.2f} V, Vbc={vbc_rms:.2f} V, Vca={vca_rms:.2f} V (imbal={rms_imbal_pct:.2f}%)")
    print(f"  Fundamental ({f_fund:.1f} Hz)  : |Vab|={m_ab:.2f} V, |Vbc|={m_bc:.2f} V, |Vca|={m_ca:.2f} V")
    print(f"  Phase separations         : AB-BC={d_ab_bc:.1f} deg, BC-CA={d_bc_ca:.1f} deg, CA-AB={d_ca_ab:.1f} deg")
    print(f"  Overcurrent fault peak    : {i_peak_fault:.1f} A (comparator tripped at t={t_trip*1e3:.4f} ms)")
    print(f"  EXTI0 shutdown latency    : {shutdown_us:.3f} us (limit < 5.0 us)")
    print(f"  Post-fault latch (2.65ms+): max_gate={post_gates_max:.3f} V, FAULT_LED_peak={fault_led_peak:.2f} V")

    assert ov_a == 0 and ov_b == 0 and ov_c == 0, f"Shoot-through detected: A={ov_a}, B={ov_b}, C={ov_c}"
    assert len(dt_gaps_us) >= 10 and min_dt_us >= 0.5, f"Dead-time blanking missing/too short: n={len(dt_gaps_us)}, min={min_dt_us:.2f} us"
    assert rms_imbal_pct < 5.0, f"Unbalanced 3-phase RMS: {rms_imbal_pct:.2f}%"
    assert all(112.0 <= d <= 128.0 for d in (d_ab_bc, d_bc_ca, d_ca_ab)), (
        f"Phase separation out of 120+/-8 deg: {d_ab_bc:.1f}, {d_bc_ca:.1f}, {d_ca_ab:.1f}"
    )
    assert shutdown_us < 5.0, f"EXTI0 shutdown too slow: {shutdown_us:.3f} us >= 5.0 us"
    assert post_gates_max < 0.2 and fault_led_peak > 3.0, (
        f"Fault latch failed: max_gate={post_gates_max:.3f} V, FAULT_LED_peak={fault_led_peak:.2f} V"
    )
    assert elapsed < 20.0, f"Wall time exceeded 20 s budget: {elapsed:.2f} s"
    print("\nPROJECT 9 REAL STM32F103 3-PHASE SVPWM BLDC INVERTER PASSED ALL ASSERTIONS!")


if __name__ == "__main__":
    main()
