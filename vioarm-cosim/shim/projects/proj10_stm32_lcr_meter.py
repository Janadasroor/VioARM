#!/usr/bin/env python3
"""Project 10: 72 MHz STM32F103 Precision LCR / Impedance Meter + SPICE Analog Front-End.

Compiles `fw/stm32f103_lcr_meter.c` to a CubeIDE 0x0800_0000 `.hex` image and
co-simulates it live in VioMATRIXC SPICE wired to a 3-phase switched-DUT LCR front-end:
  - DAC1 (vioarm_dac0): 16-sample DDS sine wave excitation (1.65 V +/- 1.00 Vpk @ 6.25 kHz, 100 kSa/s TIM2)
  - R_sense = 1 kOhm reference sense resistor
  - VSWITCH-switched DUTs referenced to 1.65 V mid-rail AC ground:
      * Phase 1 (0.0 - 1.8 ms): Pure 1 kOhm resistor  -> |H|=0.500, angle =   0.0 deg -> PA0 (FLAG_RES), PA4 (MAG_HIGH=1)
      * Phase 2 (1.8 - 3.6 ms): 100 nF capacitor      -> |H|=0.247, angle = -75.7 deg -> PA1 (FLAG_CAP), PA4 (MAG_HIGH=0)
      * Phase 3 (3.6 - 5.4 ms): 10 mH inductor        -> |H|=0.366, angle = +68.6 deg -> PA2 (FLAG_IND), PA4 (MAG_HIGH=1)
  - 2nd-order Sallen-Key unity-gain low-pass buffer (fc ~ 23.2 kHz, Q ~ 0.73) -> vioarm_adc0
  - DAC2 (vioarm_dac1): Demodulated phase angle telemetry (0.50 V = -90 deg, 1.65 V = 0 deg, 2.80 V = +90 deg)
  - GPIOA flags: PA0=RES, PA1=CAP, PA2=IND, PA3=SYNC_FRAME, PA4=MAG_HIGH
"""
from __future__ import annotations

import os
import subprocess
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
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
WORK = Path("/tmp/vioarm_proj10_lcr_meter")


def build_hex(phase_cal_samples: int | None = None) -> Path:
    WORK.mkdir(parents=True, exist_ok=True)
    elf = WORK / "stm32f103_lcr_meter.elf"
    hex_path = WORK / "stm32f103_lcr_meter.hex"
    cmd = [
        "arm-none-eabi-gcc",
        "-mcpu=cortex-m3",
        "-mthumb",
        "-O2",
        "-Wall",
        "-Wextra",
        "-ffreestanding",
        "-nostdlib",
        f"-T{FW_DIR / 'stm32f103_0800.ld'}",
    ]
    if phase_cal_samples is not None:
        cmd.append(f"-DPHASE_CAL_SAMPLES={phase_cal_samples}U")
    cmd += [
        str(FW_DIR / "stm32f103_lcr_meter.c"),
        "-o",
        str(elf),
    ]
    subprocess.run(cmd, check=True)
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

    wave = WORK / "lcr_meter.dat"
    cir = WORK / "proj10_lcr_meter.cir"
    cir.write_text(f"""* Project 10: 72 MHz STM32F103 Precision LCR / Impedance Meter
.model mcu d_cosim(simulation="{shim_link}"
+ lib_args=["stm32f103" "{hex_path}" "-" "PA0;PA1;PA2;PA3;PA4"] delay=1n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=30n t_fall=30n)
.model sw_dut SW(Ron=0.1 Roff=10Meg Vt=0.5 Vh=0.05)

* 1) MCU digital co-sim block (MUST precede viospice_jit)
a_mcu null [d_res d_cap d_ind d_sync d_maghi] null mcu
a_out [d_res d_cap d_ind d_sync d_maghi] [v_res v_cap v_ind v_sync v_maghi] d2a
Rpa0 v_res   0 100k
Rpa1 v_cap   0 100k
Rpa2 v_ind   0 100k
Rpa3 v_sync  0 100k
Rpa4 v_maghi 0 100k

* 2) DAC1 excitation sine wave (vioarm_dac0) & DAC2 phase telemetry (vioarm_dac1)
Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_exc jit_dac0
a_dac1 [v_zero] v_phase_dac jit_dac1
Rexc   v_exc 0 100k
Rphdac v_phase_dac 0 100k

* 3) Reference sense resistor (1 kOhm) + 1.65 V AC ground
Vmid v_mid 0 DC 1.65
Rsense v_exc v_dut 1k

* 4) VSWITCH phase control (0-1.8ms: R, 1.8-3.6ms: C, 3.6-5.4ms: L)
V_sw_r v_sw_r 0 PWL(0 1  1.79m 1  1.81m 0  5.4m 0)
V_sw_c v_sw_c 0 PWL(0 0  1.79m 0  1.81m 1  3.59m 1  3.61m 0  5.4m 0)
V_sw_l v_sw_l 0 PWL(0 0  3.59m 0  3.61m 1  5.4m 1)

* Phase 1: Pure 1 kOhm resistor
S_r  v_dut v_r_n v_sw_r 0 sw_dut
R_dut v_r_n v_mid 1k

* Phase 2: 100 nF capacitor (with tiny series DCR/ESR for smooth transient switching)
S_c  v_dut v_c_n v_sw_c 0 sw_dut
C_dut v_c_n v_mid 100n
R_cb v_c_n v_mid 1Meg

* Phase 3: 10 mH inductor (with realistic 5 Ohm coil DCR)
S_l  v_dut v_l_n v_sw_l 0 sw_dut
L_dut v_l_n v_l_dcr 10m
R_ldcr v_l_dcr v_mid 5

* 5) 2nd-order Sallen-Key unity-gain low-pass buffer (R1=R2=1k, C1=10n, C2=4.7n -> fc~23.2kHz, Q~0.73)
R_sk1 v_dut  v_sk_a 1k
R_sk2 v_sk_a v_sk_p 1k
C_sk1 v_sk_a v_sk_out 10n
C_sk2 v_sk_p v_mid 4.7n
E_sk  v_sk_out 0 v_sk_p v_sk_out 1000
R_sko v_sk_out 0 100k

* 6) VioARM ADC1 CH0 injection from Sallen-Key buffer output
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sk_out] v_adc_mon jit_adc0
Rm0 v_adc_mon 0 1Meg

.tran 2u 5.4m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_exc) v(v_sk_out) v(v_phase_dac) v(v_res) v(v_cap) v(v_ind) v(v_sync) v(v_maghi)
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
        raise RuntimeError(f"ngspice failed (rc={res.returncode}):\n{res.stderr[:500]}")
    return wave, dt


def dac2_to_deg(v: float) -> float:
    return (v - 1.65) * (90.0 / 1.15)


def main() -> None:
    hex_path = build_hex()
    wave, elapsed = run_sim(hex_path)
    arr = np.loadtxt(wave, skiprows=1)
    t = arr[:, 0]
    v_exc, v_adc, v_phdac, v_res, v_cap, v_ind, v_sync, v_maghi = [arr[:, 2 * i + 1] for i in range(8)]

    def avg_in(y: np.ndarray, t0: float, t1: float) -> float:
        m = (t >= t0) & (t <= t1)
        return float(np.mean(y[m]))

    def pp_in(y: np.ndarray, t0: float, t1: float) -> float:
        m = (t >= t0) & (t <= t1)
        return float(np.max(y[m]) - np.min(y[m]))

    # Settled measurement windows for each phase
    w1 = (1.0e-3, 1.75e-3)
    w2 = (2.8e-3, 3.55e-3)
    w3 = (4.6e-3, 5.35e-3)

    exc_pp = pp_in(v_exc, *w1)

    p1_pp = pp_in(v_adc, *w1)
    p1_phv = avg_in(v_phdac, *w1)
    p1_res = avg_in(v_res, *w1)
    p1_cap = avg_in(v_cap, *w1)
    p1_ind = avg_in(v_ind, *w1)
    p1_mag = avg_in(v_maghi, *w1)

    p2_pp = pp_in(v_adc, *w2)
    p2_phv = avg_in(v_phdac, *w2)
    p2_res = avg_in(v_res, *w2)
    p2_cap = avg_in(v_cap, *w2)
    p2_ind = avg_in(v_ind, *w2)
    p2_mag = avg_in(v_maghi, *w2)

    p3_pp = pp_in(v_adc, *w3)
    p3_phv = avg_in(v_phdac, *w3)
    p3_res = avg_in(v_res, *w3)
    p3_cap = avg_in(v_cap, *w3)
    p3_ind = avg_in(v_ind, *w3)
    p3_mag = avg_in(v_maghi, *w3)

    sync_edges = int(np.sum((v_sync[:-1] < 1.65) & (v_sync[1:] >= 1.65)))
    # Estimate DAC1 sine frequency from rising mid-rail crossings in Phase 1
    m_f = (t >= 0.3e-3) & (t <= 1.7e-3)
    t_f = t[m_f]
    v_f = v_exc[m_f]
    crossings = t_f[:-1][(v_f[:-1] < 1.65) & (v_f[1:] >= 1.65)]
    f_exc_hz = 1.0 / float(np.mean(np.diff(crossings))) if len(crossings) >= 2 else 0.0

    print(f"\n=== Project 10: 72 MHz STM32F103 Precision LCR / Impedance Meter ({hex_path.stat().st_size} B .hex, {elapsed:.2f} s) ===")
    print(f"  DAC1 Excitation (vioarm_dac0) : {exc_pp:.3f} Vpp @ {f_exc_hz:.1f} Hz | SYNC_FRAME rising edges = {sync_edges}")
    print(f"  Phase 1 (R = 1 kOhm)          : V_adc={p1_pp:.3f} Vpp, DAC2={p1_phv:.3f} V ({dac2_to_deg(p1_phv):+5.1f} deg), "
          f"RES={p1_res:.2f} V, CAP={p1_cap:.2f} V, IND={p1_ind:.2f} V, MAG_HI={p1_mag:.2f} V")
    print(f"  Phase 2 (C = 100 nF)          : V_adc={p2_pp:.3f} Vpp, DAC2={p2_phv:.3f} V ({dac2_to_deg(p2_phv):+5.1f} deg), "
          f"RES={p2_res:.2f} V, CAP={p2_cap:.2f} V, IND={p2_ind:.2f} V, MAG_HI={p2_mag:.2f} V")
    print(f"  Phase 3 (L = 10 mH)           : V_adc={p3_pp:.3f} Vpp, DAC2={p3_phv:.3f} V ({dac2_to_deg(p3_phv):+5.1f} deg), "
          f"RES={p3_res:.2f} V, CAP={p3_cap:.2f} V, IND={p3_ind:.2f} V, MAG_HI={p3_mag:.2f} V")

    # Plot 5-panel engineering chart inside /tmp
    out_png = WORK / "proj10_stm32_lcr_meter.png"
    plt.style.use("dark_background")
    fig, axes = plt.subplots(5, 1, figsize=(13, 11), dpi=130, sharex=True)
    fig.patch.set_facecolor("#0d1117")
    t_ms = t * 1e3
    panels = [
        ("1. DAC1 DDS Sine Excitation (vioarm_dac0, 1.65 +/- 1.0 V)", [(v_exc, "V_exc (V)", "#58a6ff")]),
        ("2. Sallen-Key Buffered DUT Voltage -> ADC1 CH0 (vioarm_adc0)", [(v_adc, "V_sk_out (V)", "#facc15")]),
        ("3. DAC2 Synchronous I/Q Phase Telemetry (0.5V=-90°, 1.65V=0°, 2.8V=+90°)", [(v_phdac, "DAC2 Phase (V)", "#d2a8ff")]),
        ("4. DUT Classification Flags: RES (PA0), CAP (PA1), IND (PA2)", [
            (v_res, "FLAG_RES (PA0)", "#3fb950"),
            (v_cap, "FLAG_CAP (PA1)", "#22d3ee"),
            (v_ind, "FLAG_IND (PA2)", "#f78166"),
        ]),
        ("5. Frame Sync (PA3) & Magnitude High Flag (PA4)", [
            (v_sync, "SYNC_FRAME (PA3)", "#94a3b8"),
            (v_maghi, "MAG_HIGH (PA4)", "#f59e0b"),
        ]),
    ]
    for ax, (title, traces) in zip(axes, panels):
        ax.set_facecolor("#161b22")
        for y, lbl, col in traces:
            ax.plot(t_ms, y, label=lbl, color=col, linewidth=1.35)
        ax.axvline(1.8, color="#6e7681", linestyle=":", linewidth=1.0)
        ax.axvline(3.6, color="#6e7681", linestyle=":", linewidth=1.0)
        ax.set_title(title, fontsize=10, fontweight="bold", color="#f0f6fc", loc="left")
        ax.grid(True, color="#30363d", linestyle="--", linewidth=0.5, alpha=0.6)
        ax.legend(loc="upper right", fontsize=8, framealpha=0.7, facecolor="#0d1117", edgecolor="#30363d")
    axes[-1].set_xlabel("Time (ms)", fontsize=9.5, color="#c9d1d9")
    fig.suptitle(
        "VioARM + VioMATRIXC: 72 MHz STM32F103 Precision LCR / Impedance Meter (DDS DAC1 + Sallen-Key + DMA1 + I/Q)",
        fontsize=12.5, fontweight="bold", color="#f0f6fc", y=0.992,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.978])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"  Chart saved to {out_png}")

    # Assertions
    assert 1.80 <= exc_pp <= 2.20, f"DAC1 excitation Vpp out of range: {exc_pp}"
    assert 2000.0 <= f_exc_hz <= 8000.0, f"Unexpected excitation frequency: {f_exc_hz}"
    assert sync_edges >= 6, f"Too few I/Q sync frames: {sync_edges}"
    assert p1_res > 3.0 and p1_cap < 0.3 and p1_ind < 0.3, f"Phase 1 (R) misclassified: R={p1_res}, C={p1_cap}, L={p1_ind}"
    assert p2_cap > 3.0 and p2_res < 0.3 and p2_ind < 0.3, f"Phase 2 (C) misclassified: R={p2_res}, C={p2_cap}, L={p2_ind}"
    assert p3_ind > 3.0 and p3_res < 0.3 and p3_cap < 0.3, f"Phase 3 (L) misclassified: R={p3_res}, C={p3_cap}, L={p3_ind}"
    assert p2_phv < 1.35 < p1_phv < 1.95 < p3_phv, f"DAC2 phase ordering failed: C={p2_phv}, R={p1_phv}, L={p3_phv}"
    assert p1_mag > 3.0 and p2_mag < 0.3 and p3_mag > 3.0, f"Magnitude flag failed: R={p1_mag}, C={p2_mag}, L={p3_mag}"
    assert elapsed < 5.0, f"Wall time exceeded 5s budget: {elapsed:.2f} s"
    print("\nPROJECT 10 STM32F103 PRECISION LCR METER PASSED ALL ASSERTIONS!")


if __name__ == "__main__":
    main()
