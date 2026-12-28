#!/usr/bin/env python3
"""Master runner for ALL 300 CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE examples (Suites 1-14)."""
from __future__ import annotations

import concurrent.futures
import json
import subprocess
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
WORK_ROOT = Path("/tmp/vioarm_examples_100")

SUITES = [
    ("suite_01_power_supply",            "01. Power Electronics & DC-DC (001-017)"),
    ("suite_02_motor_actuators",         "02. Motors, H-Bridges & Actuators (018-034)"),
    ("suite_03_sensors_thermal",         "03. Sensors & Thermal Control (035-051)"),
    ("suite_04_signal_audio_dac",        "04. Signal Gen, Audio & DAC (052-068)"),
    ("suite_05_lighting_led_hmi",        "05. Lighting, LED Drivers & HMI (069-084)"),
    ("suite_06_comms_protection_safety", "06. Safety & Mixed-Signal Logic (085-100)"),
    ("suite_07_battery_bms_ev",          "07. Battery BMS & EV Charging (101-125)"),
    ("suite_08_automotive_ecu",          "08. Automotive ECU & Powertrain (126-150)"),
    ("suite_09_industrial_plc",          "09. Industrial PLC & Automation (151-175)"),
    ("suite_10_medical_biomed",          "10. Medical & Lab Instruments (176-200)"),
    ("suite_11_audio_synth_dsp",         "11. Audio Synth & Analog DSP (201-225)"),
    ("suite_12_rf_comms_timing",         "12. RF Comms & Digital Timing (226-250)"),
    ("suite_13_home_iot_agri",           "13. Smart Home, IoT & Agri (251-275)"),
    ("suite_14_robotics_aero_test",      "14. Robotics, Aero & ATE (276-300)"),
]

SHOWCASE_200 = [
    ("ex106", "106: Coulomb-Counter SoC", 3),
    ("ex121", "121: Charge-Pump Gate Supply", 3),
    ("ex129", "129: Ignition Coil Dwell & Spark", 2),
    ("ex141", "141: Power-Mirror H-Bridge", 3),
    ("ex154", "154: Conveyor VFD Soft-Ramp", 2),
    ("ex161", "161: Industrial 0-10V Output", 2),
    ("ex176", "176: ECG R-Peak Detector", 2),
    ("ex195", "195: TENS Biphasic Stimulator", 2),
    ("ex201", "201: Guitar Fuzz Clipper", 3),
    ("ex217", "217: Karplus-Strong Pluck", 2),
    ("ex227", "227: SPI Mode-0 Master Burst", 3),
    ("ex234", "234: IR NEC 38kHz Burst", 2),
    ("ex256", "256: Coffee-Maker PI Brew", 2),
    ("ex273", "273: Wine-Cooler Peltier", 2),
    ("ex291", "291: ATE Zener Breakdown", 2),
    ("ex300", "300: Grand Finale Spacecraft EPS", 3),
]


def run_one_suite(name: str) -> tuple[str, float, list[dict]]:
    t0 = time.perf_counter()
    script = SUITE_DIR / f"{name}.py"
    res = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, timeout=180)
    if res.returncode != 0:
        raise RuntimeError(f"{name} failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}")
    data = json.loads((WORK_ROOT / f"{name}_results.json").read_text())
    return name, time.perf_counter() - t0, data


def find_wave(prefix: str) -> Path | None:
    for d in sorted(WORK_ROOT.glob(f"{prefix}*")):
        w = d / "wave.txt"
        if w.exists():
            return w
    return None


def render_dashboard(all_results: list[dict], out_png: Path) -> None:
    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.style.use("dark_background")
    fig, axes = plt.subplots(4, 4, figsize=(18, 13.5), dpi=130)
    fig.patch.set_facecolor("#0d1117")
    colors = ["#58a6ff", "#3fb950", "#f78166", "#d2a8ff"]

    for ax, (prefix, title, max_ch) in zip(axes.flat, SHOWCASE_200):
        ax.set_facecolor("#161b22")
        wpath = find_wave(prefix)
        if wpath and wpath.exists():
            arr = np.loadtxt(wpath, skiprows=1)
            if arr.ndim == 1:
                arr = arr[None, :]
            t_us = arr[:, 0] * 1e6
            header_cols = wpath.read_text().splitlines()[0].split()
            n_cols = min(max_ch, arr.shape[1] // 2)
            for i in range(n_cols):
                lbl = header_cols[2 * i + 1] if 2 * i + 1 < len(header_cols) else f"ch{i}"
                ax.plot(t_us, arr[:, 2 * i + 1], color=colors[i % len(colors)], linewidth=1.25, label=lbl, alpha=0.92)
            ax.legend(loc="best", fontsize=6.5, framealpha=0.65, facecolor="#0d1117", edgecolor="#30363d")
        ax.set_title(f"{title} [PASS]", fontsize=9.2, fontweight="bold", color="#3fb950", loc="left")
        ax.set_xlabel("Time (us)", fontsize=7.5, color="#8b949e")
        ax.grid(True, color="#30363d", linestyle="--", linewidth=0.45, alpha=0.55)
        ax.tick_params(colors="#c9d1d9", labelsize=7)

    passed = sum(1 for r in all_results if r["passed"])
    total = len(all_results)
    fig.suptitle(
        f"VioARM + VioMATRIXC: {passed}/{total} Real-World CubeIDE 0x0800_0000 .HEX + SPICE Examples (Suites 7-14 Showcase)",
        fontsize=14,
        fontweight="bold",
        color="#f0f6fc",
        y=0.992,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.975])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> None:
    t0 = time.perf_counter()
    all_results: list[dict] = []
    suite_times: dict[str, float] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as ex:
        futs = [ex.submit(run_one_suite, name) for name, _ in SUITES]
        for fut in futs:
            name, dt, rows = fut.result()
            suite_times[name] = dt
            all_results.extend(rows)

    all_results.sort(key=lambda r: r["num"])
    wall = time.perf_counter() - t0
    passed = sum(1 for r in all_results if r["passed"])
    print(f"\n{'Suite':<46} {'Pass':>7} {'Wall':>7}")
    print("-" * 64)
    for name, label in SUITES:
        rows = [r for r in all_results if r["suite"] == name]
        p = sum(1 for r in rows if r["passed"])
        print(f"{label:<46} {p:>3}/{len(rows):<3} {suite_times[name]:>6.2f}s")
    print("-" * 64)
    print(f"{'TOTAL (ALL 14 SUITES)':<46} {passed:>3}/{len(all_results):<3} {wall:>6.2f}s")

    out_png = Path(
        "/working_dir/c_de6320405a6d12f8/artifacts/file_generation/ttl=63d/output/vioarm_300_examples_showcase.png"
    )
    render_dashboard(all_results, out_png)
    print(f"Dashboard saved to {out_png}")
    if passed != 300 or len(all_results) != 300:
        sys.exit(1)


if __name__ == "__main__":
    main()
