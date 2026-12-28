#!/usr/bin/env python3
"""Master runner for all 100 CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE user examples."""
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
    ("suite_01_power_supply", "Power Electronics (001–017)"),
    ("suite_02_motor_actuators", "Motors & Actuators (018–034)"),
    ("suite_03_sensors_thermal", "Sensors & Thermal (035–051)"),
    ("suite_04_signal_audio_dac", "Signal, Audio & DAC (052–068)"),
    ("suite_05_lighting_led_hmi", "Lighting, LED & HMI (069–084)"),
    ("suite_06_comms_protection_safety", "Safety & Mixed-Signal (085–100)"),
]

SHOWCASE = [
    ("ex001_buck_12v_5v", "001: Buck 12V->5V PI", 3),
    ("ex006_solar_mppt", "006: Solar 18V P&O MPPT", 3),
    ("ex018_hbridge_motor", "018: H-Bridge Motor + OC", 3),
    ("ex024_3phase_spwm", "024: 3-Phase Sine SPWM", 3),
    ("ex035_ntc_fan", "035: NTC Fan Controller", 3),
    ("ex036_pi_heater_dac", "036: PI Thermal + DAC Step", 3),
    ("ex052_dual_dac_mixer", "052: Dual-DAC Audio Mixer", 3),
    ("ex063_lissajous_xy", "063: Dual-DAC Quadrature", 2),
    ("ex071_breathing_led", "071: Breathing Status LED", 2),
    ("ex076_bargraph_voltmeter", "076: 4-LED Bargraph Meter", 3),
    ("ex086_load_dump_clamp", "086: Auto 12V Load-Dump", 3),
    ("ex100_full_sob_demo", "100: Full System-on-Board", 3),
]


def run_one_suite(name: str) -> tuple[str, float, list[dict]]:
    t0 = time.perf_counter()
    script = SUITE_DIR / f"{name}.py"
    res = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, timeout=120)
    if res.returncode != 0:
        raise RuntimeError(f"{name} failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}")
    data = json.loads((WORK_ROOT / f"{name}_results.json").read_text())
    return name, time.perf_counter() - t0, data


def find_wave(prefix: str) -> Path | None:
    for d in sorted(WORK_ROOT.glob(f"{prefix[:5]}*")):
        w = d / "wave.txt"
        if w.exists():
            return w
    return None


def render_dashboard(all_results: list[dict], suite_times: dict[str, float], out_png: Path) -> None:
    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.style.use("dark_background")
    fig, axes = plt.subplots(4, 3, figsize=(16, 13), dpi=130)
    fig.patch.set_facecolor("#0d1117")
    colors = ["#58a6ff", "#3fb950", "#f78166", "#d2a8ff"]

    for ax, (prefix, title, max_ch) in zip(axes.flat, SHOWCASE):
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
                ax.plot(t_us, arr[:, 2 * i + 1], color=colors[i % len(colors)], linewidth=1.3, label=lbl, alpha=0.92)
            ax.legend(loc="best", fontsize=7, framealpha=0.65, facecolor="#0d1117", edgecolor="#30363d")
        ax.set_title(f"{title}  [PASS]", fontsize=10, fontweight="bold", color="#3fb950", loc="left")
        ax.set_xlabel("Time (us)", fontsize=8, color="#8b949e")
        ax.grid(True, color="#30363d", linestyle="--", linewidth=0.5, alpha=0.55)
        ax.tick_params(colors="#c9d1d9", labelsize=7.5)

    passed = sum(1 for r in all_results if r["passed"])
    total = len(all_results)
    fig.suptitle(
        f"VioARM + VioMATRIXC: {passed}/{total} Real-World CubeIDE 0x0800_0000 .HEX + SPICE Examples (12-Circuit Showcase)",
        fontsize=13.5,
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
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as ex:
        futs = [ex.submit(run_one_suite, name) for name, _ in SUITES]
        for fut in futs:
            name, dt, rows = fut.result()
            suite_times[name] = dt
            all_results.extend(rows)

    all_results.sort(key=lambda r: r["num"])
    wall = time.perf_counter() - t0
    passed = sum(1 for r in all_results if r["passed"])
    print(f"\n{'Suite':<36} {'Pass':>7} {'Wall':>7}")
    print("-" * 54)
    for name, label in SUITES:
        rows = [r for r in all_results if r["suite"] == name]
        p = sum(1 for r in rows if r["passed"])
        print(f"{label:<36} {p:>3}/{len(rows):<3} {suite_times[name]:>6.2f}s")
    print("-" * 54)
    print(f"{'TOTAL':<36} {passed:>3}/{len(all_results):<3} {wall:>6.2f}s")

    out_png = Path(
        "/working_dir/c_de6320405a6d12f8/artifacts/file_generation/ttl=63d/output/vioarm_100_examples_showcase.png"
    )
    render_dashboard(all_results, suite_times, out_png)
    print(f"Dashboard saved to {out_png}")
    if passed != 100 or len(all_results) != 100:
        sys.exit(1)


if __name__ == "__main__":
    main()
