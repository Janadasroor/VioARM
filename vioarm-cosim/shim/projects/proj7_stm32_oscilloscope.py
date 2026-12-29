#!/usr/bin/env python3
"""Project 7: Real 72 MHz STM32F103 Hardware Digital Oscilloscope + SPICE Analog Front-End (AFE).

Compiles `fw/stm32f103_oscilloscope.c` to a CubeIDE 0x0800_0000 `.hex` image and
co-simulates it live in VioMATRIXC SPICE wired to a complete Analog Front-End:
  - Phase 1 (0.0 - 1.4 ms): Small 0.40 Vpp 4 kHz sine riding on +2.0 V DC offset
      -> Firmware detects DC offset, engages AC coupling relay (PA0), and auto-ranges PGA to 4x!
  - Phase 2 (1.4 - 2.6 ms): Large 14.0 Vpp (+/-7 V) 4 kHz sine wave
      -> Firmware auto-ranges PGA down to 1x and engages 10:1 resistive attenuator (PA1)!
  - Phase 3 (2.6 - 3.4 ms): +/-22 V over-voltage surge
      -> Dual Schottky clamp diodes protect ADC pin (0..3.3 V) and firmware trips CLIP_OVP (PA6)!
  - Throughout: DAC1 (vioarm_dac0 = 1.85 V) sets external hardware trigger comparator threshold
      driving PB0 -> PA5 TRIG_LED; PA4 outputs 2.5 kHz probe-compensation calibration square wave.
"""
from __future__ import annotations

import os
import subprocess
import sys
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
WORK = Path("/tmp/vioarm_proj7_oscilloscope")


def build_hex() -> Path:
    WORK.mkdir(parents=True, exist_ok=True)
    elf = WORK / "stm32f103_oscilloscope.elf"
    hex_path = WORK / "stm32f103_oscilloscope.hex"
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
            str(FW_DIR / "stm32f103_oscilloscope.c"),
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

    wave = WORK / "oscilloscope_afe.dat"
    cir = WORK / "proj7_oscilloscope.cir"
    cir.write_text(f"""* Project 7: Real 72 MHz STM32F103 Hardware Oscilloscope + SPICE Analog Front-End (AFE)
.model mcu d_cosim(simulation="{shim_link}"
+ lib_args=["stm32f103" "{hex_path}" "PB0" "PA0;PA1;PA2;PA3;PA4;PA5;PA6"] delay=1n)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=30n t_fall=30n)
.model sw_relay SW(Ron=0.5 Roff=10Meg Vt=1.65 Vh=0.1)
.model d_schottky D(Is=1e-6 N=1.05 Rs=1.0)

* 1) MCU digital co-sim block (MUST precede viospice_jit)
a_in  [v_trig_comp] [d_pb0] a2d
a_mcu [d_pb0] [d_ac d_att d_g0 d_g1 d_cal d_trig d_clip] null mcu
a_out [d_ac d_att d_g0 d_g1 d_cal d_trig d_clip] [v_ac v_att v_g0 v_g1 v_cal v_trig_led v_clip] d2a
Rpa0 v_ac       0 100k
Rpa1 v_att      0 100k
Rpa2 v_g0       0 100k
Rpa3 v_g1       0 100k
Rpa4 v_cal      0 100k
Rpa5 v_trig_led 0 100k
Rpa6 v_clip     0 100k

* 2) DAC1 hardware trigger threshold (1.85 V)
Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_trig_ref jit_dac0
Rtr v_trig_ref 0 100k

* 3) 3-Phase Signal Under Test (DUT Probe Input):
*    0.0-1.4ms: +2.0V DC + 0.25Vpk 4kHz sine (tests AC coupling + PGA 4x auto-range)
*    1.4-2.6ms: 7.0Vpk (14 Vpp) 4kHz sine    (tests 10:1 attenuator + PGA 1x)
*    2.6-3.4ms: 22.0Vpk (44 Vpp) 4kHz surge  (tests Schottky clamp + CLIP_OVP alarm)
V_s1 v_s1 0 SIN(0 1 4k)
V_p1 v_p1 0 PWL(0 1  1.39m 1  1.41m 0  3.4m 0)
V_p2 v_p2 0 PWL(0 0  1.39m 0  1.41m 1  2.59m 1  2.61m 0  3.4m 0)
V_p3 v_p3 0 PWL(0 0  2.59m 0  2.61m 1  3.4m 1)
B_dut v_dut 0 V = V(v_p1)*(2.0 + 0.25*V(v_s1)) + V(v_p2)*(7.0*V(v_s1)) + V(v_p3)*(22.0*V(v_s1))
Rdut v_dut 0 1Meg

* 4) Relay-Switched AC/DC Coupling Stage (PA0 = 1 -> AC coupled via 10nF + 10k)
C_ac  v_dut v_ac_node 10n
R_ac  v_ac_node 0 10k
B_inv_ac v_dc_en 0 V = 3.3 - V(v_ac)
S_dc  v_dut     v_coup v_dc_en 0 sw_relay
S_ac  v_ac_node v_coup v_ac    0 sw_relay
R_cp  v_coup 0 1Meg

* 5) Relay-Switched 10:1 Input Attenuator (PA1 = 1 -> 1/10 resistive divider)
R_a1  v_coup v_att10 90k
R_a2  v_att10 0 10k
B_inv_att v_x1_en 0 V = 3.3 - V(v_att)
S_x1  v_coup  v_pre v_x1_en 0 sw_relay
S_x10 v_att10 v_pre v_att   0 sw_relay
R_pre v_pre 0 1Meg

* 6) Programmable Gain Amplifier (PGA: 1x, 2x, 4x via PA3:PA2) centered at 1.65 V mid-rail
B_gain v_gain_code 0 V = u(V(v_g0) - 1.65) + 2*u(V(v_g1) - 1.65)
B_pga  v_pga_raw 0 V = 1.65 + V(v_pre) * (1 + u(V(v_gain_code) - 0.5) + 2*u(V(v_gain_code) - 1.5))

* 7) Dual-Schottky Input Protection Clamp to 3.3 V / GND protecting STM32 ADC1 CH0
R_prot v_pga_raw v_adc_in 470
V_3v3  v_3v3 0 DC 3.3
D_hi   v_adc_in v_3v3 d_schottky
D_lo   0 v_adc_in d_schottky

* 8) External Hardware Analog Trigger Comparator (v_adc_in > v_trig_ref -> PB0)
B_comp v_trig_comp 0 V = 3.3 * (0.5 + 0.5 * tanh(40 * (V(v_adc_in) - V(v_trig_ref))))
R_cmp  v_trig_comp 0 100k

* 9) VioARM ADC1 CH0 injection
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_adc_in] v_adc_mon jit_adc0
Rm0 v_adc_mon 0 1Meg

.tran 2u 3.4m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dut) v(v_adc_in) v(v_trig_ref) v(v_ac) v(v_att) v(v_gain_code) v(v_trig_led) v(v_clip) v(v_cal)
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


def main() -> None:
    hex_path = build_hex()
    wave, elapsed = run_sim(hex_path)
    arr = np.loadtxt(wave, skiprows=1)
    t = arr[:, 0]
    v_dut, v_adc, v_tref, v_ac, v_att, v_gcode, v_tled, v_clip, v_cal = [arr[:, 2 * i + 1] for i in range(9)]

    def avg_in(y: np.ndarray, t0: float, t1: float) -> float:
        m = (t >= t0) & (t <= t1)
        return float(np.mean(y[m]))

    def max_in(y: np.ndarray, t0: float, t1: float) -> float:
        m = (t >= t0) & (t <= t1)
        return float(np.max(y[m]))

    def min_in(y: np.ndarray, t0: float, t1: float) -> float:
        m = (t >= t0) & (t <= t1)
        return float(np.min(y[m]))

    tref_v = avg_in(v_tref, 0.5e-3, 3.3e-3)
    p1_ac = avg_in(v_ac, 0.9e-3, 1.35e-3)
    p1_gain = avg_in(v_gcode, 0.9e-3, 1.35e-3)
    p1_adc_pp = max_in(v_adc, 0.9e-3, 1.35e-3) - min_in(v_adc, 0.9e-3, 1.35e-3)

    p2_att = avg_in(v_att, 2.0e-3, 2.55e-3)
    p2_gain = avg_in(v_gcode, 2.0e-3, 2.55e-3)
    p2_adc_pp = max_in(v_adc, 2.0e-3, 2.55e-3) - min_in(v_adc, 2.0e-3, 2.55e-3)

    p3_clip = max_in(v_clip, 2.9e-3, 3.35e-3)
    p3_adc_max = max_in(v_adc, 2.6e-3, 3.4e-3)
    p3_adc_min = min_in(v_adc, 2.6e-3, 3.4e-3)
    trig_max = max_in(v_tled, 0.5e-3, 3.3e-3)
    cal_edges = int(np.sum((v_cal[:-1] < 1.65) & (v_cal[1:] >= 1.65)))

    print(f"\n=== Project 7: Real 72 MHz STM32F103 Hardware Oscilloscope ({hex_path.stat().st_size} B .hex, {elapsed:.2f} s) ===")
    print(f"  DAC1 Hardware Trigger Ref : {tref_v:.3f} V (expected ~1.85 V) | TRIG_LED peak = {trig_max:.2f} V")
    print(f"  Phase 1 (2V DC + 0.5Vpp)  : AC_COUP={p1_ac:.2f} V, PGA_code={p1_gain:.2f} (4x=2), ADC_Vpp={p1_adc_pp:.2f} V")
    print(f"  Phase 2 (14 Vpp +/-7V)    : ATTEN_10X={p2_att:.2f} V, PGA_code={p2_gain:.2f} (1x=0), ADC_Vpp={p2_adc_pp:.2f} V")
    print(f"  Phase 3 (44 Vpp +/-22V)   : CLIP_OVP={p3_clip:.2f} V, Clamped ADC=[{p3_adc_min:.2f}, {p3_adc_max:.2f}] V")
    print(f"  Probe Cal Output (PA4)    : {cal_edges} rising edges (~2.5 kHz)")

    # Plot 5-panel engineering chart
    out_png = Path(
        "/working_dir/c_de6320405a6d12f8/artifacts/file_generation/ttl=63d/output/proj7_stm32_oscilloscope.png"
    )
    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.style.use("dark_background")
    fig, axes = plt.subplots(5, 1, figsize=(13, 11), dpi=130, sharex=True)
    fig.patch.set_facecolor("#0d1117")
    t_ms = t * 1e3
    panels = [
        ("1. Probe Input Signal Under Test (0.5 Vpp+2V DC -> 14 Vpp -> 44 Vpp Surge)", [(v_dut, "V_dut (V)", "#58a6ff")]),
        ("2. Conditioned & Schottky-Clamped ADC1 CH0 Input vs. DAC1 Trigger Ref", [(v_adc, "V_adc_in (V)", "#facc15"), (v_tref, "DAC1 Trig Ref (1.85V)", "#f87171")]),
        ("3. Auto-Range Relay Controls: AC Coupling (PA0) & 10:1 Attenuator (PA1)", [(v_ac, "AC_COUP (PA0)", "#3fb950"), (v_att, "ATTEN_10X (PA1)", "#f78166")]),
        ("4. Auto-Range PGA Gain Code (0=1x, 1=2x, 2=4x) & Probe Cal Output (PA4)", [(v_gcode, "PGA Code (PA3:PA2)", "#d2a8ff"), (v_cal * 0.5, "CAL 2.5kHz (0.5x)", "#22d3ee")]),
        ("5. Hardware Comparator Trigger LED (PA5) & Over-Voltage Clip Alarm (PA6)", [(v_tled, "TRIG_LED (PA5)", "#34d399"), (v_clip, "CLIP_OVP (PA6)", "#f85149")]),
    ]
    for ax, (title, traces) in zip(axes, panels):
        ax.set_facecolor("#161b22")
        for y, lbl, col in traces:
            ax.plot(t_ms, y, label=lbl, color=col, linewidth=1.35)
        ax.axvline(1.4, color="#6e7681", linestyle=":", linewidth=1.0)
        ax.axvline(2.6, color="#6e7681", linestyle=":", linewidth=1.0)
        ax.set_title(title, fontsize=10, fontweight="bold", color="#f0f6fc", loc="left")
        ax.grid(True, color="#30363d", linestyle="--", linewidth=0.5, alpha=0.6)
        ax.legend(loc="upper right", fontsize=8, framealpha=0.7, facecolor="#0d1117", edgecolor="#30363d")
    axes[-1].set_xlabel("Time (ms)", fontsize=9.5, color="#c9d1d9")
    fig.suptitle(
        "VioARM + VioMATRIXC: Real 72 MHz STM32F103 Hardware Oscilloscope (AFE + PGA + 10:1 Atten + DAC Trigger + DMA1)",
        fontsize=12.5, fontweight="bold", color="#f0f6fc", y=0.992,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.978])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"Chart saved to {out_png}")

    assert 1.80 <= tref_v <= 1.90, f"DAC1 trigger ref out of range: {tref_v}"
    assert p1_ac > 3.0, f"Phase 1 AC coupling did not engage: {p1_ac}"
    assert p1_gain >= 1.5, f"Phase 1 PGA did not auto-range up to 4x: {p1_gain}"
    assert p2_att > 3.0, f"Phase 2 10:1 attenuator did not engage: {p2_att}"
    assert p2_gain < 0.5, f"Phase 2 PGA did not step down to 1x: {p2_gain}"
    assert p3_clip > 3.0, f"Phase 3 OVP clip alarm did not trip: {p3_clip}"
    assert -0.6 <= p3_adc_min and p3_adc_max <= 3.9, f"Schottky clamp failed: [{p3_adc_min}, {p3_adc_max}]"
    assert trig_max > 3.0 and cal_edges >= 6, f"Trigger/Cal failed: trig={trig_max}, cal={cal_edges}"
    print("\nPROJECT 7 REAL STM32 HARDWARE OSCILLOSCOPE PASSED ALL ASSERTIONS!")


if __name__ == "__main__":
    main()
