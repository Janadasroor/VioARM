#!/usr/bin/env python3
"""Project 8: Real 72 MHz STM32F103 Digital Synchronous Buck-Boost SMPS.

Compiles `fw/stm32f103_buck_boost.c` to a CubeIDE 0x0800_0000 `.hex` image and
co-simulates it live in VioMATRIXC SPICE wired to a non-inverting 2-switch
Buck-Boost power stage:
  - Phase 1 (0.0 - 2.5 ms): V_in = 18.0 V (Buck mode, MODE=0, DAC1=1.20 V)
      -> M_buck (IRFZ44N) switches at 50 kHz, M_boost OFF; regulates V_out = 12.0 V.
  - Step  (2.5 - 2.6 ms): V_in steps down 18.0 V -> 7.0 V
      -> Hardware comparator triggers PB0 -> firmware switches to Boost mode (MODE=1, DAC1=2.40 V).
  - Phase 2 (2.6 - 5.5 ms): V_in = 7.0 V (Boost mode, MODE=1, DAC1=2.40 V)
      -> M_buck held ON, M_boost (IRFZ44N) switches at 50 kHz; regulates V_out = 12.0 V.
  - Real IRFZ44N VDMOS switches, Schottky diodes, L=100uH (80mOhm ESR), C=220uF (50mOhm ESR),
    6:1 voltage divider -> ADC1 CH0 (circular DMA1_CH1), PG (PA3) & MODE (PA2) status GPIOs.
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
WORK = Path("/tmp/vioarm_proj8_buck_boost")


def build_hex() -> Path:
    WORK.mkdir(parents=True, exist_ok=True)
    elf = WORK / "stm32f103_buck_boost.elf"
    hex_path = WORK / "stm32f103_buck_boost.hex"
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
            str(FW_DIR / "stm32f103_buck_boost.c"),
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

    wave = WORK / "buck_boost.dat"
    cir = WORK / "proj8_buck_boost.cir"
    cir.write_text(f"""* Project 8: Real 72 MHz STM32F103 Digital Synchronous Buck-Boost SMPS
.model mcu d_cosim(simulation="{shim_link}"
+ lib_args=["stm32f103" "{hex_path}" "PB0" "PA0;PA1;PA2;PA3"] delay=1n)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=25n t_fall=25n)
.model d_schottky D(Is=5e-5 N=1.05 Rs=0.03)
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
.options method=gear reltol=5e-3

* 1) MCU digital co-sim block (MUST precede viospice_jit)
a_in  [v_mode_comp] [d_pb0] a2d
a_mcu [d_pb0] [d_buck d_boost d_mode d_pg] null mcu
a_out [d_buck d_boost d_mode d_pg] [v_pa0 v_pa1 v_mode v_pg] d2a
Rpa0 v_pa0  0 100k
Rpa1 v_pa1  0 100k
Rpa2 v_mode 0 100k
Rpa3 v_pg   0 100k

* 2) DAC1 mode/reference telemetry (1.20 V = Buck, 2.40 V = Boost)
Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac_tel jit_dac0
Rdtel v_dac_tel 0 100k

* 3) Input supply rail: 18 V (Buck) -> 7 V (Boost) step at t = 2.5 ms
V_in v_in 0 PWL(0 18  2.45m 18  2.55m 7  5.5m 7)

* Hardware Vin mode comparator -> PB0 (1 when Vin < 12.0 V -> Boost mode)
B_mcomp v_mode_comp 0 V = 3.3 * (0.5 + 0.5 * tanh(10 * (12.0 - V(v_in))))
R_mcmp  v_mode_comp 0 100k

* 4) Isolated 12 V gate drivers for IRFZ44N VDMOS switches (smooth tanh)
B_gbuck  g_buck_drv v_sw1 V = 6 * (1 + tanh(4 * (V(v_pa0) - 1.65)))
Rg_buck  g_buck_drv g_buck 10
B_gboost g_boost_drv 0    V = 6 * (1 + tanh(4 * (V(v_pa1) - 1.65)))
Rg_boost g_boost_drv g_boost 10

* 5) Non-inverting 2-switch Buck-Boost Power Stage (IRFZ44N + Schottky + L/C + ESR)
M_buck  v_in  g_buck  v_sw1 v_sw1 IRFZ44N
D_buck  0     v_sw1   d_schottky

R_esr_l v_sw1 v_la    0.08
L_f     v_la  v_sw2   100u

M_boost v_sw2 g_boost 0     0     IRFZ44N
D_boost v_sw2 v_out   d_schottky

C_f     v_out v_cout  220u
R_esr_c v_cout 0      0.05
R_load  v_out 0       12

* 6) 6:1 Voltage Divider Feedback (12.0 V -> 2.00 V) into STM32F103 ADC1 CH0
R_fb1 v_out   v_sense 50k
R_fb2 v_sense 0       10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sense] v_adc_mon jit_adc0
Rm0 v_adc_mon 0 1Meg

.ic v(v_out)=12.0 v(v_cout)=0.0
.tran 1u 5.5m 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_out) i(L_f) v(v_mode) v(v_pg) v(v_dac_tel)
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
    v_in, v_out, i_l, v_mode, v_pg, v_dac = [arr[:, 2 * i + 1] for i in range(6)]

    def avg_in(y: np.ndarray, t0: float, t1: float) -> float:
        m = (t >= t0) & (t <= t1)
        return float(np.mean(y[m]))

    def pp_in(y: np.ndarray, t0: float, t1: float) -> float:
        m = (t >= t0) & (t <= t1)
        return float(np.max(y[m]) - np.min(y[m]))

    buck_vin = avg_in(v_in, 1.5e-3, 2.4e-3)
    buck_vout = avg_in(v_out, 1.5e-3, 2.4e-3)
    buck_rip = pp_in(v_out, 1.5e-3, 2.4e-3)
    buck_il = avg_in(i_l, 1.5e-3, 2.4e-3)
    buck_mode = avg_in(v_mode, 1.5e-3, 2.4e-3)
    buck_pg = avg_in(v_pg, 1.5e-3, 2.4e-3)
    buck_dac = avg_in(v_dac, 1.5e-3, 2.4e-3)

    boost_vin = avg_in(v_in, 4.5e-3, 5.45e-3)
    boost_vout = avg_in(v_out, 4.5e-3, 5.45e-3)
    boost_rip = pp_in(v_out, 4.5e-3, 5.45e-3)
    boost_il = avg_in(i_l, 4.5e-3, 5.45e-3)
    boost_mode = avg_in(v_mode, 4.5e-3, 5.45e-3)
    boost_pg = avg_in(v_pg, 4.5e-3, 5.45e-3)
    boost_dac = avg_in(v_dac, 4.5e-3, 5.45e-3)

    print(f"\n=== Project 8: Real 72 MHz STM32F103 Synchronous Buck-Boost SMPS ({hex_path.stat().st_size} B .hex, {elapsed:.2f} s) ===")
    print(f"  Buck  (1.5-2.4 ms) : Vin={buck_vin:.2f} V, Vout={buck_vout:.3f} V (rip={buck_rip*1e3:.0f} mVpp), IL={buck_il:.2f} A, MODE={buck_mode:.2f} V, PG={buck_pg:.2f} V, DAC1={buck_dac:.3f} V")
    print(f"  Boost (4.5-5.45ms) : Vin={boost_vin:.2f} V, Vout={boost_vout:.3f} V (rip={boost_rip*1e3:.0f} mVpp), IL={boost_il:.2f} A, MODE={boost_mode:.2f} V, PG={boost_pg:.2f} V, DAC1={boost_dac:.3f} V")

    # Save 4-panel dark-mode engineering chart
    out_png = WORK / "proj8_stm32_buck_boost.png"
    plt.style.use("dark_background")
    fig, axes = plt.subplots(4, 1, figsize=(12.5, 9.5), dpi=130, sharex=True)
    fig.patch.set_facecolor("#0d1117")
    t_ms = t * 1e3
    panels = [
        ("1. Input Supply Step (18 V Buck -> 7 V Boost) & Regulated 12.0 V Output", [(v_in, "V_in (V)", "#58a6ff"), (v_out, "V_out (V)", "#facc15")]),
        ("2. Inductor Current i(L_f) (100 uH + 80 mOhm ESR)", [(i_l, "I_L (A)", "#3fb950")]),
        ("3. Firmware Status GPIOs: MODE (PA2: 0=Buck, 1=Boost) & PG (PA3)", [(v_mode, "MODE (PA2)", "#f78166"), (v_pg, "PG (PA3)", "#34d399")]),
        ("4. DAC1 Telemetry Output (1.20 V Buck / 2.40 V Boost)", [(v_dac, "DAC1 Telemetry (V)", "#d2a8ff")]),
    ]
    for ax, (title, traces) in zip(axes, panels):
        ax.set_facecolor("#161b22")
        for y, lbl, col in traces:
            ax.plot(t_ms, y, label=lbl, color=col, linewidth=1.35)
        ax.axvline(2.5, color="#6e7681", linestyle=":", linewidth=1.0)
        ax.set_title(title, fontsize=10, fontweight="bold", color="#f0f6fc", loc="left")
        ax.grid(True, color="#30363d", linestyle="--", linewidth=0.5, alpha=0.6)
        ax.legend(loc="upper right", fontsize=8, framealpha=0.7, facecolor="#0d1117", edgecolor="#30363d")
    axes[-1].set_xlabel("Time (ms)", fontsize=9.5, color="#c9d1d9")
    fig.suptitle(
        "VioARM + VioMATRIXC: Real 72 MHz STM32F103 Digital Synchronous Buck-Boost SMPS (IRFZ44N + TIM2 50 kHz + DMA1 + DAC1)",
        fontsize=12, fontweight="bold", color="#f0f6fc", y=0.992,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.976])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"Chart saved to {out_png}")

    assert 11.4 <= buck_vout <= 12.6, f"Buck Vout out of range: {buck_vout:.3f} V"
    assert 11.4 <= boost_vout <= 12.6, f"Boost Vout out of range: {boost_vout:.3f} V"
    assert buck_mode < 0.3, f"Buck MODE GPIO should be LOW: {buck_mode:.2f} V"
    assert boost_mode > 3.0, f"Boost MODE GPIO should be HIGH: {boost_mode:.2f} V"
    assert buck_pg > 3.0, f"Buck PG GPIO should be HIGH: {buck_pg:.2f} V"
    assert boost_pg > 3.0, f"Boost PG GPIO should be HIGH: {boost_pg:.2f} V"
    assert 1.15 <= buck_dac <= 1.25, f"Buck DAC1 telemetry out of range: {buck_dac:.3f} V"
    assert 2.35 <= boost_dac <= 2.45, f"Boost DAC1 telemetry out of range: {boost_dac:.3f} V"
    assert elapsed < 5.0, f"Wall time exceeded 5.0 s: {elapsed:.2f} s"
    print("\nPROJECT 8 REAL STM32 SYNCHRONOUS BUCK-BOOST SMPS PASSED ALL ASSERTIONS!")


if __name__ == "__main__":
    main()
