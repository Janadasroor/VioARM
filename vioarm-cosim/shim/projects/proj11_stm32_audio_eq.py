#!/usr/bin/env python3
"""Project 11: Real 72 MHz STM32F103 Digital Audio Equalizer & Soft-Knee Limiter.

Compiles `fw/stm32f103_audio_eq.c` to a CubeIDE 0x0800_0000 `.hex` image and
co-simulates it live in VioMATRIXC SPICE with a full analog audio signal chain:
  - Multi-amplitude 2 kHz audio test tone (centered at 1.65 V mid-rail):
      Phase 1 (0.0 - 1.5 ms): Normal level   (0.35 Vpk / 0.70 Vpp) -> EQ active (+3 dB), no limiting
      Phase 2 (1.5 - 3.0 ms): Loud overdrive (1.50 Vpk / 3.00 Vpp) -> Soft-knee limiter + CLIP LED
  - RC anti-alias filter (fc ≈ 15.9 kHz) feeding STM32 ADC1 CH0 (`vioarm_adc0`)
  - Bare-metal 72 MHz STM32F103 DSP: TIM2 IRQ 28 @ 50 kSa/s + circular DMA1_CH1 +
      Q14 fixed-point biquad peaking EQ + soft-knee dynamic range limiter -> DAC1 (`vioarm_dac0`)
      + status LEDs PA0 (SIG_ACTIVE), PA1 (LIMIT_LED), PA2 (CLIP_LED) + WFI
  - 2nd-order Sallen-Key Butterworth reconstruction LPF (fc ≈ 8.0 kHz)
  - Diode-biased 2N2222 / 2N3906 Class-AB push-pull speaker driver into a 32 Ohm load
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
WORK = Path("/tmp/vioarm_proj11_audio_eq")


def build_hex() -> Path:
    WORK.mkdir(parents=True, exist_ok=True)
    elf = WORK / "stm32f103_audio_eq.elf"
    hex_path = WORK / "stm32f103_audio_eq.hex"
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
            str(FW_DIR / "stm32f103_audio_eq.c"),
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

    wave = WORK / "audio_eq.dat"
    cir = WORK / "proj11_audio_eq.cir"
    cir.write_text(f"""* Project 11: Real 72 MHz STM32F103 Digital Audio Equalizer & Soft-Knee Limiter
.model mcu d_cosim(simulation="{shim_link}"
+ lib_args=["stm32f103" "{hex_path}" "PB0" "PA0;PA1;PA2"] delay=1n)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=30n t_fall=30n)
.model d_bias D(Is=2.52e-9 N=1.752 Rs=0.568)
.model q_2n2222 NPN(Is=14.34f Bf=255.9 Vaf=74.03 Ikf=0.2847 Rb=10 Rc=1)
.model q_2n3906 PNP(Is=1.41f Bf=180.7 Vaf=18.7 Ikf=0.08 Rb=10 Rc=1)

* 1) MCU digital co-sim block (MUST precede viospice_jit)
V_en  v_eq_en 0 DC 3.3
a_in  [v_eq_en] [d_pb0] a2d
a_mcu [d_pb0] [d_sig d_lim d_clip] null mcu
a_out [d_sig d_lim d_clip] [v_sig v_lim v_clip] d2a
Rpa0 v_sig  0 100k
Rpa1 v_lim  0 100k
Rpa2 v_clip 0 100k

* 2) Multi-amplitude 2 kHz audio test tone (centered at 1.65 V mid-rail)
*    Phase 1 (0.0 - 1.5 ms): 0.35 Vpk (0.70 Vpp) normal level
*    Phase 2 (1.5 - 3.0 ms): 1.50 Vpk (3.00 Vpp) loud overdrive
V_tone v_tone 0 SIN(0 1 2k)
V_env  v_env  0 PWL(0 0.35  1.45m 0.35  1.55m 1.50  3.0m 1.50)
B_in   v_aud_in 0 V = 1.65 + V(v_env) * V(v_tone)
R_in   v_aud_in 0 100k

* 3) RC Anti-Alias Filter (R=1k, C=10nF -> fc = 15.9 kHz) -> STM32 ADC1 CH0
R_aa   v_aud_in v_adc_in 1k
C_aa   v_adc_in 0 10n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_adc_in] v_adc_mon jit_adc0
Rm0    v_adc_mon 0 1Meg

* 4) STM32 DAC1 Output (vioarm_dac0)
Vref0  v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac_out jit_dac0
Rdac   v_dac_out 0 100k

* 5) 2nd-Order Sallen-Key Butterworth Reconstruction LPF (fc ≈ 8.0 kHz)
*    R1=R2=2.0k, C1=14.1nF (2*C/sqrt(2)), C2=7.07nF (C*sqrt(2)/2) -> Q = 0.707
R_sk1  v_dac_out v_sk_n1 2.0k
R_sk2  v_sk_n1   v_sk_p  2.0k
C_sk1  v_sk_n1   v_lpf   14.1n
C_sk2  v_sk_p    0       7.07n
B_sk   v_lpf 0 V = V(v_sk_p)
R_lpf  v_lpf 0 100k

* 6) AC Coupling + Diode-Biased 2N2222 / 2N3906 Class-AB Push-Pull Speaker Driver (32 Ohm)
V_pos  v_pos 0 DC 5.0
V_neg  v_neg 0 DC -5.0
C_ac   v_lpf v_drv_in 4.7u
R_ac   v_drv_in 0 100k

R_b1   v_pos    v_bhi    1.5k
D_b1   v_bhi    v_drv_in d_bias
D_b2   v_drv_in v_blo    d_bias
R_b2   v_blo    v_neg    1.5k

Q_npn  v_pos v_bhi v_en q_2n2222
Q_pnp  v_neg v_blo v_ep q_2n3906
R_en   v_en  v_spk 1.0
R_ep   v_ep  v_spk 1.0
R_spk  v_spk 0     32

.tran 2u 3.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_aud_in) v(v_adc_in) v(v_dac_out) v(v_lpf) v(v_spk) v(v_sig) v(v_lim) v(v_clip)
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
    v_in, v_adc, v_dac, v_lpf, v_spk, v_sig, v_lim, v_clip = [arr[:, 2 * i + 1] for i in range(8)]

    def win(t0: float, t1: float) -> np.ndarray:
        return (t >= t0) & (t <= t1)

    def vpp_in(y: np.ndarray, t0: float, t1: float) -> float:
        m = win(t0, t1)
        return float(np.max(y[m]) - np.min(y[m]))

    def vrms_ac(y: np.ndarray, t0: float, t1: float) -> float:
        m = win(t0, t1)
        seg = y[m]
        return float(np.sqrt(np.mean((seg - np.mean(seg)) ** 2)))

    # Phase 1 steady-state: 0.4 - 1.4 ms (normal 0.35 Vpk / 0.70 Vpp)
    p1_in_pp  = vpp_in(v_in,  0.4e-3, 1.4e-3)
    p1_dac_pp = vpp_in(v_dac, 0.4e-3, 1.4e-3)
    p1_lpf_pp = vpp_in(v_lpf, 0.4e-3, 1.4e-3)
    p1_spk_pp = vpp_in(v_spk, 0.4e-3, 1.4e-3)
    p1_eq_gain = vrms_ac(v_dac, 0.4e-3, 1.4e-3) / max(vrms_ac(v_adc, 0.4e-3, 1.4e-3), 1e-6)
    p1_sig = float(np.max(v_sig[win(0.4e-3, 1.4e-3)]))
    p1_lim = float(np.max(v_lim[win(0.4e-3, 1.4e-3)]))
    p1_clp = float(np.max(v_clip[win(0.4e-3, 1.4e-3)]))

    # Phase 2 steady-state: 1.8 - 2.95 ms (overdrive 1.50 Vpk / 3.00 Vpp)
    p2_in_pp  = vpp_in(v_in,  1.8e-3, 2.95e-3)
    p2_dac_pp = vpp_in(v_dac, 1.8e-3, 2.95e-3)
    p2_lpf_pp = vpp_in(v_lpf, 1.8e-3, 2.95e-3)
    p2_spk_pp = vpp_in(v_spk, 1.8e-3, 2.95e-3)
    p2_in_ratio  = p2_in_pp / max(p1_in_pp, 1e-6)
    p2_dac_ratio = p2_dac_pp / max(p1_dac_pp, 1e-6)
    p2_gain_red_db = 20.0 * np.log10(
        (vrms_ac(v_dac, 1.8e-3, 2.95e-3) / max(vrms_ac(v_adc, 1.8e-3, 2.95e-3), 1e-6)) / max(p1_eq_gain, 1e-6)
    )
    p2_sig = float(np.max(v_sig[win(1.8e-3, 2.95e-3)]))
    p2_lim = float(np.max(v_lim[win(1.8e-3, 2.95e-3)]))
    p2_clp = float(np.max(v_clip[win(1.8e-3, 2.95e-3)]))

    # Speaker driver voltage transfer (LPF -> 32 Ohm speaker)
    spk_gain_p1 = vrms_ac(v_spk, 0.4e-3, 1.4e-3) / max(vrms_ac(v_lpf, 0.4e-3, 1.4e-3), 1e-6)
    spk_gain_p2 = vrms_ac(v_spk, 1.8e-3, 2.95e-3) / max(vrms_ac(v_lpf, 1.8e-3, 2.95e-3), 1e-6)
    spk_p2_pwr_mw = ((vrms_ac(v_spk, 1.8e-3, 2.95e-3)) ** 2 / 32.0) * 1e3

    print(
        f"\n=== Project 11: Real 72 MHz STM32F103 Digital Audio Equalizer & Limiter "
        f"({hex_path.stat().st_size} B .hex, {elapsed:.2f} s) ==="
    )
    print(
        f"  Phase 1 (Normal 0.35 Vpk)    : IN={p1_in_pp:.2f} Vpp | DAC={p1_dac_pp:.2f} Vpp "
        f"(EQ gain={p1_eq_gain:.2f}x / {20*np.log10(p1_eq_gain):+.2f} dB) | "
        f"LPF={p1_lpf_pp:.2f} Vpp | SPK={p1_spk_pp:.2f} Vpp | LEDs=[SIG:{p1_sig:.1f} LIM:{p1_lim:.1f} CLIP:{p1_clp:.1f}]"
    )
    print(
        f"  Phase 2 (Overdrive 1.50 Vpk) : IN={p2_in_pp:.2f} Vpp ({p2_in_ratio:.2f}x) | "
        f"DAC={p2_dac_pp:.2f} Vpp ({p2_dac_ratio:.2f}x, GR={p2_gain_red_db:+.2f} dB) | "
        f"LPF={p2_lpf_pp:.2f} Vpp | SPK={p2_spk_pp:.2f} Vpp ({spk_p2_pwr_mw:.1f} mW @ 32R) | "
        f"LEDs=[SIG:{p2_sig:.1f} LIM:{p2_lim:.1f} CLIP:{p2_clp:.1f}]"
    )
    print(f"  Class-AB Speaker Driver Gain : Phase1={spk_gain_p1:.3f}x, Phase2={spk_gain_p2:.3f}x")

    # Save 4-panel waveform plot
    out_png = WORK / "proj11_stm32_audio_eq.png"
    plt.style.use("dark_background")
    fig, axes = plt.subplots(4, 1, figsize=(12.5, 9.5), dpi=130, sharex=True)
    fig.patch.set_facecolor("#0d1117")
    t_ms = t * 1e3
    panels = [
        ("1. Audio Test Tone Input & RC Anti-Alias Filtered ADC1 CH0", [(v_in, "V_aud_in (V)", "#58a6ff"), (v_adc, "V_adc_in (V)", "#facc15")]),
        ("2. STM32 DAC1 Output (Biquad EQ + Soft-Knee Limiter) & Sallen-Key LPF", [(v_dac, "DAC1 Out (V)", "#3fb950"), (v_lpf, "Sallen-Key LPF (V)", "#d2a8ff")]),
        ("3. Class-AB Push-Pull Speaker Driver Output (2N2222 / 2N3906, 32 Ω Load)", [(v_spk, "V_spk (V)", "#22d3ee")]),
        ("4. STM32 Status LEDs: SIG_ACTIVE (PA0), LIMIT_LED (PA1), CLIP_LED (PA2)", [(v_sig, "SIG (PA0)", "#34d399"), (v_lim, "LIMIT (PA1)", "#f59e0b"), (v_clip, "CLIP (PA2)", "#f85149")]),
    ]
    for ax, (title, traces) in zip(axes, panels):
        ax.set_facecolor("#161b22")
        for y, lbl, col in traces:
            ax.plot(t_ms, y, label=lbl, color=col, linewidth=1.35)
        ax.axvline(1.5, color="#6e7681", linestyle=":", linewidth=1.0)
        ax.set_title(title, fontsize=10, fontweight="bold", color="#f0f6fc", loc="left")
        ax.grid(True, color="#30363d", linestyle="--", linewidth=0.5, alpha=0.6)
        ax.legend(loc="upper right", fontsize=8, framealpha=0.7, facecolor="#0d1117", edgecolor="#30363d")
    axes[-1].set_xlabel("Time (ms)", fontsize=9.5, color="#c9d1d9")
    fig.suptitle(
        "VioARM + VioMATRIXC: Project 11 — 72 MHz STM32F103 Digital Audio Equalizer & Soft-Knee Limiter",
        fontsize=12.5, fontweight="bold", color="#f0f6fc", y=0.99,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.975])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"Chart saved to {out_png}")

    # Verification assertions
    assert elapsed < 5.0, f"Simulation too slow: {elapsed:.2f} s (>= 5.0 s)"
    assert 1.15 <= p1_eq_gain <= 1.65, f"Phase 1 biquad EQ gain out of range: {p1_eq_gain:.3f}x"
    assert p1_sig > 3.0, f"Phase 1 SIG_ACTIVE LED did not turn on: {p1_sig:.2f} V"
    assert p1_lim < 0.5, f"Phase 1 LIMIT_LED falsely tripped: {p1_lim:.2f} V"
    assert p1_clp < 0.5, f"Phase 1 CLIP_LED falsely tripped: {p1_clp:.2f} V"
    assert p2_in_ratio > 3.8, f"Phase 2 overdrive step too small: {p2_in_ratio:.2f}x"
    assert p2_dac_ratio < 2.6, f"Phase 2 soft-knee limiter did not compress output: {p2_dac_ratio:.2f}x"
    assert p2_gain_red_db < -3.0, f"Phase 2 gain reduction too small: {p2_gain_red_db:.2f} dB"
    assert p2_lim > 3.0, f"Phase 2 LIMIT_LED did not illuminate: {p2_lim:.2f} V"
    assert p2_clp > 3.0, f"Phase 2 CLIP_LED did not illuminate: {p2_clp:.2f} V"
    assert 0.65 <= spk_gain_p1 <= 1.05, f"Phase 1 Class-AB speaker driver gain out of range: {spk_gain_p1:.3f}"
    assert 0.65 <= spk_gain_p2 <= 1.05, f"Phase 2 Class-AB speaker driver gain out of range: {spk_gain_p2:.3f}"
    print("\nPROJECT 11 STM32F103 DIGITAL AUDIO EQUALIZER & LIMITER PASSED ALL ASSERTIONS!")


if __name__ == "__main__":
    main()
