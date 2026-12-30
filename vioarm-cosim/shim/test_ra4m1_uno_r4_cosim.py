#!/usr/bin/env python3
"""End-to-end Arduino UNO R4 (Renesas RA4M1) SPICE co-simulation test in VioMATRIXC.

Compiles `fw/ra4m1_uno_r4_adc_pwm_dac.c` with `arm-none-eabi-gcc -mcpu=cortex-m4`
targeting 0x0000_0000, converts to Intel HEX, and runs a live VioMATRIXC
ngspice transient simulation using board alias `uno_r4_minima`:
  - 48 MHz HOCO clock + SysTick 100 us hardware ISR + WFI
  - ADC140 14-bit scan on AN000 (vioarm_adc0): 0.825 V (t < 4 ms) -> 2.475 V (t >= 4 ms)
  - GPT320 20 kHz hardware PWM on P107 / D6 (PB7) -> 1 kOhm / 0.47 uF RC filter
  - PORT1 P111 / D13 LED_BUILTIN (PB11) threshold indicator (> 1.65 V)
  - DAC12 12-bit analog output on A0 / P014 (vioarm_dac0) mirroring AN000
"""

import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

SHIM_DIR = Path(__file__).resolve().parent
FW_DIR = SHIM_DIR / "fw"
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[2]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"


def build_ra4m1_fw(work_dir: Path) -> tuple[Path, Path]:
    elf_path = work_dir / "ra4m1_uno_r4_adc_pwm_dac.elf"
    hex_path = work_dir / "ra4m1_uno_r4_adc_pwm_dac.hex"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m4",
            "-mthumb",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            f"-T{FW_DIR / 'ra4m1_0000.ld'}",
            str(FW_DIR / "ra4m1_uno_r4_adc_pwm_dac.c"),
            "-o",
            str(elf_path),
        ],
        check=True,
    )
    subprocess.run(
        ["arm-none-eabi-objcopy", "-O", "ihex", str(elf_path), str(hex_path)],
        check=True,
    )
    return elf_path, hex_path


def run_spice(fw_path: Path, work_dir: Path, tag: str) -> dict[str, float]:
    shim_link = work_dir / "libvioarm_xspice_shim.so"
    if not shim_link.exists():
        shim_link.symlink_to(SHIM_SO)
    (work_dir / "spinit").write_text(
        f"* Local VioMATRIXC co-sim spinit\n"
        f"if $?xspice_enabled\n"
        f" codemodel {ANALOG_CM}\n"
        f" codemodel {DIGITAL_CM}\n"
        f"end\n"
    )

    cir = work_dir / f"ra4m1_{tag}.cir"
    cir.write_text(
        f"""* Arduino UNO R4 / Renesas RA4M1 ({tag}) ADC140 -> GPT320 PWM + DAC12 + D13 LED

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["uno_r4_minima" "{fw_path}" "-" "PB7;PB11"]
+  delay=1n)
a_mcu null [d_pb7 d_pb11] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac [d_pb7 d_pb11] [v_pwm v_led] d2a

Vsen v_sen 0 PWL(0 0.825 3.99m 0.825 4.01m 2.475 8m 2.475)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sen] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_sen] v_dac0 jit_dac0
Rdac0 v_dac0 0 100k

R_lpf v_pwm v_filt 1k
C_lpf v_filt 0 0.47u
R_led v_led 0 10k

.tran 2u 8m 0 2u
.meas tran vfilt_low  AVG v(v_filt) FROM=2.5m TO=3.8m
.meas tran vfilt_high AVG v(v_filt) FROM=6.5m TO=7.8m
.meas tran vled_low   AVG v(v_led)  FROM=2.5m TO=3.8m
.meas tran vled_high  AVG v(v_led)  FROM=6.5m TO=7.8m
.meas tran vdac_low   AVG v(v_dac0) FROM=2.5m TO=3.8m
.meas tran vdac_high  AVG v(v_dac0) FROM=6.5m TO=7.8m
.end
"""
    )

    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(work_dir)
    res = subprocess.run(
        [str(NGSPICE), "-b", str(cir)],
        cwd=str(work_dir),
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    out = res.stdout + "\n" + res.stderr
    if res.returncode != 0:
        raise RuntimeError(f"ngspice exit {res.returncode}:\n{out}")
    vals = {}
    for key in ("vfilt_low", "vfilt_high", "vled_low", "vled_high", "vdac_low", "vdac_high"):
        m = re.search(rf"{key}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
        if not m:
            raise AssertionError(f"Missing measurement {key} in ngspice output:\n{out}")
        vals[key] = float(m.group(1))
    return vals


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="vioarm_ra4m1_cosim_") as tmp:
        work_dir = Path(tmp)
        elf_path, hex_path = build_ra4m1_fw(work_dir)
        for tag, fw in (("elf", elf_path), ("hex", hex_path)):
            vals = run_spice(fw, work_dir, tag)
            print(
                f"[RA4M1 UNO R4 {tag.upper()}] "
                f"vfilt_low={vals['vfilt_low']:.3f}V (expect ~0.825V), "
                f"vfilt_high={vals['vfilt_high']:.3f}V (expect ~2.475V), "
                f"D13(P111)={vals['vled_low']:.3f}V->{vals['vled_high']:.3f}V, "
                f"DAC12(A0)={vals['vdac_low']:.3f}V->{vals['vdac_high']:.3f}V"
            )
            assert 0.72 <= vals["vfilt_low"] <= 0.93, f"vfilt_low out of range: {vals}"
            assert 2.35 <= vals["vfilt_high"] <= 2.60, f"vfilt_high out of range: {vals}"
            assert vals["vled_low"] < 0.1, f"vled_low should be 0V: {vals}"
            assert vals["vled_high"] > 3.1, f"vled_high should be 3.3V: {vals}"
            assert 0.75 <= vals["vdac_low"] <= 0.90, f"vdac_low out of range: {vals}"
            assert 2.40 <= vals["vdac_high"] <= 2.55, f"vdac_high out of range: {vals}"
    print("PASS: Arduino UNO R4 (Renesas RA4M1) ELF & HEX SPICE co-simulation verified!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
