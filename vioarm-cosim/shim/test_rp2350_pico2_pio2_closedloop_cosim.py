#!/usr/bin/env python3
"""Closed-loop RP2350 (Raspberry Pi Pico 2) Cortex-M33 FPU + PIO2 + ADC0 + TIMER1 SPICE co-sim.

Compiles `fw/rp2350_m33_pio2_closedloop.c` with:
  `arm-none-eabi-gcc -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard -O2`
targeting 0x1000_0000 (4 MiB XIP flash / 520 KiB SRAM), converts to Intel HEX, and
runs both ELF and HEX live on VioMATRIXC ngspice using board `"pico2"`:
  - 150 MHz PLL_SYS + RP2350 CLK_SYS_DIV=0x0001_0000
  - PIO2 SM0 32-step hardware PWM on GP0 (co-sim PA0) driving a loaded RC plant (1k/0.47u/4.7k, ~17.5% droop)
  - True closed-loop analog feedback: v(v_out) -> RP2350 ADC0 (vioarm_adc0)
  - TIMER1 ALARM0 (IRQ 4, 10 kHz) waking Cortex-M33 from atomic WFI to run hardware-FP PI loop:
      t < 5 ms:  1.55 V setpoint, GP25 LED (PB9) = 0 V
      t >= 5 ms: 2.35 V setpoint, GP25 LED (PB9) = 3.3 V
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


def build_fw(work_dir: Path) -> tuple[Path, Path]:
    elf_path = work_dir / "rp2350_m33_pio2_closedloop.elf"
    hex_path = work_dir / "rp2350_m33_pio2_closedloop.hex"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m33",
            "-mthumb",
            "-mfpu=fpv5-sp-d16",
            "-mfloat-abi=hard",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            f"-T{FW_DIR / 'rp2350_1000.ld'}",
            str(FW_DIR / "rp2350_m33_pio2_closedloop.c"),
            "-o",
            str(elf_path),
        ],
        check=True,
    )
    subprocess.run(
        ["arm-none-eabi-objcopy", "-O", "ihex", str(elf_path), str(hex_path)],
        check=True,
    )
    first_line = hex_path.read_text().splitlines()[0].strip()
    assert first_line == ":020000041000EA", f"Expected 0x10000000 ELA record, got {first_line!r}"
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

    cir = work_dir / f"rp2350_pico2_{tag}.cir"
    cir.write_text(
        f"""* RP2350 Pico 2 ({tag}) Cortex-M33 FPU + PIO2 + ADC0 + TIMER1 Closed-Loop PI Regulator

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["pico2" "{fw_path}" "-" "PA0;PB9"]
+  delay=1n)
a_mcu null [d_pa0 d_pb9] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac [d_pa0 d_pb9] [v_pwm v_led] d2a

* Loaded RC plant (~17.5% DC droop from 4.7k load)
R_s v_pwm v_out 1k
C_p v_out 0 0.47u
R_load v_out 0 4.7k
R_led v_led 0 10k

* True closed-loop analog feedback: v(v_out) -> RP2350 ADC0
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_out] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

.tran 2u 10m 0 2u
.meas tran vout_low  AVG v(v_out) FROM=3.2m TO=4.8m
.meas tran vout_high AVG v(v_out) FROM=8.0m TO=9.8m
.meas tran vpwm_low  AVG v(v_pwm) FROM=3.2m TO=4.8m
.meas tran vpwm_high AVG v(v_pwm) FROM=8.0m TO=9.8m
.meas tran vled_low  AVG v(v_led) FROM=3.2m TO=4.8m
.meas tran vled_high AVG v(v_led) FROM=8.0m TO=9.8m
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
    assert "mismatched XSPICE/co-simulator" not in out, f"Unexpected XSPICE mismatch warning:\n{out}"
    vals = {}
    for key in ("vout_low", "vout_high", "vpwm_low", "vpwm_high", "vled_low", "vled_high"):
        m = re.search(rf"{key}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
        if not m:
            raise AssertionError(f"Missing measurement {key} in ngspice output:\n{out}")
        vals[key] = float(m.group(1))
    return vals


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="vioarm_rp2350_pio2_cl_") as tmp:
        work_dir = Path(tmp)
        elf_path, hex_path = build_fw(work_dir)
        for tag, fw in (("elf", elf_path), ("hex", hex_path)):
            vals = run_spice(fw, work_dir, tag)
            print(
                f"[RP2350 Pico 2 {tag.upper()} M33+FPU+PIO2] "
                f"vout_low={vals['vout_low']:.3f}V (sp=1.550V, vpwm={vals['vpwm_low']:.3f}V), "
                f"vout_high={vals['vout_high']:.3f}V (sp=2.350V, vpwm={vals['vpwm_high']:.3f}V), "
                f"GP25={vals['vled_low']:.3f}V->{vals['vled_high']:.3f}V"
            )
            assert 1.43 <= vals["vout_low"] <= 1.67, f"vout_low out of range: {vals}"
            assert 2.23 <= vals["vout_high"] <= 2.47, f"vout_high out of range: {vals}"
            assert vals["vpwm_high"] > vals["vout_high"] + 0.30, (
                f"PI loop did not compensate load droop: {vals}"
            )
            assert vals["vled_low"] < 0.1, f"GP25 LED should be 0V on low step: {vals}"
            assert vals["vled_high"] > 3.1, f"GP25 LED should be 3.3V on high step: {vals}"
    print("PASS: RP2350 (Pico 2) Cortex-M33 FPU + PIO2 + ADC0 + TIMER1 ELF & HEX SPICE co-sim verified!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
