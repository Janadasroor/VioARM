#!/usr/bin/env python3
"""End-to-end Nordic nRF52840 SPICE co-simulation test in VioMATRIXC.

Compiles `fw/nrf52840_saadc_pwm.c` with `arm-none-eabi-gcc -mcpu=cortex-m4`
targeting 0x0000_0000, converts to Intel HEX, and runs a live VioMATRIXC
ngspice transient simulation using board alias `nano33ble`:
  - CLOCK HFXO (64 MHz) + TIMER0 100 us hardware ISR (IRQ 8 + WFI)
  - SAADC EasyDMA CH0 (AIN0 / vioarm_adc0): 0.825 V (t < 4 ms) -> 2.475 V (t >= 4 ms)
  - PWM0 EasyDMA 20 kHz hardware PWM on P0.00 (PA0) -> 1 kOhm / 0.47 uF RC filter
  - Nano 33 BLE LED P0.13 (PA13) & Feather LED P1.15 (PC15) threshold indicators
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


def build_nrf52_fw(work_dir: Path) -> tuple[Path, Path]:
    elf_path = work_dir / "nrf52840_saadc_pwm.elf"
    hex_path = work_dir / "nrf52840_saadc_pwm.hex"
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
            f"-T{FW_DIR / 'nrf52840_0000.ld'}",
            str(FW_DIR / "nrf52840_saadc_pwm.c"),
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

    cir = work_dir / f"nrf52840_{tag}.cir"
    cir.write_text(
        f"""* Nordic nRF52840 ({tag}) Closed-Loop EasyDMA SAADC -> 20 kHz PWM0 -> RC Filter + LEDs

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["nano33ble" "{fw_path}" "-" "PA0;PA13;PC15"]
+  delay=1n)
a_mcu null [d_pa0 d_pa13 d_pc15] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac [d_pa0 d_pa13 d_pc15] [v_pwm v_led0 v_led1] d2a

Vsen v_sen 0 PWL(0 0.825 3.99m 0.825 4.01m 2.475 8m 2.475)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sen] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

R_lpf v_pwm v_filt 1k
C_lpf v_filt 0 0.47u
R_led0 v_led0 0 10k
R_led1 v_led1 0 10k

.tran 2u 8m 0 2u
.meas tran vfilt_low  AVG v(v_filt) FROM=2.5m TO=3.8m
.meas tran vfilt_high AVG v(v_filt) FROM=6.5m TO=7.8m
.meas tran vled0_low  AVG v(v_led0) FROM=2.5m TO=3.8m
.meas tran vled0_high AVG v(v_led0) FROM=6.5m TO=7.8m
.meas tran vled1_high AVG v(v_led1) FROM=6.5m TO=7.8m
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
    for key in ("vfilt_low", "vfilt_high", "vled0_low", "vled0_high", "vled1_high"):
        m = re.search(rf"{key}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
        if not m:
            raise AssertionError(f"Missing measurement {key} in ngspice output:\n{out}")
        vals[key] = float(m.group(1))
    return vals


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="vioarm_nrf52840_cosim_") as tmp:
        work_dir = Path(tmp)
        elf_path, hex_path = build_nrf52_fw(work_dir)
        for tag, fw in (("elf", elf_path), ("hex", hex_path)):
            vals = run_spice(fw, work_dir, tag)
            print(
                f"[nRF52840 {tag.upper()}] "
                f"vfilt_low={vals['vfilt_low']:.3f}V (expect ~0.825V), "
                f"vfilt_high={vals['vfilt_high']:.3f}V (expect ~2.475V), "
                f"P0.13={vals['vled0_low']:.3f}V->{vals['vled0_high']:.3f}V, "
                f"P1.15={vals['vled1_high']:.3f}V"
            )
            assert 0.72 <= vals["vfilt_low"] <= 0.93, f"vfilt_low out of range: {vals}"
            assert 2.35 <= vals["vfilt_high"] <= 2.60, f"vfilt_high out of range: {vals}"
            assert vals["vled0_low"] < 0.1, f"vled0_low should be 0V: {vals}"
            assert vals["vled0_high"] > 3.1, f"vled0_high should be 3.3V: {vals}"
            assert vals["vled1_high"] > 3.1, f"vled1_high should be 3.3V: {vals}"
    print("PASS: Nordic nRF52840 (nano33ble) ELF & HEX SPICE co-simulation verified!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
