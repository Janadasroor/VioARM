#!/usr/bin/env python3
"""Closed-loop nRF52840 PWM0 EasyDMA + SAADC EasyDMA + FPU PI regulator SPICE co-simulation.

Compiles `fw/nrf52840_saadc_pwm_closedloop.c` with `arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O2`
and runs a live VioMATRIXC ngspice transient simulation where:
  - PWM0 EasyDMA drives 20 kHz hardware PWM on P0.13 (PA13)
  - P0.13 drives a loaded RC plant (1 kOhm / 0.47 uF / 4.7 kOhm load, ~17.5% DC droop)
  - Plant output v(v_out) feeds back directly into nRF52840 SAADC CH0 (vioarm_adc0)
  - TIMER0 (10 kHz) wakes the Cortex-M4F from WFI to run a hardware-FP PI loop tracking:
      t < 5 ms:  1.50 V setpoint
      t >= 5 ms: 2.20 V setpoint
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


def build_fw(work_dir: Path) -> Path:
    elf_path = work_dir / "nrf52840_saadc_pwm_closedloop.elf"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m4",
            "-mthumb",
            "-mfpu=fpv4-sp-d16",
            "-mfloat-abi=hard",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            f"-T{FW_DIR / 'nrf52840_0000.ld'}",
            str(FW_DIR / "nrf52840_saadc_pwm_closedloop.c"),
            "-o",
            str(elf_path),
        ],
        check=True,
    )
    return elf_path


def run_spice(fw_path: Path, work_dir: Path) -> dict[str, float]:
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

    cir = work_dir / "nrf52840_saadc_pwm_closedloop.cir"
    cir.write_text(
        f"""* nRF52840 PWM0 EasyDMA + SAADC EasyDMA + FPU Closed-Loop PI Regulator

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["nano33ble" "{fw_path}" "-" "PA13"]
+  delay=1n)
a_mcu null [d_pa13] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac [d_pa13] [v_pwm] d2a

* Loaded RC plant (~17.5% DC droop from 4.7k load)
R_s v_pwm v_out 1k
C_p v_out 0 0.47u
R_load v_out 0 4.7k

* True closed-loop analog feedback: v(v_out) -> nRF52840 SAADC CH0
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_out] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

.tran 2u 10m 0 2u
.meas tran vout_low  AVG v(v_out) FROM=3.2m TO=4.8m
.meas tran vout_high AVG v(v_out) FROM=8.0m TO=9.8m
.meas tran vpwm_low  AVG v(v_pwm) FROM=3.2m TO=4.8m
.meas tran vpwm_high AVG v(v_pwm) FROM=8.0m TO=9.8m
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
    for key in ("vout_low", "vout_high", "vpwm_low", "vpwm_high"):
        m = re.search(rf"{key}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
        if not m:
            raise AssertionError(f"Missing measurement {key} in ngspice output:\n{out}")
        vals[key] = float(m.group(1))
    return vals


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="vioarm_nrf52_cl_") as tmp:
        work_dir = Path(tmp)
        elf_path = build_fw(work_dir)
        vals = run_spice(elf_path, work_dir)
        print(
            f"[nRF52840 EasyDMA+FPU Closed-Loop] "
            f"vout_low={vals['vout_low']:.3f}V (sp=1.500V, vpwm={vals['vpwm_low']:.3f}V), "
            f"vout_high={vals['vout_high']:.3f}V (sp=2.200V, vpwm={vals['vpwm_high']:.3f}V)"
        )
        assert 1.40 <= vals["vout_low"] <= 1.60, f"vout_low out of range: {vals}"
        assert 2.10 <= vals["vout_high"] <= 2.30, f"vout_high out of range: {vals}"
        assert vals["vpwm_high"] > vals["vout_high"] + 0.30, (
            f"PI loop did not compensate load droop: {vals}"
        )
    print("PASS: nRF52840 PWM0 EasyDMA + SAADC EasyDMA + FPU closed-loop SPICE regulator verified!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
