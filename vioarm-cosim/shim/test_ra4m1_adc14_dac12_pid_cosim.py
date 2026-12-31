#!/usr/bin/env python3
"""Closed-loop Renesas RA4M1 (UNO R4) 14-bit ADC140 + 12-bit DAC12 + AGT0 ICU analog PI controller.

Compiles `fw/ra4m1_adc14_dac12_pid.c` with `arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O2`
and runs a live VioMATRIXC ngspice transient simulation where:
  - 12-bit DAC12 (A0 / vioarm_dac0) drives a 2-stage loaded RC plant (1k/0.22u + 1k/0.22u + 4.7k load, ~30% DC droop)
  - Plant output v(v_out) feeds back directly into 14-bit ADC140 AN000 (vioarm_adc0)
  - AGT0 underflow routed through ICU IELSR0 (event 0x1E -> NVIC IRQ 0) runs a 10 kHz FPU PI loop tracking:
      t < 5 ms:  1.20 V setpoint
      t >= 5 ms: 1.90 V setpoint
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
    elf_path = work_dir / "ra4m1_adc14_dac12_pid.elf"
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
            f"-T{FW_DIR / 'ra4m1_0000.ld'}",
            str(FW_DIR / "ra4m1_adc14_dac12_pid.c"),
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

    cir = work_dir / "ra4m1_adc14_dac12_pid.cir"
    cir.write_text(
        f"""* Renesas RA4M1 (UNO R4) 14-bit ADC140 + 12-bit DAC12 + AGT0 ICU Closed-Loop Analog PI

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["uno_r4_minima" "{fw_path}" "-" "PB11"]
+  delay=1n)
a_mcu null [d_pb11] null mcu

* 12-bit DAC12 analog output driving 2-stage loaded RC plant (~30% DC attenuation)
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_out] v_dac0 jit_dac0
R1 v_dac0 v_mid 1k
C1 v_mid 0 0.22u
R2 v_mid v_out 1k
C2 v_out 0 0.22u
R_load v_out 0 4.7k

* True closed-loop analog feedback: v(v_out) -> 14-bit ADC140 AN000
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_out] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

.tran 2u 10m 0 2u
.meas tran vout_low  AVG v(v_out)  FROM=3.2m TO=4.8m
.meas tran vout_high AVG v(v_out)  FROM=8.0m TO=9.8m
.meas tran vdac_low  AVG v(v_dac0) FROM=3.2m TO=4.8m
.meas tran vdac_high AVG v(v_dac0) FROM=8.0m TO=9.8m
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
    for key in ("vout_low", "vout_high", "vdac_low", "vdac_high"):
        m = re.search(rf"{key}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
        if not m:
            raise AssertionError(f"Missing measurement {key} in ngspice output:\n{out}")
        vals[key] = float(m.group(1))
    return vals


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="vioarm_ra4m1_pid_") as tmp:
        work_dir = Path(tmp)
        elf_path = build_fw(work_dir)
        vals = run_spice(elf_path, work_dir)
        print(
            f"[RA4M1 ADC140+DAC12+AGT0 Closed-Loop] "
            f"vout_low={vals['vout_low']:.3f}V (sp=1.200V, vdac={vals['vdac_low']:.3f}V), "
            f"vout_high={vals['vout_high']:.3f}V (sp=1.900V, vdac={vals['vdac_high']:.3f}V)"
        )
        assert 1.12 <= vals["vout_low"] <= 1.28, f"vout_low out of range: {vals}"
        assert 1.82 <= vals["vout_high"] <= 1.98, f"vout_high out of range: {vals}"
        assert vals["vdac_high"] > 2.50, (
            f"DAC12 did not boost voltage to overcome 30% 2-stage droop: {vals}"
        )
    print("PASS: Renesas RA4M1 14-bit ADC140 + 12-bit DAC12 + AGT0 closed-loop SPICE PID verified!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
