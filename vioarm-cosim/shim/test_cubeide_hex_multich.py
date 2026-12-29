#!/usr/bin/env python3
"""End-to-end CubeIDE-style 0x0800_0000 Intel HEX + multi-channel DAC/ADC SPICE co-sim test.

Compiles `fw/stm32f103_multich_dac_adc.c` with `arm-none-eabi-gcc` using
`fw/stm32f103_0800.ld` (FLASH ORIGIN = 0x08000000), converts to Intel HEX via
`arm-none-eabi-objcopy -O ihex`, verifies the `:020000040800F2` Extended Linear
Address record, and runs a live VioMATRIXC SPICE transient simulation exercising:
  - vioarm_dac0 (2.40 V) -> 2:1 divider (1.20 V) -> vioarm_adc0 (ADC1 CH0)
  - vioarm_dac1 (1.65 V) -> 3:1 divider (0.55 V) -> vioarm_adc1 (ADC1 CH1)
  - Vref5       (2.64 V) -------------------------> vioarm_adc5 (ADC1 CH5)
  - GPIO outputs PA0 (CH0 ok), PA1 (CH1 ok), PA2 (CH5 ok), PA3 (all ok)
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


def build_cubeide_hex(work_dir: Path) -> tuple[Path, Path]:
    elf_path = work_dir / "stm32f103_multich.elf"
    hex_path = work_dir / "stm32f103_multich.hex"
    cmd_cc = [
        "arm-none-eabi-gcc",
        "-mcpu=cortex-m3",
        "-mthumb",
        "-O2",
        "-Wall",
        "-Wextra",
        "-ffreestanding",
        "-nostdlib",
        f"-T{FW_DIR / 'stm32f103_0800.ld'}",
        str(FW_DIR / "stm32f103_multich_dac_adc.c"),
        "-o",
        str(elf_path),
    ]
    subprocess.run(cmd_cc, check=True)
    subprocess.run(
        ["arm-none-eabi-objcopy", "-O", "ihex", str(elf_path), str(hex_path)],
        check=True,
    )
    hex_text = hex_path.read_text()
    first_line = hex_text.splitlines()[0].strip()
    assert first_line == ":020000040800F2", f"Expected 0x08000000 ELA record, got {first_line!r}"
    return elf_path, hex_path


def run_spice(fw_path: Path, work_dir: Path, tag: str) -> dict[str, float]:
    shim_link = work_dir / "libvioarm_xspice_shim.so"
    if not shim_link.exists():
        shim_link.symlink_to(SHIM_SO)
    cir = work_dir / f"test_{tag}.cir"
    (work_dir / "spinit").write_text(
        f"* Local VioMATRIXC co-sim spinit\n"
        f"if $?xspice_enabled\n"
        f" codemodel {ANALOG_CM}\n"
        f" codemodel {DIGITAL_CM}\n"
        f"end\n"
    )
    netlist = f"""* CubeIDE 0x08000000 {tag.upper()} + multi-channel DAC/ADC co-simulation

* 1) MCU digital co-sim block (MUST precede viospice_jit blocks so RTLD_GLOBAL loads first)
.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["stm32f103" "{fw_path}" "-" "PA0;PA1;PA2;PA3"]
+  delay=1n)
a_mcu null [pa0_d pa1_d pa2_d pa3_d] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=5n t_fall=5n)
a_out [pa0_d pa1_d pa2_d pa3_d] [v_pa0 v_pa1 v_pa2 v_pa3] d2a
Rpa0 v_pa0 0 100k
Rpa1 v_pa1 0 100k
Rpa2 v_pa2 0 100k
Rpa3 v_pa3 0 100k

* 2) Dual DAC outputs -> resistive dividers -> isolated ADC channels 0 and 1
Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_dac0 jit_dac0
a_dac1 [v_zero] v_dac1 jit_dac1

* 2:1 divider on DAC0 (2.40 V -> 1.20 V)
R0a v_dac0 v_div0 10k
R0b v_div0 0 10k

* 3:1 divider on DAC1 (1.65 V -> 0.55 V)
R1a v_dac1 v_div1 20k
R1b v_div1 0 10k

* External 2.64 V source on ADC channel 5
Vref5 v_ref5 0 DC 2.64

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc5 viospice_jit(jit_id="vioarm_adc5")
a_adc0 [v_div0] v_adc0_mon jit_adc0
a_adc1 [v_div1] v_adc1_mon jit_adc1
a_adc5 [v_ref5] v_adc5_mon jit_adc5
Rmon0 v_adc0_mon 0 1Meg
Rmon1 v_adc1_mon 0 1Meg
Rmon5 v_adc5_mon 0 1Meg

.tran 5u 500u 0 5u
.meas tran dac0_end FIND v(v_dac0) AT=400u
.meas tran dac1_end FIND v(v_dac1) AT=400u
.meas tran div0_end FIND v(v_div0) AT=400u
.meas tran div1_end FIND v(v_div1) AT=400u
.meas tran ref5_end FIND v(v_ref5) AT=400u
.meas tran pa0_end  FIND v(v_pa0)  AT=400u
.meas tran pa1_end  FIND v(v_pa1)  AT=400u
.meas tran pa2_end  FIND v(v_pa2)  AT=400u
.meas tran pa3_end  FIND v(v_pa3)  AT=400u
.end
"""
    cir.write_text(netlist)
    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(work_dir)
    env["LD_LIBRARY_PATH"] = f"{_VIOARM_ROOT / 'target' / 'release'}:" + env.get("LD_LIBRARY_PATH", "")
    res = subprocess.run(
        [str(NGSPICE), "-b", str(cir)],
        capture_output=True,
        text=True,
        env=env,
        timeout=30,
    )
    if res.returncode != 0:
        print(res.stdout)
        print(res.stderr, file=sys.stderr)
        raise RuntimeError(f"ngspice failed for {tag} (rc={res.returncode})")

    meas = {}
    for m in re.finditer(r"^\s*([a-z0-9_]+)\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", res.stdout, re.M):
        meas[m.group(1)] = float(m.group(2))
    return meas


def verify(meas: dict[str, float], label: str) -> None:
    expected = {
        "dac0_end": (2.35, 2.45),
        "dac1_end": (1.60, 1.70),
        "div0_end": (1.17, 1.23),
        "div1_end": (0.53, 0.57),
        "ref5_end": (2.63, 2.65),
        "pa0_end":  (3.0, 3.4),
        "pa1_end":  (3.0, 3.4),
        "pa2_end":  (3.0, 3.4),
        "pa3_end":  (3.0, 3.4),
    }
    print(f"\n[{label}] Measurements at t=400 us:")
    ok = True
    for k, (lo, hi) in expected.items():
        v = meas.get(k, float("nan"))
        passed = lo <= v <= hi
        status = "PASS" if passed else "FAIL"
        print(f"  {k:10s} = {v:8.4f} V  (expected [{lo:.2f}, {hi:.2f}])  [{status}]")
        if not passed:
            ok = False
    if not ok:
        raise AssertionError(f"{label} failed measurement assertions")


def main() -> None:
    work = Path("/tmp/vioarm_cubeide_hex_test")
    work.mkdir(parents=True, exist_ok=True)
    elf_path, hex_path = build_cubeide_hex(work)
    hex_lines = hex_path.read_text().splitlines()
    print(f"Built CubeIDE-style 0x08000000 firmware:")
    print(f"  ELF: {elf_path.stat().st_size} bytes")
    print(f"  HEX: {hex_path.stat().st_size} bytes ({len(hex_lines)} lines, header={hex_lines[0]})")

    meas_hex = run_spice(hex_path, work, "hex")
    verify(meas_hex, "CubeIDE 0x08000000 .HEX")

    meas_elf = run_spice(elf_path, work, "elf")
    verify(meas_elf, "CubeIDE 0x08000000 .ELF")

    print("\nALL CUBEIDE 0x08000000 (.HEX + .ELF) MULTI-CHANNEL DAC/ADC TESTS PASSED!")


if __name__ == "__main__":
    main()
