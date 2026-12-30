#!/usr/bin/env python3
"""End-to-end Raspberry Pi Pico (RP2040) SPICE co-simulation test in VioMATRIXC.

Compiles `fw/rp2040_pico_pwm_adc.c` with `arm-none-eabi-gcc -mcpu=cortex-m0plus`
targeting 0x1000_0000 (XIP flash), converts to Intel HEX, and runs a live
VioMATRIXC ngspice transient simulation exercising:
  - RP2040 XOSC -> PLL_SYS (125 MHz) -> CLOCKS
  - TIMER_IRQ_0 (100 us hardware timer ISR + WFI)
  - ADC CH0 (GP26 / vioarm_adc0) driven by a stepped SPICE source:
      t < 4 ms:  0.825 V (25% of 3.3 V) -> PWM0A ~25% duty -> RC filter ~0.825 V, GP25 LED = 0 V
      t >= 4 ms: 2.475 V (75% of 3.3 V) -> PWM0A ~75% duty -> RC filter ~2.475 V, GP25 LED = 3.3 V
  - Hardware PWM Slice 0 CH A on GP0 (co-sim PA0) driving a 1 kOhm / 0.47 uF RC low-pass filter
  - Pico onboard LED GP25 (co-sim PB9) threshold indicator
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


def build_rp2040_fw(work_dir: Path) -> tuple[Path, Path]:
    elf_path = work_dir / "rp2040_pico_pwm_adc.elf"
    hex_path = work_dir / "rp2040_pico_pwm_adc.hex"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m0plus",
            "-mthumb",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            f"-T{FW_DIR / 'rp2040_1000.ld'}",
            str(FW_DIR / "rp2040_pico_pwm_adc.c"),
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

    cir = work_dir / f"rp2040_pico_{tag}.cir"
    cir.write_text(
        f"""* Raspberry Pi Pico (RP2040) {tag} Closed-Loop ADC -> 20 kHz PWM -> RC Filter + LED Co-Sim

* 1) RP2040 MCU digital co-sim block: PA0 = GP0 (PWM0A), PB9 = GP25 (onboard LED)
.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["pico" "{fw_path}" "-" "PA0;PB9"]
+  delay=1n)
a_mcu null [d_pa0 d_pb9] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac [d_pa0 d_pb9] [v_pwm v_led] d2a

* 2) Stepped analog sensor voltage on RP2040 ADC0 (GP26): 0.825 V -> 2.475 V at t = 4 ms
Vsen v_sen 0 PWL(0 0.825 3.99m 0.825 4.01m 2.475 8m 2.475)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sen] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

* 3) Analog RC low-pass filter on GP0 PWM output (fc ~ 338 Hz, tau = 0.47 ms)
R_lpf v_pwm v_filt 1k
C_lpf v_filt 0 0.47u
R_led v_led 0 10k

.tran 2u 8m 0 2u
.meas tran vfilt_low  AVG v(v_filt) FROM=2.5m TO=3.8m
.meas tran vfilt_high AVG v(v_filt) FROM=6.5m TO=7.8m
.meas tran vled_low   AVG v(v_led)  FROM=2.5m TO=3.8m
.meas tran vled_high  AVG v(v_led)  FROM=6.5m TO=7.8m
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
    for key in ("vfilt_low", "vfilt_high", "vled_low", "vled_high"):
        m = re.search(rf"{key}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
        if not m:
            raise AssertionError(f"Missing measurement {key} in ngspice output:\n{out}")
        vals[key] = float(m.group(1))
    return vals


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="vioarm_rp2040_cosim_") as tmp:
        work_dir = Path(tmp)
        elf_path, hex_path = build_rp2040_fw(work_dir)
        for tag, fw in (("elf", elf_path), ("hex", hex_path)):
            vals = run_spice(fw, work_dir, tag)
            print(
                f"[RP2040 Pico {tag.upper()}] "
                f"vfilt_low={vals['vfilt_low']:.3f}V (expect ~0.825V), "
                f"vfilt_high={vals['vfilt_high']:.3f}V (expect ~2.475V), "
                f"vled_low={vals['vled_low']:.3f}V (expect 0.000V), "
                f"vled_high={vals['vled_high']:.3f}V (expect 3.300V)"
            )
            assert 0.72 <= vals["vfilt_low"] <= 0.93, f"vfilt_low out of range: {vals}"
            assert 2.35 <= vals["vfilt_high"] <= 2.60, f"vfilt_high out of range: {vals}"
            assert vals["vled_low"] < 0.1, f"vled_low should be 0V: {vals}"
            assert vals["vled_high"] > 3.1, f"vled_high should be 3.3V: {vals}"
    print("PASS: Raspberry Pi Pico (RP2040) ELF & HEX SPICE co-simulation verified!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
