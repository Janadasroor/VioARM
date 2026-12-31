#!/usr/bin/env python3
"""Live VioMATRIXC ngspice co-simulation of VioPy v0.3 (`def` functions + `return` +
`global` + hardware `pwm()`) running on Raspberry Pi Pico 2 (RP2350 Cortex-M33 @ 150 MHz)
with concurrent PL011 UART0 live REPL tuning."""

import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

SHIM_DIR = Path(__file__).resolve().parent
FW_DIR = SHIM_DIR / "fw"
VIOARM_ROOT = SHIM_DIR.parent.parent
VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(VIOARM_ROOT.parent / "VioMATRIXC")))
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
NGSPICE = VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="viopy_v03_rp2350_") as tmp:
        work = Path(tmp)
        elf = work / "rp2350_viopy_v03_live_pwm_repl.elf"
        subprocess.run(
            [
                "arm-none-eabi-g++",
                "-mcpu=cortex-m33",
                "-mthumb",
                "-mfpu=fpv5-sp-d16",
                "-mfloat-abi=hard",
                "-O2",
                "-std=c++17",
                "-fno-exceptions",
                "-fno-rtti",
                "-Wall",
                "-Wextra",
                "-ffreestanding",
                "-nostdlib",
                f"-T{FW_DIR / 'rp2350_viopy.ld'}",
                str(FW_DIR / "rp2350_viopy_v03_live_pwm_repl.cpp"),
                "-o",
                str(elf),
            ],
            check=True,
        )
        subprocess.run(["arm-none-eabi-size", str(elf)], check=True)

        shim_link = work / "libvioarm_xspice_shim.so"
        shim_link.symlink_to(SHIM_SO)
        (work / "spinit").write_text(
            f"if $?xspice_enabled\n"
            f" codemodel {ANALOG_CM}\n"
            f" codemodel {DIGITAL_CM}\n"
            f"end\n"
        )

        # Live UART0 REPL commands injected while RP2350 @ 150 MHz regulates the SPICE plant!
        rx_script = work / "uart0_repl.txt"
        rx_script.write_text(
            "# Live Python commands sent over RP2350 PL011 UART0 during ngspice transient\n"
            "6.0: def err_pct(v, s): return (v - s) * 100.0 / s\n"
            "10.5: print('p1 v=', adc_mv(0), 'e%=', err_pct(adc_mv(0), sp))\n"
            "15.5: kp = 0.055\n"
            "16.5: ki = 0.025\n"
            "17.5: sp = 2350.0\n"
            "27.0: print('p2 v=', adc_mv(0), 'u%=', u_pct)\n"
            "30.0: print('pwm_cc=', mem32_read(0x400A800C))\n"
            "32.5: sp = 1300.0\n"
            "41.5: print('p3 v=', adc_mv(0), 'sp=', sp)\n"
        )
        tx_log = work / "uart0_tx.log"

        cir = work / "rp2350_viopy_v03_pwm.cir"
        cir.write_text(
            f"""* VioPy v0.3 (`def` + `pwm`) Live RP2350 Pico 2 Controller + UART0 REPL

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["pico2" "{elf}" "-" "PA0;PB9"]
+  delay=1n)
a_mcu null [d_pa0 d_pb9] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac [d_pa0 d_pb9] [v_pwm v_led] d2a

* Loaded RC plant (~17.5% DC droop from 4.7k load) driven by RP2350 150 kHz hardware PWM0_A
R_s v_pwm v_out 1k
C_p v_out 0 0.47u
R_load v_out 0 4.7k
R_led v_led 0 10k

* True closed-loop analog feedback: v(v_out) -> RP2350 ADC0
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_out] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

.tran 2u 45m 0 2u
.meas tran vout_p1  AVG v(v_out) FROM=9.0m  TO=15.0m
.meas tran vout_p2  AVG v(v_out) FROM=25.0m TO=31.0m
.meas tran vout_p3  AVG v(v_out) FROM=39.5m TO=44.5m
.meas tran vpwm_p2  AVG v(v_pwm) FROM=25.0m TO=31.0m
.meas tran vled_p1  AVG v(v_led) FROM=9.0m  TO=15.0m
.meas tran vled_p2  AVG v(v_led) FROM=25.0m TO=31.0m
.meas tran vled_p3  AVG v(v_led) FROM=39.5m TO=44.5m
.end
"""
        )

        env = os.environ.copy()
        env["SPICE_SCRIPTS"] = str(work)
        env["VIOARM_UART_CHANNEL"] = "uart0"
        env["VIOARM_UART_RX_SCRIPT"] = str(rx_script)
        env["VIOARM_UART_TX_LOG"] = str(tx_log)
        env["VIOARM_UART_BYTE_US"] = "50"

        res = subprocess.run(
            [str(NGSPICE), "-b", str(cir)],
            cwd=str(work),
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        out = res.stdout + "\n" + res.stderr
        if res.returncode != 0:
            raise RuntimeError(f"ngspice exit {res.returncode}:\n{out}")

        vals = {}
        for k in ("vout_p1", "vout_p2", "vout_p3", "vpwm_p2", "vled_p1", "vled_p2", "vled_p3"):
            m = re.search(rf"{k}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
            if not m:
                raise AssertionError(f"Missing {k}:\n{out}")
            vals[k] = float(m.group(1))

        transcript = tx_log.read_text(errors="replace") if tx_log.exists() else ""
        print("=== LIVE RP2350 PICO 2 UART0 REPL TRANSCRIPT (DURING NGSPICE TRANSIENT) ===")
        print(transcript)
        print("=== NGSPICE ANALOG & DIGITAL MEASUREMENTS (RP2350 150 MHz Cortex-M33) ===")
        print(f"Phase 1 (boot def pid_step, sp=1.550V): vout={vals['vout_p1']:.3f}V, GP25={vals['vled_p1']:.3f}V")
        print(f"Phase 2 (REPL sp=2.350V, tuned):        vout={vals['vout_p2']:.3f}V (vpwm={vals['vpwm_p2']:.3f}V), GP25={vals['vled_p2']:.3f}V")
        print(f"Phase 3 (REPL sp=1.300V):               vout={vals['vout_p3']:.3f}V, GP25={vals['vled_p3']:.3f}V")

        assert 1.47 <= vals["vout_p1"] <= 1.63, f"Phase 1 out of range: {vals}"
        assert 2.27 <= vals["vout_p2"] <= 2.43, f"Phase 2 out of range: {vals}"
        assert 1.22 <= vals["vout_p3"] <= 1.38, f"Phase 3 out of range: {vals}"
        assert vals["vpwm_p2"] > vals["vout_p2"] + 0.35, f"PWM did not compensate load droop: {vals}"
        assert vals["vled_p1"] < 0.1 and vals["vled_p2"] > 3.1 and vals["vled_p3"] < 0.1
        assert "def err_pct(v, s):" in transcript
        assert "p1 v=" in transcript and "e%=" in transcript
        assert "p2 v=" in transcript and "u%=" in transcript
        assert "pwm_cc=" in transcript
        assert "p3 v=" in transcript and "sp= 1300.000" in transcript
        print("PASS: VioPy v0.3 (`def` + `pwm`) live RP2350 Pico 2 controller verified in ngspice!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
