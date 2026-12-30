#!/usr/bin/env python3
"""Live VioMATRIXC ngspice co-simulation of VioPy 0.2 on STM32F407 running a
2 kHz Python PID controller while accepting live USART1 REPL commands to tune
Kp/Ki/Kd, change setpoints, inspect ADC/DAC telemetry, and poke GPIOD MMIO."""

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
    with tempfile.TemporaryDirectory(prefix="viopy_live_pid_repl_") as tmp:
        work = Path(tmp)
        elf = work / "stm32f407_viopy_live_pid_repl.elf"
        subprocess.run(
            [
                "arm-none-eabi-g++",
                "-mcpu=cortex-m4",
                "-mthumb",
                "-mfpu=fpv4-sp-d16",
                "-mfloat-abi=hard",
                "-O2",
                "-std=c++17",
                "-fno-exceptions",
                "-fno-rtti",
                "-Wall",
                "-Wextra",
                "-ffreestanding",
                "-nostdlib",
                f"-T{FW_DIR / 'stm32f407_viopy.ld'}",
                str(FW_DIR / "stm32f407_viopy_live_pid_repl.cpp"),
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

        # Live timed USART1 REPL commands injected WHILE ngspice is running!
        rx_script = work / "repl_commands.txt"
        rx_script.write_text(
            "# Live Python commands sent over USART1 during 90 ms ngspice transient\n"
            "15.0: print('p1 v=', adc_mv(0), 'u=', u_mv)\n"
            "20.0: kp = 1.05\n"
            "21.5: ki = 0.85\n"
            "23.0: kd = 0.06\n"
            "24.5: sp = 1950.0\n"
            "50.0: mem32_write(0x40020C18, 1 << 14)\n"
            "51.0: print('p2 v=', adc_mv(0), 'kp=', kp)\n"
            "54.0: hex(mem32_read(0x40020C14))\n"
            "57.5: sp = 1400.0\n"
            "82.0: print('p3 v=', adc_mv(0), 'sp=', sp)\n"
        )
        tx_log = work / "usart1_tx.log"

        cir = work / "viopy_live_pid_repl.cir"
        cir.write_text(
            f"""* VioPy Live Interactive PID + USART1 REPL on STM32F407 in ngspice

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["stm32f407" "{elf}" "-" "PD12;PD14"]
+  delay=1n)
a_mcu null [d_pd12 d_pd14] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac_dig [d_pd12 d_pd14] [v_led12 v_led14] d2a
R_led12 v_led12 0 10k
R_led14 v_led14 0 10k

* STM32F407 12-bit DAC0 driving 2-stage loaded RC plant (~30% DC droop)
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_out] v_dac0 jit_dac0
R1 v_dac0 v_mid 1k
C1 v_mid 0 0.22u
R2 v_mid v_out 1k
C2 v_out 0 0.22u
R_load v_out 0 4.7k

* True closed-loop analog feedback: v(v_out) -> STM32F407 ADC1 CH0
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_out] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

.tran 5u 90m 0 5u
.meas tran vout_p1   AVG v(v_out)   FROM=14.0m TO=19.0m
.meas tran vout_p2   AVG v(v_out)   FROM=49.0m TO=56.0m
.meas tran vout_p3   AVG v(v_out)   FROM=81.0m TO=88.0m
.meas tran vdac_p2   AVG v(v_dac0)  FROM=49.0m TO=56.0m
.meas tran vled12_p1 AVG v(v_led12) FROM=14.0m TO=19.0m
.meas tran vled12_p2 AVG v(v_led12) FROM=49.0m TO=56.0m
.meas tran vled12_p3 AVG v(v_led12) FROM=81.0m TO=88.0m
.meas tran vled14_p1 AVG v(v_led14) FROM=14.0m TO=19.0m
.meas tran vled14_p3 AVG v(v_led14) FROM=81.0m TO=88.0m
.end
"""
        )

        env = os.environ.copy()
        env["SPICE_SCRIPTS"] = str(work)
        env["VIOARM_UART_CHANNEL"] = "usart1"
        env["VIOARM_UART_RX_SCRIPT"] = str(rx_script)
        env["VIOARM_UART_TX_LOG"] = str(tx_log)
        env["VIOARM_UART_BYTE_US"] = "100"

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
        for k in (
            "vout_p1", "vout_p2", "vout_p3", "vdac_p2",
            "vled12_p1", "vled12_p2", "vled12_p3",
            "vled14_p1", "vled14_p3",
        ):
            m = re.search(rf"{k}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
            if not m:
                raise AssertionError(f"Missing {k}:\n{out}")
            vals[k] = float(m.group(1))

        transcript = tx_log.read_text(errors="replace") if tx_log.exists() else ""
        print("=== LIVE STM32F407 USART1 REPL TRANSCRIPT (DURING NGSPICE TRANSIENT) ===")
        print(transcript)
        print("=== NGSPICE ANALOG & DIGITAL MEASUREMENTS ===")
        print(
            f"Phase 1 (boot sp=1.100V):        vout={vals['vout_p1']:.3f}V, "
            f"PD12={vals['vled12_p1']:.3f}V, PD14={vals['vled14_p1']:.3f}V"
        )
        print(
            f"Phase 2 (REPL sp=1.950V, tuned): vout={vals['vout_p2']:.3f}V "
            f"(vdac={vals['vdac_p2']:.3f}V), PD12={vals['vled12_p2']:.3f}V"
        )
        print(
            f"Phase 3 (REPL sp=1.400V, PD14!): vout={vals['vout_p3']:.3f}V, "
            f"PD12={vals['vled12_p3']:.3f}V, PD14={vals['vled14_p3']:.3f}V"
        )

        assert 1.04 <= vals["vout_p1"] <= 1.16, f"Phase 1 out of range: {vals}"
        assert 1.88 <= vals["vout_p2"] <= 2.02, f"Phase 2 out of range: {vals}"
        assert 1.34 <= vals["vout_p3"] <= 1.46, f"Phase 3 out of range: {vals}"
        assert vals["vdac_p2"] > 2.65, f"DAC did not compensate 30% droop at 1.95V: {vals}"
        assert vals["vled12_p1"] < 0.1 and vals["vled12_p2"] > 3.1 and vals["vled12_p3"] < 0.1
        assert vals["vled14_p1"] < 0.1 and vals["vled14_p3"] > 3.1
        assert "p1 v=" in transcript
        assert "p2 v=" in transcript and "kp= 1.050" in transcript
        assert "0x00005000" in transcript
        assert "p3 v=" in transcript and "sp= 1400.000" in transcript
        print("PASS: Live USART1 REPL PID tuning + MMIO poke verified inside ngspice!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
