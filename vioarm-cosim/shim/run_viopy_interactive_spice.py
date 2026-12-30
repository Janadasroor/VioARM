#!/usr/bin/env python3
"""Interactive terminal & POSIX FIFO launcher/tester for VioPy 0.2 live PID + USART1 REPL
running inside VioMATRIXC ngspice on STM32F407.

Usage:
  Interactive (type Python commands by hand while ngspice runs):
    python3 vioarm-cosim/shim/run_viopy_interactive_spice.py [--duration-ms 250] [--pace 200]

  Automated live E2E verification:
    python3 vioarm-cosim/shim/run_viopy_interactive_spice.py --test-fifo
    python3 vioarm-cosim/shim/run_viopy_interactive_spice.py --test-stdin
"""

import argparse
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

SHIM_DIR = Path(__file__).resolve().parent
FW_DIR = SHIM_DIR / "fw"
VIOARM_ROOT = SHIM_DIR.parent.parent
VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(VIOARM_ROOT.parent / "VioMATRIXC")))
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
NGSPICE = VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"


def build_firmware(work: Path) -> Path:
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
    return elf


def write_netlist(work: Path, elf: Path, duration_ms: float) -> Path:
    shim_link = work / "libvioarm_xspice_shim.so"
    shim_link.symlink_to(SHIM_SO)
    (work / "spinit").write_text(
        f"if $?xspice_enabled\n"
        f" codemodel {ANALOG_CM}\n"
        f" codemodel {DIGITAL_CM}\n"
        f"end\n"
    )
    t_end = duration_ms
    t_m1 = max(1.0, duration_ms - 8.0)
    t_m2 = max(t_m1 + 0.5, duration_ms - 1.0)
    cir = work / "viopy_interactive.cir"
    cir.write_text(
        f"""* VioPy Interactive Live PID + USART1 REPL on STM32F407 in ngspice

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["stm32f407" "{elf}" "-" "PD12;PD14"]
+  delay=1n)
a_mcu null [d_pd12 d_pd14] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac_dig [d_pd12 d_pd14] [v_led12 v_led14] d2a
R_led12 v_led12 0 10k
R_led14 v_led14 0 10k

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_out] v_dac0 jit_dac0
R1 v_dac0 v_mid 1k
C1 v_mid 0 0.22u
R2 v_mid v_out 1k
C2 v_out 0 0.22u
R_load v_out 0 4.7k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_out] v_adc0_mon jit_adc0
Rmon0 v_adc0_mon 0 1Meg

.tran 5u {t_end:.1f}m 0 5u
.meas tran vout_end   AVG v(v_out)   FROM={t_m1:.1f}m TO={t_m2:.1f}m
.meas tran vled12_end AVG v(v_led12) FROM={t_m1:.1f}m TO={t_m2:.1f}m
.meas tran vled14_end AVG v(v_led14) FROM={t_m1:.1f}m TO={t_m2:.1f}m
.end
"""
    )
    return cir


def parse_meas(out: str) -> dict:
    vals = {}
    for k in ("vout_end", "vled12_end", "vled14_end"):
        m = re.search(rf"{k}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\\d+)?)", out)
        if not m:
            raise AssertionError(f"Missing {k} in ngspice output:\n{out}")
        vals[k] = float(m.group(1))
    return vals


def run_live_test(mode: str) -> int:
    assert mode in ("fifo", "stdin")
    with tempfile.TemporaryDirectory(prefix=f"viopy_{mode}_") as tmp:
        work = Path(tmp)
        elf = build_firmware(work)
        cir = write_netlist(work, elf, duration_ms=65.0)

        env = os.environ.copy()
        env["SPICE_SCRIPTS"] = str(work)
        env["VIOARM_UART_CHANNEL"] = "usart1"
        env["VIOARM_UART_TX_ECHO"] = "1"
        env["VIOARM_UART_BYTE_US"] = "100"
        # 50x wall-clock pacing: 65 ms simulated takes ~3.25 s wall-clock
        env["VIOARM_UART_PACE_RATIO"] = "50"

        fifo_path = work / "usart1_rx.fifo"
        if mode == "fifo":
            os.mkfifo(fifo_path)
            env["VIOARM_UART_RX_FIFO"] = str(fifo_path)
        else:
            env["VIOARM_UART_RX_STDIN"] = "1"

        proc = subprocess.Popen(
            [str(NGSPICE), "-b", str(cir)],
            cwd=str(work),
            env=env,
            stdin=subprocess.PIPE if mode == "stdin" else subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

        captured_err: list[str] = []
        ready_ev = threading.Event()

        def read_stderr() -> None:
            assert proc.stderr is not None
            while True:
                ch = proc.stderr.read(1)
                if not ch:
                    break
                captured_err.append(ch)
                if "".join(captured_err[-4:]) == ">>> ":
                    ready_ev.set()

        t_err = threading.Thread(target=read_stderr, daemon=True)
        t_err.start()

        assert ready_ev.wait(timeout=5.0), "Timed out waiting for STM32F407 REPL prompt"

        cmds = [
            "kp = 1.05",
            "ki = 0.85",
            "kd = 0.06",
            "sp = 1950.0",
            "mem32_write(0x40020C18, 1 << 14)",
            "hex(mem32_read(0x40020C14))",
            "print('live_v=', adc_mv(0), 'sp=', sp)",
        ]

        def send_line(line: str) -> None:
            if mode == "fifo":
                # Separate open/write/close per command proves FIFO stays alive across writers!
                with open(fifo_path, "w", encoding="utf-8") as f:
                    f.write(line + "\n")
                    f.flush()
            else:
                assert proc.stdin is not None
                proc.stdin.write(line + "\n")
                proc.stdin.flush()

        for cmd in cmds:
            send_line(cmd)
            time.sleep(0.18)

        if mode == "stdin" and proc.stdin is not None:
            proc.stdin.close()

        assert proc.stdout is not None
        stdout = proc.stdout.read()
        proc.wait(timeout=30.0)
        t_err.join(timeout=5.0)
        stderr_text = "".join(captured_err)
        if proc.returncode != 0:
            raise RuntimeError(f"ngspice exit {proc.returncode}:\n{stdout}\n{stderr_text}")

        vals = parse_meas(stdout + "\n" + stderr_text)
        print(f"=== LIVE {mode.upper()} USART1 REPL ECHO (STDERR) ===")
        print(stderr_text)
        print(
            f"[LIVE {mode.upper()} NGSPICE] vout_end={vals['vout_end']:.3f}V (sp=1.950V), "
            f"PD12={vals['vled12_end']:.3f}V, PD14={vals['vled14_end']:.3f}V"
        )

        assert 1.88 <= vals["vout_end"] <= 2.02, f"vout_end out of range: {vals}"
        assert vals["vled12_end"] > 3.1, f"PD12 expected 3.3V: {vals}"
        assert vals["vled14_end"] > 3.1, f"PD14 expected 3.3V: {vals}"
        assert "0x00005000" in stderr_text
        assert "live_v=" in stderr_text and "sp= 1950.000" in stderr_text
        print(f"PASS: Live interactive {mode.upper()} UART console bridge verified inside ngspice!")
    return 0


def run_interactive(duration_ms: float, pace: float) -> int:
    with tempfile.TemporaryDirectory(prefix="viopy_interactive_") as tmp:
        work = Path(tmp)
        elf = build_firmware(work)
        cir = write_netlist(work, elf, duration_ms=duration_ms)

        env = os.environ.copy()
        env["SPICE_SCRIPTS"] = str(work)
        env["VIOARM_UART_CHANNEL"] = "usart1"
        env["VIOARM_UART_RX_STDIN"] = "1"
        env["VIOARM_UART_TX_ECHO"] = "1"
        env["VIOARM_UART_BYTE_US"] = "100"
        env["VIOARM_UART_PACE_RATIO"] = str(pace)

        print(
            f"Launching STM32F407 VioPy PID + live USART1 REPL in ngspice "
            f"({duration_ms:.0f} ms sim @ {pace:.0f}x wall-clock pacing).\n"
            f"Type Python commands like: sp = 1950.0 | kp = 1.2 | adc_mv(0) | hex(mem32_read(0x40020C14))\n",
            file=sys.stderr,
            flush=True,
        )
        res = subprocess.run([str(NGSPICE), "-b", str(cir)], cwd=str(work), env=env, check=False)
        return res.returncode


def main() -> int:
    ap = argparse.ArgumentParser(description="Interactive & FIFO VioPy STM32F407 + ngspice runner")
    ap.add_argument("--test-fifo", action="store_true", help="Run automated live POSIX FIFO E2E test")
    ap.add_argument("--test-stdin", action="store_true", help="Run automated live stdin E2E test")
    ap.add_argument("--duration-ms", type=float, default=250.0, help="Transient duration in ms (interactive)")
    ap.add_argument("--pace", type=float, default=200.0, help="Wall-clock pacing ratio (interactive)")
    args = ap.parse_args()

    if args.test_fifo:
        return run_live_test("fifo")
    if args.test_stdin:
        return run_live_test("stdin")
    return run_interactive(args.duration_ms, args.pace)


if __name__ == "__main__":
    sys.exit(main())
