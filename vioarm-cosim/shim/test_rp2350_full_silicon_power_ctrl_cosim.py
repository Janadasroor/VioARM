#!/usr/bin/env python3
"""Full-Silicon RP2350 (Pico 2) Stress Co-Simulation in VioMATRIXC ngspice.

Exercises >90% of modeled RP2350 silicon simultaneously in a 20 ms closed-loop SPICE transient:
  - Rail 1 (GP0/PA0): Hardware PWM0_A -> 1k/0.47u/4.7k RC plant -> ADC CH0 (1.40 V -> 2.25 V)
  - Rail 2 (GP1/PA1): PIO2 SM0 fed by DMA CH1 -> 1k/0.47u/4.7k RC plant -> ADC CH1 (1.85 V -> 1.15 V)
  - Sync   (GP2/PA2): PIO0 SM0 50% duty square wave (~1.65 V avg)
  - Strobe (GP3/PA3): PIO1 SM0 25% duty pulse train (~0.825 V avg)
  - LED    (GP25/PB9): SIO output tracking Rail 1 >= 1.80 V (0 V -> 3.3 V)
  - Clocks/Timers/Comms/System: RESETS (all 29), XOSC, PLL_SYS (150 MHz), PLL_USB (48 MHz),
    ROSC entropy, CLOCKS, IO_BANK0, PADS_BANK0, DWT CYCCNT, SysTick (1 kHz), TIMER0, TIMER1 (4 kHz IRQ),
    WATCHDOG (armed + kicked + SCRATCH0..3), DMA CH0 (mem-to-mem telemetry) + CH1 (PIO2),
    SPI0 (16-bit LBM loopback), I2C0 (400 kHz master), UART0 (live telemetry log).
"""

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
    with tempfile.TemporaryDirectory(prefix="rp2350_full_silicon_") as tmp:
        work = Path(tmp)
        elf = work / "rp2350_full_silicon_power_ctrl.elf"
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
                str(FW_DIR / "rp2350_full_silicon_power_ctrl.cpp"),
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

        tx_log = work / "uart0_telem.log"
        cir = work / "rp2350_full_silicon.cir"
        cir.write_text(
            f"""* RP2350 Pico 2 Full-Silicon Dual-Rail Power Supply + Triple-PIO + DMA + SPI + I2C

.model mcu d_cosim(
+  simulation="{shim_link}"
+  lib_args=["pico2" "{elf}" "-" "PA0;PA1;PA2;PA3;PB9"]
+  delay=1n)
a_mcu null [d_pwm0 d_pio2 d_pio0 d_pio1 d_led] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=5n t_fall=5n)
a_dac [d_pwm0 d_pio2 d_pio0 d_pio1 d_led] [v_pwm0 v_pio2 v_pio0 v_pio1 v_led] d2a

* Rail 1: Hardware PWM0_A (GP0) -> loaded RC plant (~17.5% droop) -> ADC CH0
R1_s v_pwm0 v_rail1 1k
C1_p v_rail1 0 0.47u
R1_l v_rail1 0 4.7k

* Rail 2: PIO2 SM0 fed by DMA CH1 (GP1) -> loaded RC plant (~17.5% droop) -> ADC CH1
R2_s v_pio2 v_rail2 1k
C2_p v_rail2 0 0.47u
R2_l v_rail2 0 4.7k

* PIO0 (50% sync clock), PIO1 (25% strobe), GP25 LED load resistors
R_pio0 v_pio0 0 10k
R_pio1 v_pio1 0 10k
R_led  v_led  0 10k

* Dual closed-loop analog feedback -> RP2350 ADC CH0 & CH1
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rail1] v_mon0 jit_adc0
Rmon0 v_mon0 0 1Meg

.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc1 [v_rail2] v_mon1 jit_adc1
Rmon1 v_mon1 0 1Meg

.tran 2u 20m 0 2u
.meas tran r1_p1    AVG v(v_rail1) FROM=6.0m  TO=9.8m
.meas tran r1_p2    AVG v(v_rail1) FROM=15.5m TO=19.8m
.meas tran r2_p1    AVG v(v_rail2) FROM=6.0m  TO=9.8m
.meas tran r2_p2    AVG v(v_rail2) FROM=15.5m TO=19.8m
.meas tran pio0_avg AVG v(v_pio0)  FROM=4.0m  TO=19.0m
.meas tran pio1_avg AVG v(v_pio1)  FROM=4.0m  TO=19.0m
.meas tran led_p1   AVG v(v_led)   FROM=6.0m  TO=9.8m
.meas tran led_p2   AVG v(v_led)   FROM=15.5m TO=19.8m
.end
"""
        )

        env = os.environ.copy()
        env["SPICE_SCRIPTS"] = str(work)
        env["VIOARM_UART_CHANNEL"] = "uart0"
        env["VIOARM_UART_TX_LOG"] = str(tx_log)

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
        for k in ("r1_p1", "r1_p2", "r2_p1", "r2_p2", "pio0_avg", "pio1_avg", "led_p1", "led_p2"):
            m = re.search(rf"{k}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", out)
            if not m:
                raise AssertionError(f"Missing {k}:\n{out}")
            vals[k] = float(m.group(1))

        telem = tx_log.read_text(errors="replace") if tx_log.exists() else ""
        print("=== RP2350 FULL-SILICON UART0 TELEMETRY LOG ===")
        print(telem)
        print("=== NGSPICE DUAL-RAIL + TRIPLE-PIO MEASUREMENTS ===")
        print(f"Rail 1 (PWM0_A -> ADC0):       {vals['r1_p1']:.3f}V (sp=1.400V) -> {vals['r1_p2']:.3f}V (sp=2.250V)")
        print(f"Rail 2 (DMA1->PIO2 -> ADC1):   {vals['r2_p1']:.3f}V (sp=1.850V) -> {vals['r2_p2']:.3f}V (sp=1.150V)")
        print(f"PIO0 50% sync (GP2):           {vals['pio0_avg']:.3f}V (expect ~1.650V)")
        print(f"PIO1 25% strobe (GP3):         {vals['pio1_avg']:.3f}V (expect ~0.825V)")
        print(f"SIO Pico 2 LED (GP25):         {vals['led_p1']:.3f}V -> {vals['led_p2']:.3f}V")

        assert "SPI0=PASS" in telem and "I2C0=PASS" in telem, f"SPI0/I2C0 failed:\n{telem}"
        assert "dma_ok=3" in telem or "dma_ok=4" in telem, f"DMA CH0 telemetry failed:\n{telem}"
        assert 1.32 <= vals["r1_p1"] <= 1.48, f"Rail 1 Phase 1 out of range: {vals}"
        assert 2.17 <= vals["r1_p2"] <= 2.33, f"Rail 1 Phase 2 out of range: {vals}"
        assert 1.75 <= vals["r2_p1"] <= 1.95, f"Rail 2 Phase 1 out of range: {vals}"
        assert 1.05 <= vals["r2_p2"] <= 1.25, f"Rail 2 Phase 2 out of range: {vals}"
        assert 1.50 <= vals["pio0_avg"] <= 1.80, f"PIO0 50% square wave out of range: {vals}"
        assert 0.70 <= vals["pio1_avg"] <= 0.95, f"PIO1 25% strobe out of range: {vals}"
        assert vals["led_p1"] < 0.1 and vals["led_p2"] > 3.1, f"GP25 LED mismatch: {vals}"
        print("PASS: RP2350 full-silicon (>90% hardware) dual-rail SPICE co-simulation verified!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
