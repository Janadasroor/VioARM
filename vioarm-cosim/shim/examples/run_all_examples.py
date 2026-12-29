#!/usr/bin/env python3
"""Compile & run 8 real-world CubeIDE-style 0x0800_0000 .HEX + SPICE user examples.

Each example compiles authentic bare-metal C firmware (`ex01..ex08_*.c`) into a
standard STM32 0x0800_0000 Intel HEX file, pairs it with a real analog/power
SPICE netlist, runs VioMATRIXC transient co-simulation in parallel, verifies
quantitative electrical + firmware assertions, and renders an 8-panel waveform
summary chart.
"""

from __future__ import annotations

import concurrent.futures
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

EXAMPLES_DIR = Path(__file__).resolve().parent
SHIM_DIR = EXAMPLES_DIR.parent
LD_SCRIPT = SHIM_DIR / "fw" / "stm32f103_0800.ld"
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[3]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
WORK_ROOT = Path("/tmp/vioarm_user_examples")


@dataclass
class ExampleResult:
    idx: int
    slug: str
    title: str
    hex_bytes: int
    elapsed_s: float
    passed: bool
    summary: str
    wave_path: Path
    signals: list[str]


def compile_hex(c_name: str, work: Path) -> tuple[Path, int]:
    work.mkdir(parents=True, exist_ok=True)
    elf = work / "fw.elf"
    hex_path = work / "fw.hex"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m3",
            "-mthumb",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            f"-I{EXAMPLES_DIR}",
            f"-T{LD_SCRIPT}",
            str(EXAMPLES_DIR / c_name),
            "-o",
            str(elf),
        ],
        check=True,
    )
    subprocess.run(
        ["arm-none-eabi-objcopy", "-O", "ihex", str(elf), str(hex_path)],
        check=True,
    )
    header = hex_path.read_text().splitlines()[0].strip()
    assert header == ":020000040800F2", f"{c_name}: bad HEX header {header!r}"
    return hex_path, hex_path.stat().st_size


def prepare_spice_dir(work: Path) -> Path:
    work.mkdir(parents=True, exist_ok=True)
    (work / "spinit").write_text(
        "* VioMATRIXC local spinit\n"
        "if $?xspice_enabled\n"
        f" codemodel {ANALOG_CM}\n"
        f" codemodel {DIGITAL_CM}\n"
        "end\n"
    )
    shim_link = work / "libvioarm_xspice_shim.so"
    if not shim_link.exists():
        shim_link.symlink_to(SHIM_SO)
    return shim_link


def run_ngspice(cir: Path, work: Path) -> str:
    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(work)
    env["LD_LIBRARY_PATH"] = f"{_VIOARM_ROOT / 'target' / 'release'}:" + env.get("LD_LIBRARY_PATH", "")
    res = subprocess.run(
        [str(NGSPICE), "-b", str(cir)],
        capture_output=True,
        text=True,
        env=env,
        timeout=45,
    )
    if res.returncode != 0:
        raise RuntimeError(f"ngspice failed ({res.returncode}):\n{res.stdout}\n{res.stderr}")
    return res.stdout + "\n" + res.stderr


def load_wrdata(path: Path, n_signals: int) -> tuple[np.ndarray, list[np.ndarray]]:
    data = np.loadtxt(path, skiprows=1)
    if data.ndim == 1:
        data = data[None, :]
    t = data[:, 0]
    ys = [data[:, 2 * i + 1] for i in range(n_signals)]
    return t, ys


def val_at(t: np.ndarray, y: np.ndarray, target_t: float) -> float:
    return float(np.interp(target_t, t, y))


def avg_in(t: np.ndarray, y: np.ndarray, t0: float, t1: float) -> float:
    mask = (t >= t0) & (t <= t1)
    return float(np.mean(y[mask])) if np.any(mask) else float("nan")


# ---------------------------------------------------------------------------
# 8 Real-World User Examples
# ---------------------------------------------------------------------------

def run_ex01() -> ExampleResult:
    t0 = time.perf_counter()
    work = WORK_ROOT / "ex01_ntc_fan"
    shim = prepare_spice_dir(work)
    fw, hsz = compile_hex("ex01_ntc_fan.c", work)
    wave = work / "wave.txt"
    cir = work / "circuit.cir"
    cir.write_text(f"""* Ex01: Smart NTC Thermistor Fan Controller (STM32F103 .HEX + SPICE)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_fan d_ot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_fan d_ot] [v_fan_g v_ot] d2a
Rgf v_fan_g 0 100k
Rot v_ot 0 100k

* Swept NTC divider voltage: 25C (0.8V) -> 75C (2.8V) -> 25C (0.8V)
Vntc v_ntc 0 PWL(0 0.8  100u 0.8  450u 2.8  550u 2.8  900u 0.8  1m 0.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc] v_ntc_m jit_adc0
Rm0 v_ntc_m 0 1Meg

* Low-side NMOS fan driver (12 V fan coil + flyback diode)
V12 v_12 0 DC 12
Lfan v_12 v_fn 200u
Rfan v_fn v_fd 12
Dfly v_fd v_12 dmod
.model dmod D(Is=1e-9 N=1.5)
.model sw_nmos VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)
Sfan v_fd 0 v_fan_g 0 sw_nmos

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ntc) v(v_fan_g) v(v_ot)
quit
.endc
.end
""")
    run_ngspice(cir, work)
    t, [v_ntc, v_fan, v_ot] = load_wrdata(wave, 3)
    # Cool at 80us: fan=0, ot=0; Hot at 500us: fan=3.3, ot=3.3; Hysteresis hold at 700us (v_ntc~1.5V): fan=3.3, ot=0; Cooled at 960us: fan=0
    c_fan = val_at(t, v_fan, 80e-6)
    h_fan = val_at(t, v_fan, 500e-6)
    h_ot = val_at(t, v_ot, 500e-6)
    hys_fan = val_at(t, v_fan, 720e-6)
    end_fan = val_at(t, v_fan, 960e-6)
    ok = (c_fan < 0.2) and (h_fan > 3.0) and (h_ot > 3.0) and (hys_fan > 3.0) and (end_fan < 0.2)
    return ExampleResult(
        1, "ex01_ntc_fan", "1. NTC Thermistor Fan Controller",
        hsz, time.perf_counter() - t0, ok,
        f"Cool={c_fan:.1f}V, Hot={h_fan:.1f}V/OT={h_ot:.1f}V, HystHold={hys_fan:.1f}V, End={end_fan:.1f}V",
        wave, ["NTC Temp (V)", "Fan Gate (V)", "Over-Temp LED (V)"]
    )


def run_ex02() -> ExampleResult:
    t0 = time.perf_counter()
    work = WORK_ROOT / "ex02_hbridge_motor"
    shim = prepare_spice_dir(work)
    fw, hsz = compile_hex("ex02_hbridge_motor.c", work)
    wave = work / "wave.txt"
    cir = work / "circuit.cir"
    cir.write_text(f"""* Ex02: Bidirectional H-Bridge DC Motor with Over-Current Trip
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

* FWD pulse 50..300us, REV pulse 400..650us, then FWD+stall 750..1000us
Vfwd v_fwd 0 PWL(0 0  49u 0  50u 3.3  300u 3.3  301u 0  749u 0  750u 3.3  1m 3.3)
Vrev v_rev 0 PWL(0 0  399u 0 400u 3.3 650u 3.3  651u 0  1m 0)
a_in [v_fwd v_rev] [d_fwd d_rev] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1;PA2"] delay=1n)
a_mcu [d_fwd d_rev] [d_in1 d_in2 d_flt] null mcu
a_out [d_in1 d_in2 d_flt] [v_in1 v_in2 v_flt] d2a
R1 v_in1 0 100k
R2 v_in2 0 100k
R3 v_flt 0 100k

* H-Bridge behavioral power stage (12 V bus) driving RL motor (R=6 Ohm, L=400 uH)
E_va v_a 0 VALUE={{12.0 * (V(v_in1) / 3.3)}}
E_vb v_b 0 VALUE={{12.0 * (V(v_in2) / 3.3)}}
Rmot v_a v_m1 6
Lmot v_m1 v_b 400u

* Current-sense amplifier (1.0 V/A + injected 2.6 V stall fault at t=820 us)
Vis_stall v_stall 0 PWL(0 0  819u 0  820u 2.6  1m 2.6)
B_is v_isense 0 V=abs(V(v_a, v_m1))/6.0 + V(v_stall)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_isense] v_is_m jit_adc0
Rm0 v_is_m 0 1Meg

* Differential motor voltage for clean plotting
B_vmot v_mot 0 V=V(v_a) - V(v_b)

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mot) v(v_isense) v(v_flt)
quit
.endc
.end
""")
    run_ngspice(cir, work)
    t, [v_mot, v_is, v_flt] = load_wrdata(wave, 3)
    fwd_v = val_at(t, v_mot, 200e-6)
    rev_v = val_at(t, v_mot, 550e-6)
    post_flt_v = val_at(t, v_mot, 900e-6)
    flt_hi = val_at(t, v_flt, 900e-6)
    ok = (fwd_v > 10.0) and (rev_v < -10.0) and (abs(post_flt_v) < 0.5) and (flt_hi > 3.0)
    return ExampleResult(
        2, "ex02_hbridge_motor", "2. H-Bridge Motor + OC Trip",
        hsz, time.perf_counter() - t0, ok,
        f"FWD={fwd_v:+.1f}V, REV={rev_v:+.1f}V, OC_Trip={flt_hi:.1f}V -> Vmot={post_flt_v:.1f}V",
        wave, ["V_motor (V)", "I_sense (V)", "OC Fault (V)"]
    )


def run_ex03() -> ExampleResult:
    t0 = time.perf_counter()
    work = WORK_ROOT / "ex03_dual_dac_mixer"
    shim = prepare_spice_dir(work)
    fw, hsz = compile_hex("ex03_dual_dac_mixer.c", work)
    wave = work / "wave.txt"
    cir = work / "circuit.cir"
    cir.write_text(f"""* Ex03: Dual-DAC Sine + Harmonic Triangle Summer & VU Meter
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_vu0 d_vu1 d_vu2] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_vu0 d_vu1 d_vu2] [v_vu0 v_vu1 v_vu2] d2a
Rvu0 v_vu0 0 100k
Rvu1 v_vu1 0 100k
Rvu2 v_vu2 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_dac0 jit_dac0
a_dac1 [v_zero] v_dac1 jit_dac1

* Equal-weight analog resistor summer + RC reconstruction low-pass filter
Rs0 v_dac0 v_sum 10k
Rs1 v_dac1 v_sum 10k
Cfilt v_sum 0 1n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sum] v_sum_m jit_adc0
Rm0 v_sum_m 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_dac1) v(v_sum)
quit
.endc
.end
""")
    run_ngspice(cir, work)
    t, [v_d0, v_d1, v_sum] = load_wrdata(wave, 3)
    mask = t >= 200e-6
    p2p0 = float(np.ptp(v_d0[mask]))
    p2p1 = float(np.ptp(v_d1[mask]))
    p2ps = float(np.ptp(v_sum[mask]))
    ok = (p2p0 > 1.5) and (p2p1 > 1.0) and (p2ps > 1.0)
    return ExampleResult(
        3, "ex03_dual_dac_mixer", "3. Dual-DAC Audio Mixer + Filter",
        hsz, time.perf_counter() - t0, ok,
        f"DAC0 p2p={p2p0:.2f}V, DAC1 p2p={p2p1:.2f}V, Mixed p2p={p2ps:.2f}V",
        wave, ["DAC0 Sine (V)", "DAC1 Tri (V)", "Filtered Mix (V)"]
    )


def run_ex04() -> ExampleResult:
    t0 = time.perf_counter()
    work = WORK_ROOT / "ex04_solar_mppt"
    shim = prepare_spice_dir(work)
    fw, hsz = compile_hex("ex04_solar_mppt.c", work)
    wave = work / "wave.txt"
    cir = work / "circuit.cir"
    cir.write_text(f"""* Ex04: Solar Panel Buck Converter with Dual-ADC P&O MPPT
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_act] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_act] [v_pwm v_act] d2a
Rp0 v_pwm 0 100k
Rp1 v_act 0 100k

* Behavioral PV panel: Voc=18V, Rser=6 Ohm (MPP = 9V @ 1.5A = 13.5W) + Cin=10uF
Vpv_oc v_oc 0 DC 18
Rpv_s v_oc v_pv 6
Cin v_pv 0 10u

* Buck power stage (high-side MOSFET switch + Schottky freewheeling diode)
.model sw_hi VSWITCH(Ron=0.08 Roff=1Meg Von=2.0 Voff=0.8)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
Shi v_pv v_sw v_pwm 0 sw_hi
Dfree 0 v_sw dschottky
L1 v_sw v_out 100u
Cout v_out 0 22u
Rload v_out 0 4

* Dual-channel ADC sensing: CH0 = Vpv/6, CH1 = Ipv * 1.0 V/A
Rvp1 v_pv v_vp_s 50k
Rvp2 v_vp_s 0 10k
B_ipv v_ip_s 0 V=max(0, (18.0 - V(v_pv))/6.0)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vp_s] v_m0 jit_adc0
a_adc1 [v_ip_s] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 1.5m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pv) v(v_out) v(v_ip_s)
quit
.endc
.end
""")
    run_ngspice(cir, work)
    t, [v_pv, v_out, v_ip] = load_wrdata(wave, 3)
    vpv_end = avg_in(t, v_pv, 1.0e-3, 1.5e-3)
    vout_end = avg_in(t, v_out, 1.0e-3, 1.5e-3)
    ipv_end = avg_in(t, v_ip, 1.0e-3, 1.5e-3)
    p_pv = vpv_end * ipv_end
    ok = (6.0 <= vpv_end <= 14.0) and (vout_end >= 4.0) and (p_pv >= 8.0)
    return ExampleResult(
        4, "ex04_solar_mppt", "4. Solar Buck P&O MPPT",
        hsz, time.perf_counter() - t0, ok,
        f"Vpv={vpv_end:.2f}V, Ipv={ipv_end:.2f}A, Ppv={p_pv:.1f}W, Vout={vout_end:.2f}V",
        wave, ["V_pv (V)", "V_out (V)", "I_pv (A)"]
    )


def run_ex05() -> ExampleResult:
    t0 = time.perf_counter()
    work = WORK_ROOT / "ex05_ups_brownout"
    shim = prepare_spice_dir(work)
    fw, hsz = compile_hex("ex05_ups_brownout.c", work)
    wave = work / "wave.txt"
    cir = work / "circuit.cir"
    cir.write_text(f"""* Ex05: UPS Mains Failover & Hardware Brownout Reset Recovery
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_alive d_loss] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alive d_loss] [v_alive v_loss] d2a
R0 v_alive 0 100k
R1 v_loss 0 100k

* Mains drops first (120us -> early warning on PA1), then VDD droops below 2.0V BOR (220..360us), then restores
Vmains v_mains 0 PWL(0 2.5  115u 2.5  125u 1.0  420u 1.0  430u 2.5  600u 2.5)
Vvdd   v_vdd   0 PWL(0 3.3  210u 3.3  230u 1.2  340u 1.2  360u 3.3  600u 3.3)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_mains] v_m0 jit_adc0
a_vdd  [v_vdd]   v_vm jit_vdd
Rm0 v_m0 0 1Meg
Rmv v_vm 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vdd) v(v_alive) v(v_loss)
quit
.endc
.end
""")
    run_ngspice(cir, work)
    t, [v_vdd, v_alive, v_loss] = load_wrdata(wave, 3)
    alive_pre = val_at(t, v_alive, 80e-6)
    loss_warn = val_at(t, v_loss, 170e-6)
    alive_bor = val_at(t, v_alive, 290e-6)
    alive_rec = val_at(t, v_alive, 520e-6)
    loss_rec = val_at(t, v_loss, 520e-6)
    ok = (alive_pre > 3.0) and (loss_warn > 3.0) and (alive_bor < 0.2) and (alive_rec > 3.0) and (loss_rec < 0.2)
    return ExampleResult(
        5, "ex05_ups_brownout", "5. UPS Failover & BOR Recovery",
        hsz, time.perf_counter() - t0, ok,
        f"Normal={alive_pre:.1f}V, Warn={loss_warn:.1f}V, BOR={alive_bor:.1f}V, Reboot={alive_rec:.1f}V",
        wave, ["VDD Rail (V)", "SYS_ALIVE (V)", "MAINS_LOSS (V)"]
    )


def run_ex06() -> ExampleResult:
    t0 = time.perf_counter()
    work = WORK_ROOT / "ex06_servo_pot"
    shim = prepare_spice_dir(work)
    fw, hsz = compile_hex("ex06_servo_pot.c", work)
    wave = work / "wave.txt"
    cir = work / "circuit.cir"
    cir.write_text(f"""* Ex06: Potentiometer-Controlled Proportional Actuator / RC Servo
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm] [v_pwm] d2a

* User twists potentiometer wiper across 3 positions: 0.4V -> 1.65V -> 2.9V
Vpot v_pot 0 PWL(0 0.4  400u 0.4  410u 1.65  800u 1.65  810u 2.9  1.2m 2.9)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pot] v_pm jit_adc0
Rm0 v_pm 0 1Meg

* Actuator RC position integrator (tau = 47 us)
Rint v_pwm v_pos 4.7k
Cint v_pos 0 10n

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pot) v(v_pos) v(v_pwm)
quit
.endc
.end
""")
    run_ngspice(cir, work)
    t, [v_pot, v_pos, v_pwm] = load_wrdata(wave, 3)
    p1 = avg_in(t, v_pos, 250e-6, 390e-6)
    p2 = avg_in(t, v_pos, 650e-6, 790e-6)
    p3 = avg_in(t, v_pos, 1050e-6, 1190e-6)
    ok = (0.45 <= p1 <= 0.85) and (1.45 <= p2 <= 1.85) and (2.45 <= p3 <= 2.95) and (p1 < p2 < p3)
    return ExampleResult(
        6, "ex06_servo_pot", "6. Potentiometer RC Actuator",
        hsz, time.perf_counter() - t0, ok,
        f"Pos(0.4V)={p1:.2f}V -> Pos(1.65V)={p2:.2f}V -> Pos(2.9V)={p3:.2f}V",
        wave, ["Pot Wiper (V)", "Actuator Pos (V)", "PWM Drive (V)"]
    )


def run_ex07() -> ExampleResult:
    t0 = time.perf_counter()
    work = WORK_ROOT / "ex07_sensor_alarm"
    shim = prepare_spice_dir(work)
    fw, hsz = compile_hex("ex07_sensor_alarm.c", work)
    wave = work / "wave.txt"
    cir = work / "circuit.cir"
    cir.write_text(f"""* Ex07: 3-Channel Industrial Sensor Window Comparator & Alarm
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_ok d_flt d_buz] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok d_flt d_buz] [v_ok v_flt v_buz] d2a
R0 v_ok 0 100k
R1 v_flt 0 100k
R2 v_buz 0 100k

* 3 independent sensors: CH0=24V bus div (2.0V OK), CH1=4-20mA (1.8V OK), CH2=Temp ramping 1.2V->2.7V (trips >2.2V)
Vbus  v_ch0 0 DC 2.0
Vloop v_ch1 0 DC 1.8
Vtemp v_ch2 0 PWL(0 1.2  150u 1.2  350u 2.7  500u 2.7)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_ch0] v_m0 jit_adc0
a_adc1 [v_ch1] v_m1 jit_adc1
a_adc2 [v_ch2] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ch2) v(v_ok) v(v_flt)
quit
.endc
.end
""")
    run_ngspice(cir, work)
    t, [v_ch2, v_ok, v_flt] = load_wrdata(wave, 3)
    ok_pre = val_at(t, v_ok, 100e-6)
    flt_pre = val_at(t, v_flt, 100e-6)
    ok_post = val_at(t, v_ok, 420e-6)
    flt_post = val_at(t, v_flt, 420e-6)
    ok = (ok_pre > 3.0) and (flt_pre < 0.2) and (ok_post < 0.2) and (flt_post > 3.0)
    return ExampleResult(
        7, "ex07_sensor_alarm", "7. 3-Ch Industrial Sensor Alarm",
        hsz, time.perf_counter() - t0, ok,
        f"Pre-trip OK={ok_pre:.1f}V/FLT={flt_pre:.1f}V -> Post-trip OK={ok_post:.1f}V/FLT={flt_post:.1f}V",
        wave, ["CH2 Temp (V)", "GREEN_OK (V)", "RED_FAULT (V)"]
    )


def run_ex08() -> ExampleResult:
    t0 = time.perf_counter()
    work = WORK_ROOT / "ex08_pid_heater"
    shim = prepare_spice_dir(work)
    fw, hsz = compile_hex("ex08_pid_heater.c", work)
    wave = work / "wave.txt"
    cir = work / "circuit.cir"
    cir.write_text(f"""* Ex08: Closed-Loop Fixed-Point PI Thermal Plant with Dynamic Setpoint Step
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_hi] [v_pwm v_hi] d2a
Rhi v_hi 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

* 2-stage RC thermal plant
Rth1 v_pwm v_t1 2k
Cth1 v_t1 0 10n
Rth2 v_t1 v_temp 4k
Cth2 v_temp 0 10n
Ramb v_temp 0 47k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_tm jit_adc0
Rm0 v_tm 0 1Meg

.tran 2u 3.5m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sp) v(v_temp) v(v_hi)
quit
.endc
.end
""")
    run_ngspice(cir, work)
    t, [v_sp, v_temp, v_hi] = load_wrdata(wave, 3)
    sp1 = avg_in(t, v_sp, 0.8e-3, 1.1e-3)
    y1 = avg_in(t, v_temp, 0.8e-3, 1.1e-3)
    sp2 = avg_in(t, v_sp, 2.8e-3, 3.4e-3)
    y2 = avg_in(t, v_temp, 2.8e-3, 3.4e-3)
    ok = (abs(y1 - sp1) < 0.12) and (abs(y2 - sp2) < 0.12) and (sp2 > sp1 + 0.8)
    return ExampleResult(
        8, "ex08_pid_heater", "8. Closed-Loop PI Thermal Plant",
        hsz, time.perf_counter() - t0, ok,
        f"SP1={sp1:.2f}V -> Y1={y1:.2f}V | SP2={sp2:.2f}V -> Y2={y2:.2f}V",
        wave, ["Setpoint DAC0 (V)", "Plant Temp (V)", "Step Flag (V)"]
    )


def render_summary_chart(results: list[ExampleResult], out_png: Path) -> None:
    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.style.use("dark_background")
    fig, axes = plt.subplots(4, 2, figsize=(15, 13), dpi=130)
    fig.patch.set_facecolor("#0d1117")
    colors = ["#58a6ff", "#3fb950", "#f78166"]

    for ax, r in zip(axes.flat, sorted(results, key=lambda x: x.idx)):
        ax.set_facecolor("#161b22")
        t, ys = load_wrdata(r.wave_path, len(r.signals))
        t_us = t * 1e6
        for y, lbl, col in zip(ys, r.signals, colors):
            ax.plot(t_us, y, label=lbl, color=col, linewidth=1.4, alpha=0.92)
        badge = "PASS" if r.passed else "FAIL"
        badge_col = "#3fb950" if r.passed else "#f85149"
        ax.set_title(f"{r.title}  [{badge}]", fontsize=10.5, fontweight="bold", color=badge_col, loc="left")
        ax.set_xlabel("Time (us)", fontsize=8.5, color="#8b949e")
        ax.grid(True, color="#30363d", linestyle="--", linewidth=0.5, alpha=0.6)
        ax.legend(loc="best", fontsize=7.5, framealpha=0.65, facecolor="#0d1117", edgecolor="#30363d")
        ax.tick_params(colors="#c9d1d9", labelsize=8)

    fig.suptitle(
        "VioARM + VioMATRIXC: 8 Real-World CubeIDE 0x0800_0000 .HEX + SPICE Co-Simulation Examples",
        fontsize=13.5,
        fontweight="bold",
        color="#f0f6fc",
        y=0.992,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.975])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> None:
    runners = [run_ex01, run_ex02, run_ex03, run_ex04, run_ex05, run_ex06, run_ex07, run_ex08]
    t_all = time.perf_counter()
    results: list[ExampleResult] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as ex:
        futs = [ex.submit(fn) for fn in runners]
        for fut in futs:
            results.append(fut.result())

    results.sort(key=lambda r: r.idx)
    print(f"\n{'#':<3} {'Example':<34} {'HEX':>6} {'Time':>6} {'Status':<6}  Key Measurements")
    print("-" * 112)
    passed = 0
    for r in results:
        st = "PASS" if r.passed else "FAIL"
        if r.passed:
            passed += 1
        print(f"{r.idx:<3} {r.title:<34} {r.hex_bytes:>5}B {r.elapsed_s:>5.2f}s {st:<6}  {r.summary}")
    print("-" * 112)
    print(f"Total: {passed}/{len(results)} examples PASSED in {time.perf_counter() - t_all:.2f} s wall time")

    chart_path = Path(
        "/working_dir/c_de6320405a6d12f8/artifacts/file_generation/ttl=63d/output/vioarm_8_user_examples.png"
    )
    render_summary_chart(results, chart_path)
    print(f"Chart saved to {chart_path}")

    if passed != len(results):
        sys.exit(1)


if __name__ == "__main__":
    main()
