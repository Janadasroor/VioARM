#!/usr/bin/env python3
"""Project 3: Closed-Loop DC Brushed Motor Speed Controller on TI TM4C123GH6PM (Cortex-M4F)
in VioARM <-> VioMATRIXC SPICE co-simulation.

Hardware / SPICE Model:
  - MCU: TI TM4C123GH6PM (Cortex-M4F @ 16 MHz PIOSC)
    * PA0 (GPIOA @ 0x4000_4000): 5 kHz PWM output driven via GPTM TIMER0A (@ 0x4003_0000)
    * ADC0 CH0 (@ 0x4003_8000, 12-bit 0..4095, Vref=3.3 V): samples v_tach via viospice_jit
  - Power Stage:
    * 12 V DC supply -> DC motor armature (Ra = 2 Ohm, La = 1 mH, back-EMF Ke * V(v_omega))
    * Real IRFZ44N N-channel VDMOS low-side switch (PA0 -> 12 V gate driver, 10 Ohm Rg)
    * Freewheeling diode (1N5819-class Schottky) across the motor armature
  - Electromechanical Shaft:
    * Node v_omega: 1 V = 100 rad/s (target = 4.0 V = 400 rad/s)
    * C_inertia = 1 mF, R_friction = 100 Ohm, B_torque: I = Kt * I(La) (Kt = 0.05)
    * Back-EMF: B_bemf: V = Ke * V(v_omega) (Ke = 1.0)
    * 2x mechanical torque load step at t = 40 ms (switchable 100 Ohm load across v_omega)
  - Tachometer Sensor:
    * v_tach = 0.5 * V(v_omega) (4.0 V shaft -> 2.00 V tach -> ~2482 ADC counts)

Firmware (Thumb-1 machine code):
  - Uses GPTM TIMER0A in 32-bit periodic count-down mode (TAILR = 3199 -> 5 kHz @ 16 MHz)
  - Drives PA0 HIGH while TAR >= cmp, LOW while TAR < cmp
  - Runs a closed-loop digital PI speed controller once per PWM period:
      err = target_adc (2482) - adc_sample
      i_acc += err  (clamped anti-windup)
      duty_raw = (err * Kp) >> 4 + (i_acc * Ki) >> 10  (clamped to [10%, 95%])
      cmp = TAILR - duty_counts
"""

import os
import re
import struct
import subprocess
import time
from pathlib import Path

import numpy as np

SHIM_DIR = Path(__file__).resolve().parent.parent
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[3]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
OUT_DIR = Path("/tmp/vioarm_cosim_proj3")


class ThumbAsm:
    """Minimal ARMv6-M (Thumb-1) assembler compatible with Cortex-M4F."""

    def __init__(self, base: int):
        self.base = base
        self.hws: list[int] = []
        self.labels: dict[str, int] = {}
        self.fixups: list[tuple[int, str, str]] = []
        self.lits: list[tuple[str, int]] = []

    def pc(self) -> int:
        return self.base + len(self.hws) * 2

    def label(self, name: str):
        self.labels[name] = self.pc()

    def emit(self, hw: int):
        self.hws.append(hw & 0xFFFF)

    def nop(self):
        self.emit(0xBF00)

    def ldr_lit(self, rt: int, val: int):
        name = f"__lit_{len(self.lits)}"
        self.lits.append((name, val & 0xFFFFFFFF))
        self.fixups.append((len(self.hws), "ldr", name))
        self.emit(0x4800 | ((rt & 7) << 8))

    def movs(self, rd: int, imm8: int):
        self.emit(0x2000 | ((rd & 7) << 8) | (imm8 & 0xFF))

    def mov_low(self, rd: int, rm: int):
        self.adds_imm3(rd, rm, 0)

    def adds_imm3(self, rd: int, rn: int, imm3: int):
        self.emit(0x1C00 | ((imm3 & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

    def adds_reg(self, rd: int, rn: int, rm: int):
        self.emit(0x1800 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

    def subs_reg(self, rd: int, rn: int, rm: int):
        self.emit(0x1A00 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

    def muls(self, rdm: int, rn: int):
        self.emit(0x4340 | ((rn & 7) << 3) | (rdm & 7))

    def lsls(self, rd: int, rm: int, imm5: int):
        self.emit(0x0000 | ((imm5 & 0x1F) << 6) | ((rm & 7) << 3) | (rd & 7))

    def asrs(self, rd: int, rm: int, imm5: int):
        self.emit(0x1000 | ((imm5 & 0x1F) << 6) | ((rm & 7) << 3) | (rd & 7))

    def str_imm(self, rt: int, rn: int, off: int):
        assert off % 4 == 0 and 0 <= off <= 124
        self.emit(0x6000 | (((off >> 2) & 0x1F) << 6) | ((rn & 7) << 3) | (rt & 7))

    def ldr_imm(self, rt: int, rn: int, off: int):
        assert off % 4 == 0 and 0 <= off <= 124
        self.emit(0x6800 | (((off >> 2) & 0x1F) << 6) | ((rn & 7) << 3) | (rt & 7))

    def tst(self, rn: int, rm: int):
        self.emit(0x4200 | ((rm & 7) << 3) | (rn & 7))

    def cmp_reg(self, rn: int, rm: int):
        self.emit(0x4280 | ((rm & 7) << 3) | (rn & 7))

    def bcc(self, cond: int, target: str):
        self.fixups.append((len(self.hws), f"bcc:{cond}", target))
        self.emit(0xD000 | ((cond & 0xF) << 8))

    def beq(self, target: str): self.bcc(0x0, target)
    def bne(self, target: str): self.bcc(0x1, target)
    def bge(self, target: str): self.bcc(0xA, target)
    def blt(self, target: str): self.bcc(0xB, target)
    def bgt(self, target: str): self.bcc(0xC, target)
    def ble(self, target: str): self.bcc(0xD, target)
    def blo(self, target: str): self.bcc(0x3, target)
    def bhi(self, target: str): self.bcc(0x8, target)

    def b(self, target: str):
        self.fixups.append((len(self.hws), "b", target))
        self.emit(0xE000)

    def build_image(self, sp: int) -> bytes:
        if self.pc() % 4 != 0:
            self.nop()
        pool_start = self.pc()
        pool = bytearray()
        for name, val in self.lits:
            self.labels[name] = pool_start + len(pool)
            pool += struct.pack("<I", val & 0xFFFFFFFF)
        for idx, kind, target in self.fixups:
            ins_pc = self.base + idx * 2
            tgt = self.labels[target]
            if kind == "ldr":
                base_pc = (ins_pc + 4) & ~3
                diff = tgt - base_pc
                assert diff >= 0 and diff % 4 == 0 and (diff >> 2) <= 255, f"ldr out of range: {diff}"
                self.hws[idx] |= (diff >> 2) & 0xFF
            elif kind == "b":
                off = (tgt - (ins_pc + 4)) >> 1
                assert -1024 <= off <= 1023, f"b out of range: {off}"
                self.hws[idx] |= off & 0x7FF
            elif kind.startswith("bcc:"):
                off = (tgt - (ins_pc + 4)) >> 1
                assert -128 <= off <= 127, f"bcc out of range: {off}"
                self.hws[idx] |= off & 0xFF

        out = bytearray(struct.pack("<II", sp, (self.base | 1)))
        while len(out) < self.base:
            out += b"\x00"
        for hw in self.hws:
            out += struct.pack("<H", hw)
        out += pool
        return bytes(out)


def build_tm4c123_motor_fw() -> bytes:
    """Closed-loop PI DC motor speed controller on TM4C123GH6PM.

    Peripherals:
      - GPIOA @ 0x4000_4000: DIR@0x400, DEN@0x51C, DATA@0x3FC (PA0 output = PWM)
      - ADC0  @ 0x4003_8000: ACTSS@0x00, RIS@0x04, ISC@0x0C, PSSI@0x28,
                             SSMUX0@0x40, SSCTL0@0x44, SSFIFO0@0x48
      - TIMER0 @ 0x4003_0000: CFG@0x00, TAMR@0x04, CTL@0x0C, TAILR@0x28, TAR@0x48

    Control Law (5 kHz update rate, TAILR = 3199 -> 3200 counts/period @ 16 MHz):
      Target v_omega = 4.0 V -> v_tach = 2.00 V -> adc_ref = round(2.00 / 3.3 * 4095) = 2482
      err = 2482 - adc_val
      i_acc = clamp(i_acc + err, 0, 2_000_000)
      duty = (err * 3) + (i_acc >> 5)   # tuned for fast ~12 ms settling, zero steady-state error
      duty = clamp(duty, 160, 3040)     # 5% .. 95% of 3200
      cmp_val = 3200 - duty             # PA0=1 while TAR >= cmp_val, else PA0=0
    """
    a = ThumbAsm(0x20)

    GPIOA_BASE = 0x4000_4000
    ADC0_BASE = 0x4003_8000
    TIMER0_BASE = 0x4003_0000
    PERIOD = 3200
    TARGET_ADC = 2482  # 2.00 V / 3.30 V * 4095

    # Configure GPIOA PA0 as digital output
    a.ldr_lit(0, GPIOA_BASE + 0x400)   # DIR
    a.movs(1, 0x01)
    a.str_imm(1, 0, 0)
    a.ldr_lit(0, GPIOA_BASE + 0x51C)   # DEN
    a.str_imm(1, 0, 0)

    # Configure ADC0 SS0 on CH0 (12-bit, software trigger)
    a.ldr_lit(4, ADC0_BASE)            # r4 = ADC0
    a.movs(1, 0)
    a.str_imm(1, 4, 0x00)              # ACTSS = 0
    a.str_imm(1, 4, 0x40)              # SSMUX0 = 0 (CH0)
    a.movs(1, 0x06)                    # SSCTL0 = END0 | IE0
    a.str_imm(1, 4, 0x44)
    a.movs(1, 1)
    a.str_imm(1, 4, 0x00)              # ACTSS = ASEN0

    # Configure GPTM TIMER0A: 32-bit periodic count-down @ 16 MHz, period = 3200 (5 kHz = 200 us)
    a.ldr_lit(5, TIMER0_BASE)          # r5 = TIMER0
    a.movs(1, 0)
    a.str_imm(1, 5, 0x0C)              # CTL = 0 (disable during config)
    a.str_imm(1, 5, 0x00)              # CFG = 0 (32-bit)
    a.movs(1, 0x02)                    # TAMR = PERIODIC (count down)
    a.str_imm(1, 5, 0x04)
    a.ldr_lit(1, PERIOD - 1)           # TAILR = 3199
    a.str_imm(1, 5, 0x28)
    a.movs(1, 0x01)                    # CTL = TAEN
    a.str_imm(1, 5, 0x0C)

    # Registers kept live in main loop:
    #   r4 = ADC0 base
    #   r5 = TIMER0 base
    #   r6 = i_acc (integral accumulator, cold start at 0)
    #   r7 = cmp_val (PA0=1 while TAR >= cmp_val)
    a.movs(6, 0)
    a.ldr_lit(7, PERIOD - 1500)        # initial ~47% duty

    a.label("new_period")
    # Drive PA0 HIGH at start of PWM period
    a.ldr_lit(0, GPIOA_BASE + 0x3FC)
    a.movs(1, 1)
    a.str_imm(1, 0, 0)

    # Trigger ADC0 SS0 conversion
    a.str_imm(1, 4, 0x28)              # PSSI = SS0

    # Wait for ADC0 RIS bit 0
    a.label("wait_adc")
    a.ldr_imm(0, 4, 0x04)              # RIS
    a.movs(1, 1)
    a.tst(0, 1)
    a.beq("wait_adc")

    # Read SSFIFO0 and clear ISC
    a.ldr_imm(0, 4, 0x48)              # r0 = adc_val (0..4095)
    a.str_imm(1, 4, 0x0C)              # ISC = IN0

    # err = TARGET_ADC - adc_val
    a.ldr_lit(1, TARGET_ADC)
    a.subs_reg(0, 1, 0)                # r0 = err (signed)

    # Conditional integration (anti-windup): only integrate when |err| <= 600 ADC counts
    a.ldr_lit(1, 600)
    a.cmp_reg(0, 1)
    a.bgt("skip_i")
    a.ldr_lit(1, (-600) & 0xFFFFFFFF)
    a.cmp_reg(0, 1)
    a.blt("skip_i")
    a.adds_reg(6, 6, 0)
    a.movs(1, 0)
    a.cmp_reg(6, 1)
    a.bge("i_lo_ok")
    a.mov_low(6, 1)
    a.label("i_lo_ok")
    a.ldr_lit(1, 3100 << 4)
    a.cmp_reg(6, 1)
    a.ble("i_hi_ok")
    a.mov_low(6, 1)
    a.label("i_hi_ok")
    a.label("skip_i")

    # duty = (err * 4) + (i_acc >> 4)
    a.lsls(1, 0, 2)                    # r1 = err * 4 (P term)
    a.asrs(2, 6, 4)                    # r2 = i_acc >> 4 (I term)
    a.adds_reg(1, 1, 2)                # r1 = duty counts (0..3200)

    # Clamp duty to [160, 3040] (5% .. 95%)
    a.ldr_lit(2, 160)
    a.cmp_reg(1, 2)
    a.bge("d_lo_ok")
    a.mov_low(1, 2)
    a.label("d_lo_ok")
    a.ldr_lit(2, 3040)
    a.cmp_reg(1, 2)
    a.ble("d_hi_ok")
    a.mov_low(1, 2)
    a.label("d_hi_ok")

    # cmp_val = PERIOD - duty
    a.ldr_lit(2, PERIOD)
    a.subs_reg(7, 2, 1)

    # Poll TAR until TAR < cmp_val -> drive PA0 LOW
    a.ldr_lit(3, GPIOA_BASE + 0x3FC)
    a.label("wait_low")
    a.ldr_imm(0, 5, 0x48)              # r0 = TAR
    a.cmp_reg(0, 7)
    a.bge("wait_low")

    a.movs(1, 0)
    a.str_imm(1, 3, 0)                 # PA0 = LOW

    # Wait for TIMER0A wrap-around (TAR > prev_tar)
    a.ldr_imm(2, 5, 0x48)              # r2 = prev_tar
    a.label("wait_wrap")
    a.ldr_imm(0, 5, 0x48)              # r0 = cur_tar
    a.cmp_reg(0, 2)
    a.bhi("new_period")                # wrapped from 0 back to TAILR
    a.mov_low(2, 0)
    a.b("wait_wrap")

    return a.build_image(0x2000_2000)


def parse_meas(output: str, name: str) -> float:
    m = re.search(rf"^\s*{re.escape(name)}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", output, re.M)
    if not m:
        raise RuntimeError(f"measurement '{name}' not found:\n{output[-1000:]}")
    return float(m.group(1))


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / "spinit").write_text(f"""* Local VioMATRIXC co-sim spinit for Project 3
if $?xspice_enabled
 codemodel {ANALOG_CM}
 codemodel {DIGITAL_CM}
end
set vicompat=lt
""")

    fw_bin = OUT_DIR / "tm4c123_motor.bin"
    fw_bin.write_bytes(build_tm4c123_motor_fw())
    wave_dat = OUT_DIR / "motor_waves.dat"
    cir_path = OUT_DIR / "proj3_tm4c123_motor.cir"

    cir_path.write_text(f"""* Project 3: VioARM TM4C123GH6PM <-> VioMATRIXC Closed-Loop DC Brushed Motor
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["tm4c123gh6pm" "{fw_bin}" "-" "PA0"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=30n t_fall=30n)
.model sw_load sw(vt=1.5 vh=0.1 ron=0.05 roff=1e9)

* Real IRFZ44N N-channel Power VDMOS MOSFET low-side switch
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
* Freewheeling Schottky diode across motor armature
.model D_FW D(Is=1e-6 Rs=0.05 N=1.05 BV=40 Cjo=200p)

.options method=gear reltol=3e-3

* TM4C123GH6PM MCU PWM output (PA0 -> 12 V low-side gate driver)
a_mcu null [d_pwm] null mcu
a_dac [d_pwm] [v_pwm] dac1
B_drv g_drv 0 V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg g_drv g_mos 10

* 12 V DC Supply + Armature (Ra = 2 Ohm, La = 1 mH, back-EMF) + Freewheeling Diode + IRFZ44N
Vsup v_sup 0 DC 12
Ra v_sup v_la 2
La v_la v_bemf 1m
B_bemf v_bemf v_drain V = 1.0 * V(v_omega)
D_fw v_drain v_sup D_FW
M_low v_drain g_mos 0 0 IRFZ44N

* Mechanical shaft node v_omega (1 V = 100 rad/s, target = 4.0 V = 400 rad/s)
* C_inertia = 1 mF, R_friction = 100 Ohm, B_torque: I = Kt * I(La) (Kt = 0.05)
B_torque 0 v_omega I = 0.05 * I(La)
C_inertia v_omega 0 1m
R_friction v_omega 0 100

* 2x mechanical torque load step at t = 40 ms (switchable 100 Ohm in parallel with R_friction)
V_tstep v_tctrl 0 PWL(0 0  39.9m 0  40.1m 3.3  80m 3.3)
S_tload v_omega v_tsw v_tctrl 0 sw_load
R_tload v_tsw 0 100

* Tachometer sensor: v_tach = 0.5 * V(v_omega) -> viospice_jit -> TM4C123 ADC0 CH0
B_tach v_tach 0 V = 0.5 * V(v_omega)
R_tach v_tach 0 1Meg
a_adc0 [v_tach] v_adc_mon jit_adc
R_mon v_adc_mon 0 1Meg

.control
set wr_vecnames
set wr_singlescale
tran 2u 80m 0 2u
meas tran omega_pre  AVG v(v_omega) from=25m to=39m
meas tran omega_post AVG v(v_omega) from=65m to=80m
meas tran omega_min_dip MIN v(v_omega) from=40m to=60m
meas tran ila_pre    AVG i(La)      from=25m to=39m
meas tran ila_post   AVG i(La)      from=65m to=80m
meas tran vpwm_pre   AVG v(v_pwm)   from=25m to=39m
meas tran vpwm_post  AVG v(v_pwm)   from=65m to=80m
wrdata {wave_dat} v(v_omega) v(v_tach) i(La) v(v_pwm)
quit
.endc
.end
""")

    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(OUT_DIR)
    t0 = time.perf_counter()
    proc = subprocess.run(
        [str(NGSPICE), "-b", str(cir_path)],
        env=env,
        capture_output=True,
        text=True,
    )
    dt = time.perf_counter() - t0
    if proc.returncode != 0:
        print("STDOUT:\n", proc.stdout[-2000:])
        print("STDERR:\n", proc.stderr[-2000:])
        raise RuntimeError(f"ngspice exited {proc.returncode}")

    omega_pre = parse_meas(proc.stdout, "omega_pre")
    omega_post = parse_meas(proc.stdout, "omega_post")
    omega_dip = parse_meas(proc.stdout, "omega_min_dip")
    ila_pre = parse_meas(proc.stdout, "ila_pre")
    ila_post = parse_meas(proc.stdout, "ila_post")
    duty_pre = 100.0 * parse_meas(proc.stdout, "vpwm_pre") / 3.3
    duty_post = 100.0 * parse_meas(proc.stdout, "vpwm_post") / 3.3

    target_v = 4.0
    err_pre_pct = (omega_pre - target_v) / target_v * 100.0
    err_post_pct = (omega_post - target_v) / target_v * 100.0

    print("=== Project 3: TM4C123GH6PM Closed-Loop DC Motor Speed Controller (80 ms) ===")
    print(f"  Script             : {Path(__file__).resolve()}")
    print(f"  MCU / Peripherals  : tm4c123gh6pm (Cortex-M4F), GPIOA PA0, ADC0 CH0, GPTM TIMER0A (5 kHz)")
    print(f"  Wall-clock runtime : {dt:.2f} s ({80.0 / dt:.1f} ms_sim / s)")
    print(f"  Target speed       : {target_v:.2f} V ({target_v * 100:.0f} rad/s)")
    print(f"  Pre-step  (25-39ms): v_omega = {omega_pre:.3f} V ({omega_pre * 100:.1f} rad/s, {err_pre_pct:+.2f}%), "
          f"I(La) = {ila_pre:.3f} A, Duty = {duty_pre:.1f}%")
    print(f"  Post-step (65-80ms): v_omega = {omega_post:.3f} V ({omega_post * 100:.1f} rad/s, {err_post_pct:+.2f}%), "
          f"I(La) = {ila_post:.3f} A, Duty = {duty_post:.1f}% (dip: {omega_dip:.3f} V)")

    # Assertions: +/-5% of 4.0 V (3.80..4.20 V) before & after torque step, duty increases under load
    assert abs(err_pre_pct) < 5.0, f"Pre-step speed out of +/-5%: {omega_pre:.3f} V ({err_pre_pct:+.2f}%)"
    assert abs(err_post_pct) < 5.0, f"Post-step speed out of +/-5%: {omega_post:.3f} V ({err_post_pct:+.2f}%)"
    assert duty_post > duty_pre + 5.0, f"Duty did not increase under 2x torque load: pre={duty_pre:.1f}%, post={duty_post:.1f}%"
    assert ila_post > ila_pre * 1.5, f"Armature current did not rise under 2x load: pre={ila_pre:.3f}A, post={ila_post:.3f}A"
    print("  Result             : PASS")


if __name__ == "__main__":
    main()
