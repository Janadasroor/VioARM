#!/usr/bin/env python3
"""Project 2: Closed-Loop 5V -> 12.0V Boost DC-DC Converter on STM32G474xx
(Cortex-M4F, ADC v3) in VioARM <-> VioMATRIXC SPICE Co-Simulation.

Features:
  - MCU: stm32g474xx (16 MHz HSI default, Cortex-M4F, ADC v3 12-bit)
      * GPIOA @ 0x4800_0000 (MODER@0x00, BSRR@0x18) -> PA0 PWM output
      * TIM2  @ 0x4000_0000 (IRQ 28) -> 20 kHz PWM (PSC=0, ARR=799)
      * ADC1  @ 0x5000_0000 (v3: ISR@0x00 EOC=bit2, CR@0x08 ADEN/ADSTART/ADVREGEN,
                             SQR1@0x30=0, DR@0x40)
  - SPICE Power Stage:
      * 5 V DC input -> L = 100 uH (0.1 Ohm ESR)
      * Real IRFZ44N VDMOS low-side switch (12 V gate driver from PA0)
      * Schottky diode D_sch (Is=1e-6, Rs=0.05, N=1.05, Cjo=200p)
      * C = 100 uF output capacitor
      * 2x load step: 24 Ohm (6 W) -> 12 Ohm (12 W) at t = 6 ms
  - Feedback:
      * 5:1 resistive divider (40k / 10k: 12.0 V -> 2.40 V)
      * viospice_jit(jit_id="vioarm_adc0") -> STM32G474xx ADC1 CH0
  - Firmware:
      * Closed-loop digital PI controller regulating Vout to 12.0 V (+/-4%)
      * Duty cycle clamped strictly to <= 80% to avoid boost saturation
"""

import os
import re
import struct
import subprocess
import time
from pathlib import Path

import numpy as np

_VIOARM_ROOT = Path(__file__).resolve().parents[3]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
SHIM_SO = _VIOARM_ROOT / "vioarm-cosim/shim/libvioarm_xspice_shim.so"
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
OUT_DIR = Path("/tmp/vioarm_cosim_proj2")

# Switching parameters (STM32G474xx default HSI16 = 16 MHz)
CPU_HZ = 16_000_000
ARR = 399  # 16 MHz / (399 + 1) = 40 kHz (T = 25 us) -> deep CCM
DUTY_MIN = 20   # 5%
DUTY_MAX = 320  # 80% strict clamp (320 / 400 = 0.80)

# Feedback: 5:1 divider -> 12.0 V -> 2.40 V -> 2.40 / 3.3 * 4095 = 2978
ADC_REF = 2978


class ThumbAsm:
    """Minimal ARMv6-M (Thumb-1) assembler."""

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

    def adds_reg(self, rd: int, rn: int, rm: int):
        self.emit(0x1800 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

    def subs_reg(self, rd: int, rn: int, rm: int):
        self.emit(0x1A00 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

    def asrs(self, rd: int, rm: int, imm5: int):
        self.emit(0x1000 | ((imm5 & 0x1F) << 6) | ((rm & 7) << 3) | (rd & 7))

    def mov_low(self, rd: int, rm: int):
        self.emit(0x1C00 | ((rm & 7) << 3) | (rd & 7))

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
    def bge(self, target: str): self.bcc(0xA, target)
    def ble(self, target: str): self.bcc(0xD, target)

    def b(self, target: str):
        self.fixups.append((len(self.hws), "b", target))
        self.emit(0xE000)

    def bx_lr(self):
        self.emit(0x4770)

    def finalize(self) -> bytes:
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
                diff = tgt - ((ins_pc + 4) & ~3)
                assert diff >= 0 and diff % 4 == 0 and (diff >> 2) <= 255
                self.hws[idx] |= (diff >> 2) & 0xFF
            elif kind == "b":
                off = (tgt - (ins_pc + 4)) >> 1
                assert -1024 <= off <= 1023
                self.hws[idx] |= off & 0x7FF
            elif kind.startswith("bcc:"):
                off = (tgt - (ins_pc + 4)) >> 1
                assert -128 <= off <= 127
                self.hws[idx] |= off & 0xFF
        out = bytearray()
        for hw in self.hws:
            out += struct.pack("<H", hw)
        out += pool
        return bytes(out)


def assemble_stm32g4_boost_fw() -> bytes:
    """Assemble STM32G474xx closed-loop PI boost controller firmware.

    Peripherals:
      GPIOA @ 0x4800_0000: MODER@0x00 (PA0 = 01 output), BSRR@0x18
      TIM2  @ 0x4000_0000: IRQ 28, PSC=0, ARR=399 (40 kHz @ 16 MHz HSI)
      ADC1  @ 0x5000_0000: v3 (ISR@0x00 EOC=bit2, CR@0x08 ADEN=b0 ADSTART=b2 ADVREGEN=b28,
                               SQR1@0x30=0, DR@0x40)

    Control law (executed once per 40 kHz PWM period on ADC1 EOC):
      err   = 2978 - ADC1_DR             (5:1 divider: 12.0 V -> 2.40 V -> 2978 counts)
      i_acc = clamp(i_acc + err, DUTY_MIN<<7, DUTY_MAX<<7)
      duty  = clamp((i_acc >> 7) + (err >> 5), DUTY_MIN, DUTY_MAX)
      TIM2_CCR1 = duty
    """
    code_base = 0xC0
    a = ThumbAsm(code_base)

    a.label("default_handler")
    a.b("default_handler")

    # TIM2_IRQHandler (IRQ 28)
    a.label("tim2_irq")
    a.ldr_lit(0, 0x4000_0000)   # r0 = TIM2
    a.ldr_imm(1, 0, 0x10)       # r1 = TIM2_SR
    a.movs(2, 0)
    a.str_imm(2, 0, 0x10)       # clear TIM2_SR
    a.ldr_lit(3, 0x4800_0018)   # r3 = GPIOA_BSRR

    # UIF (bit 0): turn ON switch (PA0=1) and trigger ADC1 CH0
    a.movs(2, 1)
    a.tst(1, 2)
    a.beq("chk_cc1")
    a.movs(2, 1)                # BS0
    a.str_imm(2, 3, 0)
    a.ldr_lit(0, 0x5000_0000)   # ADC1 v3
    a.ldr_lit(2, 0x1000_0005)   # ADVREGEN | ADSTART | ADEN
    a.str_imm(2, 0, 0x08)
    a.bx_lr()

    # CC1IF: turn OFF switch (PA0=0)
    a.label("chk_cc1")
    a.ldr_lit(2, 0x0001_0000)   # BR0
    a.str_imm(2, 3, 0)
    a.bx_lr()

    # Reset_Handler
    a.label("reset")
    # GPIOA MODER: PA0 = 01 (general-purpose output)
    a.ldr_lit(0, 0x4800_0000)
    a.movs(1, 0x01)
    a.str_imm(1, 0, 0x00)

    # ADC1 v3 init: ADVREGEN=1, then ADEN=1, SQR1=0 (1 conv, CH0)
    a.ldr_lit(4, 0x5000_0000)   # r4 = ADC1
    a.ldr_lit(1, 0x1000_0000)   # ADVREGEN=1
    a.str_imm(1, 4, 0x08)
    a.ldr_lit(1, 0x1000_0001)   # ADVREGEN | ADEN
    a.str_imm(1, 4, 0x08)
    a.movs(1, 0)
    a.str_imm(1, 4, 0x30)       # SQR1 = 0

    # TIM2 init: PSC=0, ARR=399 (40 kHz @ 16 MHz), initial CCR1=120 (30% soft start)
    a.ldr_lit(5, 0x4000_0000)   # r5 = TIM2
    a.movs(1, 0)
    a.str_imm(1, 5, 0x28)       # PSC = 0
    a.ldr_lit(1, ARR)
    a.str_imm(1, 5, 0x2C)       # ARR = 399
    a.movs(1, 120)
    a.str_imm(1, 5, 0x34)       # CCR1 = 120
    a.movs(1, 0x60)
    a.str_imm(1, 5, 0x18)       # CCMR1: OC1M = PWM1
    a.movs(1, 0x01)
    a.str_imm(1, 5, 0x20)       # CCER: CC1E = 1
    a.movs(1, 1)
    a.str_imm(1, 5, 0x14)       # EGR: UG = 1
    a.movs(1, 0)
    a.str_imm(1, 5, 0x10)       # SR = 0
    a.movs(1, 0x03)             # DIER: UIE | CC1IE
    a.str_imm(1, 5, 0x0C)

    # Enable TIM2 IRQ (28) in NVIC_ISER0
    a.ldr_lit(0, 0xE000_E100)
    a.ldr_lit(1, 1 << 28)
    a.str_imm(1, 0, 0x00)

    # Start TIM2 counter
    a.movs(1, 1)
    a.str_imm(1, 5, 0x00)       # CR1: CEN = 1

    # PI state: r6 = i_acc (scaled << 10), init to 220 << 10 (~55% duty)
    a.ldr_lit(6, 220 << 10)

    a.label("wait_eoc")
    a.ldr_imm(0, 4, 0x00)       # ADC1_ISR
    a.movs(1, 4)                # EOC = bit 2
    a.tst(0, 1)
    a.beq("wait_eoc")

    # Read ADC1_DR (clears EOC) and compute err = ADC_REF - DR
    a.ldr_imm(1, 4, 0x40)       # r1 = ADC1_DR
    a.ldr_lit(0, ADC_REF)       # r0 = 2978
    a.subs_reg(0, 0, 1)         # r0 = err (signed)

    # Integral update + anti-windup clamp [DUTY_MIN<<10, DUTY_MAX<<10]
    a.adds_reg(6, 6, 0)
    a.ldr_lit(1, DUTY_MIN << 10)
    a.cmp_reg(6, 1)
    a.bge("i_lo_ok")
    a.mov_low(6, 1)
    a.label("i_lo_ok")
    a.ldr_lit(1, DUTY_MAX << 10)
    a.cmp_reg(6, 1)
    a.ble("i_hi_ok")
    a.mov_low(6, 1)
    a.label("i_hi_ok")

    # PI output: duty = (i_acc >> 10) + (err >> 5)
    a.asrs(1, 6, 10)
    a.asrs(2, 0, 5)
    a.adds_reg(1, 1, 2)

    # Duty clamp [DUTY_MIN, DUTY_MAX] (<= 80% max)
    a.movs(2, DUTY_MIN)
    a.cmp_reg(1, 2)
    a.bge("d_lo_ok")
    a.mov_low(1, 2)
    a.label("d_lo_ok")
    a.ldr_lit(2, DUTY_MAX)
    a.cmp_reg(1, 2)
    a.ble("d_hi_ok")
    a.mov_low(1, 2)
    a.label("d_hi_ok")

    a.str_imm(1, 5, 0x34)       # TIM2_CCR1 = duty
    a.b("wait_eoc")

    code = a.finalize()
    vecs = [0] * (code_base // 4)
    vecs[0] = 0x2000_2000       # initial SP
    vecs[1] = a.labels["reset"] | 1
    for i in range(2, len(vecs)):
        vecs[i] = a.labels["default_handler"] | 1
    vecs[16 + 28] = a.labels["tim2_irq"] | 1

    out = bytearray()
    for v in vecs:
        out += struct.pack("<I", v)
    out += code
    return bytes(out)


def parse_meas(output: str, name: str) -> float:
    m = re.search(rf"^\s*{re.escape(name)}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", output, re.M)
    if not m:
        print(output)
        raise RuntimeError(f"measurement '{name}' not found")
    return float(m.group(1))


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / "spinit").write_text(f"""* Local VioMATRIXC co-sim spinit for Project 2
if $?xspice_enabled
 codemodel {ANALOG_CM}
 codemodel {DIGITAL_CM}
end
set vicompat=lt
""")

    fw_bin = OUT_DIR / "stm32g474_boost.bin"
    fw_bin.write_bytes(assemble_stm32g4_boost_fw())
    wave_dat = OUT_DIR / "boost_waves.dat"

    cir = OUT_DIR / "proj2_stm32g4_boost.cir"
    cir.write_text(f"""* VioARM <-> VioMATRIXC: Project 2 Closed-Loop 5V -> 12.0V Boost DC-DC Converter (STM32G474xx)
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32g474xx" "{fw_bin}" "-" "PA0"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=20n t_fall=20n)
.model sw_load sw(vt=1.5 vh=0.1 ron=0.05 roff=1e9)

* Real IRFZ44N N-channel Power VDMOS MOSFET
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)

* Schottky boost catch diode
.model D_sch D(Is=1e-6 Rs=0.05 N=1.05 Cjo=200p)

.options method=gear reltol=3e-3

* STM32G474xx MCU driving PA0 PWM at 40 kHz
a_mcu null [d_pwm] null mcu
a_dac [d_pwm] [v_pwm] dac1

* 12 V low-side gate driver (smooth tanh for fast convergence) + 10 Ohm Rg
B_drv g_drv 0 V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
R_g g_drv g_sw 10

* 5 V -> 12.0 V Boost Power Stage
Vin v_in 0 DC 5
R_esr v_in v_l1 0.1
L_boost v_l1 v_sw 100u
M_sw v_sw g_sw 0 0 IRFZ44N
D_boost v_sw v_out D_sch
C_out v_out 0 100u

* Load stepping from 24 Ohm (6 W) to 12 Ohm (12 W) at t = 6 ms
R_load v_out 0 24
V_lstep v_lctrl 0 PWL(0 0  5.99m 0  6.01m 3.3  12m 3.3)
S_step v_out v_lsw v_lctrl 0 sw_load
R_step v_lsw 0 24

* 5:1 resistive voltage divider feedback (12.0 V -> 2.40 V) into ADC1 CH0
R_fb1 v_out v_fb 40k
R_fb2 v_fb 0 10k
a_adc0 [v_fb] v_adc_mon jit_adc
R_mon v_adc_mon 0 1Meg

.control
set wr_vecnames
set wr_singlescale
tran 250n 12m 0 250n
meas tran vout_24ohm AVG v(v_out) from=4.5m to=5.9m
meas tran vout_12ohm AVG v(v_out) from=10.5m to=12m
meas tran vrip_24ohm PP  v(v_out) from=5.0m to=5.9m
meas tran vrip_12ohm PP  v(v_out) from=11.0m to=12m
meas tran duty_24ohm AVG v(v_pwm) from=4.5m to=5.9m
meas tran duty_12ohm AVG v(v_pwm) from=10.5m to=12m
wrdata {wave_dat} v(v_out) v(v_pwm) i(L_boost) i(Vin)
quit
.endc
.end
""")

    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(OUT_DIR)
    t0 = time.perf_counter()
    proc = subprocess.run(
        [str(NGSPICE), "-b", str(cir)],
        env=env,
        capture_output=True,
        text=True,
    )
    dt = time.perf_counter() - t0
    if proc.returncode != 0:
        print("STDOUT:\n", proc.stdout)
        print("STDERR:\n", proc.stderr)
        raise RuntimeError(f"ngspice exited {proc.returncode}")

    vout_24 = parse_meas(proc.stdout, "vout_24ohm")
    vout_12 = parse_meas(proc.stdout, "vout_12ohm")
    vrip_24 = parse_meas(proc.stdout, "vrip_24ohm")
    vrip_12 = parse_meas(proc.stdout, "vrip_12ohm")
    duty_24 = parse_meas(proc.stdout, "duty_24ohm") / 3.3 * 100.0
    duty_12 = parse_meas(proc.stdout, "duty_12ohm") / 3.3 * 100.0

    data = np.loadtxt(wave_dat, skiprows=1)
    t_s = data[:, 0]
    t_ms = t_s * 1e3
    v_out = data[:, 1]
    v_pwm = data[:, 2]
    i_l = data[:, 3]
    i_in = -data[:, 4]

    def avg_window(sig, t0_ms, t1_ms):
        m = (t_ms >= t0_ms) & (t_ms <= t1_ms)
        return float(np.trapezoid(sig[m], t_s[m]) / (t_s[m][-1] - t_s[m][0]))

    pin_24 = avg_window(5.0 * i_in, 4.5, 5.9)
    pout_24 = avg_window(v_out * v_out / 24.0, 4.5, 5.9)
    eff_24 = 100.0 * pout_24 / pin_24 if pin_24 > 0 else 0.0

    pin_12 = avg_window(5.0 * i_in, 10.5, 12.0)
    pout_12 = avg_window(v_out * v_out / 12.0, 10.5, 12.0)
    eff_12 = 100.0 * pout_12 / pin_12 if pin_12 > 0 else 0.0

    il_max = float(np.max(i_l))
    duty_shift = duty_12 - duty_24

    print("=== Project 2: STM32G474xx Closed-Loop 5V -> 12.0V Boost DC-DC Converter ===")
    print(f"  Wall-clock runtime : {dt:.2f} s ({12.0 / dt:.2f} ms_sim / s, {len(t_s):,} SPICE timesteps)")
    print(f"  24 Ohm (6 W)       : Vout = {vout_24:.3f} V (err {(vout_24-12)/12*100:+.2f}%), Ripple = {vrip_24:.3f} Vpp, Duty = {duty_24:.1f}%, Pin = {pin_24:.2f} W, Pout = {pout_24:.2f} W, Eff = {eff_24:.1f}%")
    print(f"  12 Ohm (12 W)      : Vout = {vout_12:.3f} V (err {(vout_12-12)/12*100:+.2f}%), Ripple = {vrip_12:.3f} Vpp, Duty = {duty_12:.1f}%, Pin = {pin_12:.2f} W, Pout = {pout_12:.2f} W, Eff = {eff_12:.1f}%")
    print(f"  Duty cycle shift   : {duty_shift:+.1f}% ({duty_24:.1f}% -> {duty_12:.1f}%, max clamp 80.0%)")
    print(f"  Peak L current     : {il_max:.2f} A")

    # PASS assertions
    assert abs(vout_24 - 12.0) / 12.0 <= 0.04, f"Vout@24Ohm out of +/-4%: {vout_24:.3f} V"
    assert abs(vout_12 - 12.0) / 12.0 <= 0.04, f"Vout@12Ohm out of +/-4%: {vout_12:.3f} V"
    assert eff_24 >= 75.0 and eff_12 >= 75.0, f"Low efficiency: 24Ohm={eff_24:.1f}%, 12Ohm={eff_12:.1f}%"
    assert duty_12 <= 80.5 and duty_24 <= 80.5, f"Duty exceeded 80% clamp: 24Ohm={duty_24:.1f}%, 12Ohm={duty_12:.1f}%"
    assert duty_12 > duty_24, f"Expected duty to increase on 2x load step: {duty_24:.1f}% -> {duty_12:.1f}%"
    print("  PASS!")


if __name__ == "__main__":
    main()
