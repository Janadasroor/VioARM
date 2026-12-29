#!/usr/bin/env python3
"""Project 5: Closed-Loop Constant-Current LED Buck Driver (350 mA) with Line-Step Regulation
on STM32U575 (Cortex-M33, 14-bit ADC v3) in VioARM <-> VioMATRIXC SPICE co-simulation.

Topology:
  - Vin: PWL stepping 12 V -> 16 V at t = 15 ms (total 30 ms transient)
  - Buck switch: real IRFZ44N VDMOS driven by PA0 -> 12 V high-side gate driver
  - Freewheeling diode: Schottky diode
  - LC filter: L = 220 uH (0.1 Ohm DCR), C = 47 uF (0.05 Ohm ESR)
  - Load: 3x white LEDs in series (D_led, Vf ~ 3.0 V each -> ~9.0 V string)
  - Current sense: R_sense = 1.0 Ohm to GND -> 5x sense amp B_isense (350 mA -> 1.75 V -> ~8688 ADC1)
  - MCU: stm32u575 (GPIOA @ 0x4202_0000, TIM2 @ 0x4000_0000 IRQ 45, ADC1 @ 0x4202_8000 14-bit)
  - Firmware: Closed-loop digital PI current controller regulating I_led to 350 mA (+/-5%)
"""

import os
import re
import struct
import subprocess
import time
from pathlib import Path

_VIOARM_ROOT = Path(__file__).resolve().parents[3]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
SHIM_SO = _VIOARM_ROOT / "vioarm-cosim/shim/libvioarm_xspice_shim.so"
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
WORK_DIR = Path("/tmp/vioarm_cosim_proj5")


class ThumbAsm:
    """Minimal ARMv6-M / Thumb-1 assembler compatible with Cortex-M33."""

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
        self.emit(0x1C00 | ((rm & 7) << 3) | (rd & 7))

    def adds_reg(self, rd: int, rn: int, rm: int):
        self.emit(0x1800 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

    def subs_reg(self, rd: int, rn: int, rm: int):
        self.emit(0x1A00 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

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
    def bge(self, target: str): self.bcc(0xA, target)
    def blt(self, target: str): self.bcc(0xB, target)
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
        pool_bytes = bytearray()
        for name, val in self.lits:
            self.labels[name] = pool_start + len(pool_bytes)
            pool_bytes += struct.pack("<I", val & 0xFFFFFFFF)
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
                assert -1024 <= off <= 1023
                self.hws[idx] |= off & 0x7FF
            elif kind.startswith("bcc:"):
                off = (tgt - (ins_pc + 4)) >> 1
                assert -128 <= off <= 127
                self.hws[idx] |= off & 0xFF
        out = bytearray()
        for hw in self.hws:
            out += struct.pack("<H", hw)
        out += pool_bytes
        return bytes(out)


def assemble_stm32u575_led_buck_fw() -> bytes:
    """Closed-loop digital PI current controller for 350 mA LED buck driver on STM32U575.

    Peripherals:
      - GPIOA @ 0x4202_0000: PA0 push-pull output (MODER@0x00=0x01, BSRR@0x18)
      - TIM2  @ 0x4000_0000: IRQ 45 (NVIC_ISER1 bit 13), ARR=799
        * UIF   (bit 0): PA0 HIGH (buck switch ON), trigger ADC1 CH0 conversion
        * CC1IF (bit 1): PA0 LOW  (buck switch OFF)
      - ADC1  @ 0x4202_8000: 14-bit ADC v3 (0..16383 @ 3.3 V)
        * ISR@0x00 (EOC = bit 2), CR@0x08 (ADVREGEN=bit 28, ADEN=bit 0, ADSTART=bit 2)
        * SQR1@0x30 = 0, DR@0x40
        * Target: I_led = 350 mA -> V_sense = 0.35 V -> 5x amp = 1.75 V -> ADC = 8688
    """
    code_base = 0x100  # 64 vector entries (covers TIM2 IRQ 45 -> slot 61)
    a = ThumbAsm(code_base)

    GPIOA_BASE = 0x4202_0000
    GPIOA_BSRR = GPIOA_BASE + 0x18
    ADC1_BASE = 0x4202_8000
    TIM2_BASE = 0x4000_0000
    NVIC_ISER1 = 0xE000_E104

    ARR = 199        # 4 MHz MSIS / 200 = 20 kHz switching (50 us period)
    CCR_INIT = 156   # ~78% initial duty cycle (close to Vin=12V operating point)
    CCR_MIN = 20     # 10% min duty
    CCR_MAX = 180    # 90% max duty
    ADC_REF = 8688   # 350 mA * 1.0 Ohm * 5 * 16383 / 3.3 V = 8688

    a.label("default_handler")
    a.b("default_handler")

    # TIM2_IRQHandler (IRQ 45)
    a.label("tim2_irq")
    a.ldr_lit(0, TIM2_BASE)
    a.ldr_imm(1, 0, 0x10)       # r1 = TIM2_SR
    a.movs(2, 0)
    a.str_imm(2, 0, 0x10)       # clear TIM2_SR
    a.ldr_lit(3, GPIOA_BSRR)

    # Check UIF (bit 0) -> turn switch ON (PA0=1) and trigger ADC1
    a.movs(2, 1)
    a.tst(1, 2)
    a.beq("chk_cc1")
    a.movs(2, 1)                # BS0
    a.str_imm(2, 3, 0)
    a.ldr_lit(0, ADC1_BASE)
    a.ldr_lit(2, 0x1000_0005)   # ADVREGEN | ADSTART | ADEN
    a.str_imm(2, 0, 0x08)       # ADC1_CR
    a.bx_lr()

    # Compare event -> turn switch OFF (PA0=0) if CNT >= CCR1 and trigger ADC1
    a.label("chk_cc1")
    a.ldr_imm(1, 0, 0x24)       # r1 = TIM2_CNT
    a.ldr_imm(2, 0, 0x34)       # r2 = TIM2_CCR1
    a.cmp_reg(1, 2)
    a.blt("irq_done")
    a.ldr_lit(2, 0x0001_0000)   # BR0
    a.str_imm(2, 3, 0)
    a.ldr_lit(0, ADC1_BASE)
    a.ldr_lit(2, 0x1000_0005)   # ADVREGEN | ADSTART | ADEN
    a.str_imm(2, 0, 0x08)       # ADC1_CR

    a.label("irq_done")
    a.bx_lr()

    # Reset_Handler
    a.label("reset")
    # Configure GPIOA PA0 as output (MODER = 0x01)
    a.ldr_lit(0, GPIOA_BASE)
    a.movs(1, 0x01)
    a.str_imm(1, 0, 0x00)

    # Configure ADC1 (14-bit v3)
    a.ldr_lit(4, ADC1_BASE)     # r4 = ADC1
    a.ldr_lit(1, 0x1000_0000)   # ADVREGEN = 1, DEEPPWD = 0
    a.str_imm(1, 4, 0x08)       # CR
    a.ldr_lit(1, 0x1000_0001)   # ADVREGEN | ADEN
    a.str_imm(1, 4, 0x08)       # CR
    a.movs(1, 0)
    a.str_imm(1, 4, 0x30)       # SQR1 = 0 (1 conversion, ch 0)

    # Configure TIM2
    a.ldr_lit(5, TIM2_BASE)     # r5 = TIM2
    a.movs(1, 0)
    a.str_imm(1, 5, 0x28)       # PSC = 0
    a.ldr_lit(1, ARR)
    a.str_imm(1, 5, 0x2C)       # ARR = 799
    a.ldr_lit(1, CCR_INIT)
    a.str_imm(1, 5, 0x34)       # CCR1 = 540
    a.movs(1, 0x60)             # CCMR1: OC1M = PWM1
    a.str_imm(1, 5, 0x18)
    a.movs(1, 0x01)             # CCER: CC1E = 1
    a.str_imm(1, 5, 0x20)
    a.movs(1, 1)
    a.str_imm(1, 5, 0x14)       # EGR: UG = 1
    a.movs(1, 0)
    a.str_imm(1, 5, 0x10)       # SR = 0
    a.movs(1, 0x03)             # DIER: UIE | CC1IE
    a.str_imm(1, 5, 0x0C)

    # Enable TIM2 IRQ 45 in NVIC_ISER1 (bit 45 - 32 = 13)
    a.ldr_lit(0, NVIC_ISER1)
    a.ldr_lit(1, 1 << 13)
    a.str_imm(1, 0, 0)

    # Start TIM2 counter
    a.movs(1, 1)
    a.str_imm(1, 5, 0x00)       # CR1: CEN = 1

    # PI controller state: r6 = integrator (scaled << 12)
    a.ldr_lit(6, CCR_INIT << 12)
    a.ldr_lit(7, ADC_REF)       # r7 = 8688 (350 mA reference)

    a.label("pi_loop")
    # Wait for ADC1 EOC (ISR bit 2)
    a.ldr_imm(0, 4, 0x00)
    a.movs(1, 4)
    a.tst(0, 1)
    a.beq("pi_loop")

    # err = ADC_REF - ADC1_DR (signed)
    a.ldr_imm(0, 4, 0x40)       # r0 = ADC1_DR (0..16383)
    a.subs_reg(0, 7, 0)         # r0 = err

    # Integrator update: r6 += err >> 2 (effective Ki = 1 / 16384 per sample)
    a.asrs(1, 0, 2)
    a.adds_reg(6, 6, 1)

    # Anti-windup clamp on r6 to [CCR_MIN << 12, CCR_MAX << 12]
    a.ldr_lit(1, CCR_MIN << 12)
    a.cmp_reg(6, 1)
    a.bge("int_lo_ok")
    a.mov_low(6, 1)
    a.label("int_lo_ok")
    a.ldr_lit(1, CCR_MAX << 12)
    a.cmp_reg(6, 1)
    a.ble("int_hi_ok")
    a.mov_low(6, 1)
    a.label("int_hi_ok")

    # Output: duty = (integrator >> 12) + (err >> 9)  (Kp = 1/512)
    a.asrs(1, 6, 12)
    a.asrs(2, 0, 9)
    a.adds_reg(1, 1, 2)

    # Clamp duty to [CCR_MIN, CCR_MAX]
    a.ldr_lit(2, CCR_MIN)
    a.cmp_reg(1, 2)
    a.bge("d_lo_ok")
    a.mov_low(1, 2)
    a.label("d_lo_ok")
    a.ldr_lit(2, CCR_MAX)
    a.cmp_reg(1, 2)
    a.ble("d_hi_ok")
    a.mov_low(1, 2)
    a.label("d_hi_ok")

    # Update TIM2_CCR1
    a.str_imm(1, 5, 0x34)
    a.b("pi_loop")

    code = a.finalize()
    vecs = [0] * (code_base // 4)
    vecs[0] = 0x2000_2000
    vecs[1] = a.labels["reset"] | 1
    for i in range(2, len(vecs)):
        vecs[i] = a.labels["default_handler"] | 1
    vecs[16 + 45] = a.labels["tim2_irq"] | 1

    out = bytearray()
    for v in vecs:
        out += struct.pack("<I", v)
    out += code
    return bytes(out)


def parse_meas(output: str, name: str) -> float:
    m = re.search(rf"^\s*{re.escape(name)}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", output, re.M)
    if not m:
        print(output[-1500:])
        raise RuntimeError(f"measurement '{name}' not found")
    return float(m.group(1))


def main():
    WORK_DIR.mkdir(parents=True, exist_ok=True)

    spinit = WORK_DIR / "spinit"
    spinit.write_text(f"""* Local VioMATRIXC co-sim spinit for Project 5
if $?xspice_enabled
 codemodel {ANALOG_CM}
 codemodel {DIGITAL_CM}
end
set vicompat=lt
""")

    fw_bin = WORK_DIR / "stm32u575_led_buck.bin"
    fw_bin.write_bytes(assemble_stm32u575_led_buck_fw())

    cir = WORK_DIR / "proj5_stm32u5_led_driver.cir"
    cir.write_text(f"""* Project 5: Closed-Loop 350 mA LED Buck Driver (STM32U575 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32u575" "{fw_bin}" "-" "PA0"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=30n t_fall=30n)

* Real IRFZ44N-class N-channel Power VDMOS MOSFET
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
* Schottky freewheeling diode
.model D_schottky D(Is=1e-5 N=1.05 Rs=0.05 Cjo=200p BV=40)
* White LED model (Vf ~ 3.0 V @ 350 mA)
.model D_led D(Is=5e-26 N=2.0 Rs=0.1 Cjo=50p)

.options method=gear reltol=3e-3

* STM32U575 MCU driving PA0 PWM
a_mcu null [d_pwm] null mcu
a_dac [d_pwm] [v_pwm] dac1

* High-side 12 V gate driver (referenced to switch node v_sw)
B_drv g_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
R_g   g_drv g_sw 10

* Input voltage line step: 12 V -> 16 V at t = 15 ms
V_in v_in 0 PWL(0 12  14.9m 12  15.1m 16  30m 16)

* Buck power stage: IRFZ44N + Schottky freewheeling + L=220 uH + C=47 uF
M_sw v_in g_sw v_sw v_sw IRFZ44N
D_fw 0 v_sw D_schottky
R_dcr v_sw v_l 0.1
L_bk v_l v_out 220u
R_esr v_out v_c 0.05
C_bk v_c 0 47u

* 3x white LEDs in series (~9.0 V string) + 1.0 Ohm current-sense resistor
D_led1 v_out v_led1 D_led
D_led2 v_led1 v_led2 D_led
D_led3 v_led2 v_sense D_led
R_sense v_sense 0 1.0

* 5x current sense amplifier -> 14-bit ADC1 (350 mA -> 0.35 V -> 1.75 V -> ~8688)
B_isense v_isense 0 V = 5 * V(v_sense)
a_adc0 [v_isense] v_adc_mon jit_adc
R_mon v_adc_mon 0 1Meg

.control
tran 1u 30m 0 1u
meas tran i_led_12v  AVG v(v_sense) from=10m to=14.5m
meas tran i_led_16v  AVG v(v_sense) from=24m to=29.5m
meas tran v_out_12v  AVG v(v_out)   from=10m to=14.5m
meas tran v_out_16v  AVG v(v_out)   from=24m to=29.5m
meas tran v_in_12v   AVG v(v_in)    from=10m to=14.5m
meas tran v_in_16v   AVG v(v_in)    from=24m to=29.5m
meas tran i_led_pk   MAX v(v_sense) from=10m to=29.5m
meas tran v_pwm_avg  AVG v(v_pwm)   from=10m to=14.5m
meas tran v_pwm_16v  AVG v(v_pwm)   from=24m to=29.5m
quit
.endc
.end
""")

    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(WORK_DIR)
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

    i_12v = parse_meas(proc.stdout, "i_led_12v")
    i_16v = parse_meas(proc.stdout, "i_led_16v")
    vout_12v = parse_meas(proc.stdout, "v_out_12v")
    vout_16v = parse_meas(proc.stdout, "v_out_16v")
    vin_12v = parse_meas(proc.stdout, "v_in_12v")
    vin_16v = parse_meas(proc.stdout, "v_in_16v")
    i_pk = parse_meas(proc.stdout, "i_led_pk")
    d_12v = parse_meas(proc.stdout, "v_pwm_avg") / 3.3 * 100.0
    d_16v = parse_meas(proc.stdout, "v_pwm_16v") / 3.3 * 100.0

    err_12v_pct = (i_12v - 0.350) / 0.350 * 100.0
    err_16v_pct = (i_16v - 0.350) / 0.350 * 100.0
    line_reg_pct = abs(i_16v - i_12v) / 0.350 * 100.0
    line_reg_per_v = line_reg_pct / (vin_16v - vin_12v)

    print("=== Project 5: Closed-Loop 350 mA LED Buck Driver (STM32U575, 14-bit ADC) ===")
    print(f"  Wall-clock runtime : {dt:.2f} s ({30.0 / dt:.1f} ms_sim / s)")
    print(f"  Vin = {vin_12v:.2f} V     : I_led = {i_12v*1e3:.2f} mA (err {err_12v_pct:+.2f}%), V_out = {vout_12v:.3f} V, Duty = {d_12v:.1f}%")
    print(f"  Vin = {vin_16v:.2f} V     : I_led = {i_16v*1e3:.2f} mA (err {err_16v_pct:+.2f}%), V_out = {vout_16v:.3f} V, Duty = {d_16v:.1f}%")
    print(f"  Peak I_led (10-30m): {i_pk*1e3:.2f} mA")
    print(f"  Line regulation    : {line_reg_pct:.2f}% over 12 V -> 16 V ({line_reg_per_v:.3f}%/V)")

    assert abs(err_12v_pct) <= 5.0, f"I_led @ 12V out of +/-5%: {i_12v*1e3:.2f} mA ({err_12v_pct:+.2f}%)"
    assert abs(err_16v_pct) <= 5.0, f"I_led @ 16V out of +/-5%: {i_16v*1e3:.2f} mA ({err_16v_pct:+.2f}%)"
    assert line_reg_pct <= 5.0, f"Line regulation too high: {line_reg_pct:.2f}%"
    print("  RESULT             : PASS")


if __name__ == "__main__":
    main()
