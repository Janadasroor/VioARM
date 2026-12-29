#!/usr/bin/env python3
"""Project 1: Closed-Loop 12V -> 5.0V Synchronous Buck Converter
on STM32F407 (Cortex-M4F) in VioARM <-> VioMATRIXC SPICE co-simulation.

Features:
  - STM32F407 (Cortex-M4F) executing bare-metal Thumb-1 closed-loop PI firmware
    - GPIOA @ 0x4002_0000: MODER@0x00, BSRR@0x18 (PA0=HS, PA1=LS)
    - TIM2  @ 0x4000_0000: Hardware PWM IRQ (IRQ 28) at 20 kHz
    - ADC1  @ 0x4001_2000: SR@0x00 (EOC=bit1), CR2@0x08 (ADON=bit0, SWSTART=bit30),
                           SQR3@0x34=0, DR@0x4C (12-bit, 0..3.3 V)
  - 12 V DC input -> 2x real IRFZ44N VDMOS MOSFETs (synchronous buck)
  - Smooth RC dead-time + isolated 12 V tanh gate drivers (zero shoot-through)
  - LC filter: L = 100 uH (0.1 Ohm ESR), C = 100 uF (fc ~ 1.59 kHz)
  - 2:1 resistive divider (5.00 V -> 2.50 V) -> viospice_jit("vioarm_adc0")
  - Load step: 5 Ohm (5 W) -> 2.5 Ohm (10 W) at t = 10 ms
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
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
WORK_DIR = Path("/tmp/vioarm_cosim_proj1")


class ThumbAsm:
    """Minimal ARMv6-M / Thumb-1 assembler compatible with Cortex-M4F."""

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

    def muls(self, rdm: int, rn: int):
        self.emit(0x4340 | ((rn & 7) << 3) | (rdm & 7))

    def asrs(self, rd: int, rm: int, imm5: int):
        self.emit(0x1000 | ((imm5 & 0x1F) << 6) | ((rm & 7) << 3) | (rd & 7))

    def mov_low(self, rd: int, rm: int):
        # adds rd, rm, #0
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


def assemble_stm32f407_buck_fw() -> bytes:
    """Closed-loop digital PI controller for 12V -> 5.00V synchronous buck.

    TIM2 (20 kHz PWM @ 16 MHz HSI default: PSC=0, ARR=799, period=50 us):
      - UIF   (bit 0): turn high-side ON (PA0=1, PA1=0) & trigger ADC1 CH0 SWSTART
      - CC1IF (bit 1): turn low-side  ON (PA0=0, PA1=1)

    ADC1 CH0 reads Vout / 2 via viospice_jit("vioarm_adc0"):
      Target: Vout = 5.00 V -> V_sense = 2.50 V -> ADC_REF = round(4095 * 2.50 / 3.30) = 3102.

    Digital PI (Q10 fixed-point integrator, executes once per switching cycle on EOC):
      err   = 3102 - ADC1_DR
      i_acc = clamp(i_acc + (err * 2), 40 << 10, 720 << 10)
      duty  = clamp((i_acc >> 10) + (err >> 5), 40, 720)
      TIM2_CCR1 = duty
    """
    ARR = 799
    DUTY_INIT = 340          # ~42.5% initial duty (near 5.0/12.0 = 41.7% + losses)
    DUTY_MIN = 40            # 5% min duty (> ISR latency)
    DUTY_MAX = 720           # 90% max duty
    ADC_REF = 3102           # 2.50 V / 3.30 V * 4095

    code_base = 0xC0
    a = ThumbAsm(code_base)

    a.label("default_handler")
    a.b("default_handler")

    # TIM2_IRQHandler (IRQ 28)
    a.label("tim2_irq")
    a.ldr_lit(0, 0x4000_0000)  # r0 = TIM2
    a.ldr_imm(1, 0, 0x10)      # r1 = TIM2_SR
    a.movs(2, 0)
    a.str_imm(2, 0, 0x10)      # clear TIM2_SR
    a.ldr_lit(3, 0x4002_0018)  # r3 = GPIOA_BSRR

    # Check UIF (bit 0)
    a.movs(2, 1)
    a.tst(1, 2)
    a.beq("chk_cc1")
    # High-side ON (PA0=1, PA1=0 -> BS0 | BR1)
    a.ldr_lit(2, 0x0002_0001)
    a.str_imm(2, 3, 0)
    # Trigger ADC1 CH0 conversion (CR2 = SWSTART | ADON)
    a.ldr_lit(0, 0x4001_2000)
    a.ldr_lit(2, 0x4000_0001)
    a.str_imm(2, 0, 0x08)
    a.bx_lr()

    # CC1IF: Low-side ON (PA0=0, PA1=1 -> BS1 | BR0)
    a.label("chk_cc1")
    a.ldr_lit(2, 0x0001_0002)
    a.str_imm(2, 3, 0)
    a.bx_lr()

    # Reset_Handler
    a.label("reset")
    # GPIOA: PA0, PA1 as push-pull outputs (MODER bits 1:0=01, 3:2=01 -> 0x05)
    a.ldr_lit(0, 0x4002_0000)
    a.movs(1, 0x05)
    a.str_imm(1, 0, 0x00)

    # ADC1: SQR3=0 (CH0), CR2=ADON (bit 0)
    a.ldr_lit(4, 0x4001_2000)  # r4 = ADC1
    a.movs(1, 0)
    a.str_imm(1, 4, 0x34)      # SQR3 = 0
    a.movs(1, 1)
    a.str_imm(1, 4, 0x08)      # CR2 = ADON

    # TIM2: PSC=0, ARR=799 (20 kHz @ 16 MHz), CCR1=DUTY_INIT
    a.ldr_lit(5, 0x4000_0000)  # r5 = TIM2
    a.movs(1, 0)
    a.str_imm(1, 5, 0x28)      # PSC = 0
    a.ldr_lit(1, ARR)
    a.str_imm(1, 5, 0x2C)      # ARR = 799
    a.ldr_lit(1, DUTY_INIT)
    a.str_imm(1, 5, 0x34)      # CCR1 = DUTY_INIT
    a.movs(1, 0x60)            # CCMR1: OC1M = PWM1 (110)
    a.str_imm(1, 5, 0x18)
    a.movs(1, 0x01)            # CCER: CC1E = 1
    a.str_imm(1, 5, 0x20)
    a.movs(1, 0x01)            # EGR: UG = 1
    a.str_imm(1, 5, 0x14)
    a.movs(1, 0x00)            # SR = 0
    a.str_imm(1, 5, 0x10)
    a.movs(1, 0x03)            # DIER: UIE | CC1IE
    a.str_imm(1, 5, 0x0C)

    # Enable TIM2 IRQ (IRQ 28) in NVIC_ISER0
    a.ldr_lit(0, 0xE000_E100)
    a.ldr_lit(1, 1 << 28)
    a.str_imm(1, 0, 0x00)

    # Start TIM2 (CR1: CEN = 1)
    a.movs(1, 1)
    a.str_imm(1, 5, 0x00)

    # r6 = i_acc (Q10 fixed-point integrator)
    a.ldr_lit(6, DUTY_INIT << 10)

    a.label("wait_eoc")
    a.ldr_imm(0, 4, 0x00)      # r0 = ADC1_SR
    a.movs(1, 2)               # EOC = bit 1
    a.tst(0, 1)
    a.beq("wait_eoc")

    # err = ADC_REF - ADC1_DR
    a.ldr_lit(0, ADC_REF)
    a.ldr_imm(1, 4, 0x4C)      # r1 = ADC1_DR (clears EOC)
    a.subs_reg(0, 0, 1)        # r0 = err (signed)

    # Integrator update: i_acc += err * 2 (Ki = 2/1024 per cycle)
    a.mov_low(1, 0)
    a.movs(2, 2)
    a.muls(1, 2)
    a.adds_reg(6, 6, 1)

    # Clamp i_acc to [DUTY_MIN << 10, DUTY_MAX << 10]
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

    # duty = (i_acc >> 10) + (err >> 5)  (Kp = 0.03125 counts/LSB)
    a.asrs(1, 6, 10)
    a.asrs(2, 0, 5)
    a.adds_reg(1, 1, 2)

    # Clamp duty to [DUTY_MIN, DUTY_MAX]
    a.ldr_lit(2, DUTY_MIN)
    a.cmp_reg(1, 2)
    a.bge("d_lo_ok")
    a.mov_low(1, 2)
    a.label("d_lo_ok")
    a.ldr_lit(2, DUTY_MAX)
    a.cmp_reg(1, 2)
    a.ble("d_hi_ok")
    a.mov_low(1, 2)
    a.label("d_hi_ok")

    # Update TIM2_CCR1
    a.str_imm(1, 5, 0x34)
    a.b("wait_eoc")

    code = a.finalize()
    vecs = [0] * (code_base // 4)
    vecs[0] = 0x2000_2000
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
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    (WORK_DIR / "spinit").write_text(f"""* Local VioMATRIXC co-sim spinit (Project 1)
if $?xspice_enabled
 codemodel {ANALOG_CM}
 codemodel {DIGITAL_CM}
end
set vicompat=lt
""")

    fw_bin = WORK_DIR / "stm32f407_buck.bin"
    fw_bin.write_bytes(assemble_stm32f407_buck_fw())
    wave_dat = WORK_DIR / "proj1_buck_waves.dat"
    cir = WORK_DIR / "proj1_stm32f4_buck.cir"

    cir.write_text(f"""* Project 1: VioARM STM32F407 <-> VioMATRIXC SPICE Closed-Loop 12V->5V Synchronous Buck
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32f407" "{fw_bin}" "-" "PA0;PA1"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=20n t_fall=20n)
.model sw_load sw(vt=1.5 vh=0.1 ron=0.05 roff=1e9)

* Real IRFZ44N-class N-channel Power VDMOS MOSFET (body diode + nonlinear Cgd/Cgs + Rds_on)
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
.options method=gear reltol=3e-3

* STM32F407 MCU PWM outputs (PA0 = High-Side, PA1 = Low-Side)
a_mcu null [d_hs d_ls] null mcu
a_ghs [d_hs] [cmd_hs] dac1
a_gls [d_ls] [cmd_ls] dac1

* Smooth hardware dead-time (RC filter + asymmetric threshold 2.4V -> turn-on delay, fast turn-off)
Rdt_hs cmd_hs dt_hs 1k
Cdt_hs dt_hs  0     120p
Rdt_ls cmd_ls dt_ls 1k
Cdt_ls dt_ls  0     120p

* Isolated 12 V half-bridge gate drivers (smooth tanh -> fast Newton convergence) + 10 Ohm Rg
B_ghs g_hs_drv v_sw V = 6 * (1 + tanh(4 * (V(dt_hs) - 2.4)))
Rg_hs g_hs_drv g_hs 10
B_gls g_ls_drv 0    V = 6 * (1 + tanh(4 * (V(dt_ls) - 2.4)))
Rg_ls g_ls_drv g_ls 10

* 12 V DC bus & 2x IRFZ44N Synchronous Buck Power Stage
Vbus v_bus 0 DC 12
M_hs v_bus g_hs v_sw v_sw IRFZ44N
M_ls v_sw  g_ls 0    0    IRFZ44N

* LC Output Filter: L = 100 uH (0.1 Ohm ESR), C = 100 uF (fc ~ 1.59 kHz)
R_l  v_sw  v_la  0.1
L_f  v_la  v_out 100u
C_f  v_out 0     100u

* Load: 5 Ohm (5 W) nominal -> 2.5 Ohm (10 W) step at t = 10 ms
R_load v_out 0 5
V_lstep v_lctrl 0 PWL(0 0  9.95m 0  10.05m 3.3  20m 3.3)
S_step v_out v_lsw v_lctrl 0 sw_load
R_step v_lsw 0 5

* 2:1 Voltage Divider Feedback (5.00 V -> 2.50 V) into STM32F407 ADC1 CH0
R_fb1 v_out   v_sense 10k
R_fb2 v_sense 0       10k
a_adc0 [v_sense] v_adc_mon jit_adc
R_mon v_adc_mon 0 1Meg

.control
set wr_vecnames
set wr_singlescale
tran 0.5u 20m 0 0.5u
meas tran vout_5ohm   AVG v(v_out) from=6m to=9.9m
meas tran vout_2p5ohm AVG v(v_out) from=16m to=19.9m
wrdata {wave_dat} v(v_out) v(v_sw) i(L_f) i(Vbus)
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

    vout_5 = parse_meas(proc.stdout, "vout_5ohm")
    vout_2p5 = parse_meas(proc.stdout, "vout_2p5ohm")

    data = np.loadtxt(wave_dat, skiprows=1)
    t_s = data[:, 0]
    t_ms = t_s * 1e3
    v_out = data[:, 1]
    v_sw = data[:, 2]
    i_l = data[:, 3]
    i_bus = -data[:, 4]

    def avg_window(sig, t0_ms, t1_ms):
        m = (t_ms >= t0_ms) & (t_ms <= t1_ms)
        return float(np.trapezoid(sig[m], t_s[m]) / (t_s[m][-1] - t_s[m][0]))

    def pp_window(sig, t0_ms, t1_ms):
        m = (t_ms >= t0_ms) & (t_ms <= t1_ms)
        return float(np.max(sig[m]) - np.min(sig[m]))

    pin_5 = avg_window(12.0 * i_bus, 6.0, 9.9)
    pout_5 = avg_window(v_out * v_out / 5.0, 6.0, 9.9)
    eff_5 = 100.0 * pout_5 / pin_5 if pin_5 > 0 else 0.0
    vpp_5 = pp_window(v_out, 6.0, 9.9)

    pin_2p5 = avg_window(12.0 * i_bus, 16.0, 19.9)
    pout_2p5 = avg_window(v_out * v_out / 2.5, 16.0, 19.9)
    eff_2p5 = 100.0 * pout_2p5 / pin_2p5 if pin_2p5 > 0 else 0.0
    vpp_2p5 = pp_window(v_out, 16.0, 19.9)

    # Check steady-state peak bus current (after initial startup cap charge)
    ibus_pk_ss = float(np.max(i_bus[t_ms >= 3.0]))
    ibus_pk_all = float(np.max(i_bus))

    # Estimate switching frequency from v_sw rising edges in steady state
    m_sw = (t_ms >= 8.0) & (t_ms <= 9.0)
    sw_edges = np.sum((v_sw[m_sw][:-1] < 6.0) & (v_sw[m_sw][1:] >= 6.0))
    f_sw_est = sw_edges / 1e-3

    err_5 = (vout_5 - 5.0) / 5.0 * 100.0
    err_2p5 = (vout_2p5 - 5.0) / 5.0 * 100.0

    print("=== Project 1: STM32F407 Closed-Loop 12V -> 5.0V Synchronous Buck (IRFZ44N VDMOS) ===")
    print(f"  Wall-clock runtime   : {dt:.2f} s ({20.0 / dt:.2f} ms_sim / s, {len(t_s):,} SPICE timesteps)")
    print(f"  Estimated f_sw       : {f_sw_est / 1e3:.2f} kHz")
    print(f"  5.0 Ohm (5 W)  [6-9.9ms]  : Vout = {vout_5:.3f} V ({err_5:+.2f}%), Ripple = {vpp_5*1e3:.1f} mVpp, Eff = {eff_5:.1f}%")
    print(f"  2.5 Ohm (10 W) [16-19.9ms]: Vout = {vout_2p5:.3f} V ({err_2p5:+.2f}%), Ripple = {vpp_2p5*1e3:.1f} mVpp, Eff = {eff_2p5:.1f}%")
    print(f"  Peak I(Vbus) (t>=3ms): {ibus_pk_ss:.2f} A (all-time incl. startup: {ibus_pk_all:.2f} A)")

    assert abs(vout_5 - 5.0) / 5.0 <= 0.03, f"vout_5ohm={vout_5:.3f} V exceeds +/-3%"
    assert abs(vout_2p5 - 5.0) / 5.0 <= 0.03, f"vout_2p5ohm={vout_2p5:.3f} V exceeds +/-3%"
    assert eff_5 > 70.0 and eff_2p5 > 70.0, f"Low efficiency: 5ohm={eff_5:.1f}%, 2.5ohm={eff_2p5:.1f}%"
    assert ibus_pk_ss < 10.0, f"Possible shoot-through: ibus_pk_ss={ibus_pk_ss:.2f} A"
    print("  PASS!")


if __name__ == "__main__":
    main()
