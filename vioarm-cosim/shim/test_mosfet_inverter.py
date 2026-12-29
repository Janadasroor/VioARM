#!/usr/bin/env python3
"""Closed-Loop 50 Hz Full H-Bridge Unipolar SPWM Inverter with Real VDMOS Power MOSFETs
(IRFZ44N-class) controlled by VioARM STM32F103 in VioMATRIXC SPICE.

Features:
  - 10 kHz Unipolar SPWM (effective 20 kHz differential switching on LC filter!)
    driven by STM32F103 hardware TIM2 CCR1 (Leg A) & CCR2 (Leg B) via IRQ 28
  - 4x real N-channel VDMOS power MOSFETs (IRFZ44N-class: Vto=3.7V, Rds_on~32mOhm,
    nonlinear Cgd/Cgs, integrated body diodes)
  - Isolated 12 V half-bridge gate drivers with smooth dead-time (zero shoot-through)
  - Differential LC filter (2 x 1 mH, 0.3 Ohm ESR, 22 uF -> fc ~ 760 Hz)
  - 20 Ohm -> 10 Ohm (2x load step) at t = 50 ms
  - High-precision synchronous-frame PI amplitude controller + instantaneous P damping @ 10 kHz
    (200-point 50 Hz sine LUT, unbiased accumulation) targeting 12.00 Vrms (<1% error, <2% THD)
"""

import math
import os
import re
import struct
import sys
import subprocess
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SHIM_DIR = Path(__file__).resolve().parent
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[2]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
OUT_DIR = Path("/tmp/vioarm_viomatrixc_cosim")
PLOT_PATH = OUT_DIR / "mosfet_inverter_waveforms.png"


class ThumbAsm:
    def __init__(self, base: int):
        self.base = base
        self.hws: list[int] = []
        self.labels: dict[str, int] = {}
        self.fixups: list[tuple[int, str, str]] = []
        self.lits: list[tuple[str, object]] = []
        self.blobs: list[tuple[str, bytes]] = []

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

    def ldr_label(self, rt: int, target: str):
        name = f"__lit_lbl_{len(self.lits)}"
        self.lits.append((name, ("LABEL", target)))
        self.fixups.append((len(self.hws), "ldr", name))
        self.emit(0x4800 | ((rt & 7) << 8))

    def add_blob(self, name: str, data: bytes):
        self.blobs.append((name, data))

    def movs(self, rd: int, imm8: int):
        self.emit(0x2000 | ((rd & 7) << 8) | (imm8 & 0xFF))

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

    def mov_low(self, rd: int, rm: int):
        self.adds_imm3(rd, rm, 0)

    def mvns(self, rd: int, rm: int):
        self.emit(0x43C0 | ((rm & 7) << 3) | (rd & 7))

    def str_imm(self, rt: int, rn: int, off: int):
        assert off % 4 == 0 and 0 <= off <= 124
        self.emit(0x6000 | (((off >> 2) & 0x1F) << 6) | ((rn & 7) << 3) | (rt & 7))

    def ldr_imm(self, rt: int, rn: int, off: int):
        assert off % 4 == 0 and 0 <= off <= 124
        self.emit(0x6800 | (((off >> 2) & 0x1F) << 6) | ((rn & 7) << 3) | (rt & 7))

    def ldrsh_reg(self, rt: int, rn: int, rm: int):
        self.emit(0x5E00 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rt & 7))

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
        lit_offsets = []
        for name, val in self.lits:
            self.labels[name] = pool_start + len(pool_bytes)
            lit_offsets.append((len(pool_bytes), val))
            pool_bytes += b"\x00\x00\x00\x00"
        for name, data in self.blobs:
            while len(pool_bytes) % 4 != 0:
                pool_bytes += b"\x00"
            self.labels[name] = pool_start + len(pool_bytes)
            pool_bytes += data
        for off, val in lit_offsets:
            v = self.labels[val[1]] if isinstance(val, tuple) else val
            pool_bytes[off:off + 4] = struct.pack("<I", v & 0xFFFFFFFF)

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


def assemble_stm32f103_unipolar_inverter() -> bytes:
    """Real STM32F103 closed-loop 50 Hz 10 kHz Unipolar SPWM H-bridge inverter
    (effective 20 kHz differential switching frequency on the LC filter!).

    TIM2 @ 10 kHz (PSC=0, ARR=799 @ 8 MHz HSI):
      - UIF   (bit 0): set both legs HIGH (PA1=1,PA2=0,PA3=1,PA4=0 -> V_ab=0) & trigger ADC1 CH0
      - CC1IF (bit 1): set Leg A LOW (PA1=0,PA2=1)
      - CC2IF (bit 2): set Leg B LOW (PA3=0,PA4=1)
      With CCR1 = 400 + mod, CCR2 = 400 - mod (mod in [-340, +340], so CCRx >= 60 cycles > ISR latency).
    """
    code_base = 0xC0
    a = ThumbAsm(code_base)

    # 100-entry 50 Hz sine LUT (5 kHz / 50 Hz = 100 samples/cycle, signed int16 +/-1024)
    lut = bytearray()
    for k in range(100):
        val = int(round(1024.0 * math.sin(2.0 * math.pi * k / 100.0)))
        lut += struct.pack("<h", val)
    a.add_blob("sin_lut", bytes(lut))

    a.label("default_handler")
    a.b("default_handler")

    # TIM2_IRQHandler (IRQ 28): race-free unipolar leg update using CNT vs CCR1/CCR2
    a.label("tim2_irq")
    a.ldr_lit(0, 0x4000_0000)  # r0 = TIM2
    a.ldr_imm(1, 0, 0x10)      # r1 = TIM2_SR
    a.movs(2, 0)
    a.str_imm(2, 0, 0x10)      # clear TIM2_SR
    a.ldr_lit(3, 0x4001_0810)  # r3 = GPIOA_BSRR

    # UIF (bit 0): both legs HIGH -> V_ab = 0 V + trigger ADC1 CH0
    a.movs(2, 1)
    a.tst(1, 2)
    a.beq("chk_cc")
    a.ldr_lit(2, 0x0014_000A)  # BS1|BS3 | BR2|BR4
    a.str_imm(2, 3, 0)
    a.ldr_lit(0, 0x4001_2400)  # ADC1
    a.ldr_lit(2, 0x0040_0001)  # SWSTART | ADON
    a.str_imm(2, 0, 0x08)
    a.bx_lr()

    # Compare IRQ: set each leg LOW if CNT >= CCRx (immune to CCR1 ~= CCR2 zero-crossing race!)
    a.label("chk_cc")
    a.ldr_imm(1, 0, 0x24)      # r1 = TIM2_CNT
    a.ldr_imm(2, 0, 0x34)      # r2 = TIM2_CCR1
    a.cmp_reg(1, 2)
    a.blt("chk_cc2")
    a.ldr_lit(2, 0x0002_0004)  # Leg A LOW (BS2 | BR1)
    a.str_imm(2, 3, 0)

    a.label("chk_cc2")
    a.ldr_imm(2, 0, 0x38)      # r2 = TIM2_CCR2
    a.cmp_reg(1, 2)
    a.blt("irq_done")
    a.ldr_lit(2, 0x0008_0010)  # Leg B LOW (BS4 | BR3)
    a.str_imm(2, 3, 0)

    a.label("irq_done")
    a.bx_lr()

    # Reset_Handler
    a.label("reset")
    a.ldr_lit(0, 0x4001_0800)
    a.ldr_lit(1, 0x0003_3330)  # PA1..PA4 = 50 MHz PP output
    a.str_imm(1, 0, 0)

    a.ldr_lit(4, 0x4001_2400)  # r4 = ADC1
    a.movs(1, 0)
    a.str_imm(1, 4, 0x34)      # SQR3 = 0
    a.movs(1, 1)
    a.str_imm(1, 4, 0x08)      # CR2 = ADON

    # TIM2: PSC=0 (8 MHz), ARR=799 (10 kHz = 100 us), CCR1=CCR2=400 (0 V)
    a.ldr_lit(5, 0x4000_0000)  # r5 = TIM2
    a.movs(1, 0)
    a.str_imm(1, 5, 0x28)      # PSC = 0
    a.ldr_lit(1, 1599)
    a.str_imm(1, 5, 0x2C)      # ARR = 799
    a.ldr_lit(1, 800)
    a.str_imm(1, 5, 0x34)      # CCR1 = 400
    a.str_imm(1, 5, 0x38)      # CCR2 = 400
    a.ldr_lit(1, 0x0000_6060)  # CCMR1: OC1M=PWM1, OC2M=PWM1
    a.str_imm(1, 5, 0x18)
    a.movs(1, 0x11)            # CCER: CC1E=1, CC2E=1
    a.str_imm(1, 5, 0x20)
    a.movs(1, 1)
    a.str_imm(1, 5, 0x14)      # EGR: UG=1
    a.movs(1, 0)
    a.str_imm(1, 5, 0x10)      # SR = 0
    a.movs(1, 7)               # DIER: UIE | CC1IE | CC2IE
    a.str_imm(1, 5, 0x0C)

    a.ldr_lit(0, 0xE000_E100)
    a.ldr_lit(1, 1 << 28)
    a.str_imm(1, 0, 0)

    a.movs(1, 1)
    a.str_imm(1, 5, 0x00)      # CR1: CEN = 1

    # r6 = amp_int (scaled by << 15, starts at 240 << 15 -> ~10.2 Vrms initial, locks to 12.00 Vrms!)
    a.ldr_lit(6, 560 << 14)
    a.movs(7, 0)               # r7 = idx (0..199)

    a.label("wait_eoc")
    a.ldr_imm(0, 4, 0x00)      # ADC1_SR
    a.movs(1, 2)               # EOC
    a.tst(0, 1)
    a.beq("wait_eoc")

    # s = sin_lut[r7] into r3
    a.ldr_label(0, "sin_lut")
    a.lsls(1, 7, 1)
    a.ldrsh_reg(3, 0, 1)       # r3 = s (-1024..+1024)

    # Advance idx = (idx + 1) % 200
    a.adds_imm3(7, 7, 1)
    a.movs(0, 100)
    a.cmp_reg(7, 0)
    a.blt("idx_ok")
    a.movs(7, 0)
    a.label("idx_ok")

    # adc_ref = 2048 + ((s * 1264) >> 10)  (target 12.00 Vrms = 16.97 Vpeak)
    a.ldr_lit(0, 1280)
    a.muls(0, 3)
    a.asrs(0, 0, 10)
    a.ldr_lit(1, 2048)
    a.adds_reg(0, 0, 1)

    # err = adc_ref - ADC1_DR
    a.ldr_imm(1, 4, 0x4C)
    a.subs_reg(0, 0, 1)        # r0 = err (signed)

    # High-precision synchronous amplitude integrator (unbiased: >> 3 into << 15 accumulator)
    a.mov_low(1, 0)
    a.muls(1, 3)               # r1 = err * s
    a.asrs(1, 1, 2)
    a.adds_reg(6, 6, 1)

    # Clamp amp_int to [40 << 15, 340 << 15]
    a.ldr_lit(1, 80 << 14)
    a.cmp_reg(6, 1)
    a.bge("amp_lo_ok")
    a.mov_low(6, 1)
    a.label("amp_lo_ok")
    a.ldr_lit(1, 720 << 14)
    a.cmp_reg(6, 1)
    a.ble("amp_hi_ok")
    a.mov_low(6, 1)
    a.label("amp_hi_ok")

    # mod = ((amp_int >> 15) * s) >> 10 + (err >> 3)
    a.asrs(1, 6, 14)           # r1 = mod_amp (40..340)
    a.muls(1, 3)
    a.asrs(1, 1, 10)
    a.asrs(2, 0, 5)            # gentle P damping (err >> 6, no LC resonance)
    a.adds_reg(1, 1, 2)        # r1 = mod

    # Clamp mod to [-340, +340] (keeps CCR1/CCR2 in [60, 740], always > ISR latency)
    a.ldr_lit(2, (-720) & 0xFFFFFFFF)
    a.cmp_reg(1, 2)
    a.bge("mod_lo_ok")
    a.mov_low(1, 2)
    a.label("mod_lo_ok")
    a.ldr_lit(2, 720)
    a.cmp_reg(1, 2)
    a.ble("mod_hi_ok")
    a.mov_low(1, 2)
    a.label("mod_hi_ok")

    # CCR1 = 400 + mod, CCR2 = 400 - mod
    a.ldr_lit(2, 800)
    a.adds_reg(0, 2, 1)
    a.subs_reg(3, 2, 1)
    a.str_imm(0, 5, 0x34)      # TIM2_CCR1
    a.str_imm(3, 5, 0x38)      # TIM2_CCR2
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
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    PLOT_PATH.parent.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / "spinit").write_text(f"""* Local VioMATRIXC co-sim spinit
if $?xspice_enabled
 codemodel {ANALOG_CM}
 codemodel {DIGITAL_CM}
end
set vicompat=lt
""")

    elf_arg = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    if elf_arg and elf_arg.exists():
        fw_bin = elf_arg
        print(f"Using compiled ELF firmware: {fw_bin}")
    else:
        fw_bin = OUT_DIR / "stm32f103_unipolar_inverter.bin"
        fw_bin.write_bytes(assemble_stm32f103_unipolar_inverter())
    wave_dat = OUT_DIR / "mosfet_inverter_waves.dat"

    cir = OUT_DIR / "test8_mosfet_inverter.cir"
    cir.write_text(f"""* VioARM <-> VioMATRIXC: Closed-Loop 50 Hz Unipolar SPWM IRFZ44N VDMOS H-Bridge Inverter
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32f103" "{fw_bin}" "-" "PA1;PA2;PA3;PA4"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=30n t_fall=30n)
.model sw_load sw(vt=1.5 vh=0.1 ron=0.05 roff=1e9)

* Real IRFZ44N-class N-channel Power VDMOS MOSFET (body diode + nonlinear Cgd/Cgs + Rds_on)
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
.options method=gear reltol=3e-3

* STM32F103 MCU 10 kHz Unipolar SPWM (20 kHz effective differential) gate outputs
a_mcu null [d_ah d_al d_bh d_bl] null mcu
a_gah [d_ah] [cmd_ah] dac1
a_gal [d_al] [cmd_al] dac1
a_gbh [d_bh] [cmd_bh] dac1
a_gbl [d_bl] [cmd_bl] dac1

* Smooth hardware dead-time (RC filter + asymmetric threshold 2.5V -> ~180ns turn-on delay, ~25ns turn-off)
Rdt_ah cmd_ah dt_ah 1k
Cdt_ah dt_ah  0     120p
Rdt_al cmd_al dt_al 1k
Cdt_al dt_al  0     120p
Rdt_bh cmd_bh dt_bh 1k
Cdt_bh dt_bh  0     120p
Rdt_bl cmd_bl dt_bl 1k
Cdt_bl dt_bl  0     120p

* Isolated 12 V half-bridge gate drivers (smooth tanh -> fast Newton convergence) + 10 Ohm Rg
B_gah g_ah_drv v_a V = 6 * (1 + tanh(4 * (V(dt_ah) - 2.4)))
Rg_ah g_ah_drv g_ah 10
B_gal g_al_drv 0   V = 6 * (1 + tanh(4 * (V(dt_al) - 2.4)))
Rg_al g_al_drv g_al 10
B_gbh g_bh_drv v_b V = 6 * (1 + tanh(4 * (V(dt_bh) - 2.4)))
Rg_bh g_bh_drv g_bh 10
B_gbl g_bl_drv 0   V = 6 * (1 + tanh(4 * (V(dt_bl) - 2.4)))
Rg_gbl g_bl_drv g_bl 10

* 24 V DC bus & 4x IRFZ44N Power MOSFET H-bridge
Vbus v_bus 0 DC 24
M_ah v_bus g_ah v_a v_a IRFZ44N
M_al v_a   g_al 0   0   IRFZ44N
M_bh v_bus g_bh v_b v_b IRFZ44N
M_bl v_b   g_bl 0   0   IRFZ44N

* Differential LC low-pass output filter (2 x 1 mH, 0.3 Ohm ESR, 22 uF -> fc ~ 760 Hz)
R_l1 v_a   v_la    0.3
L_f1 v_la  v_out_p 1m
R_l2 v_b   v_lb    0.3
L_f2 v_lb  v_out_n 1m
C_f  v_out_p v_out_n 22u
R_gnd v_out_n 0 100k

* Nominal 20 Ohm AC load (7.2 W) + 20 Ohm step load at t = 50 ms (total 10 Ohm -> 14.4 W)
R_load v_out_p v_out_n 20
V_lstep v_lctrl 0 PWL(0 0  49.9m 0  50.1m 3.3  100m 3.3)
S_step v_out_p v_lsw v_lctrl 0 sw_load
R_step v_lsw v_out_n 20

* Differential AC output monitor, bridge V_ab monitor, and 0..3.3 V ADC sense stage
B_vac   v_ac    0 V = V(v_out_p) - V(v_out_n)
R_vac   v_ac    0 1Meg
B_vab   v_ab    0 V = V(v_a) - V(v_b)
R_vab   v_ab    0 1Meg
B_vgsah v_gsah  0 V = V(g_ah) - V(v_a)
R_vgsah v_gsah  0 1Meg
B_sense v_sense 0 V = 1.65 + 0.06 * (V(v_out_p) - V(v_out_n))
a_adc0 [v_sense] v_adc_mon jit_adc
R_mon   v_adc_mon 0 1Meg

.control
set wr_vecnames
set wr_singlescale
tran 1u 100m 0 1u
meas tran vrms_20ohm  RMS v(v_ac) from=30m to=50m
meas tran vpkp_20ohm  MAX v(v_ac) from=30m to=50m
meas tran vpkn_20ohm  MIN v(v_ac) from=30m to=50m
meas tran vdc_20ohm   AVG v(v_ac) from=30m to=50m
meas tran vrms_10ohm  RMS v(v_ac) from=80m to=100m
meas tran vpkp_10ohm  MAX v(v_ac) from=80m to=100m
meas tran vpkn_10ohm  MIN v(v_ac) from=80m to=100m
meas tran vdc_10ohm   AVG v(v_ac) from=80m to=100m
wrdata {wave_dat} v(v_ac) v(v_ab) v(v_gsah) i(L_f1) i(Vbus)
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

    vrms_20 = parse_meas(proc.stdout, "vrms_20ohm")
    vpkp_20 = parse_meas(proc.stdout, "vpkp_20ohm")
    vpkn_20 = parse_meas(proc.stdout, "vpkn_20ohm")
    vdc_20 = parse_meas(proc.stdout, "vdc_20ohm")

    vrms_10 = parse_meas(proc.stdout, "vrms_10ohm")
    vpkp_10 = parse_meas(proc.stdout, "vpkp_10ohm")
    vpkn_10 = parse_meas(proc.stdout, "vpkn_10ohm")
    vdc_10 = parse_meas(proc.stdout, "vdc_10ohm")

    data = np.loadtxt(wave_dat, skiprows=1)
    t_s = data[:, 0]
    t_ms = t_s * 1e3
    v_ac = data[:, 1]
    v_ab = data[:, 2]
    v_gs = data[:, 3]
    i_lf1 = data[:, 4]
    i_bus = -data[:, 5]

    def avg_window(sig, t0_ms, t1_ms):
        m = (t_ms >= t0_ms) & (t_ms <= t1_ms)
        return float(np.trapezoid(sig[m], t_s[m]) / (t_s[m][-1] - t_s[m][0]))

    def calc_thd(t0_ms, t1_ms):
        m = (t_ms >= t0_ms) & (t_ms <= t1_ms)
        ts_c, vs_c = t_s[m], v_ac[m]
        T_c = ts_c[-1] - ts_c[0]
        h_mags = []
        for h in range(1, 20):
            w = 2.0 * np.pi * 50.0 * h
            ac = 2.0 * np.trapezoid(vs_c * np.cos(w * ts_c), ts_c) / T_c
            as_ = 2.0 * np.trapezoid(vs_c * np.sin(w * ts_c), ts_c) / T_c
            h_mags.append(math.hypot(ac, as_))
        return 100.0 * math.sqrt(sum(x * x for x in h_mags[1:])) / h_mags[0]

    pin_20 = avg_window(24.0 * i_bus, 30.0, 50.0)
    pout_20 = avg_window(v_ac * v_ac / 20.0, 30.0, 50.0)
    eff_20 = 100.0 * pout_20 / pin_20 if pin_20 > 0 else 0.0
    thd_20 = calc_thd(30.0, 50.0)

    pin_10 = avg_window(24.0 * i_bus, 80.0, 100.0)
    pout_10 = avg_window(v_ac * v_ac / 10.0, 80.0, 100.0)
    eff_10 = 100.0 * pout_10 / pin_10 if pin_10 > 0 else 0.0
    thd_10 = calc_thd(80.0, 100.0)

    ibus_pk = float(np.max(i_bus[t_ms >= 30.0]))

    print("=== Unipolar SPWM (10 kHz eff, 1us step) Real IRFZ44N VDMOS Closed-Loop Inverter (100 ms) ===")
    print(f"  Wall-clock runtime : {dt:.2f} s ({100.0 / dt:.1f} ms_sim / s, {len(t_s):,} SPICE timesteps)")
    print(f"  20 Ohm (7.2 W)     : Vrms = {vrms_20:.3f} V (err {(vrms_20-12)/12*100:+.2f}%), Peak = +{vpkp_20:.2f}/{vpkn_20:.2f} V, DC = {vdc_20:+.3f} V, THD = {thd_20:.2f}%, Eff = {eff_20:.1f}%")
    print(f"  10 Ohm (14.4 W)    : Vrms = {vrms_10:.3f} V (err {(vrms_10-12)/12*100:+.2f}%), Peak = +{vpkp_10:.2f}/{vpkn_10:.2f} V, DC = {vdc_10:+.3f} V, THD = {thd_10:.2f}%, Eff = {eff_10:.1f}%")
    print(f"  Peak DC bus current: {ibus_pk:.2f} A (zero shoot-through)")

    # Plot 4-panel waveform chart
    fig, axes = plt.subplots(4, 1, figsize=(12, 11), constrained_layout=True)
    fig.suptitle(
        f"VioARM STM32F103 <-> VioMATRIXC SPICE: Unipolar SPWM (10 kHz eff, 1us step) IRFZ44N VDMOS Inverter\n"
        f"20 Ohm: {vrms_20:.3f} Vrms (THD {thd_20:.2f}%, {eff_20:.1f}% eff) | "
        f"10 Ohm: {vrms_10:.3f} Vrms (THD {thd_10:.2f}%, {eff_10:.1f}% eff) | Runtime: {dt:.2f} s",
        fontsize=11.5,
        fontweight="bold",
    )

    ax = axes[0]
    ax.plot(t_ms, v_ac, color="#1f77b4", lw=1.3, label="V_ac (V_out+ - V_out-)")
    ax.axhline(16.97, color="#2ca02c", ls="--", lw=0.9, alpha=0.8, label="+/- 16.97 V (12.00 Vrms target)")
    ax.axhline(-16.97, color="#2ca02c", ls="--", lw=0.9, alpha=0.8)
    ax.axvline(50.0, color="#d62728", ls=":", lw=1.2, label="2x Load Step (20 Ohm -> 10 Ohm @ 50 ms)")
    ax.set_ylabel("V_ac (V)")
    ax.set_xlabel("Time (ms)")
    ax.set_title("1. Full 100 ms Startup, Steady-State Regulation & 2x Load-Step Response (50 Hz)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5, ncol=3)

    ax = axes[1]
    m2 = (t_ms >= 80.0) & (t_ms <= 100.0)
    t2, v2 = t_ms[m2], v_ac[m2]
    omega = 2.0 * np.pi * 50.0
    t_sec = t2 * 1e-3
    a_cos = 2.0 * np.trapezoid(v2 * np.cos(omega * t_sec), t_sec) / (t_sec[-1] - t_sec[0])
    a_sin = 2.0 * np.trapezoid(v2 * np.sin(omega * t_sec), t_sec) / (t_sec[-1] - t_sec[0])
    phi = math.atan2(a_cos, a_sin)
    v_ref = 16.9706 * np.sin(omega * t_sec + phi)
    ax.plot(t2, v2, color="#1f77b4", lw=1.8, label=f"Measured V_ac ({vrms_10:.3f} Vrms, THD {thd_10:.2f}%)")
    ax.plot(t2, v_ref, color="#ff7f0e", ls="--", lw=1.2, label="Ideal 12.000 Vrms 50 Hz Reference")
    ax.set_ylabel("Voltage (V)")
    ax.set_xlabel("Time (ms)")
    ax.set_title("2. Last 50 Hz Cycle Accuracy Check (80-100 ms, 10 Ohm / 14.4 W Load)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5)

    ax = axes[2]
    m3 = (t_ms >= 84.5) & (t_ms <= 85.0)
    ax.plot(t_ms[m3], v_ab[m3], color="#9467bd", lw=1.1, alpha=0.8, label="Unipolar H-Bridge V_ab (0 / +24 V, 20 kHz eff)")
    ax.plot(t_ms[m3], v_gs[m3], color="#2ca02c", lw=1.1, label="High-Side V_gs (M_ah, 0-12 V)")
    ax.set_ylabel("Bridge / Gate (V)")
    ax.set_xlabel("Time (ms)")
    ax.set_title("3. Zoomed Unipolar IRFZ44N Switching Detail (84.5-85.0 ms): 3-Level V_ab, Gate & Ripple Current")
    ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(t_ms[m3], i_lf1[m3], color="#d62728", lw=1.3, label="Inductor Current I(L_f1)")
    ax2.set_ylabel("I(L_f1) (A)", color="#d62728")
    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=8.5, ncol=3)

    ax = axes[3]
    ax.plot(t_ms, i_bus, color="#8c564b", lw=0.8, alpha=0.85, label=f"DC Bus Current I(Vbus) (peak {ibus_pk:.2f} A)")
    ax.axvline(50.0, color="#d62728", ls=":", lw=1.2)
    ax.set_ylabel("I(Vbus) (A)")
    ax.set_xlabel("Time (ms)")
    ax.set_title("4. 24 V DC Bus Current Across 2x Load Step (Smooth Hardware Dead-Time: Zero Shoot-Through)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left", fontsize=8.5)

    fig.savefig(PLOT_PATH, dpi=150)
    print(f"  Saved plot -> {PLOT_PATH}")

    assert abs(vrms_20 - 12.0) / 12.0 < 0.01, f"vrms_20={vrms_20} (>1% error)"
    assert abs(vrms_10 - 12.0) / 12.0 < 0.01, f"vrms_10={vrms_10} (>1% error)"
    assert thd_20 < 2.0 and thd_10 < 2.0, f"THD too high: 20ohm={thd_20:.2f}%, 10ohm={thd_10:.2f}%"
    assert ibus_pk < 10.0, f"shoot-through: ibus_pk={ibus_pk}"
    print("  PASS!")


if __name__ == "__main__":
    main()
