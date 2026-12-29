#!/usr/bin/env python3
"""Project 4: 3-Phase 6-Switch IRFZ44N VDMOS Inverter (120-deg Balanced Output)
+ 16-bit ADC1 Bus Sensing on STM32H743 (Cortex-M7) in VioARM <-> VioMATRIXC SPICE.

Features:
  - MCU: STM32H743 (Cortex-M7, 64 MHz default HSI)
    - GPIOA @ 0x5802_0000 (MODER@0x00, BSRR@0x18)
      PA0..PA5 -> 6 inverter gates (AH, AL, BH, BL, CH, CL)
      PA6      -> 16-bit ADC1 DC-bus OK status flag (3.3 V when 44000 <= DR <= 51000)
    - TIM2 @ 0x4000_0000 (IRQ 28, PSC=63, ARR=1666 -> 600 Hz step = 100 Hz 3-phase)
    - ADC1 @ 0x4002_2000 (16-bit ADC v3: ISR@0x00 EOC=bit2, CR@0x08, SQR1@0x30, DR@0x40)
  - Power stage: 24 V DC bus -> 6x IRFZ44N VDMOS MOSFETs (3 half-bridges)
    with RC + smooth tanh 12 V dead-time gate drivers (zero shoot-through)
  - Filter & load: balanced 3-phase Y-connected LC/RL filter & load
    (L = 2 mH, R_esr = 0.2 Ohm, C = 10 uF, R_load = 20 Ohm per phase to neutral)
  - Bus sensing: 24 V divided 10:1 (90k / 10k -> 2.40 V -> ~47,662 in 16-bit ADC1)
    fed into viospice_jit(jit_id="vioarm_adc0")
"""

import math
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
OUT_DIR = Path("/tmp/vioarm_cosim_proj4")


class Thumb1Asm:
    """Minimal ARMv6-M (Thumb-1) assembler compatible with Cortex-M7."""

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

    def lsls(self, rd: int, rm: int, imm5: int):
        self.emit(0x0000 | ((imm5 & 0x1F) << 6) | ((rm & 7) << 3) | (rd & 7))

    def str_imm(self, rt: int, rn: int, off: int):
        assert off % 4 == 0 and 0 <= off <= 124
        self.emit(0x6000 | (((off >> 2) & 0x1F) << 6) | ((rn & 7) << 3) | (rt & 7))

    def ldr_imm(self, rt: int, rn: int, off: int):
        assert off % 4 == 0 and 0 <= off <= 124
        self.emit(0x6800 | (((off >> 2) & 0x1F) << 6) | ((rn & 7) << 3) | (rt & 7))

    def ldr_reg(self, rt: int, rn: int, rm: int):
        self.emit(0x5800 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rt & 7))

    def tst(self, rn: int, rm: int):
        self.emit(0x4200 | ((rm & 7) << 3) | (rn & 7))

    def cmp_imm(self, rn: int, imm8: int):
        self.emit(0x2800 | ((rn & 7) << 8) | (imm8 & 0xFF))

    def cmp_reg(self, rn: int, rm: int):
        self.emit(0x4280 | ((rm & 7) << 3) | (rn & 7))

    def bcc(self, cond: int, target: str):
        self.fixups.append((len(self.hws), f"bcc:{cond}", target))
        self.emit(0xD000 | ((cond & 0xF) << 8))

    def beq(self, target: str): self.bcc(0x0, target)
    def blo(self, target: str): self.bcc(0x3, target)
    def bhi(self, target: str): self.bcc(0x8, target)
    def blt(self, target: str): self.bcc(0xB, target)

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


def make_bsrr_word(a: int, b: int, c: int) -> int:
    """Atomic GPIOA_BSRR word for PA0..PA5 = (AH, AL, BH, BL, CH, CL).
    Leaves PA6 untouched so ADC1 bus-OK status flag is independent.
    """
    set_bits = (
        ((1 << 0) if a else (1 << 1))
        | ((1 << 2) if b else (1 << 3))
        | ((1 << 4) if c else (1 << 5))
    )
    rst_bits = (
        ((1 << 1) if a else (1 << 0))
        | ((1 << 3) if b else (1 << 2))
        | ((1 << 5) if c else (1 << 4))
    ) << 16
    return set_bits | rst_bits


def assemble_stm32h743_3phase() -> bytes:
    """Build STM32H743 3-phase 180-deg (6-step) inverter + 16-bit ADC1 bus-sense firmware."""
    code_base = 0x100
    a = Thumb1Asm(code_base)

    # 6-step balanced 3-phase sequence (120-deg phase shift between A, B, C)
    states = [
        (1, 0, 0),  # 0..60 deg
        (1, 1, 0),  # 60..120 deg
        (0, 1, 0),  # 120..180 deg
        (0, 1, 1),  # 180..240 deg
        (0, 0, 1),  # 240..300 deg
        (1, 0, 1),  # 300..360 deg
    ]
    tbl = b"".join(struct.pack("<I", make_bsrr_word(*s)) for s in states)
    a.add_blob("bsrr_tbl", tbl)

    a.label("default_handler")
    a.b("default_handler")

    # TIM2_IRQHandler (IRQ 28): advance 3-phase commutation state at 600 Hz (100 Hz fundamental)
    a.label("tim2_irq")
    a.ldr_lit(0, 0x4000_0000)      # r0 = TIM2
    a.movs(1, 0)
    a.str_imm(1, 0, 0x10)          # TIM2_SR = 0 (clear UIF)

    a.ldr_lit(0, 0x2000_0000)      # r0 = &state (DTCM)
    a.ldr_imm(1, 0, 0)             # r1 = state (0..5)
    a.ldr_label(2, "bsrr_tbl")
    a.lsls(3, 1, 2)                # r3 = state * 4
    a.ldr_reg(2, 2, 3)             # r2 = bsrr_tbl[state]
    a.ldr_lit(3, 0x5802_0018)      # r3 = GPIOA_BSRR
    a.str_imm(2, 3, 0)             # update PA0..PA5 atomically

    a.adds_imm3(1, 1, 1)           # state++
    a.cmp_imm(1, 6)
    a.blt("state_ok")
    a.movs(1, 0)
    a.label("state_ok")
    a.str_imm(1, 0, 0)             # store updated state
    a.bx_lr()

    # Reset_Handler
    a.label("reset")
    # 1. Configure GPIOA PA0..PA6 as push-pull outputs (MODER = 0b01_01_01_01_01_01_01 = 0x1555)
    a.ldr_lit(0, 0x5802_0000)      # GPIOA
    a.ldr_lit(1, 0x0000_1555)
    a.str_imm(1, 0, 0x00)          # GPIOA_MODER

    # Initial safe commutation state 0 on PA0..PA5 (PA6 = 0 until ADC verified)
    a.ldr_lit(1, make_bsrr_word(*states[0]) | (1 << 22))
    a.str_imm(1, 0, 0x18)          # GPIOA_BSRR

    # Initialize state variable in DTCM = 1 (next IRQ advances to state 1)
    a.ldr_lit(0, 0x2000_0000)
    a.movs(1, 1)
    a.str_imm(1, 0, 0)

    # 2. Configure ADC1 (16-bit ADC v3 @ 0x4002_2000)
    a.ldr_lit(4, 0x4002_2000)      # r4 = ADC1
    a.ldr_lit(1, 0x1000_0000)      # ADVREGEN = bit 28
    a.str_imm(1, 4, 0x08)          # ADC1_CR
    a.ldr_lit(1, 0x1000_0001)      # ADVREGEN | ADEN (bit 0)
    a.str_imm(1, 4, 0x08)          # ADC1_CR
    a.movs(1, 0)
    a.str_imm(1, 4, 0x30)          # ADC1_SQR1 = 0 (1 conversion, ch 0)

    # 3. Configure TIM2 @ 0x4000_0000: 64 MHz / (63+1) = 1 MHz; ARR = 1666 -> 1667 us step (600 Hz -> 100 Hz)
    a.ldr_lit(5, 0x4000_0000)      # r5 = TIM2
    a.movs(1, 63)
    a.str_imm(1, 5, 0x28)          # TIM2_PSC = 63
    a.ldr_lit(1, 1666)
    a.str_imm(1, 5, 0x2C)          # TIM2_ARR = 1666
    a.movs(1, 1)
    a.str_imm(1, 5, 0x14)          # TIM2_EGR = UG
    a.movs(1, 0)
    a.str_imm(1, 5, 0x10)          # TIM2_SR = 0
    a.movs(1, 1)
    a.str_imm(1, 5, 0x0C)          # TIM2_DIER = UIE

    # Enable TIM2 IRQ (IRQ 28) in NVIC_ISER0
    a.ldr_lit(0, 0xE000_E100)
    a.ldr_lit(1, 1 << 28)
    a.str_imm(1, 0, 0)

    # Start TIM2 counter
    a.movs(1, 1)
    a.str_imm(1, 5, 0x00)          # TIM2_CR1 = CEN

    # 4. Continuous 16-bit ADC1 bus voltage check (expect 2.40 V -> ~47,662 in [44000, 51000])
    a.ldr_lit(5, 0x1000_0005)      # r5 = ADVREGEN | ADSTART (bit 2) | ADEN (bit 0)
    a.ldr_lit(6, 0x5802_0018)      # r6 = GPIOA_BSRR
    a.label("adc_loop")
    a.str_imm(5, 4, 0x08)          # start conversion
    a.label("wait_eoc")
    a.ldr_imm(0, 4, 0x00)          # ADC1_ISR
    a.movs(1, 4)                   # EOC = bit 2
    a.tst(0, 1)
    a.beq("wait_eoc")
    a.ldr_imm(0, 4, 0x40)          # r0 = ADC1_DR (16-bit)

    a.ldr_lit(1, 44000)
    a.cmp_reg(0, 1)
    a.blo("bus_fail")
    a.ldr_lit(1, 51000)
    a.cmp_reg(0, 1)
    a.bhi("bus_fail")

    # Bus OK -> assert PA6 = 1 (3.3 V)
    a.movs(1, 1 << 6)
    a.str_imm(1, 6, 0)
    a.b("adc_loop")

    # Bus FAIL -> clear PA6 = 0
    a.label("bus_fail")
    a.ldr_lit(1, 1 << 22)
    a.str_imm(1, 6, 0)
    a.b("adc_loop")

    code = a.finalize()
    vecs = [0] * (code_base // 4)
    vecs[0] = 0x2001_0000          # Initial SP (top of 64K within DTCM)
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


def fundamental_phase_deg(t_s: np.ndarray, sig: np.ndarray, freq_hz: float = 100.0) -> tuple[float, float]:
    """Return (magnitude_peak, phase_deg) of the fundamental frequency component."""
    w = 2.0 * np.pi * freq_hz
    T = t_s[-1] - t_s[0]
    a_cos = 2.0 * np.trapezoid(sig * np.cos(w * t_s), t_s) / T
    a_sin = 2.0 * np.trapezoid(sig * np.sin(w * t_s), t_s) / T
    mag = math.hypot(a_cos, a_sin)
    # sig ~= mag * sin(w*t + phi)
    phi_deg = math.degrees(math.atan2(a_cos, a_sin))
    return mag, phi_deg


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / "spinit").write_text(f"""* Local VioMATRIXC co-sim spinit (Project 4)
if $?xspice_enabled
 codemodel {ANALOG_CM}
 codemodel {DIGITAL_CM}
end
set vicompat=lt
""")

    fw_bin = OUT_DIR / "stm32h743_3phase.bin"
    fw_bin.write_bytes(assemble_stm32h743_3phase())
    wave_dat = OUT_DIR / "proj4_3phase_waves.dat"
    cir = OUT_DIR / "proj4_stm32h7_3phase.cir"

    cir.write_text(f"""* VioARM <-> VioMATRIXC Project 4: 3-Phase 6-Switch IRFZ44N VDMOS Inverter + 16-bit ADC1 Bus Sensing
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32h743" "{fw_bin}" "-" "PA0;PA1;PA2;PA3;PA4;PA5;PA6"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=30n t_fall=30n)

* Real IRFZ44N-class N-channel Power VDMOS MOSFET (body diode + nonlinear Cgd/Cgs + Rds_on)
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
.options method=gear reltol=3e-3

* STM32H743 MCU: PA0..PA5 = 6 inverter gates (AH, AL, BH, BL, CH, CL), PA6 = ADC bus-OK flag
a_mcu null [d_ah d_al d_bh d_bl d_ch d_cl d_ok] null mcu
a_gah [d_ah] [cmd_ah] dac1
a_gal [d_al] [cmd_al] dac1
a_gbh [d_bh] [cmd_bh] dac1
a_gbl [d_bl] [cmd_bl] dac1
a_gch [d_ch] [cmd_ch] dac1
a_gcl [d_cl] [cmd_cl] dac1
a_gok [d_ok] [v_pa6]  dac1
R_pa6 v_pa6 0 10k

* Hardware dead-time RC networks (1k * 120p -> smooth turn-on delay, zero shoot-through)
Rdt_ah cmd_ah dt_ah 1k
Cdt_ah dt_ah  0     120p
Rdt_al cmd_al dt_al 1k
Cdt_al dt_al  0     120p
Rdt_bh cmd_bh dt_bh 1k
Cdt_bh dt_bh  0     120p
Rdt_bl cmd_bl dt_bl 1k
Cdt_bl dt_bl  0     120p
Rdt_ch cmd_ch dt_ch 1k
Cdt_ch dt_ch  0     120p
Rdt_cl cmd_cl dt_cl 1k
Cdt_cl dt_cl  0     120p

* Isolated 12 V half-bridge gate drivers (smooth tanh -> fast Newton convergence) + 10 Ohm Rg
B_gah g_ah_drv v_a V = 6 * (1 + tanh(4 * (V(dt_ah) - 2.4)))
Rg_ah g_ah_drv g_ah 10
B_gal g_al_drv 0   V = 6 * (1 + tanh(4 * (V(dt_al) - 2.4)))
Rg_al g_al_drv g_al 10

B_gbh g_bh_drv v_b V = 6 * (1 + tanh(4 * (V(dt_bh) - 2.4)))
Rg_bh g_bh_drv g_bh 10
B_gbl g_bl_drv 0   V = 6 * (1 + tanh(4 * (V(dt_bl) - 2.4)))
Rg_bl g_bl_drv g_bl 10

B_gch g_ch_drv v_c V = 6 * (1 + tanh(4 * (V(dt_ch) - 2.4)))
Rg_ch g_ch_drv g_ch 10
B_gcl g_cl_drv 0   V = 6 * (1 + tanh(4 * (V(dt_cl) - 2.4)))
Rg_cl g_cl_drv g_cl 10

* 24 V DC bus & 6x IRFZ44N Power MOSFET 3-phase inverter bridge
Vbus v_bus 0 DC 24
M_ah v_bus g_ah v_a v_a IRFZ44N
M_al v_a   g_al 0   0   IRFZ44N
M_bh v_bus g_bh v_b v_b IRFZ44N
M_bl v_b   g_bl 0   0   IRFZ44N
M_ch v_bus g_ch v_c v_c IRFZ44N
M_cl v_c   g_cl 0   0   IRFZ44N

* 10:1 resistive divider (24 V -> 2.40 V -> ~47,662 in 16-bit ADC1)
R_div1 v_bus   v_sense 90k
R_div2 v_sense 0       10k
a_adc0 [v_sense] v_adc_mon jit_adc
R_mon  v_adc_mon 0 1Meg

* Balanced 3-phase Y-connected LC filter & RL load (L=2mH, R_esr=0.2, C=10uF, R_load=20 Ohm)
R_esr_a v_a  v_la 0.2
L_fa    v_la v_fa 2m
C_fa    v_fa v_n  10u
R_la    v_fa v_n  20

R_esr_b v_b  v_lb 0.2
L_fb    v_lb v_fb 2m
C_fb    v_fb v_n  10u
R_lb    v_fb v_n  20

R_esr_c v_c  v_lc 0.2
L_fc    v_lc v_fc 2m
C_fc    v_fc v_n  10u
R_lc    v_fc v_n  20

R_nref  v_n  0    100k

* Line-to-line filtered output voltage monitors
B_vab v_ab 0 V = V(v_fa) - V(v_fb)
R_vab v_ab 0 1Meg
B_vbc v_bc 0 V = V(v_fb) - V(v_fc)
R_vbc v_bc 0 1Meg
B_vca v_ca 0 V = V(v_fc) - V(v_fa)
R_vca v_ca 0 1Meg

.control
set wr_vecnames
set wr_singlescale
tran 5u 30m 0 5u
meas tran vab_rms RMS v(v_ab) from=20m to=30m
meas tran vbc_rms RMS v(v_bc) from=20m to=30m
meas tran vca_rms RMS v(v_ca) from=20m to=30m
meas tran pa6_val FIND v(v_pa6) AT=25m
wrdata {wave_dat} v(v_ab) v(v_bc) v(v_ca) v(v_pa6) i(Vbus)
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

    vab_rms = parse_meas(proc.stdout, "vab_rms")
    vbc_rms = parse_meas(proc.stdout, "vbc_rms")
    vca_rms = parse_meas(proc.stdout, "vca_rms")
    pa6_v = parse_meas(proc.stdout, "pa6_val")

    data = np.loadtxt(wave_dat, skiprows=1)
    t_s = data[:, 0]
    v_ab = data[:, 1]
    v_bc = data[:, 2]
    v_ca = data[:, 3]
    i_bus = -data[:, 5]

    m = (t_s >= 0.020) & (t_s <= 0.030)
    mag_ab, phi_ab = fundamental_phase_deg(t_s[m], v_ab[m], 100.0)
    mag_bc, phi_bc = fundamental_phase_deg(t_s[m], v_bc[m], 100.0)
    mag_ca, phi_ca = fundamental_phase_deg(t_s[m], v_ca[m], 100.0)

    # Wrap phase lag (ab - bc) and (bc - ca) into [0, 360)
    dphi_ab_bc = (phi_ab - phi_bc) % 360.0
    dphi_bc_ca = (phi_bc - phi_ca) % 360.0

    vrms_avg = (vab_rms + vbc_rms + vca_rms) / 3.0
    vrms_spread_pct = 100.0 * (max(vab_rms, vbc_rms, vca_rms) - min(vab_rms, vbc_rms, vca_rms)) / vrms_avg
    ibus_pk = float(np.max(i_bus[t_s >= 0.001]))

    print("=== Project 4: STM32H743 3-Phase IRFZ44N VDMOS Inverter + 16-bit ADC1 Bus Sensing ===")
    print(f"  Wall-clock runtime : {dt:.2f} s ({30.0 / dt:.1f} ms_sim/s, {len(t_s):,} SPICE points)")
    print(f"  V_ab RMS (20-30ms) : {vab_rms:.3f} V (fund pk {mag_ab:.2f} V, phase {phi_ab:+.2f} deg)")
    print(f"  V_bc RMS (20-30ms) : {vbc_rms:.3f} V (fund pk {mag_bc:.2f} V, phase {phi_bc:+.2f} deg)")
    print(f"  V_ca RMS (20-30ms) : {vca_rms:.3f} V (fund pk {mag_ca:.2f} V, phase {phi_ca:+.2f} deg)")
    print(f"  RMS imbalance      : {vrms_spread_pct:.2f}% (limit < 5.0%)")
    print(f"  Phase shift ab->bc : {dphi_ab_bc:.2f} deg (bc->ca: {dphi_bc_ca:.2f} deg, target 120 deg)")
    print(f"  PA6 bus-OK @ 25ms  : {pa6_v:.3f} V (target 3.3 V)")
    print(f"  Peak I(Vbus)       : {ibus_pk:.3f} A (t >= 1 ms, zero shoot-through)")

    assert vrms_spread_pct < 5.0, f"Unbalanced Vrms: spread={vrms_spread_pct:.2f}%"
    assert abs(dphi_ab_bc - 120.0) < 5.0, f"Phase shift ab->bc={dphi_ab_bc:.2f} deg (expected ~120)"
    assert abs(dphi_bc_ca - 120.0) < 5.0, f"Phase shift bc->ca={dphi_bc_ca:.2f} deg (expected ~120)"
    assert pa6_v > 3.2, f"PA6 bus-OK not asserted: {pa6_v:.3f} V"
    assert ibus_pk < 10.0, f"Possible shoot-through: peak I(Vbus)={ibus_pk:.3f} A"
    print("  Result             : PASS")


if __name__ == "__main__":
    main()
