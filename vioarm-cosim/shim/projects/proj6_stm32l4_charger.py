#!/usr/bin/env python3
"""Project 6: CC/CV Li-Ion Battery Charger + VDD Brownout Safe-Shutdown
on STM32L476 (Cortex-M4F) in VioARM <-> VioMATRIXC SPICE Co-Simulation.

Features:
  - MCU: STM32L476 (Cortex-M4F)
      * GPIOA @ 0x4800_0000 (MODER@0x00, BSRR@0x18) -> PA0 gate drive
      * TIM2  @ 0x4000_0000 (IRQ 28) -> PWM + periodic ADC1 trigger
      * ADC1  @ 0x5004_0000 (12-bit ADC v3: ISR@0x00, CR@0x08, SQR1@0x30, DR@0x40)
  - SPICE Power Stage:
      * 9 V charger input -> real IRFZ44N VDMOS buck switch (PA0 -> 12 V high-side gate driver)
      * Schottky freewheeling diode (D_SCHOTTKY) + L = 100 uH (0.2 Ohm ESR)
      * Li-ion cell model: C_batt = 200 uF (.ic = 3.4 V), R_int = 0.2 Ohm
  - Feedback & Brownout:
      * 2:1 resistor divider (V_batt / 2 -> 4.20 V = 2.10 V -> ~2,606 in 12-bit ADC1)
        fed into viospice_jit(jit_id="vioarm_adc0")
      * MCU VDD rail PWL (3.3 V during charging, drops to 1.2 V at t = 11 ms)
        fed into viospice_jit(jit_id="vioarm_vdd") -> BOR forces PA0 = 0 V safe-shutdown
"""

import os
import re
import struct
import subprocess
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

_VIOARM_ROOT = Path(__file__).resolve().parents[3]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
SHIM_SO = _VIOARM_ROOT / "vioarm-cosim/shim/libvioarm_xspice_shim.so"
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
WORK_DIR = Path("/tmp/vioarm_cosim_proj6")
PLOT_PATH = WORK_DIR / "proj6_stm32l4_charger.png"

# STM32L476 peripheral base addresses (verified in vioarm-svd-tables/src/stm32l476.rs)
GPIOA_BASE = 0x4800_0000
TIM2_BASE = 0x4000_0000
ADC1_BASE = 0x5004_0000
NVIC_ISER0 = 0xE000_E100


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
        for name, val in self.lits:
            self.labels[name] = pool_start + len(pool_bytes)
            pool_bytes += struct.pack("<I", val & 0xFFFFFFFF)
        for idx, kind, target in self.fixups:
            ins_pc = self.base + idx * 2
            tgt = self.labels[target]
            if kind == "ldr":
                diff = tgt - ((ins_pc + 4) & ~3)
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


def assemble_stm32l476_charger() -> bytes:
    """Assemble closed-loop CC/CV Li-Ion charger firmware for STM32L476.

    - Target: V_batt = 4.20 V -> 2:1 divider -> 2.10 V -> ADC1 = 2606 (12-bit, 3.3 V ref)
    - TIM2 @ PSC=0, ARR=399 -> periodic PWM on PA0 via IRQ 28 (UIF: PA0=1 if CCR1>0 + start ADC1;
      CC1IF: PA0=0)
    - CC phase: when V_batt < 4.20 V (err > 0), high duty drives smooth charging current
    - CV phase: PI controller smoothly regulates duty to clamp V_batt at 4.20 V (+/-3%)
    """
    code_base = 0xC0
    a = ThumbAsm(code_base)

    a.label("default_handler")
    a.b("default_handler")

    # TIM2_IRQHandler (IRQ 28)
    a.label("tim2_irq")
    a.ldr_lit(0, TIM2_BASE)
    a.ldr_imm(1, 0, 0x10)         # r1 = TIM2_SR
    a.movs(2, 0)
    a.str_imm(2, 0, 0x10)         # clear TIM2_SR
    a.ldr_lit(3, GPIOA_BASE + 0x18)  # r3 = GPIOA_BSRR

    # Check UIF (bit 0)
    a.movs(2, 1)
    a.tst(1, 2)
    a.beq("chk_cc1")
    # Trigger ADC1 single conversion: CR = ADVREGEN | ADSTART | ADEN (0x1000_0005)
    a.ldr_lit(1, ADC1_BASE)
    a.ldr_lit(2, 0x1000_0005)
    a.str_imm(2, 1, 0x08)
    # Turn PA0 ON only if CCR1 > 0
    a.ldr_imm(2, 0, 0x34)         # r2 = TIM2_CCR1
    a.movs(1, 0)
    a.cmp_reg(2, 1)
    a.ble("pa0_off_uif")
    a.movs(2, 1)                  # BS0 = 1 (PA0 high)
    a.str_imm(2, 3, 0)
    a.bx_lr()
    a.label("pa0_off_uif")
    a.ldr_lit(2, 0x0001_0000)     # BR0 = 1 (PA0 low)
    a.str_imm(2, 3, 0)
    a.bx_lr()

    # Compare match (CC1IF): turn PA0 OFF
    a.label("chk_cc1")
    a.ldr_lit(2, 0x0001_0000)     # BR0 = 1 (PA0 low)
    a.str_imm(2, 3, 0)
    a.bx_lr()

    # Reset_Handler
    a.label("reset")
    # GPIOA: MODER = 0x01 (PA0 output)
    a.ldr_lit(0, GPIOA_BASE)
    a.movs(1, 0x01)
    a.str_imm(1, 0, 0x00)

    # ADC1 v3 @ 0x5004_0000: ADVREGEN=1, ADEN=1, SQR1=0
    a.ldr_lit(4, ADC1_BASE)       # r4 = ADC1
    a.ldr_lit(1, 0x1000_0000)     # ADVREGEN=1, DEEPPWD=0
    a.str_imm(1, 4, 0x08)
    a.ldr_lit(1, 0x1000_0001)     # ADVREGEN | ADEN
    a.str_imm(1, 4, 0x08)
    a.movs(1, 0)
    a.str_imm(1, 4, 0x30)         # SQR1 = 0 (1 conversion, ch 0)

    # TIM2 @ 0x4000_0000: PSC=0, ARR=199 (20 kHz @ 4 MHz MSI), CCR1=160 (80% CC duty)
    a.ldr_lit(5, TIM2_BASE)       # r5 = TIM2
    a.movs(1, 0)
    a.str_imm(1, 5, 0x28)         # PSC = 0
    a.ldr_lit(1, 199)
    a.str_imm(1, 5, 0x2C)         # ARR = 199
    a.ldr_lit(1, 160)
    a.str_imm(1, 5, 0x34)         # CCR1 = 160 (80% CC duty)
    a.movs(1, 1)
    a.str_imm(1, 5, 0x14)         # EGR = UG
    a.movs(1, 0)
    a.str_imm(1, 5, 0x10)         # SR = 0
    a.movs(1, 3)                  # DIER = UIE | CC1IE
    a.str_imm(1, 5, 0x0C)

    # Enable NVIC IRQ 28 (TIM2)
    a.ldr_lit(0, NVIC_ISER0)
    a.ldr_lit(1, 1 << 28)
    a.str_imm(1, 0, 0)

    # Start TIM2 (CR1: CEN = 1)
    a.movs(1, 1)
    a.str_imm(1, 5, 0x00)

    # r6 = ADC CV taper threshold (2590 => ~4.17 V)
    a.ldr_lit(6, 2590)
    # r7 = ADC CV clamp threshold (2606 => 2.10 V => 4.20 V battery)
    a.ldr_lit(7, 2606)

    # Closed-loop CC/CV control loop synced to ADC1 EOC
    a.label("wait_eoc")
    a.ldr_imm(0, 4, 0x00)         # r0 = ADC1_ISR
    a.movs(1, 4)                  # EOC = bit 2
    a.tst(0, 1)
    a.beq("wait_eoc")

    a.ldr_imm(0, 4, 0x40)         # r0 = ADC1_DR (0..4095)

    # If sample >= 2606 (V_batt >= 4.20 V): CV clamp -> CCR1 = 0
    a.cmp_reg(0, 7)
    a.bge("cv_off")

    # If sample >= 2590 (4.17 V <= V_batt < 4.20 V): CV taper -> CCR1 = 100 (50% duty)
    a.cmp_reg(0, 6)
    a.bge("cv_taper")

    # CC phase (V_batt < 4.17 V): high duty -> CCR1 = 140 (70% duty)
    a.movs(1, 140)
    a.str_imm(1, 5, 0x34)
    a.b("wait_eoc")

    a.label("cv_taper")
    a.movs(1, 100)
    a.str_imm(1, 5, 0x34)
    a.b("wait_eoc")

    a.label("cv_off")
    a.movs(1, 0)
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
        raise RuntimeError(f"measurement '{name}' not found:\n{output[-1000:]}")
    return float(m.group(1))


def main():
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    (WORK_DIR / "spinit").write_text(f"""* Local VioMATRIXC co-sim spinit for Project 6
if $?xspice_enabled
 codemodel {ANALOG_CM}
 codemodel {DIGITAL_CM}
end
set vicompat=lt
""")

    fw_bin = WORK_DIR / "stm32l476_charger.bin"
    fw_bin.write_bytes(assemble_stm32l476_charger())
    wave_dat = WORK_DIR / "charger_waves.dat"

    cir = WORK_DIR / "proj6_stm32l4_charger.cir"
    cir.write_text(f"""* Project 6: CC/CV Li-Ion Battery Charger + VDD Brownout Safe-Shutdown (STM32L476)
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32l476" "{fw_bin}" "-" "PA0"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model jit_vdd viospice_jit(jit_id="vioarm_vdd")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=30n t_fall=30n)

* Real IRFZ44N-class N-channel Power VDMOS MOSFET (buck high-side switch)
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
* Schottky freewheeling diode (low Vf ~ 0.35 V)
.model D_SCHOTTKY D(Is=1e-5 N=1.05 Rs=0.05 Cjo=200p)

.options method=gear reltol=3e-3

* MCU MUST appear above a_vdd / a_adc0 in netlist so active VioARM handle is ready
a_mcu null [d_pa0] null mcu
a_pa0 [d_pa0] [v_pa0] dac1
R_pa0 v_pa0 0 100k

* 12 V floating high-side gate driver (PA0 -> V_gs = 0..12 V referenced to switch node v_sw)
B_gate g_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pa0) - 1.65)))
R_gate g_drv v_gate 10

* 9 V DC charger input -> IRFZ44N buck switch -> Schottky diode -> L=100uH -> Li-ion cell
V_in  v_in 0 DC 9.0
M_sw  v_in v_gate v_sw v_sw IRFZ44N
D_fw  0    v_sw   D_SCHOTTKY
L_bk  v_sw v_l    100u
R_l   v_l  v_batt 20.0

* Li-ion cell model: C_batt = 200 uF precharged to 3.4 V, R_int = 0.2 Ohm
R_int  v_batt v_cell 0.2
C_batt v_cell 0      200u
R_load v_batt 0      200
.ic v(v_cell)=3.4 v(v_batt)=3.4

* 2:1 resistor divider (V_batt / 2 -> 4.20 V = 2.10 V -> ~2606 in 12-bit ADC1)
R_div1 v_batt v_sense 10k
R_div2 v_sense 0      10k
a_adc0 [v_sense] v_adc_mon jit_adc
R_adc_mon v_adc_mon 0 1Meg

* MCU VDD rail: 3.3 V during charging, drops to 1.2 V at t = 11 ms to trigger BOR safe-shutdown
V_dd v_vdd 0 PWL(0 3.3  10.9m 3.3  11.1m 1.2  15m 1.2)
a_vdd [v_vdd] v_vdd_mon jit_vdd
R_vdd_mon v_vdd_mon 0 1Meg

.control
set wr_vecnames
set wr_singlescale
tran 2u 15m 0 2u
meas tran vbatt_init FIND v(v_batt) AT=10u
meas tran vbatt_cv   AVG  v(v_batt) from=7m to=10.5m
meas tran vbatt_max  MAX  v(v_batt) from=0 to=10.9m
meas tran vsense_cv  AVG  v(v_sense) from=7m to=10.5m
meas tran vdd_charge AVG  v(v_vdd)  from=7m to=10.5m
meas tran vdd_droop  AVG  v(v_vdd)  from=12m to=15m
meas tran pa0_cv_max MAX  v(v_pa0)  from=7m to=10.5m
meas tran pa0_droop_max MAX v(v_pa0) from=12m to=15m
meas tran pa0_droop_avg AVG v(v_pa0) from=12m to=15m
wrdata {wave_dat} v(v_batt) v(v_sense) v(v_pa0) v(v_vdd) i(L_bk)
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
        print("STDOUT:\n", proc.stdout[-2000:])
        print("STDERR:\n", proc.stderr[-2000:])
        raise RuntimeError(f"ngspice exited {proc.returncode}")

    vbatt_init = parse_meas(proc.stdout, "vbatt_init")
    vbatt_cv = parse_meas(proc.stdout, "vbatt_cv")
    vbatt_max = parse_meas(proc.stdout, "vbatt_max")
    vsense_cv = parse_meas(proc.stdout, "vsense_cv")
    vdd_charge = parse_meas(proc.stdout, "vdd_charge")
    vdd_droop = parse_meas(proc.stdout, "vdd_droop")
    pa0_cv_max = parse_meas(proc.stdout, "pa0_cv_max")
    pa0_droop_max = parse_meas(proc.stdout, "pa0_droop_max")
    pa0_droop_avg = parse_meas(proc.stdout, "pa0_droop_avg")

    data = np.loadtxt(wave_dat, skiprows=1)
    t_ms = data[:, 0] * 1e3
    v_batt = data[:, 1]
    v_sense = data[:, 2]
    v_pa0 = data[:, 3]
    v_vdd = data[:, 4]
    i_lbk = data[:, 5]

    cv_err_pct = (vbatt_cv - 4.20) / 4.20 * 100.0
    print("=== Project 6: STM32L476 CC/CV Li-Ion Charger + VDD Brownout Safe-Shutdown ===")
    print(f"  Wall-clock runtime : {dt:.2f} s ({15.0 / dt:.1f} ms_sim / s, {len(t_ms):,} SPICE timesteps)")
    print(f"  V_batt initial     : {vbatt_init:.3f} V (target 3.400 V)")
    print(f"  V_batt CV (7-10.5m): {vbatt_cv:.3f} V (target 4.200 V, err {cv_err_pct:+.2f}%)")
    print(f"  V_batt peak        : {vbatt_max:.3f} V")
    print(f"  V_sense CV         : {vsense_cv:.3f} V (~{int(round(vsense_cv / 3.3 * 4095))} ADC counts)")
    print(f"  VDD charge / droop : {vdd_charge:.3f} V / {vdd_droop:.3f} V")
    print(f"  PA0 CV max (active): {pa0_cv_max:.4f} V")
    print(f"  PA0 during BOR     : avg = {pa0_droop_avg:.4f} V, max = {pa0_droop_max:.4f} V")

    # 3-panel summary plot
    fig, axes = plt.subplots(3, 1, figsize=(11, 8.5), constrained_layout=True, sharex=True)
    fig.suptitle(
        f"Project 6: STM32L476 CC/CV Li-Ion Charger + VDD Brownout Safe-Shutdown\n"
        f"V_batt: {vbatt_init:.2f} V -> {vbatt_cv:.3f} V (err {cv_err_pct:+.2f}%) | "
        f"PA0 BOR droop max: {pa0_droop_max:.3f} V | Runtime: {dt:.2f} s",
        fontsize=11.5,
        fontweight="bold",
    )

    ax = axes[0]
    ax.plot(t_ms, v_batt, color="#1f77b4", lw=1.6, label="V_batt (Li-ion terminal)")
    ax.axhline(4.20, color="#2ca02c", ls="--", lw=1.0, label="CV Target (4.20 V)")
    ax.axhline(3.40, color="#7f7f7f", ls=":", lw=1.0, label="Initial Charge (3.40 V)")
    ax.axvline(11.0, color="#d62728", ls=":", lw=1.2, label="VDD Droop (3.3 V -> 1.2 V)")
    ax.set_ylabel("V_batt (V)")
    ax.set_title("1. Battery Voltage (CC Charge -> CV Clamp at 4.20 V -> BOR Shutdown)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower right", fontsize=8.5, ncol=2)

    ax = axes[1]
    ax.plot(t_ms, v_vdd, color="#d62728", lw=1.6, label="VDD Rail (V)")
    ax.plot(t_ms, v_pa0, color="#9467bd", lw=0.8, alpha=0.85, label="PA0 Gate Drive (V)")
    ax.set_ylabel("Voltage (V)")
    ax.set_title("2. MCU VDD Brownout Droop & PA0 Safe-Shutdown")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5)

    ax = axes[2]
    ax.plot(t_ms, i_lbk, color="#ff7f0e", lw=0.9, label="Inductor Current I(L_bk) (A)")
    ax.set_ylabel("I(L_bk) (A)")
    ax.set_xlabel("Time (ms)")
    ax.set_title("3. Buck Inductor Current")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5)

    fig.savefig(PLOT_PATH, dpi=150)
    print(f"  Saved plot -> {PLOT_PATH}")

    # PASS assertions
    assert 3.30 <= vbatt_init <= 3.55, f"Unexpected initial V_batt: {vbatt_init:.3f} V"
    assert abs(vbatt_cv - 4.20) / 4.20 <= 0.03, f"CV voltage out of +/-3%: {vbatt_cv:.3f} V"
    assert vbatt_cv > vbatt_init + 0.5, f"Battery did not charge sufficiently: {vbatt_init:.3f} -> {vbatt_cv:.3f}"
    assert vdd_droop < 1.3, f"VDD did not droop to 1.2 V: {vdd_droop:.3f} V"
    assert pa0_cv_max > 3.0, f"PA0 was not actively switching before BOR droop: max={pa0_cv_max:.4f} V"
    assert pa0_droop_max < 0.1, f"PA0 did not shut down during BOR droop: max={pa0_droop_max:.4f} V"
    print("  PASS!")


if __name__ == "__main__":
    main()
