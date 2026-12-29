#!/usr/bin/env python3
"""Full-Stack VioARM <-> VioMATRIXC SPICE Co-Simulation Matrix.

Runs live closed-loop SPICE mixed-signal co-simulation across ALL 23 MCU families
supported by VioARM:
  - Virtual (Cortex-M3)
  - All 20 STM32 families: C0, F0, F1, F2, F3, F4, F7, G0, G4, H5, H7,
                           L0, L1, L4, L5, U5, WB, WBA, WL, MP157
  - Both TI Tiva C families: TM4C123 (TM4C123GH6PM) and TM4C129 (TM4C1294NCPDT)

Each board executes real Thumb-1 (ARMv6-M/v7-M/v8-M compatible) firmware inside
VioMATRIXC SPICE:
  SPICE PULSE (0 -> 3.3 V -> 0 V) -> adc_bridge -> PA0 -> MCU GPIO input
  -> firmware echoes PA0 to PA1 -> dac_bridge -> 10 kOhm / 1 nF load.
Verifies v(v_out) @ 50 us (~0.0 V), @ 200 us (~3.3 V), and @ 400 us (~0.0 V).
"""

import os
import re
import struct
import subprocess
import time
from pathlib import Path

SHIM_DIR = Path(__file__).resolve().parent
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[2]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
OUT_DIR = Path("/tmp/vioarm_viomatrixc_cosim/full_stack")

# (family_label, board_name, core_arch, gpio_kind, gpioa_base, ram_sp)
FAMILIES = [
    ("Virtual",    "virtual",       "Cortex-M3",  "virtual",  0x4000_0000, 0x2000_1000),
    ("STM32C0",    "stm32c031",     "Cortex-M0+", "stm32_f4", 0x5000_0000, 0x2000_1000),
    ("STM32F0",    "stm32f072",     "Cortex-M0",  "stm32_f4", 0x4800_0000, 0x2000_1000),
    ("STM32F1",    "stm32f103",     "Cortex-M3",  "stm32_f1", 0x4001_0800, 0x2000_1000),
    ("STM32F2",    "stm32f207",     "Cortex-M3",  "stm32_f4", 0x4002_0000, 0x2000_1000),
    ("STM32F3",    "stm32f303",     "Cortex-M4F", "stm32_f4", 0x4800_0000, 0x2000_1000),
    ("STM32F4",    "stm32f407",     "Cortex-M4F", "stm32_f4", 0x4002_0000, 0x2000_1000),
    ("STM32F7",    "stm32f746",     "Cortex-M7",  "stm32_f4", 0x4002_0000, 0x2001_0000),
    ("STM32G0",    "stm32g071",     "Cortex-M0+", "stm32_f4", 0x5000_0000, 0x2000_1000),
    ("STM32G4",    "stm32g474xx",     "Cortex-M4F", "stm32_f4", 0x4800_0000, 0x2000_1000),
    ("STM32H5",    "stm32h563",     "Cortex-M33", "stm32_f4", 0x4202_0000, 0x2000_1000),
    ("STM32H7",    "stm32h743",     "Cortex-M7",  "stm32_f4", 0x5802_0000, 0x2000_1000),
    ("STM32L0",    "stm32l073",     "Cortex-M0+", "stm32_f4", 0x5000_0000, 0x2000_1000),
    ("STM32L1",    "stm32l152",     "Cortex-M3",  "stm32_f4", 0x4002_0000, 0x2000_1000),
    ("STM32L4",    "stm32l476",     "Cortex-M4F", "stm32_f4", 0x4800_0000, 0x2000_1000),
    ("STM32L5",    "stm32l552",     "Cortex-M33", "stm32_f4", 0x4202_0000, 0x2000_1000),
    ("STM32U5",    "stm32u575",     "Cortex-M33", "stm32_f4", 0x4202_0000, 0x2000_1000),
    ("STM32WB",    "stm32wb55",     "Cortex-M4F", "stm32_f4", 0x4800_0000, 0x2000_1000),
    ("STM32WBA",   "stm32wba52",    "Cortex-M33", "stm32_f4", 0x4202_0000, 0x2000_1000),
    ("STM32WL",    "stm32wle5",     "Cortex-M4",  "stm32_f4", 0x4800_0000, 0x2000_1000),
    ("STM32MP157", "stm32mp157",    "Cortex-M4F", "stm32_f4", 0x5000_2000, 0x1000_1000),
    ("TI TM4C123", "tm4c123gh6pm",  "Cortex-M4F", "ti_tiva",  0x4000_4000, 0x2000_1000),
    ("TI TM4C129", "tm4c1294ncpdt", "Cortex-M4F", "ti_tiva",  0x4005_8000, 0x2000_1000),
]


class Thumb1Asm:
    """Minimal ARMv6-M (Thumb-1) assembler that runs on M0/M0+/M3/M4/M7/M33."""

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

    def ldr_lit(self, rt: int, val: int):
        name = f"__lit_{len(self.lits)}"
        self.lits.append((name, val & 0xFFFFFFFF))
        self.fixups.append((len(self.hws), "ldr", name))
        self.emit(0x4800 | ((rt & 7) << 8))

    def movs(self, rd: int, imm8: int):
        self.emit(0x2000 | ((rd & 7) << 8) | (imm8 & 0xFF))

    def lsls(self, rd: int, rm: int, imm5: int):
        self.emit(0x0000 | ((imm5 & 0x1F) << 6) | ((rm & 7) << 3) | (rd & 7))

    def str_imm(self, rt: int, rn: int, off: int):
        self.emit(0x6000 | (((off >> 2) & 0x1F) << 6) | ((rn & 7) << 3) | (rt & 7))

    def ldr_imm(self, rt: int, rn: int, off: int):
        self.emit(0x6800 | (((off >> 2) & 0x1F) << 6) | ((rn & 7) << 3) | (rt & 7))

    def tst(self, rn: int, rm: int):
        self.emit(0x4200 | ((rm & 7) << 3) | (rn & 7))

    def cmp_reg(self, rn: int, rm: int):
        self.emit(0x4280 | ((rm & 7) << 3) | (rn & 7))

    def bcc(self, cond: int, target: str):
        self.fixups.append((len(self.hws), f'bcc:{cond}', target))
        self.emit(0xD000 | ((cond & 0xF) << 8))

    def blo(self, target: str): self.bcc(0x3, target)
    def bhi(self, target: str): self.bcc(0x8, target)

    def beq(self, target: str):
        self.fixups.append((len(self.hws), "beq", target))
        self.emit(0xD000)

    def b(self, target: str):
        self.fixups.append((len(self.hws), "b", target))
        self.emit(0xE000)

    def build_image(self, sp: int) -> bytes:
        if self.pc() % 4 != 0:
            self.emit(0xBF00)
        pool_start = self.pc()
        pool = bytearray()
        for name, val in self.lits:
            self.labels[name] = pool_start + len(pool)
            pool += struct.pack("<I", val)
        for idx, kind, target in self.fixups:
            ins_pc = self.base + idx * 2
            tgt = self.labels[target]
            if kind == "ldr":
                diff = tgt - ((ins_pc + 4) & ~3)
                assert diff >= 0 and diff % 4 == 0 and (diff >> 2) <= 255
                self.hws[idx] |= (diff >> 2) & 0xFF
            elif kind == "beq" or kind.startswith("bcc:"):
                off = (tgt - (ins_pc + 4)) >> 1
                self.hws[idx] |= off & 0xFF
            elif kind == "b":
                off = (tgt - (ins_pc + 4)) >> 1
                self.hws[idx] |= off & 0x7FF
        out = bytearray(struct.pack("<II", sp, (self.base | 1)))
        while len(out) < self.base:
            out += b"\x00"
        for hw in self.hws:
            out += struct.pack("<H", hw)
        out += pool
        return bytes(out)


def build_echo_fw(gpio_kind: str, base: int, sp: int) -> bytes:
    """Build Thumb-1 PA0 -> PA1 echo firmware for the given GPIO silicon family."""
    a = Thumb1Asm(0x10)
    if gpio_kind == "virtual":
        # DIR@0x00 = 0x2 (PA1 out, PA0 in), OUT@0x04, IN@0x08
        a.ldr_lit(0, base)
        a.movs(1, 0x02)
        a.str_imm(1, 0, 0x00)
        a.movs(4, 0x02)  # PA1 = 1
        a.movs(5, 0x00)  # PA1 = 0
        a.label("loop")
        a.ldr_imm(2, 0, 0x08)
        a.movs(3, 1)
        a.tst(2, 3)
        a.beq("low")
        a.str_imm(4, 0, 0x04)
        a.b("loop")
        a.label("low")
        a.str_imm(5, 0, 0x04)
        a.b("loop")
    elif gpio_kind == "stm32_f1":
        # CRL@0x00 = 0x34 (PA0 in float, PA1 out PP), IDR@0x08, BSRR@0x10
        a.ldr_lit(0, base)
        a.movs(1, 0x34)
        a.str_imm(1, 0, 0x00)
        a.movs(4, 0x02)
        a.lsls(5, 4, 16)
        a.label("loop")
        a.ldr_imm(2, 0, 0x08)
        a.movs(3, 1)
        a.tst(2, 3)
        a.beq("low")
        a.str_imm(4, 0, 0x10)
        a.b("loop")
        a.label("low")
        a.str_imm(5, 0, 0x10)
        a.b("loop")
    elif gpio_kind == "stm32_f4":
        # MODER@0x00 = 0x04 (PA0=00 input, PA1=01 output), IDR@0x10, BSRR@0x18
        a.ldr_lit(0, base)
        a.movs(1, 0x04)
        a.str_imm(1, 0, 0x00)
        a.movs(4, 0x02)
        a.lsls(5, 4, 16)
        a.label("loop")
        a.ldr_imm(2, 0, 0x10)
        a.movs(3, 1)
        a.tst(2, 3)
        a.beq("low")
        a.str_imm(4, 0, 0x18)
        a.b("loop")
        a.label("low")
        a.str_imm(5, 0, 0x18)
        a.b("loop")
    elif gpio_kind == "ti_tiva":
        # DIR@0x400 = 0x02 (PA1 out, PA0 in), DEN@0x51C = 0x03, DATA@0x3FC
        a.ldr_lit(0, base + 0x400)  # DIR
        a.movs(1, 0x02)
        a.str_imm(1, 0, 0)
        a.ldr_lit(0, base + 0x51C)  # DEN
        a.movs(1, 0x03)
        a.str_imm(1, 0, 0)
        a.ldr_lit(0, base + 0x3FC)  # DATA (all 8 bits unmasked)
        a.movs(4, 0x02)
        a.movs(5, 0x00)
        a.label("loop")
        a.ldr_imm(2, 0, 0)
        a.movs(3, 1)
        a.tst(2, 3)
        a.beq("low")
        a.str_imm(4, 0, 0)
        a.b("loop")
        a.label("low")
        a.str_imm(5, 0, 0)
        a.b("loop")
    else:
        raise ValueError(gpio_kind)
    return a.build_image(sp)




def build_analog_adc_fw(board: str) -> bytes:
    """Build Thumb-1 firmware that samples SPICE 1.65 V via hardware ADC CH0
    at native resolution (12-bit ~2047, 14-bit ~8191, 16-bit ~32767) and
    drives PA0=1, PA1=0 when the sample lands within +/-10% of midscale.
    """
    a = Thumb1Asm(0x10)
    lo_bound, hi_bound = 1850, 2250
    if board == "stm32f103":
        a.ldr_lit(0, 0x4001_0800)
        a.movs(1, 0x33)
        a.str_imm(1, 0, 0)
        a.ldr_lit(4, 0x4001_2400)
        a.movs(1, 0)
        a.str_imm(1, 4, 0x34)       # SQR3 = 0
        a.movs(1, 1)
        a.str_imm(1, 4, 0x08)       # ADON = 1
        a.ldr_lit(5, 0x0040_0001)   # SWSTART | ADON
        a.ldr_lit(6, 0x4001_0810)   # GPIOA_BSRR
        a.label("loop")
        a.str_imm(5, 4, 0x08)
        a.label("wait")
        a.ldr_imm(0, 4, 0x00)
        a.movs(1, 2)
        a.tst(0, 1)
        a.beq("wait")
        a.ldr_imm(0, 4, 0x4C)
        ok_val, err_val = 0x0002_0001, 0x0001_0002
    elif board == "stm32f407":
        a.ldr_lit(0, 0x4002_0000)
        a.movs(1, 0x05)
        a.str_imm(1, 0, 0)
        a.ldr_lit(4, 0x4001_2000)
        a.movs(1, 0)
        a.str_imm(1, 4, 0x34)
        a.movs(1, 1)
        a.str_imm(1, 4, 0x08)
        a.ldr_lit(5, 0x4000_0001)   # SWSTART (bit 30) | ADON
        a.ldr_lit(6, 0x4002_0018)
        a.label("loop")
        a.str_imm(5, 4, 0x08)
        a.label("wait")
        a.ldr_imm(0, 4, 0x00)
        a.movs(1, 2)
        a.tst(0, 1)
        a.beq("wait")
        a.ldr_imm(0, 4, 0x4C)
        ok_val, err_val = 0x0002_0001, 0x0001_0002
    elif board in ("stm32g474xx", "stm32u575", "stm32h743"):
        # STM32 ADC v3: ISR@0x00 (EOC=bit 2), CR@0x08 (ADEN=bit 0, ADSTART=bit 2, ADVREGEN=bit 28),
        # SQR1@0x30 (L=0, SQ1=0), DR@0x40
        cfg = {
            "stm32g474xx": (0x4800_0000, 0x5000_0000, 1850, 2250),    # 12-bit (~2047)
            "stm32u575":   (0x4202_0000, 0x4202_8000, 7400, 9000),    # 14-bit (~8191)
            "stm32h743":   (0x5802_0000, 0x4002_2000, 30000, 35500),  # 16-bit (~32767)
        }[board]
        gpio_base, adc_base, lo_bound, hi_bound = cfg
        a.ldr_lit(0, gpio_base)
        a.movs(1, 0x05)
        a.str_imm(1, 0, 0)          # MODER: PA0, PA1 output
        a.ldr_lit(4, adc_base)
        a.ldr_lit(1, 0x1000_0000)   # ADVREGEN=1, DEEPPWD=0
        a.str_imm(1, 4, 0x08)
        a.ldr_lit(1, 0x1000_0001)   # ADVREGEN | ADEN
        a.str_imm(1, 4, 0x08)
        a.movs(1, 0)
        a.str_imm(1, 4, 0x30)       # SQR1 = 0 (1 conversion, ch 0)
        a.ldr_lit(5, 0x1000_0005)   # ADVREGEN | ADSTART | ADEN
        a.ldr_lit(6, gpio_base + 0x18)  # GPIOA_BSRR
        a.label("loop")
        a.str_imm(5, 4, 0x08)
        a.label("wait")
        a.ldr_imm(0, 4, 0x00)       # ISR
        a.movs(1, 4)                # EOC = bit 2
        a.tst(0, 1)
        a.beq("wait")
        a.ldr_imm(0, 4, 0x40)       # DR
        ok_val, err_val = 0x0002_0001, 0x0001_0002
    elif board in ("tm4c123gh6pm", "tm4c1294ncpdt"):
        gpio_base = 0x4000_4000 if board == "tm4c123gh6pm" else 0x4005_8000
        a.ldr_lit(0, gpio_base + 0x400)
        a.movs(1, 0x03)
        a.str_imm(1, 0, 0)
        a.ldr_lit(0, gpio_base + 0x51C)
        a.str_imm(1, 0, 0)
        a.ldr_lit(4, 0x4003_8000)   # ADC0
        a.movs(1, 0)
        a.str_imm(1, 4, 0x00)       # ACTSS = 0
        a.str_imm(1, 4, 0x40)       # SSMUX0 = 0
        a.movs(1, 0x06)             # SSCTL0 = END0 | IE0
        a.str_imm(1, 4, 0x44)
        a.movs(1, 1)
        a.str_imm(1, 4, 0x00)       # ACTSS = ASEN0
        a.ldr_lit(6, gpio_base + 0x3FC)
        a.label("loop")
        a.movs(1, 1)
        a.str_imm(1, 4, 0x28)       # PSSI = SS0
        a.label("wait")
        a.ldr_imm(0, 4, 0x04)       # RIS
        a.movs(1, 1)
        a.tst(0, 1)
        a.beq("wait")
        a.ldr_imm(0, 4, 0x48)       # SSFIFO0
        a.str_imm(1, 4, 0x0C)       # ISC = IN0
        ok_val, err_val = 0x01, 0x02
    else:
        raise ValueError(board)

    a.ldr_lit(1, lo_bound)
    a.cmp_reg(0, 1)
    a.blo("fail")
    a.ldr_lit(1, hi_bound)
    a.cmp_reg(0, 1)
    a.bhi("fail")
    a.ldr_lit(1, ok_val)
    a.str_imm(1, 6, 0)
    a.b("loop")
    a.label("fail")
    a.ldr_lit(1, err_val)
    a.str_imm(1, 6, 0)
    a.b("loop")
    return a.build_image(0x2000_1000)


def parse_meas(output: str, name: str) -> float:
    m = re.search(rf"^\s*{re.escape(name)}\s*=\s*([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", output, re.M)
    if not m:
        raise RuntimeError(f"measurement '{name}' not found:\n{output[-500:]}")
    return float(m.group(1))


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / "spinit").write_text(f"""* Local VioMATRIXC co-sim spinit
if $?xspice_enabled
 codemodel {ANALOG_CM}
 codemodel {DIGITAL_CM}
end
set vicompat=lt
""")
    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(OUT_DIR)

    print(f"{'Family':12s} {'Board':15s} {'Core':11s} {'@50us':>8s} {'@200us':>8s} {'@400us':>8s} {'Time':>7s}  Result")
    print("-" * 80)

    t_all = time.perf_counter()
    passed = 0
    failed = []
    for fam, board, core, kind, base, sp in FAMILIES:
        fw_path = OUT_DIR / f"{board}_echo.bin"
        fw_path.write_bytes(build_echo_fw(kind, base, sp))
        cir_path = OUT_DIR / f"{board}_echo.cir"
        cir_path.write_text(f"""* VioARM <-> VioMATRIXC Full-Stack Co-Sim: {fam} ({board})
.model adc1 adc_bridge(in_low=0.8 in_high=2.0)
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["{board}" "{fw_path}" "PA0" "PA1"] delay=1n)
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)

Vstim v_in 0 PULSE(0 3.3 100u 1u 1u 200u 1m)
a_adc [v_in] [d_pa0] adc1
a_mcu [d_pa0] [d_pa1] null mcu
a_dac [d_pa1] [v_out] dac1
Rload v_out 0 10k
Cload v_out 0 1n

.tran 2u 500u 0 2u
.meas tran out_low1 FIND v(v_out) AT=50u
.meas tran out_high FIND v(v_out) AT=200u
.meas tran out_low2 FIND v(v_out) AT=400u
.end
""")
        t0 = time.perf_counter()
        proc = subprocess.run([str(NGSPICE), "-b", str(cir_path)], env=env, capture_output=True, text=True)
        dt = time.perf_counter() - t0
        if proc.returncode != 0:
            print(f"{fam:12s} {board:15s} {core:11s}  ERROR (rc={proc.returncode})")
            failed.append((board, proc.stderr.strip()[-200:]))
            continue
        try:
            v1 = parse_meas(proc.stdout, "out_low1")
            v2 = parse_meas(proc.stdout, "out_high")
            v3 = parse_meas(proc.stdout, "out_low2")
            ok = (v1 < 0.1) and (v2 > 3.2) and (v3 < 0.1)
            status = "PASS" if ok else "FAIL"
            print(f"{fam:12s} {board:15s} {core:11s} {v1:7.3f}V {v2:7.3f}V {v3:7.3f}V {dt:6.2f}s  {status}")
            if ok:
                passed += 1
            else:
                failed.append((board, f"v=({v1:.3f}, {v2:.3f}, {v3:.3f})"))
        except Exception as e:
            print(f"{fam:12s} {board:15s} {core:11s}  ERROR: {e}")
            failed.append((board, str(e)))

    total_dt = time.perf_counter() - t_all
    print("-" * 80)
    print(f"Total: {passed}/{len(FAMILIES)} families PASSED in {total_dt:.2f} s ({total_dt / len(FAMILIES):.2f} s/chip)")

    print("\nCross-Family Analog SPICE (1.65 V) -> Hardware ADC -> GPIO Verification:")
    print(f"{'Family':12s} {'Board':15s} {'ADC':8s} {'v(v_ok)':>8s} {'v(v_err)':>9s} {'Time':>7s}  Result")
    print("-" * 72)
    for fam, board, adc_lbl in [
        ("STM32F1",    "stm32f103",     "12b F1"),
        ("STM32F4",    "stm32f407",     "12b F4"),
        ("STM32G4",    "stm32g474xx",   "12b v3"),
        ("STM32U5",    "stm32u575",     "14b v3"),
        ("STM32H7",    "stm32h743",     "16b v3"),
        ("TI TM4C123", "tm4c123gh6pm",  "12b TI"),
        ("TI TM4C129", "tm4c1294ncpdt", "12b TI"),
    ]:
        fw_path = OUT_DIR / f"{board}_adc.bin"
        fw_path.write_bytes(build_analog_adc_fw(board))
        cir_path = OUT_DIR / f"{board}_adc.cir"
        cir_path.write_text(f"""* VioARM <-> VioMATRIXC Analog ADC Co-Sim: {fam} ({board})
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["{board}" "{fw_path}" "-" "PA0;PA1"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)

a_mcu null [d_ok d_err] null mcu
Vsrc v_src 0 DC 3.3
R1 v_src v_mid 10k
R2 v_mid 0 10k
a_adc0 [v_mid] v_mon jit_adc
Rmon v_mon 0 1Meg
a_ok [d_ok] [v_ok] dac1
a_err [d_err] [v_err] dac1
Rok v_ok 0 10k
Rerr v_err 0 10k

.tran 5u 400u 0 5u
.meas tran ok_v  FIND v(v_ok)  AT=300u
.meas tran err_v FIND v(v_err) AT=300u
.end
""")
        t0 = time.perf_counter()
        proc = subprocess.run([str(NGSPICE), "-b", str(cir_path)], env=env, capture_output=True, text=True)
        dt = time.perf_counter() - t0
        if proc.returncode != 0:
            failed.append((f"{board}_adc", proc.stderr.strip()[-200:]))
            print(f"{fam:12s} {board:15s} {adc_lbl:8s}  ERROR")
            continue
        v_ok = parse_meas(proc.stdout, "ok_v")
        v_err = parse_meas(proc.stdout, "err_v")
        ok = (v_ok > 3.2) and (v_err < 0.1)
        print(f"{fam:12s} {board:15s} {adc_lbl:8s} {v_ok:7.3f}V {v_err:8.3f}V {dt:6.2f}s  {'PASS' if ok else 'FAIL'}")
        if not ok:
            failed.append((f"{board}_adc", f"ok={v_ok}, err={v_err}"))

    if failed:
        print("FAILURES:")
        for b, msg in failed:
            print(f"  - {b}: {msg}")
        raise SystemExit(1)


if __name__ == "__main__":
    main()
