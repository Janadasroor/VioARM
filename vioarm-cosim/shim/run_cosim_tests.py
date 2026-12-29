#!/usr/bin/env python3
"""End-to-end VioARM <-> VioMATRIXC XSPICE mixed-signal co-simulation tests.

Test 1: STM32F103 PA0 50% duty PWM -> dac_bridge -> RC low-pass filter (10k, 100nF).
        Verifies v(v_pa0) swings 0..3.3 V and v(v_filt) settles to ~1.65 V.
Test 2: SPICE PULSE -> adc_bridge -> STM32F103 PA0 input -> firmware echoes to PA1
        -> dac_bridge -> Rload. Verifies v(v_out) tracks v(v_in) across low->high->low.
Test 3: Closed-loop analog: virtual board DAC (2.40 V) -> viospice_jit(vioarm_dac0)
        -> SPICE 2:1 resistor divider (1.20 V) -> viospice_jit(vioarm_adc0) -> ADC
        -> firmware checks 1100 <= rxmv <= 1300 and drives PA0=1 (OK), PA1=0 (ERR).
Test 4: Power-rail brownout (VDD -> BOR): SPICE PWL VDD drops from 3.3 V to 1.2 V
        and recovers to 3.3 V -> viospice_jit(vioarm_vdd) -> MCU drops PA0 in reset
        during droop and cleanly reboots to PA0=1 when VDD returns.
Test 5: Real STM32F103 hardware TIM2 PWM (25% duty via NVIC IRQ 28) -> RC filter
        + hardware EXTI0 rising-edge interrupt (SPICE PULSE -> PA0 -> IRQ 6 -> PA2).
Test 6: Real STM32F103 hardware DAC CH1 (2.40 V) -> SPICE 2:1 divider (1.20 V)
        -> hardware ADC1 CH0 -> firmware verifies 12-bit code and drives PA0/PA1.
Test 7: Closed-loop STM32F103 digital PI voltage regulator (hardware TIM2 10 kHz PWM
        + ADC1 CH0 feedback) regulating an RC plant to 1.65 V across a 2 kOhm load step.
"""

import os
import re
import struct
import subprocess
from pathlib import Path

SHIM_DIR = Path(__file__).resolve().parent
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[2]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
OUT_DIR = Path("/tmp/vioarm_viomatrixc_cosim")


def assemble_stm32f103_pwm_pa0() -> bytes:
    """STM32F103 Thumb firmware: PA0 push-pull 50% duty square wave (~5 kHz @ 8 MHz HSI)."""
    code = []

    def emit16(val: int):
        code.append(val & 0xFFFF)

    emit16(0x480D)  # 0x08: ldr r0, =0x40021018 (RCC_APB2ENR)
    emit16(0x2104)  # 0x0A: movs r1, #4 (IOPAEN)
    emit16(0x6001)  # 0x0C: str r1, [r0]
    emit16(0x480D)  # 0x0E: ldr r0, =0x40010800 (GPIOA_CRL)
    emit16(0x2103)  # 0x10: movs r1, #3 (PA0 = Output 50MHz PP)
    emit16(0x6001)  # 0x12: str r1, [r0]
    emit16(0x480C)  # 0x14: ldr r0, =0x40010810 (GPIOA_BSRR)
    emit16(0x2101)  # 0x16: movs r1, #1 (BS0)
    emit16(0x040A)  # 0x18: lsls r2, r1, #16 (BR0)
    # 0x1A: main loop
    emit16(0x6001)  # 0x1A: str r1, [r0] (PA0 = 1)
    emit16(0x23C8)  # 0x1C: movs r3, #200
    emit16(0x3B01)  # 0x1E: subs r3, #1
    emit16(0xD1FD)  # 0x20: bne 0x1E
    emit16(0x6002)  # 0x22: str r2, [r0] (PA0 = 0)
    emit16(0x23C8)  # 0x24: movs r3, #200
    emit16(0x3B01)  # 0x26: subs r3, #1
    emit16(0xD1FD)  # 0x28: bne 0x26
    emit16(0xE000 | ((-10) & 0x7FF))  # 0x2A: b 0x1A

    cur_addr = 0x08 + len(code) * 2
    while cur_addr < 0x40:
        emit16(0xBF00)
        cur_addr += 2

    out = bytearray()
    out += struct.pack("<II", 0x2000_1000, 0x0000_0009)
    for hw in code:
        out += struct.pack("<H", hw)
    assert len(out) == 0x40
    out += struct.pack("<III", 0x4002_1018, 0x4001_0800, 0x4001_0810)
    return bytes(out)


def assemble_stm32f103_echo_pa0_pa1() -> bytes:
    """STM32F103 Thumb firmware: PA0 floating input, PA1 push-pull output, loop PA1 = PA0."""
    code = []

    def emit16(val: int):
        code.append(val & 0xFFFF)

    emit16(0x480D)  # 0x08: ldr r0, =0x40021018 (RCC_APB2ENR)
    emit16(0x2104)  # 0x0A: movs r1, #4
    emit16(0x6001)  # 0x0C: str r1, [r0]
    emit16(0x480D)  # 0x0E: ldr r0, =0x40010800 (GPIOA_CRL)
    emit16(0x2134)  # 0x10: movs r1, #0x34 (PA0=in float, PA1=out PP)
    emit16(0x6001)  # 0x12: str r1, [r0]
    emit16(0x480C)  # 0x14: ldr r0, =0x40010808 (GPIOA_IDR)
    emit16(0x490D)  # 0x16: ldr r1, =0x40010810 (GPIOA_BSRR)
    emit16(0x2402)  # 0x18: movs r4, #2 (BS1)
    emit16(0x0425)  # 0x1A: lsls r5, r4, #16 (BR1)
    # 0x1C: loop
    emit16(0x6802)  # 0x1C: ldr r2, [r0]
    emit16(0x2301)  # 0x1E: movs r3, #1
    emit16(0x421A)  # 0x20: tst r2, r3
    emit16(0xD001)  # 0x22: beq 0x28
    emit16(0x600C)  # 0x24: str r4, [r1] (PA1 = 1)
    emit16(0xE000 | ((-7) & 0x7FF))  # 0x26: b 0x1C
    emit16(0x600D)  # 0x28: str r5, [r1] (PA1 = 0)
    emit16(0xE000 | ((-9) & 0x7FF))  # 0x2A: b 0x1C

    cur_addr = 0x08 + len(code) * 2
    while cur_addr < 0x40:
        emit16(0xBF00)
        cur_addr += 2

    out = bytearray()
    out += struct.pack("<II", 0x2000_1000, 0x0000_0009)
    for hw in code:
        out += struct.pack("<H", hw)
    assert len(out) == 0x40
    out += struct.pack("<IIII", 0x4002_1018, 0x4001_0800, 0x4001_0808, 0x4001_0810)
    return bytes(out)


def assemble_virtual_dac_adc_verify() -> bytes:
    """Virtual-board Thumb firmware:
    - Enable apin (CR @ 0x4000_2010 = 1), GPIO DIR @ 0x4000_0000 = 0x3 (PA0=OK, PA1=ERR).
    - Stage DAC = 2400 mV (TXMV @ 0x4000_2000 = 2400, TXGO @ 0x4000_2004 = 1).
    - Loop: read RXMV @ 0x4000_2008; if 1100 <= rxmv <= 1300 -> OUT=1 (PA0=1, PA1=0),
      else OUT=2 (PA0=0, PA1=1).
    """
    # Literal pool at 0x60:
    #   0x60: 0x4000_2010 (APIN_CR)
    #   0x64: 0x4000_2000 (APIN_TXMV)
    #   0x68: 2400        (2.400 V in mV)
    #   0x6C: 0x4000_2004 (APIN_TXGO)
    #   0x70: 0x4000_0000 (GPIO_DIR)
    #   0x74: 0x4000_0004 (GPIO_OUT)
    #   0x78: 0x4000_2008 (APIN_RXMV)
    #   0x7C: 1100        (low threshold mV)
    #   0x80: 1300        (high threshold mV)
    code = []

    def emit16(val: int):
        code.append(val & 0xFFFF)

    def ldr_lit(rt: int, target_addr: int):
        pc = 0x08 + len(code) * 2
        base = (pc + 4) & ~3
        diff = target_addr - base
        assert diff >= 0 and diff % 4 == 0 and (diff // 4) < 256
        emit16(0x4800 | (rt << 8) | (diff // 4))

    ldr_lit(0, 0x60)  # r0 = APIN_CR
    emit16(0x2101)    # movs r1, #1
    emit16(0x6001)    # str r1, [r0]
    ldr_lit(0, 0x70)  # r0 = GPIO_DIR
    emit16(0x2103)    # movs r1, #3 (PA0, PA1 outputs)
    emit16(0x6001)    # str r1, [r0]
    ldr_lit(0, 0x64)  # r0 = APIN_TXMV
    ldr_lit(1, 0x68)  # r1 = 2400
    emit16(0x6001)    # str r1, [r0]
    ldr_lit(0, 0x6C)  # r0 = APIN_TXGO
    emit16(0x2101)    # movs r1, #1
    emit16(0x6001)    # str r1, [r0]

    ldr_lit(0, 0x78)  # r0 = APIN_RXMV
    ldr_lit(1, 0x74)  # r1 = GPIO_OUT
    ldr_lit(4, 0x7C)  # r4 = 1100
    ldr_lit(5, 0x80)  # r5 = 1300

    loop_addr = 0x08 + len(code) * 2
    emit16(0x6802)    # ldr r2, [r0] (rxmv)
    emit16(0x42A2)    # cmp r2, r4   (rxmv vs 1100)
    emit16(0xD303)    # blo err      (skip 3 halfwords: cmp, bhi, movs, str, b -> wait let's compute!)
    # Replace placeholder branches cleanly after knowing exact indices:
    blo_idx = len(code) - 1
    emit16(0x42AA)    # cmp r2, r5   (rxmv vs 1300)
    emit16(0xD802)    # bhi err
    bhi_idx = len(code) - 1
    emit16(0x2301)    # movs r3, #1  (PA0=1, PA1=0)
    emit16(0x600B)    # str r3, [r1]
    b_ok_idx = len(code)
    emit16(0xE000)    # b loop

    err_addr = 0x08 + len(code) * 2
    emit16(0x2302)    # movs r3, #2  (PA0=0, PA1=1)
    emit16(0x600B)    # str r3, [r1]
    b_err_idx = len(code)
    emit16(0xE000)    # b loop

    # Patch branch targets
    def patch_bcond(idx: int, cond: int, target: int):
        pc = 0x08 + idx * 2
        off = (target - (pc + 4)) // 2
        code[idx] = 0xD000 | (cond << 8) | (off & 0xFF)

    def patch_b(idx: int, target: int):
        pc = 0x08 + idx * 2
        off = (target - (pc + 4)) // 2
        code[idx] = 0xE000 | (off & 0x7FF)

    patch_bcond(blo_idx, 0x3, err_addr)  # CC/LO
    patch_bcond(bhi_idx, 0x8, err_addr)  # HI
    patch_b(b_ok_idx, loop_addr)
    patch_b(b_err_idx, loop_addr)

    cur_addr = 0x08 + len(code) * 2
    assert cur_addr <= 0x60, f"code overflowed literal pool: {hex(cur_addr)}"
    while cur_addr < 0x60:
        emit16(0xBF00)
        cur_addr += 2

    out = bytearray()
    out += struct.pack("<II", 0x2000_1000, 0x0000_0009)
    for hw in code:
        out += struct.pack("<H", hw)
    assert len(out) == 0x60
    out += struct.pack(
        "<IIIIIIIII",
        0x4000_2010,
        0x4000_2000,
        2400,
        0x4000_2004,
        0x4000_0000,
        0x4000_0004,
        0x4000_2008,
        1100,
        1300,
    )
    return bytes(out)


def assemble_virtual_vdd_boot_latch() -> bytes:
    """Virtual-board Thumb firmware: set PA0 push-pull output high on boot, then spin."""
    fw = bytearray([
        0x00, 0x10, 0x00, 0x20,  # SP
        0x09, 0x00, 0x00, 0x00,  # reset -> 0x08 thumb
        0x03, 0x48,              # 08: ldr r0, =0x4000_0000 (DIR)
        0x01, 0x21,              # 0A: movs r1, #1
        0x01, 0x60,              # 0C: str r1, [r0]
        0x03, 0x48,              # 0E: ldr r0, =0x4000_0004 (OUT)
        0x01, 0x21,              # 10: movs r1, #1
        0x01, 0x60,              # 12: str r1, [r0]
        0xFE, 0xE7,              # 14: b .
        0x00, 0x00,              # 16: pad
    ])
    fw += struct.pack("<II", 0x4000_0000, 0x4000_0004)
    return bytes(fw)




class ThumbAsm:
    """Minimal Thumb-1 assembler with labels and PC-relative literal pool."""

    def __init__(self, base: int):
        self.base = base
        self.hws: list[int] = []
        self.labels: dict[str, int] = {}
        self.fixups: list[tuple[int, str, str]] = []  # (idx, kind, target)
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

    def beq(self, target: str):
        self.bcc(0x0, target)

    def bne(self, target: str):
        self.bcc(0x1, target)

    def blo(self, target: str):
        self.bcc(0x3, target)

    def bhi(self, target: str):
        self.bcc(0x8, target)

    def bge(self, target: str):
        self.bcc(0xA, target)

    def blt(self, target: str):
        self.bcc(0xB, target)

    def bgt(self, target: str):
        self.bcc(0xC, target)

    def ble(self, target: str):
        self.bcc(0xD, target)

    def adds_reg(self, rd: int, rn: int, rm: int):
        self.emit(0x1800 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

    def subs_reg(self, rd: int, rn: int, rm: int):
        self.emit(0x1A00 | ((rm & 7) << 6) | ((rn & 7) << 3) | (rd & 7))

    def asrs(self, rd: int, rm: int, imm5: int):
        self.emit(0x1000 | ((imm5 & 0x1F) << 6) | ((rm & 7) << 3) | (rd & 7))

    def mov_low(self, rd: int, rm: int):
        self.emit(0x1C00 | ((rm & 7) << 3) | (rd & 7))

    def b(self, target: str):
        self.fixups.append((len(self.hws), "b", target))
        self.emit(0xE000)

    def bx_lr(self):
        self.emit(0x4770)

    def wfi(self):
        self.emit(0xBF30)

    def finalize(self) -> bytes:
        # Align literal pool to 4 bytes
        if self.pc() % 4 != 0:
            self.emit(0xBF00)
        pool_bytes = bytearray()
        for name, val in self.lits:
            self.labels[name] = self.pc() + len(pool_bytes)
            pool_bytes += struct.pack("<I", val)

        for idx, kind, target in self.fixups:
            ins_pc = self.base + idx * 2
            tgt = self.labels[target]
            if kind == "ldr":
                base_pc = (ins_pc + 4) & ~3
                diff = tgt - base_pc
                assert diff >= 0 and diff % 4 == 0 and (diff >> 2) <= 255, (
                    f"ldr literal out of range: {diff}"
                )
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


def assemble_stm32f103_tim2_pwm_exti0() -> bytes:
    """Real STM32F103 hardware TIM2 PWM (25% duty via IRQ 28) + EXTI0 rising-edge (IRQ 6)."""
    code_base = 0xC0
    a = ThumbAsm(code_base)

    a.label("default_handler")
    a.b("default_handler")

    # EXTI0_IRQHandler (IRQ 6, vector 22 @ 0x58): clear PR.0 and latch PA2 = 1
    a.label("exti0_irq")
    a.ldr_lit(0, 0x4001_0400)  # EXTI
    a.movs(1, 1)
    a.str_imm(1, 0, 0x14)      # EXTI_PR = 1 (W1C)
    a.ldr_lit(0, 0x4001_0810)  # GPIOA_BSRR
    a.movs(1, 4)               # BS2 -> PA2 = 1
    a.str_imm(1, 0, 0)
    a.bx_lr()

    # TIM2_IRQHandler (IRQ 28, vector 44 @ 0xB0): UIF -> PA1=1, CC1IF -> PA1=0
    a.label("tim2_irq")
    a.ldr_lit(0, 0x4000_0000)  # TIM2
    a.ldr_imm(1, 0, 0x10)      # TIM2_SR
    a.movs(2, 0)
    a.str_imm(2, 0, 0x10)      # clear TIM2_SR
    a.ldr_lit(0, 0x4001_0810)  # GPIOA_BSRR
    a.movs(2, 1)
    a.tst(1, 2)                # UIF set?
    a.beq("tim2_cc1")
    a.movs(2, 2)               # BS1 -> PA1 = 1
    a.str_imm(2, 0, 0)
    a.bx_lr()
    a.label("tim2_cc1")
    a.movs(2, 2)
    a.lsls(2, 2, 16)           # BR1 -> PA1 = 0
    a.str_imm(2, 0, 0)
    a.bx_lr()

    # Reset_Handler
    a.label("reset")
    # Enable GPIOA, AFIO, TIM2 clocks (harmless on ungated F1, matches real firmware)
    a.ldr_lit(0, 0x4002_1018)  # RCC_APB2ENR
    a.movs(1, 5)               # IOPAEN | AFIOEN
    a.str_imm(1, 0, 0)
    a.ldr_lit(0, 0x4002_101C)  # RCC_APB1ENR
    a.movs(1, 1)               # TIM2EN
    a.str_imm(1, 0, 0)

    # GPIOA_CRL: PA0=in float (4), PA1=out PP (3), PA2=out PP (3) -> 0x334
    a.ldr_lit(0, 0x4001_0800)
    a.ldr_lit(1, 0x0000_0334)
    a.str_imm(1, 0, 0)

    # EXTI0: rising-edge trigger on line 0, unmasked
    a.ldr_lit(0, 0x4001_0400)
    a.movs(1, 1)
    a.str_imm(1, 0, 0x08)      # EXTI_RTSR = 1
    a.str_imm(1, 0, 0x00)      # EXTI_IMR  = 1

    # TIM2: PSC=79 (100kHz), ARR=19 (200us=5kHz), CCR1=5 (25% duty), PWM1, UIE|CC1IE
    a.ldr_lit(0, 0x4000_0000)
    a.movs(1, 79)
    a.str_imm(1, 0, 0x28)      # PSC
    a.movs(1, 19)
    a.str_imm(1, 0, 0x2C)      # ARR
    a.movs(1, 5)
    a.str_imm(1, 0, 0x34)      # CCR1
    a.movs(1, 0x60)
    a.str_imm(1, 0, 0x18)      # CCMR1 (OC1M=110 PWM1)
    a.movs(1, 1)
    a.str_imm(1, 0, 0x20)      # CCER (CC1E=1)
    a.str_imm(1, 0, 0x14)      # EGR (UG=1)
    a.movs(1, 0)
    a.str_imm(1, 0, 0x10)      # SR = 0 (clear UG UIF)
    a.movs(1, 3)
    a.str_imm(1, 0, 0x0C)      # DIER = UIE | CC1IE

    # NVIC ISER0: enable EXTI0 (IRQ 6) and TIM2 (IRQ 28)
    a.ldr_lit(2, 0xE000_E100)
    a.ldr_lit(1, (1 << 6) | (1 << 28))
    a.str_imm(1, 2, 0)

    # Start TIM2 (CR1.CEN = 1)
    a.movs(1, 1)
    a.str_imm(1, 0, 0x00)

    a.label("idle")
    a.wfi()
    a.b("idle")

    code = a.finalize()
    vecs = [0] * (code_base // 4)
    vecs[0] = 0x2000_2000
    vecs[1] = a.labels["reset"] | 1
    for i in range(2, len(vecs)):
        vecs[i] = a.labels["default_handler"] | 1
    vecs[16 + 6] = a.labels["exti0_irq"] | 1
    vecs[16 + 28] = a.labels["tim2_irq"] | 1

    out = bytearray()
    for v in vecs:
        out += struct.pack("<I", v)
    out += code
    return bytes(out)


def assemble_stm32f103_dac_adc_loop() -> bytes:
    """Real STM32F103 hardware DAC CH1 (2.40 V) -> SPICE divider (1.20 V) -> ADC1 CH0 -> PA0/PA1."""
    code_base = 0x40
    a = ThumbAsm(code_base)

    a.label("reset")
    # GPIOA_CRL: PA0=out PP (3), PA1=out PP (3) -> 0x33
    a.ldr_lit(0, 0x4001_0800)
    a.movs(1, 0x33)
    a.str_imm(1, 0, 0)

    # Hardware DAC (0x4000_7400): EN1=1, DHR12R1 = 2978 (~2.40 V)
    a.ldr_lit(0, 0x4000_7400)
    a.movs(1, 1)
    a.str_imm(1, 0, 0x00)      # DAC_CR = EN1
    a.ldr_lit(1, 2978)
    a.str_imm(1, 0, 0x08)      # DAC_DHR12R1 = 2978 -> DOR1 = 2978 (~2.399 V)

    # Hardware ADC1 (0x4001_2400): SQR3=0 (CH0), CR2=ADON
    a.ldr_lit(4, 0x4001_2400)  # r4 = ADC1
    a.movs(1, 0)
    a.str_imm(1, 4, 0x34)      # ADC1_SQR3 = 0 (channel 0)
    a.movs(1, 1)
    a.str_imm(1, 4, 0x08)      # ADC1_CR2 = ADON

    a.ldr_lit(5, 0x0040_0001)  # r5 = SWSTART | ADON
    a.ldr_lit(6, 0x4001_0810)  # r6 = GPIOA_BSRR

    a.label("loop")
    a.str_imm(5, 4, 0x08)      # trigger ADC1 conversion (SWSTART | ADON)

    a.label("wait_eoc")
    a.ldr_imm(0, 4, 0x00)      # ADC1_SR
    a.movs(1, 2)               # EOC = bit 1
    a.tst(0, 1)
    a.beq("wait_eoc")

    a.ldr_imm(0, 4, 0x4C)      # r0 = ADC1_DR (12-bit code; 1.20 V -> ~1489)
    a.ldr_lit(1, 1350)
    a.cmp_reg(0, 1)
    a.blo("fail")
    a.ldr_lit(1, 1650)
    a.cmp_reg(0, 1)
    a.bhi("fail")

    # OK: PA0=1, PA1=0
    a.ldr_lit(1, 0x0002_0001)
    a.str_imm(1, 6, 0)
    a.b("loop")

    a.label("fail")
    # ERR: PA0=0, PA1=1
    a.ldr_lit(1, 0x0001_0002)
    a.str_imm(1, 6, 0)
    a.b("loop")

    code = a.finalize()
    vecs = [0] * (code_base // 4)
    vecs[0] = 0x2000_2000
    vecs[1] = a.labels["reset"] | 1
    out = bytearray()
    for v in vecs:
        out += struct.pack("<I", v)
    out += code
    return bytes(out)




def assemble_stm32f103_pi_regulator() -> bytes:
    """Real STM32F103 closed-loop digital PI regulator:
    - Hardware TIM2 at 10 kHz (PSC=7, ARR=99 @ 8 MHz HSI), initial CCR1=10 (10%).
    - TIM2 IRQ 28: on UIF sets PA1=1 and triggers ADC1 CH0 (SWSTART); on CC1IF clears PA1=0.
    - Main loop: waits for ADC1.SR.EOC, reads ADC1.DR (target=2048 -> 1.65 V),
      updates PI controller:
        err = 2048 - adc
        integrator = clamp(integrator + err, 5<<10, 95<<10)
        duty = clamp((integrator >> 10) + (err >> 6), 5, 95)
        TIM2.CCR1 = duty
    """
    code_base = 0xC0
    a = ThumbAsm(code_base)

    a.label("default_handler")
    a.b("default_handler")

    # TIM2_IRQHandler (IRQ 28, vector 44 @ 0xB0)
    a.label("tim2_irq")
    a.ldr_lit(0, 0x4000_0000)  # TIM2
    a.ldr_imm(1, 0, 0x10)      # TIM2_SR
    a.movs(2, 0)
    a.str_imm(2, 0, 0x10)      # clear TIM2_SR
    a.ldr_lit(0, 0x4001_0810)  # GPIOA_BSRR
    a.movs(2, 1)
    a.tst(1, 2)                # UIF?
    a.beq("tim2_cc1")
    a.movs(2, 2)               # BS1 -> PA1 = 1
    a.str_imm(2, 0, 0)
    # Trigger ADC1 CH0 conversion on each PWM period start
    a.ldr_lit(0, 0x4001_2400)  # ADC1
    a.ldr_lit(2, 0x0040_0001)  # SWSTART | ADON
    a.str_imm(2, 0, 0x08)      # ADC1_CR2
    a.bx_lr()
    a.label("tim2_cc1")
    a.movs(2, 2)
    a.lsls(2, 2, 16)           # BR1 -> PA1 = 0
    a.str_imm(2, 0, 0)
    a.bx_lr()

    # Reset_Handler
    a.label("reset")
    # GPIOA_CRL: PA1 = output 50MHz PP (0x30)
    a.ldr_lit(0, 0x4001_0800)
    a.movs(1, 0x30)
    a.str_imm(1, 0, 0)

    # ADC1: SQR3=0 (CH0), CR2=ADON
    a.ldr_lit(4, 0x4001_2400)  # r4 = ADC1
    a.movs(1, 0)
    a.str_imm(1, 4, 0x34)      # SQR3 = 0
    a.movs(1, 1)
    a.str_imm(1, 4, 0x08)      # CR2 = ADON

    # TIM2: PSC=7 (1 MHz), ARR=99 (10 kHz), CCR1=10 (10% start), PWM1, UIE|CC1IE
    a.ldr_lit(5, 0x4000_0000)  # r5 = TIM2
    a.movs(1, 7)
    a.str_imm(1, 5, 0x28)      # PSC
    a.movs(1, 99)
    a.str_imm(1, 5, 0x2C)      # ARR
    a.movs(1, 10)
    a.str_imm(1, 5, 0x34)      # CCR1 = 10
    a.movs(1, 0x60)
    a.str_imm(1, 5, 0x18)      # CCMR1 (OC1M=110 PWM1)
    a.movs(1, 1)
    a.str_imm(1, 5, 0x20)      # CCER (CC1E=1)
    a.str_imm(1, 5, 0x14)      # EGR (UG=1)
    a.movs(1, 0)
    a.str_imm(1, 5, 0x10)      # SR = 0
    a.movs(1, 3)
    a.str_imm(1, 5, 0x0C)      # DIER = UIE | CC1IE

    # NVIC ISER0: enable TIM2 (IRQ 28)
    a.ldr_lit(0, 0xE000_E100)
    a.ldr_lit(1, 1 << 28)
    a.str_imm(1, 0, 0)

    # Start TIM2 (CR1.CEN = 1)
    a.movs(1, 1)
    a.str_imm(1, 5, 0x00)

    # r6 = integrator (initialized to 10 << 10 = 10240)
    a.ldr_lit(6, 10 << 8)

    a.label("wait_eoc")
    a.ldr_imm(0, 4, 0x00)      # ADC1_SR
    a.movs(1, 2)               # EOC
    a.tst(0, 1)
    a.beq("wait_eoc")

    # r0 = ADC1_DR, r1 = 2048 (1.65 V setpoint), r0 = err = 2048 - adc
    a.ldr_imm(2, 4, 0x4C)      # r2 = adc
    a.ldr_lit(1, 2048)
    a.subs_reg(0, 1, 2)        # r0 = err (signed)

    # integrator = clamp(integrator + err, 5<<10, 95<<10)
    a.adds_reg(6, 6, 0)
    a.ldr_lit(1, 5 << 8)
    a.cmp_reg(6, 1)
    a.bge("int_lo_ok")
    a.mov_low(6, 1)
    a.label("int_lo_ok")
    a.ldr_lit(1, 95 << 8)
    a.cmp_reg(6, 1)
    a.ble("int_hi_ok")
    a.mov_low(6, 1)
    a.label("int_hi_ok")

    # duty = (integrator >> 10) + (err >> 6)
    a.asrs(2, 6, 8)           # r2 = I term
    a.asrs(3, 0, 6)            # r3 = P term
    a.adds_reg(2, 2, 3)        # r2 = duty

    # clamp duty to [5, 95]
    a.movs(1, 5)
    a.cmp_reg(2, 1)
    a.bge("duty_lo_ok")
    a.mov_low(2, 1)
    a.label("duty_lo_ok")
    a.movs(1, 95)
    a.cmp_reg(2, 1)
    a.ble("duty_hi_ok")
    a.mov_low(2, 1)
    a.label("duty_hi_ok")

    a.str_imm(2, 5, 0x34)      # TIM2_CCR1 = duty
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


def run_ngspice(cir_path: Path) -> str:
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = f"{_VIOARM_ROOT / 'target' / 'release'}:" + env.get("LD_LIBRARY_PATH", "")
    env["SPICE_SCRIPTS"] = str(OUT_DIR)
    proc = subprocess.run(
        [str(NGSPICE), "-b", str(cir_path)],
        capture_output=True,
        text=True,
        env=env,
        timeout=60,
    )
    if proc.returncode != 0:
        print("STDOUT:\n", proc.stdout)
        print("STDERR:\n", proc.stderr)
        raise RuntimeError(f"ngspice failed with code {proc.returncode}")
    return proc.stdout + "\n" + proc.stderr


def parse_meas(output: str, name: str) -> float:
    m = re.search(rf"^\s*{re.escape(name)}\s*=\s*([+-]?[0-9.eE+-]+)", output, re.M | re.I)
    if not m:
        print(output)
        raise RuntimeError(f"measurement '{name}' not found in ngspice output")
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

    pwm_bin = OUT_DIR / "stm32f103_pwm_pa0.bin"
    echo_bin = OUT_DIR / "stm32f103_echo_pa0_pa1.bin"
    dac_adc_bin = OUT_DIR / "virtual_dac_adc_verify.bin"
    bor_bin = OUT_DIR / "virtual_vdd_bor.bin"

    pwm_bin.write_bytes(assemble_stm32f103_pwm_pa0())
    echo_bin.write_bytes(assemble_stm32f103_echo_pa0_pa1())
    dac_adc_bin.write_bytes(assemble_virtual_dac_adc_verify())
    bor_bin.write_bytes(assemble_virtual_vdd_boot_latch())

    # ------------------------------------------------------------------
    # Test 1: PWM -> RC low-pass filter
    # ------------------------------------------------------------------
    cir1 = OUT_DIR / "test1_pwm_rc.cir"
    cir1.write_text(f"""* VioARM <-> VioMATRIXC Test 1: STM32F103 PA0 PWM -> RC low-pass filter
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32f103" "{pwm_bin}" "-" "PA0"] delay=1n)
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)

a_mcu null [d_pa0] null mcu
a_dac [d_pa0] [v_pa0] dac1
R1 v_pa0 v_filt 10k
C1 v_filt 0 100n

.tran 5u 6m 0 5u
.meas tran pa0_max MAX v(v_pa0) from=1m to=6m
.meas tran pa0_min MIN v(v_pa0) from=1m to=6m
.meas tran filt_avg AVG v(v_filt) from=5m to=6m
.end
""")
    print("=== Test 1: STM32F103 PA0 PWM -> RC low-pass filter ===")
    out1 = run_ngspice(cir1)
    pa0_max = parse_meas(out1, "pa0_max")
    pa0_min = parse_meas(out1, "pa0_min")
    filt_avg = parse_meas(out1, "filt_avg")
    print(f"  pa0_min  = {pa0_min:.4f} V (expected ~0.0 V)")
    print(f"  pa0_max  = {pa0_max:.4f} V (expected ~3.3 V)")
    print(f"  filt_avg = {filt_avg:.4f} V (expected ~1.65 V)")
    assert pa0_min < 0.1 and pa0_max > 3.2 and 1.50 <= filt_avg <= 1.80
    print("  PASS!\n")

    # ------------------------------------------------------------------
    # Test 2: Closed-loop SPICE PULSE -> PA0 -> STM32F103 -> PA1 -> Rload
    # ------------------------------------------------------------------
    cir2 = OUT_DIR / "test2_gpio_echo.cir"
    cir2.write_text(f"""* VioARM <-> VioMATRIXC Test 2: Closed-loop SPICE -> PA0 -> STM32F103 -> PA1
.model adc1 adc_bridge(in_low=0.8 in_high=2.0)
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32f103" "{echo_bin}" "PA0" "PA1"] delay=1n)
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)

Vstim v_in 0 PULSE(0 3.3 100u 1u 1u 200u 1m)
a_adc [v_in] [d_pa0] adc1
a_mcu [d_pa0] [d_pa1] null mcu
a_dac [d_pa1] [v_out] dac1
Rload v_out 0 10k

.tran 2u 500u 0 2u
.meas tran out_low1 FIND v(v_out) AT=50u
.meas tran out_high FIND v(v_out) AT=200u
.meas tran out_low2 FIND v(v_out) AT=400u
.end
""")
    print("=== Test 2: Closed-loop SPICE -> PA0 -> STM32F103 -> PA1 ===")
    out2 = run_ngspice(cir2)
    out_low1 = parse_meas(out2, "out_low1")
    out_high = parse_meas(out2, "out_high")
    out_low2 = parse_meas(out2, "out_low2")
    print(f"  v(v_out) @ 50us  = {out_low1:.4f} V (expected ~0.0 V)")
    print(f"  v(v_out) @ 200us = {out_high:.4f} V (expected ~3.3 V)")
    print(f"  v(v_out) @ 400us = {out_low2:.4f} V (expected ~0.0 V)")
    assert out_low1 < 0.1 and out_high > 3.2 and out_low2 < 0.1
    print("  PASS!\n")

    # ------------------------------------------------------------------
    # Test 3: Closed-loop Analog DAC (2.4 V) -> SPICE 2:1 Divider (1.2 V) -> ADC -> GPIO
    # ------------------------------------------------------------------
    cir3 = OUT_DIR / "test3_dac_adc_loop.cir"
    cir3.write_text(f"""* VioARM <-> VioMATRIXC Test 3: Closed-loop DAC -> SPICE 2:1 Divider -> ADC
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["virtual" "{dac_adc_bin}" "-" "PA0;PA1"] delay=1n)
.model jit_dac viospice_jit(jit_id="vioarm_dac0")
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)

Vref0 v_zero 0 DC 0
a_mcu null [d_ok d_err] null mcu
a_dac0 [v_zero] v_dac jit_dac
R1 v_dac v_div 10k
R2 v_div 0 10k
a_adc0 [v_div] v_adc_mon jit_adc
Rmon v_adc_mon 0 1Meg

a_ok [d_ok] [v_ok] dac1
a_err [d_err] [v_err] dac1
Rok v_ok 0 10k
Rerr v_err 0 10k

.tran 5u 500u 0 5u
.meas tran dac_v FIND v(v_dac) AT=400u
.meas tran div_v FIND v(v_div) AT=400u
.meas tran ok_v  FIND v(v_ok)  AT=400u
.meas tran err_v FIND v(v_err) AT=400u
.end
""")
    print("=== Test 3: Closed-loop Analog DAC (2.4V) -> SPICE Divider (1.2V) -> ADC ===")
    out3 = run_ngspice(cir3)
    dac_v = parse_meas(out3, "dac_v")
    div_v = parse_meas(out3, "div_v")
    ok_v = parse_meas(out3, "ok_v")
    err_v = parse_meas(out3, "err_v")
    print(f"  v(v_dac) @ 400us = {dac_v:.4f} V (expected ~2.40 V)")
    print(f"  v(v_div) @ 400us = {div_v:.4f} V (expected ~1.20 V)")
    print(f"  v(v_ok)  @ 400us = {ok_v:.4f} V (expected ~3.30 V)")
    print(f"  v(v_err) @ 400us = {err_v:.4f} V (expected ~0.00 V)")
    assert abs(dac_v - 2.40) < 0.05
    assert abs(div_v - 1.20) < 0.05
    assert ok_v > 3.2 and err_v < 0.1
    print("  PASS!\n")

    # ------------------------------------------------------------------
    # Test 4: Power-rail VDD droop -> BOR brownout reset -> recovery
    # ------------------------------------------------------------------
    cir4 = OUT_DIR / "test4_vdd_bor.cir"
    cir4.write_text(f"""* VioARM <-> VioMATRIXC Test 4: SPICE VDD droop -> BOR reset -> recovery
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["virtual" "{bor_bin}" "-" "PA0"] delay=1n)
.model jit_vdd viospice_jit(jit_id="vioarm_vdd")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)

a_mcu null [d_pa0] null mcu
Vdd v_vdd 0 PWL(0 3.3  150u 3.3  180u 1.2  320u 1.2  350u 3.3  500u 3.3)
a_vdd [v_vdd] v_vdd_mon jit_vdd
Rmon v_vdd_mon 0 1Meg
a_dac [d_pa0] [v_pa0] dac1
Rload v_pa0 0 10k

.tran 5u 500u 0 5u
.meas tran vdd_boot  FIND v(v_vdd) AT=100u
.meas tran pa0_boot  FIND v(v_pa0) AT=100u
.meas tran vdd_droop FIND v(v_vdd) AT=250u
.meas tran pa0_droop FIND v(v_pa0) AT=250u
.meas tran vdd_recov FIND v(v_vdd) AT=450u
.meas tran pa0_recov FIND v(v_pa0) AT=450u
.end
""")
    print("=== Test 4: Power-rail VDD Droop (3.3V -> 1.2V -> 3.3V) -> BOR Reset ===")
    out4 = run_ngspice(cir4)
    vdd_boot = parse_meas(out4, "vdd_boot")
    pa0_boot = parse_meas(out4, "pa0_boot")
    vdd_droop = parse_meas(out4, "vdd_droop")
    pa0_droop = parse_meas(out4, "pa0_droop")
    vdd_recov = parse_meas(out4, "vdd_recov")
    pa0_recov = parse_meas(out4, "pa0_recov")
    print(f"  @ 100us (normal):  VDD = {vdd_boot:.2f} V, PA0 = {pa0_boot:.4f} V (expected ~3.3 V)")
    print(f"  @ 250us (droop):   VDD = {vdd_droop:.2f} V, PA0 = {pa0_droop:.4f} V (expected ~0.0 V)")
    print(f"  @ 450us (recover): VDD = {vdd_recov:.2f} V, PA0 = {pa0_recov:.4f} V (expected ~3.3 V)")
    assert pa0_boot > 3.2
    assert pa0_droop < 0.1
    assert pa0_recov > 3.2
    print("  PASS!\n")



    # ------------------------------------------------------------------
    # Test 5: Real STM32F103 Hardware TIM2 PWM (IRQ 28) + EXTI0 Edge (IRQ 6)
    # ------------------------------------------------------------------
    tim_exti_bin = OUT_DIR / "stm32f103_tim2_pwm_exti0.bin"
    tim_exti_bin.write_bytes(assemble_stm32f103_tim2_pwm_exti0())
    cir5 = OUT_DIR / "test5_stm32_tim2_exti0.cir"
    cir5.write_text(f"""* VioARM <-> VioMATRIXC Test 5: STM32F103 TIM2 PWM (25%) + EXTI0 Rising-Edge IRQ
.model adc1 adc_bridge(in_low=0.8 in_high=2.0)
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32f103" "{tim_exti_bin}" "PA0" "PA1;PA2"] delay=1n)
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)

Vtrig v_trig 0 PULSE(0 3.3 1m 1u 1u 2m 10m)
a_adc [v_trig] [d_pa0] adc1
a_mcu [d_pa0] [d_pwm d_ack] null mcu

a_pwm [d_pwm] [v_pwm] dac1
Rpwm v_pwm v_pwm_filt 10k
Cpwm v_pwm_filt 0 100n

a_ack [d_ack] [v_ack] dac1
Rack v_ack 0 10k

.tran 5u 6m 0 5u
.meas tran pwm_avg AVG v(v_pwm_filt) from=4m to=6m
.meas tran ack_pre  FIND v(v_ack) AT=500u
.meas tran ack_post FIND v(v_ack) AT=2m
.end
""")
    print("=== Test 5: STM32F103 Hardware TIM2 PWM (25%) + EXTI0 Edge IRQ ===")
    out5 = run_ngspice(cir5)
    pwm_avg = parse_meas(out5, "pwm_avg")
    ack_pre = parse_meas(out5, "ack_pre")
    ack_post = parse_meas(out5, "ack_post")
    print(f"  v(v_pwm_filt) avg = {pwm_avg:.4f} V (expected ~0.825 V for 25% duty)")
    print(f"  v(v_ack) @ 500us  = {ack_pre:.4f} V (expected ~0.00 V before EXTI0 edge)")
    print(f"  v(v_ack) @ 2ms    = {ack_post:.4f} V (expected ~3.30 V after EXTI0 edge)")
    assert 0.72 <= pwm_avg <= 0.93
    assert ack_pre < 0.1 and ack_post > 3.2
    print("  PASS!\n")

    # ------------------------------------------------------------------
    # Test 6: Real STM32F103 Hardware DAC CH1 -> SPICE 2:1 Divider -> ADC1 CH0
    # ------------------------------------------------------------------
    stm_dac_adc_bin = OUT_DIR / "stm32f103_dac_adc_loop.bin"
    stm_dac_adc_bin.write_bytes(assemble_stm32f103_dac_adc_loop())
    cir6 = OUT_DIR / "test6_stm32_dac_adc.cir"
    cir6.write_text(f"""* VioARM <-> VioMATRIXC Test 6: STM32F103 Hardware DAC CH1 -> SPICE Divider -> ADC1 CH0
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32f103" "{stm_dac_adc_bin}" "-" "PA0;PA1"] delay=1n)
.model jit_dac viospice_jit(jit_id="vioarm_dac0")
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)

Vref0 v_zero 0 DC 0
a_mcu null [d_ok d_err] null mcu
a_dac0 [v_zero] v_dac jit_dac
R1 v_dac v_div 10k
R2 v_div 0 10k
a_adc0 [v_div] v_adc_mon jit_adc
Rmon v_adc_mon 0 1Meg

a_ok [d_ok] [v_ok] dac1
a_err [d_err] [v_err] dac1
Rok v_ok 0 10k
Rerr v_err 0 10k

.tran 5u 500u 0 5u
.meas tran dac_v FIND v(v_dac) AT=400u
.meas tran div_v FIND v(v_div) AT=400u
.meas tran ok_v  FIND v(v_ok)  AT=400u
.meas tran err_v FIND v(v_err) AT=400u
.end
""")
    print("=== Test 6: STM32F103 Hardware DAC CH1 (2.4V) -> SPICE Divider (1.2V) -> ADC1 CH0 ===")
    out6 = run_ngspice(cir6)
    dac6 = parse_meas(out6, "dac_v")
    div6 = parse_meas(out6, "div_v")
    ok6 = parse_meas(out6, "ok_v")
    err6 = parse_meas(out6, "err_v")
    print(f"  v(v_dac) @ 400us = {dac6:.4f} V (expected ~2.40 V)")
    print(f"  v(v_div) @ 400us = {div6:.4f} V (expected ~1.20 V)")
    print(f"  v(v_ok)  @ 400us = {ok6:.4f} V (expected ~3.30 V)")
    print(f"  v(v_err) @ 400us = {err6:.4f} V (expected ~0.00 V)")
    assert abs(dac6 - 2.40) < 0.05
    assert abs(div6 - 1.20) < 0.05
    assert ok6 > 3.2 and err6 < 0.1
    print("  PASS!\n")



    # ------------------------------------------------------------------
    # Test 7: Closed-loop STM32F103 PI Regulator (TIM2 PWM + ADC1 Feedback)
    #         Regulating RC plant to 1.65 V across a 2 kOhm load step at 4 ms
    # ------------------------------------------------------------------
    pi_bin = OUT_DIR / "stm32f103_pi_regulator.bin"
    pi_bin.write_bytes(assemble_stm32f103_pi_regulator())
    cir7 = OUT_DIR / "test7_stm32_pi_regulator.cir"
    cir7.write_text(f"""* VioARM <-> VioMATRIXC Test 7: Closed-loop STM32F103 PI Regulator + Load Step
.model mcu d_cosim(simulation="{SHIM_SO}"
+ lib_args=["stm32f103" "{pi_bin}" "-" "PA1"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)
.model sw_load sw(vt=1.5 vh=0.1 ron=1 roff=1e9)

a_mcu null [d_pwm] null mcu
a_pwm [d_pwm] [v_pwm] dac1

* RC plant (R=1k, C=1u -> tau=1ms, low ripple) with 2k load step switched in at t=6ms
Rs v_pwm v_out 1k
Cout v_out 0 1u
Vctrl v_ctrl 0 PWL(0 0  5.99m 0  6.01m 3.3  12m 3.3)
Sload v_out v_sw v_ctrl 0 sw_load
Rload v_sw 0 2k

* Analog feedback into STM32F103 ADC1 CH0
a_adc0 [v_out] v_adc_mon jit_adc
Rmon v_adc_mon 0 1Meg

.tran 5u 12m 0 5u
.meas tran vout_noload AVG v(v_out) from=5m to=5.9m
.meas tran pwm_noload  AVG v(v_pwm) from=5m to=5.9m
.meas tran vout_loaded AVG v(v_out) from=10.5m to=12m
.meas tran pwm_loaded  AVG v(v_pwm) from=10.5m to=12m
.end
""")
    print("=== Test 7: Closed-loop STM32F103 PI Regulator (TIM2 PWM + ADC1 + 2k Load Step) ===")
    out7 = run_ngspice(cir7)
    vout_nl = parse_meas(out7, "vout_noload")
    pwm_nl = parse_meas(out7, "pwm_noload")
    vout_ld = parse_meas(out7, "vout_loaded")
    pwm_ld = parse_meas(out7, "pwm_loaded")
    duty_nl = 100.0 * pwm_nl / 3.3
    duty_ld = 100.0 * pwm_ld / 3.3
    print(f"  Unloaded (5.0-5.9ms): Vout = {vout_nl:.4f} V (target 1.65 V), PWM duty = {duty_nl:.1f}% (expected ~50%)")
    print(f"  2k Load  (10.5-12ms): Vout = {vout_ld:.4f} V (target 1.65 V), PWM duty = {duty_ld:.1f}% (expected ~75%)")
    assert abs(vout_nl - 1.65) < 0.08
    assert abs(vout_ld - 1.65) < 0.08
    assert 44.0 <= duty_nl <= 56.0
    assert 68.0 <= duty_ld <= 82.0
    print("  PASS!\n")


if __name__ == "__main__":
    main()
