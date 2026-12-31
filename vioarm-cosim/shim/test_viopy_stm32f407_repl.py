#!/usr/bin/env python3
"""Interactive live test of VioPy 0.2 USART1 REPL on STM32F407 via libvioarm_cosim.so."""

import ctypes
import subprocess
import sys
import tempfile
from pathlib import Path

SHIM_DIR = Path(__file__).resolve().parent
FW_DIR = SHIM_DIR / "fw"
VIOARM_ROOT = SHIM_DIR.parent.parent
LIB_PATH = VIOARM_ROOT / "target/release/libvioarm_cosim.so"


def build_repl(build_dir: Path) -> Path:
    elf = build_dir / "stm32f407_viopy_repl.elf"
    subprocess.run(
        [
            "arm-none-eabi-g++",
            "-mcpu=cortex-m4",
            "-mthumb",
            "-mfpu=fpv4-sp-d16",
            "-mfloat-abi=hard",
            "-O2",
            "-std=c++17",
            "-fno-exceptions",
            "-fno-rtti",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            f"-T{FW_DIR / 'stm32f407_viopy.ld'}",
            str(FW_DIR / "stm32f407_viopy_repl.cpp"),
            "-o",
            str(elf),
        ],
        check=True,
    )
    subprocess.run(["arm-none-eabi-size", str(elf)], check=True)
    return elf


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="viopy_repl_") as tmp:
        fw = build_repl(Path(tmp)).read_bytes()

    lib = ctypes.CDLL(str(LIB_PATH))
    lib.vioarm_cosim_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_uint32, ctypes.c_uint32]
    lib.vioarm_cosim_create.restype = ctypes.c_void_p
    lib.vioarm_cosim_destroy.argtypes = [ctypes.c_void_p]
    lib.vioarm_cosim_step_duration.argtypes = [ctypes.c_void_p, ctypes.c_double]
    lib.vioarm_cosim_step_duration.restype = ctypes.c_int32
    lib.vioarm_cosim_inject.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
    lib.vioarm_cosim_inject.restype = ctypes.c_int32
    lib.vioarm_cosim_drain.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t)]
    lib.vioarm_cosim_drain.restype = ctypes.c_int32
    lib.vioarm_cosim_set_external_voltage.argtypes = [ctypes.c_void_p, ctypes.c_uint8, ctypes.c_double]
    lib.vioarm_cosim_set_external_voltage.restype = ctypes.c_int32
    lib.vioarm_cosim_pin_get.argtypes = [ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8, ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint32)]
    lib.vioarm_cosim_pin_get.restype = ctypes.c_int32

    h = lib.vioarm_cosim_create(b"stm32f407", fw, len(fw), 0, 0)
    assert h, "vioarm_cosim_create(stm32f407) failed"

    # Inject 2.475 V on ADC1 CH0 so Python `adc_mv(0)` reads live hardware voltage.
    assert lib.vioarm_cosim_set_external_voltage(h, 0, 2.475) == 0

    def drain() -> str:
        buf = ctypes.create_string_buffer(4096)
        n = ctypes.c_size_t(0)
        rc = lib.vioarm_cosim_drain(h, b"usart1", buf, len(buf), ctypes.byref(n))
        assert rc == 0
        return buf.raw[:n.value].decode("utf-8", errors="replace")

    def send_cmd(cmd: str, step_ms: float = 10.0) -> str:
        # STM32F407 USART1 has a 1-byte RDR (no RX FIFO): stream 1 byte per 100 us (~115200 baud).
        for ch in (cmd + "\n").encode("utf-8"):
            b = bytes([ch])
            assert lib.vioarm_cosim_inject(h, b"usart1", b, 1) == 0
            assert lib.vioarm_cosim_step_duration(h, 100e-6) == 0
        assert lib.vioarm_cosim_step_duration(h, step_ms * 1e-3) == 0
        return drain()

    assert lib.vioarm_cosim_step_duration(h, 0.015) == 0
    transcript = drain()

    commands = [
        "2 + 3 * 4",
        "10.0 / 4.0",
        "led(12, 1)",
        "hex(mem32_read(0x40020C14))",          # GPIOD.ODR -> 0x00001000
        "mem32_write(0x40020C18, 1 << 14)",     # GPIOD.BSRR -> PD14 ON
        "hex(mem32_read(0x40020C14))",          # GPIOD.ODR -> 0x00005000
        "adc_mv(0)",                            # Live 2475.0 mV on ADC1 CH0
        "s = 0",
        "for i in range(1, 11):",
        "    s = s + i * i",
        "",
        "print('sum_sq =', s)",
        "quit()",
    ]

    for cmd in commands:
        transcript += cmd + "\n"
        transcript += send_cmd(cmd)

    print("=== LIVE STM32F407 USART1 REPL TRANSCRIPT ===")
    print(transcript)

    for pin in (12, 14):
        lvl, drv, mode = ctypes.c_uint8(), ctypes.c_uint8(), ctypes.c_uint32()
        assert lib.vioarm_cosim_pin_get(h, 3, pin, ctypes.byref(lvl), ctypes.byref(drv), ctypes.byref(mode)) == 0
        assert drv.value == 1 and lvl.value == 1, f"PD{pin} expected HIGH, got drv={drv.value} lvl={lvl.value}"

    assert "14\n" in transcript
    assert "2.500\n" in transcript
    assert "0x00001000\n" in transcript
    assert "0x00005000\n" in transcript
    assert "2474." in transcript or "2475." in transcript
    assert "sum_sq = 385\n" in transcript
    assert "Bye!\n" in transcript

    lib.vioarm_cosim_destroy(h)
    print("PASS: Live interactive VioPy USART1 REPL + mem32_read/write + ADC + GPIOD verified on STM32F407!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
