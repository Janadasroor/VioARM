# Getting Started

Requires Rust **1.83** or newer (MSRV `1.83`, matching `Cargo.toml`).

`run` and `gdb` take a positional `<IMAGE>` path (`.bin`, `.elf`, or `.hex` auto-detected):

```bash
# STM32 (Cortex-M3)
cargo run -p vioarm-cli -- run --board stm32f103 firmware.elf
cargo run -p vioarm-cli -- gdb --board stm32f103 --port 3333 firmware.elf

# TI Tiva C (TM4C123 / TM4C129)
cargo run -p vioarm-cli -- run --board tm4c123gh6pm firmware.elf
cargo run -p vioarm-cli -- run --board tm4c1294ncpdt firmware.elf

# ARMv8-M (Cortex-M33)
cargo run -p vioarm-cli -- run --board stm32u575 firmware.elf
```

## Discovering boards, pins, and docs

```bash
cargo run -p vioarm-cli -- boards
cargo run -p vioarm-cli -- boards --pins stm32f103
cargo run -p vioarm-cli -- docs cosim
```

Example boards: `stm32f103` (F1), `stm32f107` (F107), `stm32f407` (F4), `stm32h743` (H7), `stm32f072` (F0), `stm32u575` / `stm32l552` / `stm32h563` (M33), `tm4c123gh6pm` / `tm4c1294ncpdt` (TI Tiva C).

For SPICE / VioMATRIXC co-simulation, see [`cosim.md`](cosim.md).
