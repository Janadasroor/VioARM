# VioARM

An ARM Cortex-M instruction-set simulator written in Rust. VioARM executes
ARMv6-M, ARMv7-M, ARMv7E-M, and ARMv8-M (Cortex-M0/M0+/M3/M4/M7/M23/M33) firmware
with a soundness-first design: every illegal or impossible state is a typed error,
never silent undefined behavior, and execution is deterministic.

The integer core, ARMv7E-M DSP extension, and FPU (FPv4-SP and FPv5-D16) are
validated instruction-by-instruction against `qemu-system-arm` (oracle versions
`7.2.22`, `8.2.2`, and `10.2.1`) by a differential conformance suite.

## Features

- ARMv6-M, ARMv7-M (Cortex-M3/M4), ARMv7E-M DSP, Cortex-M7 (`FPv5-D16`), and
  ARMv8-M (Cortex-M23/M33 baseline & mainline) execution with broad Thumb-2 coverage.
- FPv4-SP (M4F) and FPv5-D16 (M7/M33) VFP, including M-profile FP context
  switching: FPCCR ASPEN/LSPEN/LSPACT, FPCAR, FPDSCR, CONTROL.FPCA, extended
  exception frames, and lazy stacking.
- Exceptions: vector-table entry, EXC_RETURN (basic and FP-carrying), SVC,
  fault escalation to HardFault, lockup on double fault, PRIMASK, FAULTMASK,
  BASEPRI, and IT blocks.
- Board models spanning STM32, TI Tiva C (`tm4c123*`/`tm4c129*`), Raspberry Pi Pico
  (`rp2040`/`pico`), Raspberry Pi Pico 2 (`rp2350`/`pico2`, Cortex-M33 + FPv5 @ 150 MHz),
  Nordic nRF52840 (`nrf52840`/`nano33ble`/`feather_nrf52840`/`nrf52840_dk`),
  and Arduino UNO R4 (`ra4m1`/`uno_r4`/`uno_r4_minima`/`uno_r4_wifi`): 49 SVD donors,
  577 D-names, and 523 boards (plus a generic virtual board), covering SCB, NVIC,
  SysTick, GPIO, RCC/SYSCTL/CLOCK/SYSTEM, USART/UART/SCI, timers/PWM/GPT/AGT, EXTI/GPIOTE/ICU,
  ADC/SAADC/ADC140, DAC/DAC12, SPI/SPIM/QSPI, I2C/TWIM/IIC, CAN/FDCAN, USB, ETH/EMAC,
  PPI, WDT/WATCHDOG, RTC, flash/XIP controllers, and DMA/uDMA/EasyDMA.
- SPICE co-simulation (`vioarm-cosim` C ABI + VioMATRIXC XSPICE shim), with
  300 co-sim examples and Projects 1–13.
- Opt-in translated-block JIT engine (`--features jit`, default off) backed by
  `vioarm-jit-call`.
- Raw, ELF32, and Intel HEX image loaders with strict validation.
- A GDB Remote Serial Protocol server for `arm-none-eabi-gdb` (including GDB 13
  `qXfer` compatibility).

## Workspace layout

| Crate               | Role                                                              |
| ------------------- | ----------------------------------------------------------------- |
| `vioarm-core`       | Simulator core: CPU, memory, devices, loaders. No runtime deps.   |
| `vioarm-svd`        | SVD-driven register-table code generation.                        |
| `vioarm-svd-tables` | Generated register/peripheral tables for all 49 SVD donors.       |
| `vioarm-jit-call`   | Trampoline helper crate for the opt-in translated-block JIT.      |
| `vioarm-cosim`      | C ABI / XSPICE co-simulation bridge for VioMATRIXC.               |
| `vioarm-cli`        | CLI runner: `run`, `record`, `replay`, `trace`, `benchmark`, `info`, `boards`, `docs`, `debug`, `gdb`. |
| `vioarm-gdb`        | GDB Remote Serial Protocol server.                                |
| `vioarm-qemu`       | Differential conformance harness against `qemu-system-arm`.       |
| `xtask`             | Workspace automation tasks (e.g., `cargo xtask packs`).           |

## Building

The workspace builds on Rust 1.83 or newer (MSRV `1.83`, per `Cargo.toml`).

```sh
cargo build --workspace
```

To build with the opt-in JIT engine:

```sh
cargo build -p vioarm-cli --features jit
```

## Running firmware

Run an ELF, Intel HEX, or raw binary image on any board (primary subcommands:
`run`, `record`, `replay`, `trace`, `benchmark`, `info`, `boards`, `docs`,
`debug`, `gdb`):

```sh
# An ELF on the STM32F103 board
cargo run -p vioarm-cli -- run --board stm32f103 firmware.elf

# A raw image on an STM32F103 board at the flash base
cargo run -p vioarm-cli -- run --board stm32f103 --base 0x08000000 image.bin

# Print a per-step register trace
cargo run -p vioarm-cli -- trace --board stm32f103 firmware.elf

# Print the image layout and exit
cargo run -p vioarm-cli -- info firmware.elf

# List boards, pin catalogs, or built-in docs topics
cargo run -p vioarm-cli -- boards
cargo run -p vioarm-cli -- boards --pins stm32f103
cargo run -p vioarm-cli -- docs cosim
```

The machine halts with a typed cause (`CycleBudgetExhausted`, faults, or a
reserved/unimplemented instruction) and prints the final register state.
UART-Tx output is drained and printed on exit.

### Debugging with GDB

Serve the machine to GDB over the Remote Serial Protocol:

```sh
cargo run -p vioarm-cli -- gdb --board stm32f103 --port 3333 firmware.elf
```

Then attach from GDB:

```text
target remote :3333
```

## Testing

```sh
cargo test --workspace
```

The suite includes unit tests, end-to-end images, firmware compiled with clang
in-test, and the differential conformance tests. The conformance suite runs
when `qemu-system-arm` (`7.2.22`, `8.2.2`, or `10.2.1`) is available on `PATH`
and skips gracefully otherwise; the clang-compiled firmware tests skip when
clang is not installed.

```sh
# Run the conformance suite only
cargo test -p vioarm-qemu --test conformance
```

## Known limitations

- Cycle timing: `DWT_CYCCNT` counts TRM `cyccnt` (per-opcode CPI + `FLASH_ACR` `LATENCY` `WS`), `WFI`/`WFE`/`SEV` sleep/event modeled; `cycles` stays `1c/insn` for compat.
- `HFSR.FORCED` at bit 30 and `SHCSR` `*ACT` zero to match QEMU oracle.
- STM32H743 (Cortex-M7 `FPv5-D16`): `RCC` `HSEON→HSERDY`/`PLL1-3`, `FLASH` `ACR` `LATENCY`, `PWR` `CR1/CR3` synthesize; `FMC`, `QUADSPI`, `FDCAN1/2`, `LTDC`, `DMA2D`, `DMAMUX1/2`, and `SDMMC1` (via `SDIO`) are behavioral models (not `NoBehavior` stubs), with ext `SDRAM 0xC0000000`/`QSPI 0x90000000` always-mapped (`QSPI` not yet `CR.EN` gated; `AXI` interconnect matrix remains a latch; `OCTOSPI2` is `H723`-only).
- STM32F107 Ethernet/USB/CAN and STM32F407 CCM RAM are modeled; F1 main flash `0x0800_0000` is a gated store (`0x0000_0000` alias ungated), F407 flash at `0x40023C00` shares the gate. DMA `PL` arbitration, `PSIZE`/`MSIZE`, `PINC`/`MINC`, and TIM/ADC/SPI/USART DMA request lines are modeled; burst/FIFO modes are not.
- Double-precision `UNDEFINED` on `FPv4-SP` (M4F) except `D↔S` alias moves/loads; full `FPv5-D16` arithmetic on `M7/H743` and compatible cores.

See `docs/src/cosim.md` for SPICE co-simulation details and `roadmap.md` for the full inventory and development plan.

## License

MIT. See `LICENSE`.