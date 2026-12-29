# Introduction

VioARM is a deterministic, soundness-first ARM Cortex-M instruction-set simulator
written in Rust. It executes ARMv6-M, ARMv7-M, ARMv7E-M (DSP), and ARMv8-M
(Cortex-M23/M33 baseline & mainline) firmware—including FPv4-SP and Cortex-M7
`FPv5-D16` floating-point support—with typed errors and zero `unsafe` in the
workspace core. Peripheral and memory maps are generated from CMSIS-SVD files
across 45 donors and 577 D-names covering both STM32 and TI Tiva C
(`tm4c123*`/`tm4c129*`) families.

The CPU core, DSP, and FPU semantics are checked instruction-by-instruction
against `qemu-system-arm` (`7.2.22`, `8.2.2`, and `10.2.1`) via a differential
conformance suite. VioARM includes a GDB Remote Serial Protocol server
(compatible with GDB 13 `qXfer`), an opt-in translated-block JIT engine
(`--features jit`), and a C ABI / XSPICE co-simulation bridge (`vioarm-cosim`)
for coupled mixed-signal simulation with VioMATRIXC.
