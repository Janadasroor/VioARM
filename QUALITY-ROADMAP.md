# VioARM & VioMATRIXC Parent Quality Roadmap (Main Tree)

This document is the **parent bug-prevention and accuracy roadmap** for **VioARM** and **VioMATRIXC**. Its goal is to make bugs rare by shifting from reactive auditing to structural prevention: every invariant has a single authoritative owner, every fix lands in its exact architectural layer, and every regression class is locked down by automated oracles and CI gates.

## 1. Architectural Rule: Every Fix in Its Exact Layer

Never patch around a symptom in a downstream layer. Every bug class belongs to one authoritative owner:

| Bug Class | Owning Layer (Single Source of Truth) | Never Patch Here Instead |
|---|---|---|
| Instruction encoding, immediate decode (`LSR`/`ASR #0 -> 32`), register bounds | `vioarm-core/src/cpu/decode16.rs`, `decode32.rs` | `cpu/mod.rs` execution arms or `disas.rs` alone |
| Architectural semantics (flags, `APSR.V`, `ITSTATE`, faults, `MSPLIM`, `EXC_RETURN`) | `vioarm-core/src/cpu/mod.rs`, `cpu/fpu.rs` | `jit/templates_*.rs` workarounds without matching interpreter |
| Native codegen, register allocation, host ABI, flag merge, TLB fast-path | `vioarm-core/src/jit/{templates_x64,templates_aarch64,native,tlb,runner}.rs`, `vioarm-jit-call` | Disabling JIT for a case without fixing the invariant |
| Memory routing, bit-band, flash/QSPI gates, whole-page TLB eligibility | `vioarm-core/src/mem/system.rs`, `device/scb.rs`, `device/nvic.rs` | Individual peripheral `read`/`write` handlers |
| Register offsets, reset values, RO/WO/W1C access masks | `vioarm-svd` / `vioarm-svd-tables` (generated, never hand-edited) | Hardcoded magic offsets in peripheral drivers |
| Peripheral state machines, DMA, FIFO, timer/ADC/CAN/UART timing | `vioarm-core/src/device/{stm32,rp2040,nrf52,ra4m1,ti}/*` | Board wiring in `board.rs` or cosim test timing tweaks |
| Host FFI lifecycle, handle safety, C header parity | `vioarm-cosim/src/{lib,handle}.rs` + `cbindgen` | Ad-hoc guards only in `vioarm_xspice_shim.c` |
| SPICE matrix/XSPICE callbacks, thread-safe JIT registry | `VioMATRIXC/src/{viospice_bridge.c,xspice/icm/*}` | Retries or silent clamps in Rust cosim wrappers |

---

## 2. Master Roadmap Tree

### Branch 1 — CPU, FPU & ISA Accuracy (Oracle-Locked)

**Goal:** Zero semantic drift against ARMv6-M, ARMv7-M, ARMv8-M (Baseline/Mainline), FPv4-SP, and FPv5-DP.

- [x] **1.1 Expand `vioarm-qemu` differential conformance** beyond the baseline 84 tests to lock down every past P0/P1 class:
  - `LSR`/`ASR #0 -> 32` across Thumb-16 `ShiftImm` and Thumb-2 `DpReg`, vs. register-controlled `ShiftReg` by `0`.
  - `APSR.V` preservation across all logical, shift, move, and multiply instructions.
  - VFP double-precision (`VFMS`/`VFNMA`/`VFNMS.F64`, `VSQRT.F64` across all 4 `FPSCR` `RoundMode`s + subnormals + NaN/Inf/signed-zero, `VSEL`, 4-byte aligned `VPUSH`/`VPOP`/`VLDM`/`VSTM`, `VMOV` bounds).
  - ARMv8-M TrustZone & stack limits (`MSPLIM`/`PSPLIM` on `PUSH.W`/`STMDB`/`BLXNS`/exception entry, `SAU`/`TT`, `PMSAv8` `MAIR`/`HFNMIENA`, `EXC_RETURN` + `ITSTATE` interaction).
- [x] **1.2 Decoder–Disassembler–Executor parity tests**: Fuzz random valid and boundary 16-bit/32-bit opcodes and assert `decode` never panics, `disas` formats cleanly, and illegal encodings (`n == 0`, `vd + n > 32/16`, `vm >= 31`, reserved sysregs) fail consistently.
- [x] **1.3 Host-FPU independence invariant (`cpu/fpu.rs`)**: Keep all soft-float core ops (including `sqrt_f64`) strictly integer-based (`u64`/`u128`) so C/XSPICE host FPU flags or rounding modes (`FE_UPWARD`, etc.) can never perturb guest IEEE-754 results.

### Branch 2 — Native JIT Equivalence & Host-ABI Safety

**Goal:** Native JIT output is bit-for-bit and cycle-for-cycle indistinguishable from the interpreter on both x86_64 and AArch64.

- [x] **2.1 Interpreter-as-Oracle fuzzing (`jit_fuzz`)**:
  - Gate every JIT PR on `FUZZ_TRIALS=2000` and run `FUZZ_TRIALS=50000` nightly.
  - Expand fuzzer generators to cover: `ShiftReg` across counts `0`, `1..31`, `32`, `33..255`; chained cross-page side-exits (`EXIT_MMIO`, `EXIT_POP_BRANCH`, `EXIT_HALT`); `IT` blocks ending in branches/`EXC_RETURN`; self-modifying code; and MPU region transitions.
- [x] **2.2 x86_64 / AArch64 lockstep parity**: Maintain a shared template conformance checklist so any fix in `templates_x64.rs` (register clobbers, `movzx` zero-extension, `BLX` even-target `LR`, flag merge) is verified and mirrored in `templates_aarch64.rs` in the same commit.
- [x] **2.3 Host ABI & callee-saved register contract (`vioarm-jit-call`)**:
  - Add callee-saved register canary tests across every JIT exit path (normal, chained, side-exit, callout, halt) for both SysV AMD64 and Win64 ABI.
  - Document and assert every `[rsp + N]` stack-frame slot in `native.rs` to prevent silent slot aliasing.
- [x] **2.4 Budget & link-slot lifecycle invariants**: Property-test `step_tb_block` budget save/restore, `LinkSlot` invalidation on eviction/SMC/config-epoch bump, and `TbKey`/`LinkKey` axis isolation (`it_entry`, privilege, security state, MPU epoch).

### Branch 3 — Memory Bus, MPU/SCB/NVIC & Byte-Lane Semantics

**Goal:** Eliminate silent memory corruption, stale TLB/cache state, and byte-vs-word peripheral mismatches.

- [ ] **3.1 Whole-page TLB safety invariant**: Property-test `SystemMemory::translate` and `Scb::mpu_page_uniform` across arbitrary 32-byte MPU regions, subregions, PMSAv8 regions, bit-band aliases, disabled/enabled QSPI windows, and sub-4 KiB MMIO windows — asserting no non-uniform page ever enters the fast TLB.
- [ ] **3.2 Byte-lane write idempotency audit**: Test every side-effecting peripheral register (FIFO acknowledges such as `FDCAN RXF0A`/`RXF1A`, W1C status registers, trigger/command registers) under 32-bit `write_word` (4 sequential byte writes), 16-bit halfword writes, and 8-bit byte writes so byte-lane replay cannot double-trigger or corrupt state.
- [ ] **3.3 Deterministic Reset, Snapshot & Replay contract**:
  - Mutate CPU + FPU + SCB + NVIC + `AnalogBusState` + mailboxes + peripherals, call `reset()`, and assert byte-identical state to a fresh machine (including `config_epoch` bump).
  - Assert `snapshot -> restore` and `replay` produce byte-identical traces under both interpreter and JIT modes.

### Branch 4 — Peripheral & SVD Datasheet Fidelity

**Goal:** Every peripheral matches its RM/datasheet register map, reset state, IRQ gating, and boundary behavior.

- [ ] **4.1 Standard Peripheral Conformance Contract** (applied across `device/{stm32,rp2040,nrf52,ra4m1,ti}`):
  - Out-of-window addresses return reserved/default without panic.
  - Reset values and RO/WO/W1C masks match SVD tables.
  - Disabled peripheral ignores triggers and raises no IRQs.
  - IRQ lines are strictly gated by enable/mask bits and clear properly on W1C or hardware clear sequences.
  - Stale or out-of-range FIFO/buffer indices fail safely without draining valid entries or panicking.
- [ ] **4.2 Family-focused deep verification tracks** (tracked under `audits/`):
  - **STM32**: Center-aligned timer `CMS`/`CCxIF`, FDCAN FIFO/filter/error-recovery, DMA/DMA_F4 `DBM`/`HTIF`/`MEM2MEM`, ADC injected/regular/dual/overrun, SPI 16-bit/CRC, USART DMA gating.
  - **RP2040 / RP2350**: PIO state machines, SIO spinlocks/divider/interp, DMA chaining, ADC_CS/FIFO, TrustZone/M33 wiring.
  - **nRF52840 / RA4M1 / TI TM4C**: EasyDMA/SHORTS (`ENDRX_STARTRX`/`STOPRX`), ICU/IELSR/DMAC, TM4C SysCtl/UART/uDMA/EMAC.
- [ ] **4.3 SVD table determinism**: Never hand-edit `vioarm-svd-tables/src/*.rs`; enforce `xtask` SVD determinism in CI.

### Branch 5 — Co-Simulation, FFI/ABI & VioMATRIXC Hardening

**Goal:** Memory-safe, race-free, deterministic co-simulation across Linux, macOS, and Windows.

- [ ] **5.1 VioARM C ABI (`vioarm-cosim`)**:
  - Keep `cbindgen` header sync (`vioarm_cosim_abi.h`) mandatory in CI.
  - Test every `extern "C"` entry point with NULL pointers, zero lengths, invalid UTF-8, concurrent thread contention (`try_claim`), and destroy-while-busy.
  - Replace single-global `g_active_ctx` in `vioarm_xspice_shim.c` with per-instance context routing so multiple simultaneous MCUs in one SPICE netlist cannot interleave.
- [ ] **5.2 VioMATRIXC (`ngspice` fork)**:
  - Add an AddressSanitizer + UndefinedBehaviorSanitizer (`-fsanitize=address,undefined`) CI test covering `viospice_bridge.c`, `viospice_jit`, and `d_cosim` with edge-case inputs (NULL ports/params, >64 inputs heap fallback, V1/V2 no-op callbacks, concurrent registry access).
  - Add a Windows MinGW/MSVC CI build check to continuously verify the `SRWLOCK` path in `viospice_bridge.c` and DLL symbol lookup in `viospice_jit`.
- [ ] **5.3 Protocol & tooling (`vioarm-gdb`, `semihost`, `hooks`)**:
  - Fuzz `vioarm-gdb` RSP packet parser (`read_packet` + `Session::handle`) with malformed hex checksums, `no_ack` mode, truncated writes, and oversized frames.
  - Run `cargo-fuzz` targets under `fuzz/` on a scheduled weekly workflow.

### Branch 6 — Automated CI Gates & Anti-Regression Workflow

**Goal:** Catch bugs before merge, not after.

- [ ] **6.1 Mandatory PR Gates (`ci.yml`)**:
  - `cargo fmt --check` and `cargo clippy --workspace --all-targets -- -D warnings`.
  - MSRV `1.83.0` compilation check (prevents accidental 1.84+ stdlib regressions).
  - Full workspace `cargo test` (`vioarm-jit-call`, `vioarm-core --features jit`, `vioarm-qemu`, `vioarm-cosim`, `vioarm-gdb`, `vioarm-cli`).
  - `FUZZ_TRIALS=2000 cargo test -p vioarm-core --features jit --test jit_fuzz`.
  - `vioarm-svd` determinism check + `cbindgen` header sync check.
- [ ] **6.2 Nightly / Scheduled Deep Gates**:
  - `FUZZ_TRIALS=50000` JIT differential fuzzing + `cargo-fuzz` (decoder, loader, GDB RSP, snapshot).
  - VioMATRIXC ASan/UBSan C/XSPICE build & test + representative closed-loop cosim suite.
  - Cross-target build check (`aarch64-unknown-linux-gnu` and `x86_64-pc-windows-gnu`) so AArch64 JIT and Win64 ABI/SRWLOCK paths never bit-rot.

---

## 3. Standard 5-Step Fix Protocol

Every bug fix committed to VioARM or VioMATRIXC must follow this sequence:

1. **Reproduce with a minimal failing test first** in the exact owning crate/module.
2. **Fix at the single source of truth** (see Section 1) — never via a downstream band-aid.
3. **Audit symmetric siblings** before committing (e.g., `x64` <-> `aarch64`, Thumb-16 <-> Thumb-2, `RXF0A` <-> `RXF1A`, `cfunc.mod` <-> `cfunc.c`, `disas.rs` <-> `decode*.rs`).
4. **Verify against oracles**: `vioarm-qemu` (ISA/FPU/MPU), `jit_fuzz` (JIT), `clippy -D warnings` + MSRV 1.83, and ASan/UBSan (C/XSPICE).
5. **Document non-obvious invariants** in a concise inline comment (e.g., byte-lane idempotency or host-FPU independence) so future refactors cannot accidentally regress them.
