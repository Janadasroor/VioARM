//! End-to-end machine tests: build an image, boot, run, inspect state.
//!
//! All instruction byte sequences are verified against
//! `llvm-mc -triple=thumbv6m-none-eabi`.

use std::fmt::Write as _;

use vioarm_core::error::HaltCause;
use vioarm_core::loader::{load_flat, load_hex};
use vioarm_core::machine::Machine;
use vioarm_core::mem::bus::Bus;
use vioarm_core::mem::flat::FlatMemory;
use vioarm_core::mem::system::SystemMemory;

const FLASH: u32 = 0x0000_0000;
const RAM: u32 = 0x2000_0000;
const ENTRY: u32 = 0x0000_0010;
const INIT_SP: u32 = 0x2000_8000;

/// Boot `code` at ENTRY, with a reset vector table above it.
fn boot(code: &[u8]) -> Machine<FlatMemory> {
    let mut m = Machine::new(FlatMemory::with_layout(&[FLASH, RAM], &[0x10000, 0x10000]));
    m.load_image(&load_flat(ENTRY, code));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, INIT_SP).unwrap();
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap();
    }
    m.reset().expect("reset from vector table");
    m
}

/// Boot `code` at ENTRY on an ARMv7-M (Cortex-M3/M4) core.
fn boot_v7m(code: &[u8]) -> Machine<FlatMemory> {
    let mut m = Machine::armv7m(FlatMemory::with_layout(&[FLASH, RAM], &[0x10000, 0x10000]));
    m.load_image(&load_flat(ENTRY, code));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, INIT_SP).unwrap();
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap();
    }
    m.reset().expect("reset from vector table");
    m
}

/// Boot with a full vector table: SP at 0, reset at +4, NMI at +8, and a
/// `HardFault` vector at +12 pointing at `hardfault`.
fn boot_with_vectors(
    reset: &[u8],
    hardfault: &[u8],
    code_addr: u32,
    hf_addr: u32,
) -> Machine<FlatMemory> {
    let mut m = Machine::new(FlatMemory::with_layout(&[FLASH, RAM], &[0x10000, 0x10000]));
    m.load_image(&load_flat(code_addr, reset));
    m.load_image(&load_flat(hf_addr, hardfault));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, INIT_SP).unwrap();
        mem.write_word(FLASH + 4, code_addr | 1).unwrap();
        mem.write_word(FLASH + 8, 0).unwrap();
        mem.write_word(FLASH + 12, hf_addr | 1).unwrap();
    }
    m.reset().expect("reset from vector table");
    m
}

/// `movs r0, #7; subs r0, r0, #3; muls r0, r0, r0; bx lr`
/// (bytes: 07 20 | c0 1e | 40 43 | 70 47).
const MOV_SUB_MUL: &[u8] = &[0x07, 0x20, 0xc0, 0x1e, 0x40, 0x43, 0x70, 0x47];

/// Encode a chunk as an Intel HEX data record with a correct checksum.
#[allow(clippy::cast_possible_truncation)]
fn hex_record(addr: u16, data: &[u8]) -> String {
    let mut line = format!(":{:02X}{:04X}00", data.len(), addr);
    let mut sum = data.len() as u8 + (addr >> 8) as u8 + addr as u8;
    for &b in data {
        let _ = write!(line, "{b:02X}");
        sum = sum.wrapping_add(b);
    }
    let _ = write!(line, "{:02X}", 0u8.wrapping_sub(sum));
    line.push('\n');
    line
}

/// A complete Intel HEX image: vector table + code, plus an EOF record.
#[allow(clippy::cast_possible_truncation)]
fn hex_image(code: &[u8]) -> Vec<u8> {
    let mut vt = Vec::new();
    vt.extend_from_slice(&INIT_SP.to_le_bytes());
    vt.extend_from_slice(&(ENTRY | 1).to_le_bytes());
    vt.extend_from_slice(&[0u8; 8]);
    let mut out = hex_record(0, &vt);
    let mut off = 0;
    while off < code.len() {
        let chunk = &code[off..(off + 16).min(code.len())];
        out.push_str(&hex_record(ENTRY as u16 + off as u16, chunk));
        off += chunk.len();
    }
    out.push_str(&hex_record(0, &[])); // EOF record (type 00, length 0)
    out.into_bytes()
}

/// A firmware image delivered as Intel HEX boots, runs, and computes the same
/// result as the raw-binary path.
#[test]
fn hex_loaded_image_boots_and_runs() {
    let img = load_hex(&hex_image(MOV_SUB_MUL)).unwrap();
    assert_eq!(img.segments.len(), 2, "vector table and code stay separate");
    assert!(img.entry.is_none());

    let mut m = Machine::new(FlatMemory::with_layout(&[FLASH, RAM], &[0x10000, 0x10000]));
    m.load_image(&img);
    m.reset().expect("reset from vector table");
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::FetchAbort));
    let (regs, xpsr, cycles) = m.core.snapshot();
    assert_eq!(cycles, 4);
    assert_eq!(regs.r[0], 16);
    assert!(xpsr.is_thumb());
}

#[test]
fn mov_sub_mul_arithmetic() {
    let mut m = boot(MOV_SUB_MUL);
    let err = m.run(10);
    // bx went to the unset LR, whose fetch aborts.
    assert_eq!(err, Err(HaltCause::FetchAbort));
    let (regs, xpsr, cycles) = m.core.snapshot();
    assert_eq!(cycles, 4);
    // (7 - 3) * (7 - 3) == 16, positive, non-zero. The SUBS leaves C set and
    // MULS (ARMv7-M) preserves it rather than clearing it.
    assert_eq!(regs.r[0], 16);
    assert!(!xpsr.n());
    assert!(!xpsr.z());
    assert!(xpsr.c());
    assert!(!xpsr.v());
    assert!(xpsr.is_thumb());
}

/// `adds r0, r1, r2; bx lr` with r1 = 0xFFFF_FFFF, r2 = 1.
const ADD_CARRY: &[u8] = &[0x88, 0x18, 0x70, 0x47];

#[test]
fn add_sets_carry_but_not_overflow() {
    let mut m = boot(ADD_CARRY);
    m.core.regs.r[1] = u32::MAX;
    m.core.regs.r[2] = 1;
    let err = m.run(4);
    assert_eq!(err, Err(HaltCause::FetchAbort));
    let (regs, xpsr, _) = m.core.snapshot();
    assert_eq!(regs.r[0], 0);
    assert!(xpsr.c());
    assert!(!xpsr.v());
    assert!(xpsr.z());
}

#[test]
fn add_overflow_from_max_int() {
    let mut m = boot(ADD_CARRY);
    m.core.regs.r[1] = i32::MAX as u32;
    m.core.regs.r[2] = 1;
    m.run(4).unwrap_err();
    let (regs, xpsr, _) = m.core.snapshot();
    assert_eq!(regs.r[0], i32::MIN as u32);
    assert!(!xpsr.c());
    assert!(xpsr.v());
    assert!(xpsr.n());
    assert!(!xpsr.z());
}

/// `sub sp, #8; add sp, #8; bx lr` (82 b0 | 02 b0 | 70 47).
#[test]
fn sp_changes_roundtrip() {
    let mut m = boot(&[0x82, 0xb0, 0x02, 0xb0, 0x70, 0x47]);
    m.run(5).unwrap_err();
    let (regs, _, _) = m.core.snapshot();
    assert_eq!(regs.sp, INIT_SP);
}

/// `ldr r0, [pc, #8]; bx lr` with a literal word at the aligned slot.
#[test]
fn pc_relative_literal_load() {
    let mut m = boot(&[0x02, 0x48, 0x70, 0x47]);
    let lit_addr = ((ENTRY + 4) & !3) + 4 * 2;
    m.core.mem().write_word(lit_addr, 0xabcd_1234).unwrap();
    // ldr (1), bx lr (2), then fetch of the target aborts.
    let err = m.run(4);
    assert_eq!(err, Err(HaltCause::FetchAbort));
    let (regs, _, _) = m.core.snapshot();
    assert_eq!(regs.r[0], 0xabcd_1234);
}

/// A `run(budget)` that never halts reports the budget as exhausted and the
/// cycle count reflects exactly `budget` steps.
#[test]
fn cycle_budget_is_reported() {
    // movs r0, #0; zero bytes then decode as endless lsls #0 (a "nop").
    let mut m = boot(&[0x00, 0x20]);
    let err = m.run(100);
    assert_eq!(err, Err(HaltCause::CycleBudgetExhausted));
    let (_, _, cycles) = m.core.snapshot();
    assert_eq!(cycles, 100);
}

/// Real firmware exercising conditional branches, `bl`/`bx lr`, `push`/`pop`
/// and `stm`/`ldm`, assembled with `llvm-mc -triple=thumbv6m-none-eabi`:
///
/// ```text
///     movs r0, #3        ; loop counter
///     movs r1, #0        ; accumulator
/// loop:
///     adds r1, r1, r0    ; r1 = 3 + 2 + 1 = 6
///     subs r0, r0, #1
///     bne loop
///     bl sub             ; lr = 0x1f, calls sub
///     movs r4, #0xaa
///     movs r5, #0xbb
///     push {r4, r5}      ; spill
///     movs r4, #0
///     movs r5, #0
///     pop {r4, r5}       ; restore
///     movs r0, #0x20
///     lsls r0, r0, #24   ; r0 = 0x2000_0000 (RAM base)
///     stm r0!, {r4, r5}  ; store 0xaa, 0xbb; r0 = +8
///     movs r0, #0x20
///     lsls r0, r0, #24
///     ldm r0!, {r6, r7}  ; reload into r6, r7
///     bkpt #0
/// sub:
///     adds r2, r1, #1
///     bx lr
/// ```
#[test]
fn loop_bl_push_pop_ldm_stm() {
    let mut m = boot(&[
        0x03, 0x20, 0x00, 0x21, 0x09, 0x18, 0x40, 0x1e, 0xfc, 0xd1, 0x00, 0xf0, 0x0d, 0xf8, 0xaa,
        0x24, 0xbb, 0x25, 0x30, 0xb4, 0x00, 0x24, 0x00, 0x25, 0x30, 0xbc, 0x20, 0x20, 0x00, 0x06,
        0x30, 0xc0, 0x20, 0x20, 0x00, 0x06, 0xc0, 0xc8, 0x00, 0xbe, 0x4a, 0x1c, 0x70, 0x47,
    ]);
    // `bl` lands at the `bkpt`, so the machine halts on the breakpoint.
    let err = m.run(64);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // 26 instructions retire; the bkpt halts before it is counted.
    assert_eq!(cycles, 26);
    // Loop: 3 + 2 + 1, then sub() returns r2 = 6 + 1.
    assert_eq!(regs.r[1], 6);
    assert_eq!(regs.r[2], 7);
    // push/pop round trip.
    assert_eq!(regs.r[4], 0xaa);
    assert_eq!(regs.r[5], 0xbb);
    // stm/ldm round trip via RAM.
    assert_eq!(regs.r[6], 0xaa);
    assert_eq!(regs.r[7], 0xbb);
    assert_eq!(regs.r[0], RAM + 8);
    assert_eq!(regs.sp, INIT_SP);
    // The two stored words are in memory.
    assert_eq!(m.core.mem().read_word(RAM).unwrap(), 0xaa);
    assert_eq!(m.core.mem().read_word(RAM + 4).unwrap(), 0xbb);
}

/// Thread code shared by the exception tests: two setup moves, an undefined
/// `0xBFFF` (reserved HINT), then `movs r2, #0x22; svc #0`. The trailing `svc`
/// is the stop sentinel: no SVCall vector is configured, so taking it halts
/// the machine (a bare `bkpt` would re-fault into the HardFault handler).
const EXC_THREAD: &[u8] = &[0x20, 0x00, 0x01, 0x21, 0xff, 0xbf, 0x22, 0x22, 0x00, 0xdf];
/// Patch the stacked PC forward past the faulting 16-bit instruction, so the
/// thread resumes after the bad opcode. Real hardware and QEMU stack the
/// *faulting* address for an undefined-instruction fault; a handler that
/// returns without fixing the frame re-executes the faulting opcode.
fn skip_udef() -> Vec<u8> {
    vec![
        0x06, 0x9a, // ldr r2, [sp, #24] (stacked PC)
        0x02, 0x32, // adds r2, #2
        0x06, 0x92, // str r2, [sp, #24]
    ]
}
/// The `movs r0, #0x20; lsls r0, #24; movs r3, #marker; str r3, [r0]` prologue
/// that stores `marker` to RAM. Handlers append their return (and, for a
/// fault, a frame PC fix-up) before the `bx lr`.
fn marker_store(marker: u8) -> Vec<u8> {
    vec![
        0x20, 0x20, 0x00, 0x06, // movs r0, #0x20; lsls r0, r0, #24 -> r0 = RAM
        marker, 0x23, 0x03, 0x60, // movs r3, #marker; str r3, [r0]
    ]
}
/// A `HardFault` handler that sets RAM to `marker`, skips the faulting
/// opcode, and returns with `bx lr`.
fn fault_handler(marker: u8) -> Vec<u8> {
    let mut h = marker_store(marker);
    h.extend(skip_udef());
    h.extend([0x70, 0x47]); // bx lr
    h
}
/// A `HardFault`/`SVCall` handler that sets RAM to `marker` and returns with
/// `bx lr`. Exception entry restores the interrupted PC, so this is correct
/// for faults *and* interrupts alike (no frame patching).
fn marker_handler(marker: u8) -> Vec<u8> {
    let mut h = marker_store(marker);
    h.extend([0x70, 0x47]); // bx lr
    h
}

/// An undefined instruction raises a `HardFault`: the frame is pushed, the
/// handler runs, and `bx lr` (`EXC_RETURN`) restores the thread which resumes
/// after the faulting opcode (the handler patched the stacked PC forward).
#[test]
fn hardfault_handler_runs_and_returns() {
    const CODE: u32 = 0x40;
    const HF: u32 = 0x100;
    let mut m = boot_with_vectors(EXC_THREAD, &fault_handler(0x7a), CODE, HF);
    let err = m.run(16);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // Handler ran, visible through its RAM store...
    assert_eq!(m.core.mem().read_word(RAM).unwrap(), 0x7a);
    // ...and the thread's registers are restored from the frame, clobbered
    // caller-saved registers (r0, r3) and all.
    assert_eq!(regs.r[0], 0);
    assert_eq!(regs.r[1], 1);
    assert_eq!(regs.r[2], 0x22);
    assert_eq!(regs.r[3], 0);
    assert_eq!(regs.sp, INIT_SP);
    assert_eq!(cycles, 12);
}

/// A misaligned thread SP is 8-byte-aligned on exception entry; the stacked
/// xPSR records the adjustment (ALIGN bit) and the original SP is restored on
/// return.
#[test]
fn hard_fault_aligns_misaligned_stack() {
    const CODE: u32 = 0x40;
    const HF: u32 = 0x100;
    // `sub sp, #4` (26 b1); restore checks the stacked xPSR.
    let thread = &[
        0x81, 0xb0, // sub sp, #4
        0xff, 0xbf, 0x22, 0x22, 0x00, 0xdf, // 0xbfff UDEF; movs r2,#0x22; svc #0
    ];
    let handler = &[
        0x20, 0x21, // movs r1, #0x20
        0x09, 0x06, // lsls r1, r1, #24 -> r1 = RAM
        0x07, 0x98, // ldr r0, [sp, #28] (stacked xPSR)
        0x08, 0x60, // str r0, [r1]
        0x06, 0x9a, // ldr r2, [sp, #24] (stacked PC)
        0x02, 0x32, // adds r2, #2 (skip the faulting opcode)
        0x06, 0x92, // str r2, [sp, #24]
        0x70, 0x47, // bx lr
    ];
    let mut m = boot_with_vectors(thread, handler, CODE, HF);
    let err = m.run(12);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // The stacked xPSR carries Thumb plus the ALIGN bit.
    assert_eq!(m.core.mem().read_word(RAM).unwrap(), (1 << 24) | (1 << 9));
    // The thread's SP is restored to its pre-excerpt value.
    assert_eq!(regs.sp, INIT_SP - 4);
    assert_eq!(regs.r[2], 0x22);
    assert_eq!(cycles, 11);
}

/// An exception taken from a process-stack thread pushes its frame on the
/// process SP, runs on the main SP, and returns through the PSP `EXC_RETURN`.
/// The fault handler locates the frame with `mrs r1, psp` to skip the bad
/// opcode (the live SP is the main SP, not the process SP holding the frame).
#[test]
fn exception_from_process_stack_returns_via_psp() {
    const CODE: u32 = 0x40;
    const HF: u32 = 0x100;
    const PSP: u32 = 0x2000_6000;
    const MSP: u32 = 0x2000_7000;
    let mut handler = marker_store(0x5a);
    handler.extend_from_slice(&[
        0xef, 0xf3, 0x09, 0x81, // mrs r1, psp (the frame base)
        0x8a, 0x69, // ldr r2, [r1, #24] (stacked PC)
        0x02, 0x32, // adds r2, #2 (skip the faulting opcode)
        0x8a, 0x61, // str r2, [r1, #24]
        0x70, 0x47, // bx lr
    ]);
    let mut m = boot_with_vectors(EXC_THREAD, &handler, CODE, HF);
    // Run the thread on the process stack: active SP becomes the PSP, and the
    // main stack is banked for the handler.
    m.core.control = 0x2;
    m.core.regs.sp = PSP;
    m.core.regs.psp = PSP;
    m.core.regs.msp = MSP;
    let err = m.run(16);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    assert_eq!(m.core.mem().read_word(RAM).unwrap(), 0x5a);
    // The handler ran on, and preserved, the banked main SP.
    assert_eq!(regs.msp, MSP);
    assert_eq!(regs.sp, PSP);
    assert_eq!(regs.r[2], 0x22);
    assert_eq!(cycles, 13);
}

/// An undefined instruction with no `HardFault` vector configured halts with a
/// typed cause rather than silently continuing.
#[test]
fn undefined_instruction_without_handler_halts() {
    let mut m = boot(&[0xff, 0xbf]);
    let err = m.run(4);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
}

/// Exception return through `pop {pc}` as well as `bx lr`.
#[test]
fn handler_returns_via_pop_pc() {
    const CODE: u32 = 0x40;
    const HF: u32 = 0x100;
    let mut handler = fault_handler(0x5a);
    handler.extend_from_slice(&[0x00, 0xb5, 0x00, 0xbd]); // push {lr}; pop {pc}
    let mut m = boot_with_vectors(EXC_THREAD, &handler, CODE, HF);
    let err = m.run(16);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, _) = m.core.snapshot();
    assert_eq!(m.core.mem().read_word(RAM).unwrap(), 0x5a);
    assert_eq!(regs.r[2], 0x22);
    assert_eq!(regs.sp, INIT_SP);
}

/// A 16-bit `svc` takes the `SVCall` exception (#11, vector at +0x2c): the
/// handler runs from its own vector, and `bx lr` resumes the thread one
/// halfword after the SVC.
#[test]
fn svc_takes_svcall_and_returns() {
    const CODE: u32 = 0x40;
    const SC: u32 = 0x100;
    // movs r0, #0x55 ; svc #3 ; movs r3, #0x22 ; bkpt
    let thread = &[
        0x55, 0x20, // movs r0, #0x55
        0x03, 0xdf, // svc #3
        0x22, 0x23, // movs r3, #0x22
        0x00, 0xbe, // bkpt
    ];
    let mut m = Machine::new(FlatMemory::with_layout(&[FLASH, RAM], &[0x10000, 0x10000]));
    m.load_image(&load_flat(CODE, thread));
    m.load_image(&load_flat(SC, &marker_handler(0x77)));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, INIT_SP).unwrap();
        mem.write_word(FLASH + 4, CODE | 1).unwrap();
        mem.write_word(FLASH + 8, 0).unwrap();
        mem.write_word(FLASH + 0x2c, SC | 1).unwrap(); // SVCall vector (#11)
    }
    m.reset().expect("reset from vector table");
    let err = m.run(16);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, _) = m.core.snapshot();
    // The handler ran and stored its marker; the exception return undid its
    // register clobbers, and the thread resumed after the SVC.
    assert_eq!(m.core.mem().read_word(RAM).unwrap(), 0x77);
    assert_eq!(regs.r[0], 0x55);
    assert_eq!(regs.r[3], 0x22);
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: `movw`/`movt` build a 32-bit constant, `movs rn, #ThumbExpandImm`
/// materializes a rotated immediate, and the register `orrs`/`eors` fold it in
/// (`orrs r1, r1, r0; eors r2, r2, r0`).
#[test]
fn movt_and_dp_immediate_on_armv7m() {
    // movw r0, #0xABCD ; movt r0, #0x1234 ; movs r1, #0x0F000000
    // orrs r1, r1, r0  ; movs r2, #0x0F000000 ; eors r2, r2, r0 ; bx lr
    let mut m = boot_v7m(&[
        0x4a, 0xf6, 0xcd, 0x30, 0xc1, 0xf2, 0x34, 0x20, 0x5f, 0xf0, 0x70, 0x61, 0x51, 0xea, 0x00,
        0x01, 0x5f, 0xf0, 0x70, 0x62, 0x92, 0xea, 0x00, 0x02, 0x70, 0x47,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::FetchAbort));
    let (regs, xpsr, cycles) = m.core.snapshot();
    assert_eq!(cycles, 7);
    assert_eq!(regs.r[0], 0x1234_abcd);
    // 0x0F00_0000 OR 0x1234_ABCD, then XOR the same pair.
    assert_eq!(regs.r[1], 0x1f34_abcd);
    assert_eq!(regs.r[2], 0x1d34_abcd);
    assert!(!xpsr.n() && !xpsr.z() && !xpsr.c() && !xpsr.v());
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: a shifted-register data-processing folds the shift carry into
/// `C`, and the plain `addw`/`subw` immediates work on `sp` without touching
/// the flags.
#[test]
fn shift_carry_and_addw_subw_sp_on_armv7m() {
    // movw r0, #0xFFE0 ; movt r0, #0xF000 ; lsls r1, r0, #4
    // subw sp, sp, #0x20 ; addw sp, sp, #0x20 ; bx lr
    let mut m = boot_v7m(&[
        0x4f, 0xf6, 0xe0, 0x70, 0xcf, 0xf2, 0x00, 0x00, 0x5f, 0xea, 0x00, 0x11, 0xad, 0xf2, 0x20,
        0x0d, 0x0d, 0xf2, 0x20, 0x0d, 0x70, 0x47,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::FetchAbort));
    let (regs, xpsr, cycles) = m.core.snapshot();
    assert_eq!(cycles, 6);
    assert_eq!(regs.r[0], 0xf000_ffe0);
    // LSL #4 drops the four set high nibbles; the top shifted-out bit is 1.
    assert_eq!(regs.r[1], 0x000f_fe00);
    assert!(xpsr.c());
    assert!(!xpsr.n() && !xpsr.z() && !xpsr.v());
    // The raw-immediate subw/addw cancel and leave sp and flags untouched.
    assert_eq!(regs.sp, INIT_SP);
    assert!(!xpsr.n() && !xpsr.z());
}

/// ARMv7-M: writing `ICSR.PENDSVSET` latches `PendSV` in the `SCB`; the core
/// stacks an 8-word frame, runs the `PendSV` handler, and `bx lr` restores the
/// thread, which resumes at its entry point.
#[test]
fn pendsv_handler_runs_and_returns() {
    const CODE: u32 = 0x40;
    const PS: u32 = 0x2000_0100;
    let mut m = Machine::armv7m(SystemMemory::new(FlatMemory::with_layout(
        &[FLASH, RAM],
        &[0x10000, 0x10000],
    )));
    m.load_image(&load_flat(CODE, &[0x22, 0x23, 0x00, 0xbe])); // movs r3,#0x22; bkpt
    m.load_image(&load_flat(PS, &marker_handler(0x66)));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, INIT_SP).unwrap();
        mem.write_word(FLASH + 4, CODE | 1).unwrap();
        mem.write_word(FLASH + 8, 0).unwrap();
        mem.write_word(FLASH + 0x38, PS | 1).unwrap(); // PendSV vector (#14)
    }
    m.reset().expect("reset from vector table");
    // Pend PendSV after reset, since reset clears the SCB's latches.
    m.core.mem().write_word(0xE000_ED04, 0x1000_0000).unwrap();
    let err = m.run(16);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, _) = m.core.snapshot();
    // The handler ran and stored its marker; the exception return undid its
    // register clobbers, and the thread resumed and advanced r3.
    assert_eq!(m.core.mem().read_word(RAM).unwrap(), 0x66);
    assert_eq!(regs.r[3], 0x22);
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: `udiv` returns the unsigned quotient, and a zero divisor yields
/// zero (the reset `DIV_0_TRP` state raises no fault). No flags change.
#[test]
fn divide_on_armv7m() {
    // movs r0, #100 ; movs r2, #4 ; udiv r1, r0, r2
    // movs r3, #0 ; udiv r4, r0, r3 ; bkpt
    let mut m = boot_v7m(&[
        0x64, 0x20, 0x04, 0x22, 0x90, 0xfb, 0xf2, 0xf1, 0x00, 0x23, 0x90, 0xfb, 0xf3, 0xf4, 0x00,
        0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // Two movs, two udiv, then the stopping bkpt (which costs no cycle).
    assert_eq!(cycles, 5);
    // 100 / 4 = 25; the divide-by-zero `udiv` wrote zero and left r0 intact.
    assert_eq!(regs.r[1], 25);
    assert_eq!(regs.r[4], 0);
    assert_eq!(regs.r[0], 100);
}

/// ARMv7-M: the multiply family. `mul`/`mla`/`mls` write the low 32 bits,
/// and the long forms split the 64-bit product across `RdHi:RdLo` (encoded
/// as bits11:8 / bits15:12); at these magnitudes the high words stay zero
/// and no flags move.
#[test]
fn multiply_on_armv7m() {
    // movs r0, #7 ; movs r1, #6 ; movs r2, #0
    // mul r3, r0, r1 ; mls r4, r0, r1, r3 ; mla r5, r0, r1, r2
    // smull r6, r7, r0, r1 ; umull r8, r9, r0, r1 ; bkpt
    let mut m = boot_v7m(&[
        0x07, 0x20, 0x06, 0x21, 0x00, 0x22, 0x00, 0xfb, 0x01, 0xf3, 0x00, 0xfb, 0x11, 0x34, 0x00,
        0xfb, 0x01, 0x25, 0x80, 0xfb, 0x01, 0x67, 0xa0, 0xfb, 0x01, 0x89, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, xpsr, cycles) = m.core.snapshot();
    // Eight instructions retire before the stopping bkpt.
    assert_eq!(cycles, 8);
    // mul/mla/mls agree on 7 * 6 = 42.
    assert_eq!(regs.r[3], 42);
    assert_eq!(regs.r[5], 42);
    assert_eq!(regs.r[4], 0); // 42 - 42
                              // The long products split into all-zero high words at this magnitude.
    assert_eq!(regs.r[6], 42);
    assert_eq!(regs.r[7], 0);
    assert_eq!(regs.r[8], 42);
    assert_eq!(regs.r[9], 0);
    // The Z flag remains set from `movs r2, #0`: no multiply touched the
    // flags, not even the 42 results below.
    assert!(xpsr.z() && !xpsr.n() && !xpsr.c() && !xpsr.v());
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: the dual multiply family. The halfword-product accumulators and
/// the top-word forms leave their results in a single register, while the
/// long forms split across `RdLo:RdHi`; none of them disturb the flags.
#[test]
fn dual_multiply_on_armv7m() {
    // movs r0, #7 ; movs r1, #6 ; movs r2, #0
    // smlad r3, r0, r1, r2 ; smuad r4, r0, r1 ; smmla r5, r0, r1, r2
    // smlabb r6, r0, r1, r2 ; smlalbb r8, r9, r0, r1 ; umaal r10, r11, r0, r1
    // bkpt
    let mut m = boot_v7m(&[
        0x07, 0x20, 0x06, 0x21, 0x00, 0x22, 0x20, 0xfb, 0x01, 0x23, 0x20, 0xfb, 0x01, 0xf4, 0x50,
        0xfb, 0x01, 0x25, 0x10, 0xfb, 0x01, 0x26, 0xc0, 0xfb, 0x81, 0x89, 0xe0, 0xfb, 0x61, 0xab,
        0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, xpsr, cycles) = m.core.snapshot();
    // Nine instructions retire before the stopping bkpt.
    assert_eq!(cycles, 9);
    // The single-register forms all land on 42 (or 0 for the top word).
    assert_eq!(regs.r[3], 42); // 42 + 0
    assert_eq!(regs.r[4], 42); // 42 + 0 (SMUAD)
    assert_eq!(regs.r[5], 0); // 42 >> 32
    assert_eq!(regs.r[6], 42); // 42 + 0
                               // The long forms split the product across RdLo:RdHi.
    assert_eq!(regs.r[8], 42);
    assert_eq!(regs.r[9], 0);
    assert_eq!(regs.r[10], 42);
    assert_eq!(regs.r[11], 0);
    // No accumulate overflowed, so Q stays clear; the Z flag from `movs`
    // also survives.
    assert!(!xpsr.q());
    assert!(xpsr.z() && !xpsr.n() && !xpsr.c() && !xpsr.v());
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: the unary byte/bits data-processing. `rev`/`rev16`/`revsh`/`rbit`
/// reorder, `clz` counts, and none of them touch the flags left by `movs`.
#[test]
fn unary_data_processing_on_armv7m() {
    // movs r0, #4 ; lsls r0, r0, #24  -> 0x0400_0000
    // rev r1, r0 ; rbit r2, r0 ; clz r3, r0 ; bkpt
    let mut m = boot_v7m(&[
        0x04, 0x20, 0x00, 0x06, 0x90, 0xfa, 0x80, 0xf1, 0x90, 0xfa, 0xa0, 0xf2, 0xb0, 0xfa, 0x80,
        0xf3, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, xpsr, cycles) = m.core.snapshot();
    // Five instructions retire before the stopping bkpt.
    assert_eq!(cycles, 5);
    assert_eq!(regs.r[0], 0x0400_0000);
    // rev: byte order flipped.
    assert_eq!(regs.r[1], 0x0000_0004);
    // rbit: the one set bit moves to the mirrored position (bit 26 -> 5).
    assert_eq!(regs.r[2], 0x0000_0020);
    // clz: five leading zeros above bit 26.
    assert_eq!(regs.r[3], 5);
    // No unary instruction touched the flags from movs/lsls.
    assert!(!xpsr.n() && !xpsr.z() && !xpsr.c() && !xpsr.v());
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: the bitfield family. `bfi` deposits a field, `ubfx` extracts it
/// back out, and `bfc` clears a window in place; none of them move the flags
/// left by the `movs` setup.
#[test]
fn bitfield_on_armv7m() {
    // movs r0, #0xab ; movs r2, #0
    // bfi r2, r0, #8, #8 ; ubfx r3, r2, #12, #4 ; bfc r0, #4, #4 ; bkpt
    let mut m = boot_v7m(&[
        0xab, 0x20, 0x00, 0x22, 0x60, 0xf3, 0x0f, 0x22, 0xc2, 0xf3, 0x03, 0x33, 0x6f, 0xf3, 0x07,
        0x10, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, xpsr, cycles) = m.core.snapshot();
    // Five instructions retire before the stopping bkpt.
    assert_eq!(cycles, 5);
    // bfi parked r0's low byte in r2's [15:8]; ubfx then read its top nibble.
    assert_eq!(regs.r[2], 0xAB00);
    assert_eq!(regs.r[3], 0xA);
    // bfc cleared r0's [7:4], turning 0xab into 0x0b.
    assert_eq!(regs.r[0], 0x0B);
    // Z remains set from `movs r2, #0`: no bitfield op touched the flags.
    assert!(xpsr.z() && !xpsr.n() && !xpsr.c() && !xpsr.v());
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: the parallel add/subtract family and `SEL`. `sadd8` writes the
/// per-lane GE flags, `sel` consumes them, and `uqadd8` clamps an overflowing
/// unsigned lane without touching GE or the sticky Q flag.
#[test]
fn parallel_add_sub_and_sel_on_armv7m() {
    // movs r0, #0xfe ; movs r1, #1
    // sadd8 r2, r0, r1 ; sel r3, r0, r1
    // movs r4, #0x80 ; uqadd8 r5, r4, r4 ; bkpt
    let mut m = boot_v7m(&[
        0xfe, 0x20, 0x01, 0x21, 0x80, 0xfa, 0x01, 0xf2, 0xa0, 0xfa, 0x81, 0xf3, 0x80, 0x24, 0x84,
        0xfa, 0x54, 0xf5, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, xpsr, cycles) = m.core.snapshot();
    // Six instructions retire before the stopping bkpt.
    assert_eq!(cycles, 6);
    // sadd8: lane 0 wraps (0xfe + 0x01), the rest stay zero.
    assert_eq!(regs.r[2], 0x0000_00FF);
    // sel: lane 0 follows r1 (GE0 clear), the others follow r0 (GE set).
    assert_eq!(regs.r[3], 0x0000_0001);
    // uqadd8 clamps 0x80 + 0x80 to 0xff in the low lane.
    assert_eq!(regs.r[5], 0x0000_00FF);
    // GE survives the uqadd8, and the per-lane saturation left Q clear.
    assert_eq!(xpsr.ge(), 0b1110);
    assert!(!xpsr.q());
    // `movs` left no other flags and the SIMD ops did not disturb them.
    assert!(!xpsr.n() && !xpsr.z() && !xpsr.c() && !xpsr.v());
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: the register-extend family. `sxtab` sign-extends a byte and adds
/// (wrapping through zero here), `uxtab`/`uxtab16` zero-extend with a plain or
/// per-halfword add, and the `rn == 15` two-operand `sxth` form folds away the
/// addend.
#[test]
fn extend_add_on_armv7m() {
    // movs r0, #0xff ; movs r1, #1
    // sxtab r2, r1, r0 ; uxtab r3, r1, r0 ; uxtab16 r4, r1, r0 ; sxth r5, r0
    // bkpt
    let mut m = boot_v7m(&[
        0xff, 0x20, 0x01, 0x21, 0x41, 0xfa, 0x80, 0xf2, 0x51, 0xfa, 0x80, 0xf3, 0x31, 0xfa, 0x80,
        0xf4, 0x0f, 0xfa, 0x80, 0xf5, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // Six instructions retire before the stopping bkpt.
    assert_eq!(cycles, 6);
    // sxtab: sext(0xff) + 1 wraps to zero.
    assert_eq!(regs.r[2], 0);
    // uxtab: 0xff + 1 = 0x100.
    assert_eq!(regs.r[3], 0x100);
    // uxtab16: low half 0xff + 1 = 0x100, high half 0 + 0 = 0.
    assert_eq!(regs.r[4], 0x100);
    // sxth: sign-extend the low halfword 0x00ff.
    assert_eq!(regs.r[5], 0xff);
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: the dual word `ldrd`/`strd`. `strd` sinks a register pair into a
/// pair of words, `ldrd` brings them back, and the `!`/post-indexed variants
/// step the SP base down and back up so the pair of words written at
/// `SP - 8` round-trips intact.
#[test]
fn ldrd_strd_on_armv7m() {
    // movs r0, #0xab ; movs r1, #0xcd
    // strd r0, r1, [sp, #-8] ; ldrd r2, r3, [sp, #-8]
    // strd r0, r1, [sp, #-8]! ; ldrd r4, r5, [sp], #8 ; bkpt
    let mut m = boot_v7m(&[
        0xab, 0x20, 0xcd, 0x21, 0x4d, 0xe9, 0x02, 0x01, 0x5d, 0xe9, 0x02, 0x23, 0x6d, 0xe9, 0x02,
        0x01, 0xfd, 0xe8, 0x02, 0x45, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // Six instructions retire before the stopping bkpt.
    assert_eq!(cycles, 6);
    // The offset `strd` parked the pair at SP - 8 and the offset `ldrd`
    // fetched it back; the `!` and post-indexed forms then stepped SP down
    // and up by 8, reading the same two words on the way back.
    assert_eq!(regs.r[2], 0xAB);
    assert_eq!(regs.r[3], 0xCD);
    assert_eq!(regs.r[4], 0xAB);
    assert_eq!(regs.r[5], 0xCD);
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv6-M: the 16-bit extend (`sxth`/`sxtb`/`uxth`/`uxtb`) and reverse
/// (`rev`/`rev16`/`revsh`) family. Given `r0 = 0x80`, the signed forms
/// sign-extend the field, `uxtb` keeps the byte, and the reverses flip byte
/// order per their operand width; none of them touch the flags from `movs`.
#[test]
fn extend_and_reverse_on_v6m() {
    // movs r0, #0x80
    // sxtb r1, r0 ; sxth r2, r0 ; uxtb r6, r0
    // rev r3, r0 ; rev16 r4, r0 ; revsh r5, r0 ; bkpt
    let mut m = boot(&[
        0x80, 0x20, 0x41, 0xb2, 0x02, 0xb2, 0xc6, 0xb2, 0x03, 0xba, 0x44, 0xba, 0xc5, 0xba, 0x00,
        0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, xpsr, cycles) = m.core.snapshot();
    // Seven instructions retire before the stopping bkpt.
    assert_eq!(cycles, 7);
    // 0x80 as a byte and halfword sign-extends identically...
    assert_eq!(regs.r[1], 0xFFFF_FF80);
    assert_eq!(regs.r[2], 0x0000_0080);
    assert_eq!(regs.r[6], 0x0000_0080);
    // ...and byte-reverses to 0x8000_0000, 0x0000_8000, and 0xFFFF_8000.
    assert_eq!(regs.r[3], 0x8000_0000);
    assert_eq!(regs.r[4], 0x0000_8000);
    assert_eq!(regs.r[5], 0xFFFF_8000);
    // `movs r0, #0x80` zero-extends the byte, so the flags are all clear
    // (N=0, Z=0) and no extend/reverse touched them.
    assert!(!xpsr.n() && !xpsr.z() && !xpsr.c() && !xpsr.v());
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: the `IT` (If-Then) block. `movs r0, #5` leaves Z clear, so the
/// `eq` arm of the `ite eq` pair is suppressed while its `ne` arm runs; a
/// following three-instruction `ittt ne` runs all three arms. The 16-bit ADD
/// forms inside the blocks must not clobber the flags from `movs`.
#[test]
fn it_blocks_on_armv7m() {
    // movs r0, #5 ; ite eq ; adds r1, r1, #1 (skipped) ; adds r1, r1, #7
    // ittt ne ; adds r2, r2, #1 ; adds r3, r3, #2 ; adds r4, r4, #3 ; bkpt
    let mut m = boot_v7m(&[
        0x05, 0x20, 0x0c, 0xbf, 0x01, 0x31, 0x07, 0x31, 0x1e, 0xbf, 0x01, 0x32, 0x02, 0x33, 0x03,
        0x34, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, xpsr, cycles) = m.core.snapshot();
    // The stopping bkpt does not count toward cycles.
    assert_eq!(cycles, 8);
    assert_eq!(regs.r[0], 5);
    assert_eq!(regs.r[1], 7);
    assert_eq!(regs.r[2], 1);
    assert_eq!(regs.r[3], 2);
    assert_eq!(regs.r[4], 3);
    // The in-block 16-bit ADDS forms left the flags from `movs` untouched.
    assert!(!xpsr.n() && !xpsr.z() && !xpsr.c() && !xpsr.v());
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M: ITSTATE is part of xPSR, so an exception taken inside an IT block
/// saves the block in the stacked frame and returns into it. The `svc` is the
/// second (last) instruction of an `itt ne` block; the handler's `bx lr`
/// restores ITSTATE and the instruction after the `svc` still runs under the
/// block's condition.
#[test]
fn itstate_round_trips_exception_on_armv7m() {
    // movs r0, #5 ; itt ne ; adds r1, r1, #1 ; svc 0
    // adds r2, r2, #2 ; bkpt
    let mut m = boot_v7m(&[
        0x05, 0x20, 0x1c, 0xbf, 0x01, 0x31, 0x00, 0xdf, 0x02, 0x32, 0x00, 0xbe,
    ]);
    {
        let mem = m.core.mem();
        // SVC vector (exception 11) -> handler at 0x50: `bx lr`.
        mem.write_word(11 * 4, 0x51).unwrap();
        mem.write(0x50, 0x70).unwrap();
        mem.write(0x51, 0x47).unwrap();
    }
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // The stopping bkpt does not count toward cycles.
    assert_eq!(cycles, 6);
    assert_eq!(regs.r[1], 1);
    assert_eq!(regs.r[2], 2);
    assert_eq!(regs.sp, INIT_SP);
}

/// ARMv7-M `B.W` (unconditional Thumb-2 T4) forward: jumps over a 16-bit
/// instruction. `b.w` at 0x12 with off +2 lands at 0x18, skipping `movs r1,#1`.
#[test]
fn t32_bw_forward_skips_instruction() {
    // movs r0, #5 ; b.w 0x18 ; movs r1, #1 (skipped) ; movs r2, #2 ; bkpt
    let mut m = boot_v7m(&[
        0x05, 0x20, 0x00, 0xf0, 0x01, 0xb8, 0x01, 0x21, 0x02, 0x22, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    assert_eq!(cycles, 3);
    assert_eq!(regs.r[0], 5);
    assert_eq!(regs.r[1], 0);
    assert_eq!(regs.r[2], 2);
}

/// ARMv7-M `B.W` backward with a negative offset, used as a loop back edge
/// (`off` -10 from 0x1a to 0x14). The loop exits through a 16-bit `beq`.
#[test]
fn t32_bw_backward_loop_backedge() {
    // movs r0, #5 ; movs r2, #2 ; (loop) subs r2, r2, #1 ; cmp r2, #0
    // beq 0x1e ; b.w 0x14 ; movs r3, #3 ; bkpt
    let mut m = boot_v7m(&[
        0x05, 0x20, 0x02, 0x22, 0x01, 0x3a, 0x00, 0x2a, 0x01, 0xd0, 0xff, 0xf7, 0xfb, 0xbf, 0x03,
        0x23, 0x00, 0xbe,
    ]);
    let err = m.run(12);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // movs r0, movs r2, subs, cmp, beq, b.w, subs, cmp, beq, movs r3.
    assert_eq!(cycles, 10);
    assert_eq!(regs.r[0], 5);
    assert_eq!(regs.r[2], 0);
    assert_eq!(regs.r[3], 3);
}

/// ARMv7-M `B<c>.W` (Thumb-2 T3): not taken falls through, taken skips an
/// instruction. The first `beq.w` runs with Z=0 (not taken), the second with
/// Z=1 (taken, skipping `movs r2,#2`). T3 carries I1/I2 directly (F000
/// 8003, not the J-inverted A803 — see the T3 fix note in `decode32`).
#[test]
fn t32_bcc_wide_taken_and_fallthrough() {
    // movs r0, #5 ; beq.w 0x1c ; movs r1, #1 ; movs r0, #0
    // beq.w 0x20 ; movs r2, #2 (skipped) ; movs r3, #3 ; bkpt
    let mut m = boot_v7m(&[
        0x05, 0x20, 0x00, 0xf0, 0x03, 0x80, 0x01, 0x21, 0x00, 0x20, 0x00, 0xf0, 0x01, 0x80, 0x02,
        0x22, 0x03, 0x23, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    assert_eq!(cycles, 6);
    assert_eq!(regs.r[0], 0);
    assert_eq!(regs.r[1], 1);
    assert_eq!(regs.r[2], 0);
    assert_eq!(regs.r[3], 3);
}

/// ARMv7-M `B<c>.W` backward with a negative offset as a loop back edge: a
/// `bne.w` (off -8) loops until `subs` zeroes `r2`, then falls through.
#[test]
fn t32_bne_wide_loop() {
    // movs r0, #5 ; movs r2, #2 ; (loop) subs r2, r2, #1 ; cmp r2, #0
    // bne.w 0x14 ; movs r3, #3 ; bkpt
    let mut m = boot_v7m(&[
        0x05, 0x20, 0x02, 0x22, 0x01, 0x3a, 0x00, 0x2a, 0x7f, 0xf4, 0xfc, 0xaf, 0x03, 0x23, 0x00,
        0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // movs r0, movs r2, subs, cmp, bne.w, subs, cmp, bne.w, movs r3.
    assert_eq!(cycles, 9);
    assert_eq!(regs.r[0], 5);
    assert_eq!(regs.r[2], 0);
    assert_eq!(regs.r[3], 3);
}

/// ARMv7-M `BLX` (immediate) always targets the ARM state (word-aligned, so
/// bit 0 is clear) and faults as a `NonThumbTarget`. LR is set to
/// `pc + 4 | 1` before the fault, so the caller can be resumed.
#[test]
fn t32_blx_immediate_faults_nonthumb() {
    // movs r0, #5 ; blx 0x1e ; movs r1, #1 ; movs r2, #2 ; movs r3, #3
    // movs r4, #4 ; bkpt
    let mut m = boot_v7m(&[
        0x05, 0x20, 0x00, 0xf0, 0x04, 0xe8, 0x01, 0x21, 0x02, 0x22, 0x03, 0x23, 0x04, 0x24, 0x00,
        0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::NonThumbTarget));
    let (regs, _, cycles) = m.core.snapshot();
    // The stopping BLX fault does not count toward cycles.
    assert_eq!(cycles, 1);
    assert_eq!(regs.r[0], 5);
    assert_eq!(regs.lr, 0x17);
    assert_eq!(regs.r[1], 0);
    assert_eq!(regs.r[2], 0);
    assert_eq!(regs.r[3], 0);
    assert_eq!(regs.r[4], 0);
}

/// ARMv7-M `BL` with a `J2 = 0` second halfword (only accepted since the
/// decoder mask was widened from `0xf800` to `0xd000`). `00 f0 00 f0` is
/// `bl +0x400000` — I2 is bit 22, not bit 12 (gas) — so from `0x12` it
/// targets unmapped `0x400016` and the fetch aborts. LR is still set to the
/// return address before the fault, so the caller could be resumed.
#[test]
fn t32_bl_far_with_j2_zero() {
    // movs r0, #5 ; bl 0x400016 ; movs r1, #1 ; movs r2, #2 ; bkpt
    let mut m = boot_v7m(&[
        0x05, 0x20, 0x00, 0xf0, 0x00, 0xf0, 0x01, 0x21, 0x02, 0x22, 0x00, 0xbe,
    ]);
    let err = m.run(10);
    assert_eq!(err, Err(HaltCause::FetchAbort));
    let (regs, _, _) = m.core.snapshot();
    assert_eq!(regs.pc, 0x400016);
    assert_eq!(regs.r[0], 5);
    assert_eq!(regs.r[1], 0);
    assert_eq!(regs.r[2], 0);
    assert_eq!(regs.lr, 0x17);
}

/// A `WFI` puts the machine to sleep; with nothing to wake it, every further
/// machine step spends a cycle asleep, so the cycle counter stays monotonic
/// while the core does not execute.
#[test]
fn wfi_sleeps_and_cycles_keep_advancing() {
    let mut m = boot(&[0x30, 0xbf]); // wfi
    let err = m.run(100);
    assert_eq!(err, Err(HaltCause::CycleBudgetExhausted));
    let (regs, _, cycles) = m.core.snapshot();
    assert_eq!(regs.pc, 0x12, "the instruction after the WFI");
    assert!(m.core.sleeping);
    // One cycle for the WFI itself, then a sleep cycle per further step.
    assert_eq!(cycles, 100);
}

/// An event generated by `SEV` keeps the following `WFE` from sleeping, and
/// the `WFE` consumes the event. The trailing `b .` spins without taking any
/// exception, so the consumed state is observable when the budget runs out.
#[test]
fn sev_then_wfe_does_not_sleep() {
    // sev ; wfe ; movs r0, #5 ; b .
    let mut m = boot_v7m(&[0x40, 0xbf, 0x20, 0xbf, 0x05, 0x20, 0xfe, 0xe7]);
    let err = m.run(6);
    assert_eq!(err, Err(HaltCause::CycleBudgetExhausted));
    let (regs, _, cycles) = m.core.snapshot();
    assert_eq!(cycles, 6);
    assert!(!m.core.sleeping);
    assert!(!m.core.event, "WFE consumes the event");
    assert_eq!(regs.r[0], 5);
}

/// An IWDG underflow latches a reset request; the `Machine` then performs a
/// full reset and re-boots from the vector table, consuming the latch.
#[test]
fn iwdg_underflow_requests_a_full_reset() {
    use std::sync::{Arc, Mutex};
    use vioarm_core::device::stm32::watchdog::Iwdg;
    use vioarm_core::mem::system::SystemMemory;

    let backing = FlatMemory::with_layout(&[FLASH, RAM], &[0x10000, 0x10000]);
    let mut sys = SystemMemory::new(backing);
    let latch = Arc::new(Mutex::new(false));
    sys.set_watchdog_reset(latch.clone());
    sys.attach(Box::new(Iwdg::new(latch)));
    let mut m = Machine::new(sys);
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7])); // b . (spin, 3c taken branch)
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_0000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(0x4000_3000, 0x5555).unwrap(); // unlock
        mem.write_word(0x4000_3008, 0x0010).unwrap(); // RLR = 0x10
        mem.write_word(0x4000_3000, 0xCCCC).unwrap(); // start
    }
    // The counter runs 0x10..=0x01 over 16 * 4 = 64 cycles (PR=0 divides by 4);
    // the 65th cycle underflows and latches a reset request. `b .` is 3c.
    for _ in 0..22 {
        m.step().unwrap();
        assert!(!m.core.mem().reset_requested());
    }
    m.step().unwrap();
    assert!(
        m.core.mem().reset_requested(),
        "underflow latches the reset"
    );
    // The next step performs the full reset and re-boots from the vector table.
    m.step().unwrap();
    assert!(
        !m.core.mem().reset_requested(),
        "the reset consumed the latch"
    );
    assert_eq!(m.core.regs.pc & !1, ENTRY, "re-booted at the reset entry");
}

/// A WWDG underflow also latches the machine's reset request; the `Machine`
/// performs the same full reset and re-boot.
#[test]
fn wwdg_underflow_requests_a_full_reset() {
    use std::sync::{Arc, Mutex};
    use vioarm_core::device::stm32::watchdog::Wwdg;
    use vioarm_core::mem::system::SystemMemory;

    let backing = FlatMemory::with_layout(&[FLASH, RAM], &[0x10000, 0x10000]);
    let mut sys = SystemMemory::new(backing);
    let latch = Arc::new(Mutex::new(false));
    sys.set_watchdog_reset(latch.clone());
    sys.attach(Box::new(Wwdg::new(latch)));
    let mut m = Machine::new(sys);
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7])); // b . (spin, 3c taken branch)
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_0000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(0x4000_2C00, 0x0080 | 0x007F).unwrap(); // WDGA | T = 0x7F
    }
    // The 7-bit counter runs 0x7F..=0x40 over 63*4096 PCLK cycles
    // (WDGTB=0: the PCLK/4096 base prescaler); the 64th count underflows
    // past the window and latches a reset request. `b .` is 3c, so step
    // 87382 covers cycle 262144 = the 64th count.
    for _ in 0..87_381 {
        m.step().unwrap();
        assert!(!m.core.mem().reset_requested());
    }
    m.step().unwrap();
    assert!(
        m.core.mem().reset_requested(),
        "underflow latches the reset"
    );
    // The next step performs the full reset and re-boots from the vector table.
    m.step().unwrap();
    assert!(
        !m.core.mem().reset_requested(),
        "the reset consumed the latch"
    );
    assert_eq!(m.core.regs.pc & !1, ENTRY, "re-booted at the reset entry");
}

/// The ADC's `EOC` interrupt: a software-start conversion of a host-driven
/// level completes, raises IRQ 18, and the machine dispatches to the ADC1/2
/// ISR before the spin loop resumes.
#[test]
fn adc_eoc_dispatches_its_isr() {
    use vioarm_core::board;

    const ADC1_CR1: u32 = 0x4001_2404;
    const ADC1_CR2: u32 = 0x4001_2408;
    const NVIC_ISER0: u32 = 0xE000_E100;
    const ISR: u32 = ENTRY + 4;

    // SP within the F103's 20 KiB RAM.
    let mut m = Machine::new(board::stm32f103());
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7])); // b . (spin)
                                                    // ISR: ldr r0, [pc, #4]; ldr r1, [r0]; bx lr (reading DR clears EOC), with
                                                    // the DR address (0x4001_244C) constant in the literal pool. Bytes verified
                                                    // with clang.
    m.load_image(&load_flat(
        ISR,
        &[
            0x01, 0x48, 0x01, 0x68, 0x70, 0x47, 0x00, 0x00, 0x4C, 0x24, 0x01, 0x40,
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_4000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 34 = ADC1 IRQ 18 at FLASH + 34 * 4.
        mem.write_word(FLASH + 34 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER0, 1 << 18).unwrap(); // enable ADC1_2
        mem.write_word(ADC1_CR1, 0x20).unwrap(); // EOCIE
    }
    // Host stimulus: a 12-bit analog level on every channel.
    for device in m.core.mem().devices_mut() {
        device.drive_inputs(0x0ABC);
    }
    {
        let mem = m.core.mem();
        mem.write_word(ADC1_CR2, 0x1).unwrap(); // ADON
        mem.write_word(ADC1_CR2, 0x0040_0001).unwrap(); // ADON | SWSTART
    }
    let mut entered = false;
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            entered = true;
            break;
        }
    }
    assert!(entered, "the ADC ISR was dispatched");
    // The ISR returns to the spin loop.
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ENTRY {
            return;
        }
    }
    panic!("the ADC ISR did not return to the spin loop");
}

/// The SPI's `RXNE` interrupt: a master frame of a host-driven slave byte
/// completes, raises IRQ 35, and the machine dispatches to the `SPI1` ISR,
/// which drains the data register into RAM before the spin loop resumes.
#[test]
fn spi_rxne_dispatches_its_isr() {
    use vioarm_core::board;

    const SPI1_CR1: u32 = 0x4001_3000;
    const SPI1_CR2: u32 = 0x4001_3004;
    const SPI1_DR: u32 = 0x4001_300C;
    const NVIC_ISER1: u32 = 0xE000_E104;
    const RESULT: u32 = 0x2000_0000;
    const ISR: u32 = ENTRY + 4;

    // SP within the F103's 20 KiB RAM.
    let mut m = Machine::new(board::stm32f103());
    // Spin, then the ISR reads SPI1->DR, stores it to RAM 0x2000_0000, and
    // returns. 16-bit Thumb only (the F103 boots an ARMv6-M core, so no
    // Thumb-2). Bytes verified with clang -mcpu=cortex-m0.
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7]));
    m.load_image(&load_flat(
        ISR,
        &[
            0x03, 0x48, 0x00, 0x68, // ldr r0,[pc,#12]; ldr r0,[r0]
            0x03, 0x49, 0x08, 0x60, // ldr r1,[pc,#12]; str r0,[r1]
            0x70, 0x47, // bx lr
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // padding
            0x0C, 0x30, 0x01, 0x40, // .word 0x4001300C (SPI1_DR)
            0x00, 0x00, 0x00, 0x20, // .word 0x20000000 (RESULT)
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_4000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
        mem.write_word(FLASH + 51 * 4, ISR | 1).unwrap(); // SPI1 IRQ 35
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER1, 1 << 3).unwrap(); // enable SPI1
        mem.write_word(SPI1_CR1, 0x44).unwrap(); // SPE | MSTR
        mem.write_word(SPI1_CR2, 0x40).unwrap(); // RXNEIE
    }
    // Host stimulus: the slave will answer every frame with 0xAB.
    for device in m.core.mem().devices_mut() {
        device.drive_inputs(0xAB);
    }
    {
        let mem = m.core.mem();
        mem.write_word(SPI1_DR, 0x55).unwrap(); // begin a frame
    }
    let mut entered = false;
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            entered = true;
            break;
        }
    }
    assert!(entered, "the SPI ISR was dispatched");
    // The ISR drains the received byte into RAM and returns to the spin loop.
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ENTRY {
            assert_eq!(m.core.mem().read_word(RESULT).unwrap(), 0xAB);
            return;
        }
    }
    panic!("the SPI ISR did not return to the spin loop");
}

/// The I2C's `EV` interrupt: a master receive streams in a host-driven slave
/// byte, `RXNE` raises IRQ 31, and the machine dispatches to the `I2C1` ISR,
/// which drains the data register into RAM while the spin loop spins.
#[test]
fn i2c_ev_dispatches_its_isr() {
    use vioarm_core::board;

    const I2C1_CR1: u32 = 0x4000_5400;
    const I2C1_CR2: u32 = 0x4000_5404;
    const I2C1_DR: u32 = 0x4000_5410;
    const I2C1_SR2: u32 = 0x4000_5418;
    const NVIC_ISER0: u32 = 0xE000_E100;
    const RESULT: u32 = 0x2000_0000;
    const ISR: u32 = ENTRY + 4;

    // SP within the F103's 20 KiB RAM.
    let mut m = Machine::new(board::stm32f103());
    // Spin, then the ISR reads I2C1->DR, stores it to RAM 0x2000_0000, and
    // returns. 16-bit Thumb only (the F103 boots an ARMv6-M core, so no
    // Thumb-2). Bytes verified with clang -mcpu=cortex-m0.
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7]));
    m.load_image(&load_flat(
        ISR,
        &[
            0x03, 0x48, 0x00, 0x68, // ldr r0,[pc,#12]; ldr r0,[r0]
            0x03, 0x49, 0x08, 0x60, // ldr r1,[pc,#12]; str r0,[r1]
            0x70, 0x47, // bx lr
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // padding
            0x10, 0x54, 0x00, 0x40, // .word 0x40005410 (I2C1_DR)
            0x00, 0x00, 0x00, 0x20, // .word 0x20000000 (RESULT)
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_4000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 47 = I2C1 EV IRQ 31 at FLASH + 47 * 4.
        mem.write_word(FLASH + 47 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER0, 1 << 31).unwrap(); // enable I2C1_EV
        mem.write_word(I2C1_CR1, 0x1).unwrap(); // PE
        mem.write_word(I2C1_CR2, 0x600).unwrap(); // ITEVTEN | ITBUFEN
    }
    // Host stimulus: the connected slave returns 0xA5 for every read byte.
    for device in m.core.mem().devices_mut() {
        device.drive_inputs(0xA5);
    }
    {
        let mem = m.core.mem();
        mem.write_word(I2C1_CR1, 0x101).unwrap(); // PE | START
    }
    // Let the start complete (SB), then issue the read address.
    for _ in 0..24 {
        m.step().unwrap();
    }
    {
        let mem = m.core.mem();
        mem.write_word(I2C1_DR, 0xA1).unwrap(); // 0x50 << 1 | read
    }
    // The address completes (ADDR); reading SR2 acknowledges it and streams in
    // the slave's byte, whose RXNE raises the EV interrupt.
    for _ in 0..24 {
        m.step().unwrap();
    }
    let _ = m.core.mem().read_word(I2C1_SR2).unwrap();
    let mut drained = false;
    for _ in 0..48 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            drained = true;
            break;
        }
    }
    assert!(drained, "the I2C EV ISR was dispatched");
    // The ISR drains DR (0xA5) into RAM; keep running and verify the store.
    for _ in 0..48 {
        m.step().unwrap();
    }
    assert_eq!(m.core.mem().read_word(RESULT).unwrap(), 0xA5);
}

/// The USART2 `RXNE` interrupt: a host-injected byte raises IRQ 38, and the
/// machine dispatches to the `USART2` ISR (a second USART instance, distinct
/// from `USART1`), which drains the data register into RAM while the spin loop
/// spins.
#[test]
fn usart2_rxne_dispatches_its_isr() {
    use vioarm_core::board;

    const USART2_CR1: u32 = 0x4000_440C;
    const NVIC_ISER1: u32 = 0xE000_E104;
    const RESULT: u32 = 0x2000_0000;
    const ISR: u32 = ENTRY + 4;

    // SP within the F103's 20 KiB RAM.
    let mut m = Machine::new(board::stm32f103());
    // Spin, then the ISR reads USART2->DR, stores it to RAM 0x2000_0000, and
    // returns. 16-bit Thumb only (the F103 boots an ARMv6-M core, so no
    // Thumb-2). Bytes verified with clang -mcpu=cortex-m0.
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7]));
    m.load_image(&load_flat(
        ISR,
        &[
            0x03, 0x48, 0x00, 0x68, // ldr r0,[pc,#12]; ldr r0,[r0]
            0x03, 0x49, 0x08, 0x60, // ldr r1,[pc,#12]; str r0,[r1]
            0x70, 0x47, // bx lr
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // padding
            0x04, 0x44, 0x00, 0x40, // .word 0x40004404 (USART2_DR)
            0x00, 0x00, 0x00, 0x20, // .word 0x20000000 (RESULT)
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_4000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 54 = USART2 IRQ 38 at FLASH + 54 * 4.
        mem.write_word(FLASH + 54 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER1, 1 << 6).unwrap(); // enable USART2 (IRQ 38)
        mem.write_word(USART2_CR1, 0x2020).unwrap(); // UE | RXNEIE
    }
    // Host stimulus: a byte arrives on the USART2 RX line. (The other USARTs
    // receive the same stimulus, but only USART2's IRQ is enabled.)
    for device in m.core.mem().devices_mut() {
        device.drive_inputs(0x2B);
    }
    let mut entered = false;
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            entered = true;
            break;
        }
    }
    assert!(entered, "the USART2 ISR was dispatched");
    // The ISR drains the received byte into RAM and returns to the spin loop.
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ENTRY {
            assert_eq!(m.core.mem().read_word(RESULT).unwrap(), 0x2B);
            return;
        }
    }
    panic!("the USART2 ISR did not return to the spin loop");
}

/// The TIM1 update interrupt: the counter wraps past `ARR`, `UIF` raises the
/// `TIM1_UP` line (IRQ 25 — the second line in the SVD table, after the break
/// interrupt), and the machine dispatches to the `TIM1` ISR, which latches
/// `SR` into RAM while the spin loop spins.
#[test]
fn tim1_update_dispatches_the_up_isr() {
    use vioarm_core::board;

    const TIM1_CR1: u32 = 0x4001_2C00;
    const TIM1_DIER: u32 = 0x4001_2C0C;
    const TIM1_ARR: u32 = 0x4001_2C2C;
    const NVIC_ISER0: u32 = 0xE000_E100;
    const RESULT: u32 = 0x2000_0000;
    const ISR: u32 = ENTRY + 4;

    // SP within the F103's 20 KiB RAM.
    let mut m = Machine::new(board::stm32f103());
    // Spin, then the ISR reads TIM1->SR, stores it to RAM 0x2000_0000, and
    // returns. 16-bit Thumb only (the F103 boots an ARMv6-M core, so no
    // Thumb-2). Bytes verified with clang -mcpu=cortex-m0.
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7]));
    m.load_image(&load_flat(
        ISR,
        &[
            0x03, 0x48, 0x00, 0x68, // ldr r0,[pc,#12]; ldr r0,[r0]
            0x03, 0x49, 0x08, 0x60, // ldr r1,[pc,#12]; str r0,[r1]
            0x70, 0x47, // bx lr
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // padding
            0x10, 0x2C, 0x01, 0x40, // .word 0x40012C10 (TIM1_SR)
            0x00, 0x00, 0x00, 0x20, // .word 0x20000000 (RESULT)
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_4000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 41 = TIM1_UP IRQ 25 at FLASH + 41 * 4.
        mem.write_word(FLASH + 41 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER0, 1 << 25).unwrap(); // enable TIM1_UP
        mem.write_word(TIM1_ARR, 2).unwrap(); // wrap every 3 counts
        mem.write_word(TIM1_DIER, 1).unwrap(); // UIE
        mem.write_word(TIM1_CR1, 1).unwrap(); // CEN
    }
    let mut entered = false;
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            entered = true;
            break;
        }
    }
    assert!(entered, "the TIM1_UP ISR was dispatched");
    // The ISR latches SR (UIF set) into RAM and returns to the spin loop.
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ENTRY {
            assert_eq!(m.core.mem().read_word(RESULT).unwrap(), 1);
            return;
        }
    }
    panic!("the TIM1 ISR did not return to the spin loop");
}

/// A peripheral flag the ISR clears must fire exactly once per event: entry
/// acknowledges the NVIC line, and the entry tick must not re-latch it from
/// the still-set flag (firmware can only clear `UIF` once the handler runs).
/// The ISR clears `UIF`, counts entries in RAM, and returns; after the first
/// return plus slack well short of the next wrap, the count must still be 1.
/// A double-firing machine shows 2 here (the phantom entry lands immediately
/// after the return, with `UIF` already clear).
#[test]
fn tim1_update_cleared_in_isr_fires_once_per_wrap() {
    use vioarm_core::board;

    const TIM1_CR1: u32 = 0x4001_2C00;
    const TIM1_DIER: u32 = 0x4001_2C0C;
    const TIM1_SR: u32 = 0x4001_2C10;
    const TIM1_ARR: u32 = 0x4001_2C2C;
    const NVIC_ISER0: u32 = 0xE000_E100;
    const COUNTER: u32 = 0x2000_0000;
    const ISR: u32 = ENTRY + 4;

    // SP within the F103's 20 KiB RAM.
    let mut m = Machine::new(board::stm32f103());
    // Spin, then the ISR clears TIM1->SR.UIF, bumps COUNTER, and returns.
    // 16-bit Thumb only (the F103 boots an ARMv6-M core, so no Thumb-2).
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7]));
    m.load_image(&load_flat(
        ISR,
        &[
            0x03, 0x48, // ldr r0,[pc,#12]  (TIM1_SR)
            0x00, 0x21, // movs r1,#0
            0x01, 0x60, // str r1,[r0]      (clear UIF)
            0x03, 0x49, // ldr r1,[pc,#12]  (COUNTER)
            0x0A, 0x68, // ldr r2,[r1]
            0x01, 0x32, // adds r2,#1
            0x0A, 0x60, // str r2,[r1]
            0x70, 0x47, // bx lr
            0x10, 0x2C, 0x01, 0x40, // .word TIM1_SR
            0x00, 0x00, 0x00, 0x20, // .word COUNTER
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_4000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 41 = TIM1_UP IRQ 25 at FLASH + 41 * 4.
        mem.write_word(FLASH + 41 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER0, 1 << 25).unwrap(); // enable TIM1_UP
        mem.write_word(TIM1_ARR, 999).unwrap(); // wrap every 1000 counts
        mem.write_word(TIM1_DIER, 1).unwrap(); // UIE
        mem.write_word(TIM1_SR, 0).unwrap(); // no stale UIF
        mem.write_word(TIM1_CR1, 1).unwrap(); // CEN
    }
    // First entry.
    let mut entered = false;
    for _ in 0..4000 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            entered = true;
            break;
        }
    }
    assert!(entered, "the TIM1_UP ISR was dispatched");
    // Run past the return into the spin loop, then 60 true cycles of slack
    // (far short of the 1000-count wrap period): no second wrap can happen
    // here, so any second entry is the phantom re-fire of the already-
    // serviced event.
    for _ in 0..4000 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ENTRY && m.core.mem().read_word(COUNTER).unwrap() == 1 {
            break;
        }
    }
    let t0 = m.core.cyccnt;
    while m.core.cyccnt.wrapping_sub(t0) < 60 {
        m.step().unwrap();
    }
    assert_eq!(
        m.core.mem().read_word(COUNTER).unwrap(),
        1,
        "one wrap must mean one ISR entry when the ISR clears UIF"
    );
}

/// A level-sensitive interrupt line that stays asserted (the I2C EV line under
/// `ITEVTEN`, with `SB` left set) must not starve the thread: after the
/// handler's `EXC_RETURN`, the restored instruction executes before the
/// pending exception is taken again. A thread loop that increments a RAM
/// counter therefore makes progress no matter how hot the interrupt is.
#[test]
fn a_level_pending_line_still_lets_the_thread_advance() {
    use vioarm_core::board;

    const I2C1_CR1: u32 = 0x4000_5400;
    const I2C1_CR2: u32 = 0x4000_5404;
    const NVIC_ISER0: u32 = 0xE000_E100;
    const COUNTER: u32 = 0x2000_0000;
    const ISR: u32 = ENTRY + 0x20;

    let mut m = Machine::new(board::stm32f103());
    // Thread: COUNTER += 1; loop forever. 16-bit Thumb only (ARMv6-M core).
    m.load_image(&load_flat(
        ENTRY,
        &[
            0x02, 0x48, // ldr r0, [pc, #8]
            0x01, 0x68, // ldr r1, [r0]
            0x01, 0x31, // adds r1, #1
            0x01, 0x60, // str r1, [r0]
            0xfa, 0xe7, // b 0x10
            0x00, 0x00, // padding
            0x00, 0x00, 0x00, 0x20, // .word 0x20000000 (COUNTER)
        ],
    ));
    // ISR: just return; the EV line stays pending so the dispatch repeats.
    m.load_image(&load_flat(ISR, &[0x70, 0x47, 0x00, 0x00]));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_4000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 47 = I2C1 EV IRQ 31 at FLASH + 47 * 4.
        mem.write_word(FLASH + 47 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER0, 1 << 31).unwrap(); // enable I2C1_EV
        mem.write_word(I2C1_CR1, 0x1).unwrap(); // PE
        mem.write_word(I2C1_CR2, 0x200).unwrap(); // ITEVTEN
        mem.write_word(I2C1_CR1, 0x101).unwrap(); // PE | START
    }
    // The start completes (SB set), which is a level event that never clears
    // until a DR write: the EV line stays pending for the whole run.
    for _ in 0..600 {
        m.step().unwrap();
    }
    let count = m.core.mem().read_word(COUNTER).unwrap();
    assert!(
        count >= 8,
        "the thread must keep executing between constant interrupts, got {count}"
    );
}

/// A frame driven onto the CAN1 RX0 line (IRQ 20, exception 36) wakes the
/// controller's receive ISR, which latches the identifier and releases the
/// FIFO slot. F107 is a real Cortex-M3, so the image boots an ARMv7-M core;
/// the handler is written in the 16-bit Thumb subset so the bytes stay
/// portable. Verified with clang -mcpu=cortex-m0.
#[test]
fn can_rx0_dispatches_its_isr() {
    use vioarm_core::board;

    const CAN1_IER: u32 = 0x4000_6414;
    const CAN1_RF0R: u32 = 0x4000_640C;
    const NVIC_ISER0: u32 = 0xE000_E100;
    const RESULT: u32 = 0x2000_0000;
    const ISR: u32 = ENTRY + 0x20;

    let mut m = Machine::armv7m(board::stm32f107());
    // Spin, then the ISR reads RI0R, stores it, releases RFOM0, and returns.
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7]));
    m.load_image(&load_flat(
        ISR,
        &[
            0x03, 0x48, 0x00, 0x68, // ldr r0,[pc,#12]; ldr r0,[r0]   (RI0R)
            0x03, 0x49, 0x08, 0x60, // ldr r1,[pc,#12]; str r0,[r1]   (RESULT)
            0x03, 0x48, 0x20, 0x21, // ldr r0,[pc,#12]; movs r1,#32   (RF0R, RFOM0)
            0x01, 0x60, 0x70, 0x47, // str r1,[r0]; bx lr
            0xB0, 0x65, 0x00, 0x40, // .word 0x400065B0 (CAN1_RI0R)
            0x00, 0x00, 0x00, 0x20, // .word 0x20000000 (RESULT)
            0x0C, 0x64, 0x00, 0x40, // .word 0x4000640C (CAN1_RF0R)
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_8000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 36 = CAN1_RX0 IRQ 20 at FLASH + 36 * 4.
        mem.write_word(FLASH + 36 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER0, 1 << 20).unwrap(); // enable CAN1_RX0
        mem.write_word(CAN1_IER, 1 << 1).unwrap(); // FMPIE0
    }
    // A standard frame, id 0x123, DLC 3, bytes AA BB CC, driven onto the bus.
    let mut frame = [0u8; 16];
    frame[0..4].copy_from_slice(&0x123u32.to_le_bytes());
    frame[4] = 3;
    frame[8..11].copy_from_slice(&[0xAA, 0xBB, 0xCC]);
    {
        let mem = m.core.mem();
        for byte in frame {
            for dev in mem.devices_mut() {
                dev.drive_inputs(u32::from(byte));
            }
        }
    }
    let mut entered = false;
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            entered = true;
            break;
        }
    }
    assert!(entered, "the CAN1_RX0 ISR was dispatched");
    // The ISR stores the id into RAM, releases the FIFO slot, and returns.
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ENTRY {
            assert_eq!(m.core.mem().read_word(RESULT).unwrap(), 0x123);
            assert_eq!(m.core.mem().read_word(CAN1_RF0R).unwrap() & 0b11, 0);
            return;
        }
    }
    panic!("the CAN1_RX0 ISR did not return to the spin loop");
}

/// A host frame injected on the Ethernet channel (IRQ 61, exception 77) wakes
/// the controller's ISR, which reads `DMASR`, stores it, clears the latched
/// bits, and returns. The DMA engine copied the frame into the ring buffer
/// first, so the test asserts both the ISR side effect and the landed bytes.
/// The vector sits at `FLASH + 77 * 4 = FLASH + 0x134`; the IRQ is bit 29 of
/// `ISER1`. F107 is a Cortex-M3, and the handler uses the 16-bit Thumb subset.
#[test]
fn eth_dispatches_its_isr() {
    use vioarm_core::board;

    const MAC_CR: u32 = 0x4002_8000;
    const DMA_OMR: u32 = 0x4002_9018;
    const DMA_IER: u32 = 0x4002_901c;
    const DMA_SR: u32 = 0x4002_9014;
    const DMA_RDLAR: u32 = 0x4002_900c;
    const NVIC_ISER1: u32 = 0xE000_E104;
    const RESULT: u32 = 0x2000_0000;
    const RING: u32 = 0x2000_0100;
    const BUF: u32 = 0x2000_0200;
    const ISR: u32 = ENTRY + 0x20;

    let mut m = Machine::armv7m(board::stm32f107());
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7])); // spin
                                                    // ldr r0,[pc,#12]; ldr r1,[r0]   (DMASR)
                                                    // ldr r2,[pc,#12]; str r1,[r2]   (RESULT)
                                                    // ldr r2,[pc,#12]; ands r1,r2    (mask, write-one-to-clear)
                                                    // str r1,[r0]; bx lr
    m.load_image(&load_flat(
        ISR,
        &[
            0x03, 0x48, 0x01, 0x68, // ldr r0,[pc,#12]; ldr r1,[r0]
            0x03, 0x4a, 0x11, 0x60, // ldr r2,[pc,#12]; str r1,[r2]
            0x03, 0x4a, 0x11, 0x40, // ldr r2,[pc,#12]; ands r1,r2
            0x01, 0x60, 0x70, 0x47, // str r1,[r0]; bx lr
            0x14, 0x90, 0x02, 0x40, // .word 0x40029014 (DMA_SR)
            0x00, 0x00, 0x00, 0x20, // .word 0x20000000 (RESULT)
            0x41, 0x00, 0x01, 0x00, // .word 0x00010041 (NIS|RS|TS)
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_8000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 77 = ETH IRQ 61 at FLASH + 77 * 4.
        mem.write_word(FLASH + 77 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        mem.write_word(NVIC_ISER1, 1 << 29).unwrap(); // enable ETH
                                                      // Accept every frame (RA): the test's destination is multicast and
                                                      // no hash/perfect filter is programmed.
        mem.write_word(0x4002_8004, 1 << 31).unwrap();
        // One RX descriptor ring: OWN set, 1536-byte buffer, self-chained.
        mem.write_word(RING, 0x8000_0000).unwrap();
        mem.write_word(RING + 4, 0x4000 | 0x0600).unwrap(); // RCH | RBS1
        mem.write_word(RING + 8, BUF).unwrap();
        mem.write_word(RING + 0x0c, RING).unwrap();
        mem.write_word(DMA_RDLAR, RING).unwrap();
        mem.write_word(MAC_CR, 1 << 2).unwrap(); // RE
        mem.write_word(DMA_OMR, 1 << 1).unwrap(); // SR
        mem.write_word(DMA_IER, (1 << 16) | (1 << 6)).unwrap(); // NISE|RIE
    }
    // Drive a 6-byte frame onto the channel.
    {
        let mem = m.core.mem();
        for byte in [0x01u8, 6, 0, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46] {
            for dev in mem.devices_mut() {
                dev.drive_inputs(u32::from(byte));
            }
        }
    }
    let mut entered = false;
    for _ in 0..128 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            entered = true;
            break;
        }
    }
    assert!(entered, "the ETH ISR was dispatched");
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ENTRY {
            // the bits; the DMA engine landed the frame bytes in the buffer.
            let dmasr = m.core.mem().read_word(RESULT).unwrap();
            assert_eq!(
                dmasr & 0x0001_0040,
                0x0001_0040,
                "NIS|RS latched into DMASR"
            );
            assert_eq!(m.core.mem().read_word(BUF).unwrap(), 0x4443_4241);
            assert_eq!(m.core.mem().read_word(BUF + 4).unwrap(), 0x0000_4645);
            assert_eq!(m.core.mem().read_word(DMA_SR).unwrap() & 0x0001_0040, 0);
            return;
        }
    }
    panic!("the ETH ISR did not return to the spin loop");
}

/// A SETUP packet driven onto the USB OTG FS bus (IRQ 67, exception 83)
/// wakes the controller's RX ISR, which pops the status word and clears
/// GINTSTS. The IRQ sits on ISER2 bit 3, beyond the low 32 lines.
#[test]
fn otg_fs_dispatches_its_isr() {
    use vioarm_core::board;

    const FS_GRSTCTL: u32 = 0x5000_0010;
    const FS_GUSBCFG: u32 = 0x5000_000C;
    const FS_GAHBCFG: u32 = 0x5000_0008;
    const FS_GINTSTS: u32 = 0x5000_0014;
    const FS_GINTMSK: u32 = 0x5000_0018;
    const NVIC_ISER2: u32 = 0xE000_E108;
    const RESULT: u32 = 0x2000_0000;
    const ISR: u32 = ENTRY + 0x20;

    let mut m = Machine::armv7m(board::stm32f107());
    // Spin, then the ISR pops the RX status word, stores it, clears GINTSTS,
    // and returns.
    m.load_image(&load_flat(ENTRY, &[0xFE, 0xE7]));
    m.load_image(&load_flat(
        ISR,
        &[
            0x03, 0x48, 0x01, 0x68, // ldr r0,[pc,#12]; ldr r1,[r0]   (GRXSTSR)
            0x03, 0x48, 0x01, 0x60, // ldr r0,[pc,#12]; str r1,[r0]   (RESULT)
            0x03, 0x48, 0x04, 0x49, // ldr r0,[pc,#12]; ldr r1,[pc,#16] (GINTSTS, mask)
            0x01, 0x60, 0x70, 0x47, // str r1,[r0]; bx lr
            0x1C, 0x00, 0x00, 0x50, // .word 0x5000001C (FS_GRXSTSR)
            0x00, 0x00, 0x00, 0x20, // .word 0x20000000 (RESULT)
            0x14, 0x00, 0x00, 0x50, // .word 0x50000014 (FS_GINTSTS)
            0xFF, 0xFF, 0xFF, 0xFF, // .word 0xFFFFFFFF
        ],
    ));
    {
        let mem = m.core.mem();
        mem.write_word(FLASH, 0x2000_8000).unwrap(); // SP
        mem.write_word(FLASH + 4, ENTRY | 1).unwrap(); // reset vector
                                                       // Vector 83 = OTG_FS IRQ 67 at FLASH + 83 * 4.
        mem.write_word(FLASH + 83 * 4, ISR | 1).unwrap();
    }
    m.reset().unwrap();
    {
        let mem = m.core.mem();
        // Device mode, soft reset, re-assert device mode, then mask the RX
        // level and enable the IRQ on ISER2 bit (67 - 64).
        mem.write_word(FS_GRSTCTL, 1).unwrap(); // CSRST
        mem.write_word(FS_GUSBCFG, 1 << 30).unwrap(); // FDMOD
        mem.write_word(FS_GAHBCFG, 1).unwrap(); // GINT
        mem.write_word(FS_GINTMSK, 1 << 4).unwrap(); // RXFLVL
        mem.write_word(NVIC_ISER2, 1 << 3).unwrap(); // OTG_FS
    }
    // A SETUP packet driven onto the bus: the RX status FIFO queues it.
    let frame: [u8; 10] = [0x02, 8, 0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00];
    {
        let mem = m.core.mem();
        for byte in frame {
            for dev in mem.devices_mut() {
                dev.drive_inputs(u32::from(byte));
            }
        }
    }
    let mut entered = false;
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ISR {
            entered = true;
            break;
        }
    }
    assert!(entered, "the OTG_FS ISR was dispatched");
    // The ISR stores the RX status (PKTSTS=2, BCNT=8), clears GINTSTS, returns.
    for _ in 0..64 {
        m.step().unwrap();
        if m.core.regs.pc & !1 == ENTRY {
            let status = m.core.mem().read_word(RESULT).unwrap();
            assert_eq!((status >> 4) & 0x7FF, 8, "BCNT 8");
            assert_eq!((status >> 17) & 0xF, 2, "PKTSTS SETUP");
            assert_eq!(m.core.mem().read_word(FS_GINTSTS).unwrap() & (1 << 4), 0);
            return;
        }
    }
    panic!("the OTG_FS ISR did not return to the spin loop");
}

#[test]
fn cyccnt_incudes_flash_wait_states() {
    use vioarm_core::board;
    // Four Thumb nops (movs r0,#0) at ENTRY, flash wait states via FLASH_ACR.
    const FLASH_ACR: u32 = 0x4002_2000;
    let mut m = Machine::armv7m(board::stm32f103());
    // Set 2 wait states.
    m.core.mem().write_word(FLASH_ACR, 2).unwrap();
    m.load_image(&vioarm_core::loader::load_flat(
        ENTRY,
        &[0x00, 0x20, 0x00, 0x20, 0x00, 0x20, 0x00, 0x20, 0xFE, 0xE7],
    ));
    for _ in 0..4 {
        m.step().unwrap();
    }
    assert_eq!(m.core.cycles, 4);
    assert_eq!(m.core.cyccnt, 4 * (1 + 2));
    // Back to 0 WS: cyccnt catches up by 1 per insn.
    m.core.mem().write_word(FLASH_ACR, 0).unwrap();
    m.step().unwrap();
    assert_eq!(m.core.cycles, 5);
    assert_eq!(m.core.cyccnt, 12 + 1);
}
