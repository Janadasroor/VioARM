//! Call trampolines for JIT-emitted machine code.
//!
//! # Why this crate exists
//!
//! `workspace.lints.rust.unsafe_code = "forbid"` applies to all of
//! `vioarm-core`, and `forbid` — unlike `deny` — cannot be weakened by a
//! targeted `#[allow]` anywhere in the crate. Calling emitted machine code
//! (transmuting an entry pointer to a function pointer and jumping to it)
//! is inherently unsafe, so the call site cannot live in `vioarm-core`.
//! This micro-crate encapsulates exactly that: two tiny wrappers whose
//! audit surface is Three Lines of Unsafe (marked below), called by the
//! Phase-2 emitter through safe signatures.
//!
//! # SAFETY CASE (jit-roadmap P2-0)
//!
//! A `safe` wrapper around an indirect machine-code jump is sound only if
//! every reachable entry point is valid emitted code with the matching ABI.
//! That rests on three legs, all enforced outside this crate's lines:
//!
//! 1. **Single producer.** The only producer of entry pointers is the
//!    `vioarm-core` JIT emitter (`jit/emit.rs` and its Phase-2 templates),
//!    which hands out pointers solely to committed `dynasmrt`
//!    `ExecutableBuffer`s it owns (executable, alive, same-process).
//! 2. **ABI match.** `call0` uses the C ABI and `call1` uses `sysv64` on
//!    x86_64 (`C` elsewhere) with `u64` in/out; every template honors it
//!    (covered by the P2-2 template tests, which execute through these
//!    wrappers).
//! 3. **No arbitrary entry.** Nothing else in the tree calls these
//!    functions (enforced by review: `grep call0/call1` must show only the
//!    emitter driver and these tests).
//!
//! Residual risk (emitter miscompilation jumping somewhere unintended) is
//! the general JIT-correctness risk, covered by template unit tests (P2-2)
//! and differential fuzzing (P3-2) — not by this crate's lines, which do
//! nothing but jump.
//!
//! # Hygiene
//!
//! This crate does not inherit `workspace.lints` (which would forbid
//! `unsafe_code` with no override): its own `[lints]` table allows
//! `unsafe_code` for exactly the two marked blocks and keeps everything
//! else at the workspace's levels. Any new `unsafe` here must extend the
//! SAFETY CASE above.

#![deny(missing_docs)]

/// Call JIT-emitted code at `entry` with no argument, returning its `u64`
/// result (C ABI).
///
/// # Caller obligations (see SAFETY CASE above)
///
/// `entry` must point to committed, live, executable emitter output using
/// the C ABI with a `u64` return. The emitter upholds this for every
/// pointer it hands out; do not call with any other pointer.
///
/// `clippy::not_unsafe_ptr_arg_deref` is allowed here deliberately: the
/// lint is right in general, but marking these `unsafe fn` would push the
/// `unsafe {}` block into `vioarm-core`, where `forbid(unsafe_code)` bans
/// it. Encapsulating the jump here — with the obligations above upheld by
/// the emitter legs — keeps the audit surface at two marked blocks.
#[must_use]
#[allow(clippy::not_unsafe_ptr_arg_deref)]
pub fn call0(entry: *const u8) -> u64 {
    assert!(!entry.is_null(), "vioarm-jit-call: null entry pointer");
    // THREE LINES OF UNSAFE (1/2): transmute the entry pointer and jump.
    // `sysv64` on x86_64 matches the SysV-only emitter (including Win64).
    #[cfg(target_arch = "x86_64")]
    let target: extern "sysv64" fn() -> u64 = unsafe { core::mem::transmute(entry) };
    #[cfg(not(target_arch = "x86_64"))]
    let target: extern "C" fn() -> u64 = unsafe { core::mem::transmute(entry) };
    target()
}

/// Call JIT-emitted code at `entry` with one `u64` argument, returning its
/// `u64` result.
///
/// # Caller obligations (see SAFETY CASE above)
///
/// As in [`call0`], plus: the emitted entry must take exactly one `u64`
/// argument and return `u64` (same deliberate lint allow). On x86_64 the
/// entry uses the System V convention (`sysv64`: argument in RDI — the
/// emitter is SysV-only), which is identical to `C` on Linux/macOS and the
/// only correct convention on Windows.
#[must_use]
#[allow(clippy::not_unsafe_ptr_arg_deref)]
pub fn call1(entry: *const u8, arg: u64) -> u64 {
    assert!(!entry.is_null(), "vioarm-jit-call: null entry pointer");
    // THREE LINES OF UNSAFE (2/2): transmute the entry pointer and jump.
    #[cfg(target_arch = "x86_64")]
    let target: extern "sysv64" fn(u64) -> u64 = unsafe { core::mem::transmute(entry) };
    #[cfg(not(target_arch = "x86_64"))]
    let target: extern "C" fn(u64) -> u64 = unsafe { core::mem::transmute(entry) };
    target(arg)
}

#[cfg(test)]
mod tests {
    use dynasmrt::{dynasm, AssemblyOffset};

    // Only the x64 encoding path needs the trait in scope.
    #[cfg(target_arch = "x86_64")]
    use dynasmrt::DynasmApi;

    use super::*;

    #[cfg(target_arch = "x86_64")]
    fn assemble_ret42() -> dynasmrt::ExecutableBuffer {
        let mut ops = dynasmrt::x64::Assembler::new().unwrap();
        dynasm!(ops
            ; .arch x64
            ; mov eax, 42i32
            ; ret
        );
        ops.finalize().unwrap()
    }

    #[cfg(target_arch = "aarch64")]
    fn assemble_ret42() -> dynasmrt::ExecutableBuffer {
        let mut ops = dynasmrt::aarch64::Assembler::new().unwrap();
        dynasm!(ops
            ; .arch aarch64
            ; mov x0, #42
            ; ret
        );
        ops.finalize().unwrap()
    }

    #[cfg(target_arch = "x86_64")]
    fn assemble_add1() -> dynasmrt::ExecutableBuffer {
        let mut ops = dynasmrt::x64::Assembler::new().unwrap();
        dynasm!(ops
            ; .arch x64
            ; mov rax, rdi
            ; add rax, 1i8
            ; ret
        );
        ops.finalize().unwrap()
    }

    #[cfg(target_arch = "aarch64")]
    fn assemble_add1() -> dynasmrt::ExecutableBuffer {
        let mut ops = dynasmrt::aarch64::Assembler::new().unwrap();
        dynasm!(ops
            ; .arch aarch64
            ; add x0, x0, #1
            ; ret
        );
        ops.finalize().unwrap()
    }

    #[test]
    fn call0_returns_emitted_value() {
        let buf = assemble_ret42();
        assert_eq!(call0(buf.ptr(AssemblyOffset(0))), 42);
    }

    #[test]
    fn call1_passes_argument() {
        let buf = assemble_add1();
        assert_eq!(call1(buf.ptr(AssemblyOffset(0)), 41), 42);
    }

    #[test]
    #[should_panic(expected = "null entry pointer")]
    fn call0_rejects_null() {
        let _ = call0(core::ptr::null());
    }

    #[test]
    #[should_panic(expected = "null entry pointer")]
    fn call1_rejects_null() {
        let _ = call1(core::ptr::null(), 0);
    }

    /// Branch 2.3 (QUALITY-ROADMAP): verify that calling a SysV JIT entry
    /// through `call1` preserves callee-saved registers (`r12`-`r15`; `rbx` is
    /// LLVM-reserved and clobbered/restored inside the JIT body) with explicit
    /// 16-byte stack alignment before `call`.
    #[cfg(target_arch = "x86_64")]
    #[test]
    fn call1_preserves_callee_saved_canaries() {
        let mut ops = dynasmrt::x64::Assembler::new().unwrap();
        extern "sysv64" fn call1_sysv(entry: *const u8, arg: u64) -> u64 {
            call1(entry, arg)
        }
        dynasm!(ops
            ; .arch x64
            ; push rbp
            ; push rbx
            ; push r12
            ; push r13
            ; push r14
            ; push r15
            ; sub rsp, 8
            // Clobber every callee-saved register inside the JIT body.
            ; mov rbx, QWORD 0x1111_1111_1111_1111u64 as i64
            ; mov r12, QWORD 0x2222_2222_2222_2222u64 as i64
            ; mov r13, QWORD 0x3333_3333_3333_3333u64 as i64
            ; mov r14, QWORD 0x4444_4444_4444_4444u64 as i64
            ; mov r15, QWORD 0x5555_5555_5555_5555u64 as i64
            ; lea rax, [rdi + 7]
            ; add rsp, 8
            ; pop r15
            ; pop r14
            ; pop r13
            ; pop r12
            ; pop rbx
            ; pop rbp
            ; ret
        );
        let buf = ops.finalize().unwrap();
        let entry = buf.ptr(AssemblyOffset(0));

        let c12: u64 = 0xCAFE_BABE_0000_0012;
        let c13: u64 = 0xCAFE_BABE_0000_0013;
        let c14: u64 = 0xCAFE_BABE_0000_0014;
        let c15: u64 = 0xCAFE_BABE_0000_0015;
        let (out12, out13, out14, out15): (u64, u64, u64, u64);
        let ret: u64;
        // Seed r12-r15 with known canaries, invoke `call1(entry, 35)`, and
        // verify they survive the full trampoline + JIT round-trip intact.
        unsafe {
            core::arch::asm!(
                "mov r11, rsp",
                "sub rsp, 16",
                "and rsp, -16",
                "mov [rsp], r11",
                "call {tramp}",
                "mov rsp, [rsp]",
                tramp = in(reg) call1_sysv as extern "sysv64" fn(*const u8, u64) -> u64,
                in("rdi") entry,
                in("rsi") 35u64,
                inout("r12") c12 => out12,
                inout("r13") c13 => out13,
                inout("r14") c14 => out14,
                inout("r15") c15 => out15,
                lateout("rax") ret,
                clobber_abi("sysv64"),
            );
        }
        assert_eq!(ret, 42);
        assert_eq!(out12, c12, "r12 clobbered");
        assert_eq!(out13, c13, "r13 clobbered");
        assert_eq!(out14, c14, "r14 clobbered");
        assert_eq!(out15, c15, "r15 clobbered");
    }
}
