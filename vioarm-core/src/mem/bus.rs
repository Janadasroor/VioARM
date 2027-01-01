//! The guest-visible memory interface.
//!
//! A `Bus` is what a CPU executes against. It is deliberately byte-granular:
//! multi-byte accesses must be implemented on top of it so alignment policy is
//! owned by one place per memory type. The CPU never knows whether it is
//! talking to RAM, flash, or a device; it only sees this trait.

use crate::error::BusError;
use crate::hooks::Hooks;

/// `VTOR` (the vector table offset register): the default vector-table base
/// address consulted when no `SCB` overrides the answer.
const VTOR_ADDR: u32 = 0xE000_ED08;

/// A region of the address space that a `Bus` can service.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Region {
    /// First address (inclusive).
    pub base: u32,
    /// Size in bytes.
    pub len: u32,
}

impl Region {
    /// A bus region spanning `base..base + len`.
    #[must_use]
    pub const fn new(base: u32, len: u32) -> Self {
        Self { base, len }
    }

    /// Whether `addr` falls inside this region.
    #[must_use]
    pub const fn contains(&self, addr: u32) -> bool {
        let end = self.base.saturating_add(self.len);
        addr >= self.base && addr < end
    }
}

/// A `Bus` is the unit that services load/store requests from the CPU.
pub trait Bus {
    /// Read one byte.
    ///
    /// # Errors
    ///
    /// Returns `BusError::Reserved` if `addr` is not serviced by this bus.
    fn read(&mut self, addr: u32) -> Result<u8, BusError>;

    /// Write one byte.
    ///
    /// # Errors
    ///
    /// Returns `BusError::Reserved` if `addr` is not serviced by this bus.
    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError>;

    /// Read a little-endian halfword. Implemented as two byte reads so
    /// alignment is a property of the underlying memory, not this default.
    ///
    /// # Errors
    ///
    /// Returns `BusError::Reserved` if `addr` is not serviced by this bus.
    fn read_half(&mut self, addr: u32) -> Result<u16, BusError> {
        let lo = self.read(addr)?;
        let hi = self.read(addr.wrapping_add(1))?;
        Ok(u16::from_le_bytes([lo, hi]))
    }

    /// Debugger-style flash access for image loading: force the gate open
    /// (or shut) around host-side provisioning, like an SWD programmer's
    /// unlock-program-lock sequence. Only the loader calls this; firmware
    /// still goes through its controller's state machine. Default: no
    /// gate exists, so nothing happens.
    fn set_loader_unlock(&mut self, _on: bool) {}

    /// Raw pointer to the write-generation counter, for JIT fast-path
    /// stores (one `inc` per emitted store keeps the generation exact).
    /// Creating the pointer is safe; dereferencing happens in machine
    /// code. Default `None`: blocks containing stores then stay
    /// interpreted on such buses (safe, slower).
    fn write_epoch_ptr(&mut self) -> Option<*mut u64> {
        None
    }

    /// Translate a data access to host memory (P2-3): `Direct` hands out a
    /// page-aligned host base plus the contiguous length available from
    /// it (the caller verifies the access fits one page); `Indirect`
    /// covers devices, gated regions, and unmapped addresses, which the
    /// JIT side-exits to the interpreter for. Creating the pointer is
    /// safe; the JIT dereferences it only after a TLB tag+permission hit,
    /// and mappings are stable: banks never reallocate, and any
    /// reconfiguration purges the TLB (see `config_epoch`). Default:
    /// `Indirect` (safe everywhere).
    fn translate(&mut self, _addr: u32, _access: MpuAccess) -> DataTranslate {
        DataTranslate::Indirect
    }

    /// Write a little-endian halfword.
    ///
    /// # Errors
    ///
    /// Returns `BusError::Reserved` if `addr` is not serviced by this bus.
    fn write_half(&mut self, addr: u32, val: u16) -> Result<(), BusError> {
        let [lo, hi] = val.to_le_bytes();
        self.write(addr, lo)?;
        self.write(addr.wrapping_add(1), hi)
    }

    /// Read a little-endian word.
    ///
    /// # Errors
    ///
    /// Returns `BusError::Reserved` if `addr` is not serviced by this bus.
    fn read_word(&mut self, addr: u32) -> Result<u32, BusError> {
        let lo = self.read(addr)?;
        let hi = self.read(addr.wrapping_add(1))?;
        let b2 = self.read(addr.wrapping_add(2))?;
        let b3 = self.read(addr.wrapping_add(3))?;
        Ok(u32::from_le_bytes([lo, hi, b2, b3]))
    }

    /// Write a little-endian word.
    ///
    /// # Errors
    ///
    /// Returns `BusError::Reserved` if `addr` is not serviced by this bus.
    fn write_word(&mut self, addr: u32, val: u32) -> Result<(), BusError> {
        let [b0, b1, b2, b3] = val.to_le_bytes();
        self.write(addr, b0)?;
        self.write(addr.wrapping_add(1), b1)?;
        self.write(addr.wrapping_add(2), b2)?;
        self.write(addr.wrapping_add(3), b3)
    }
}

/// A translated data access (P2-3): either directly-mapped host bytes or
/// a side exit. See `Bus::translate`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataTranslate {
    /// Host page base (page-aligned) plus contiguous bytes available from
    /// it. The page alignment is load-bearing: the JIT checks page
    /// crossings against it, and the TLB tags whole pages.
    Direct {
        /// Host page base (page-aligned).
        ptr: *mut u8,
        /// Contiguous bytes available from it.
        len: u32,
    },
    /// Device window, gated region, or unmapped address: the JIT side-exits
    /// and the interpreter performs the access (MMIO semantics, faults).
    Indirect,
}

/// What the CPU is doing with an address, as far as MPU permission checks are
/// concerned: an instruction fetch, a data read, or a data write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MpuAccess {
    /// An instruction fetch.
    Fetch,
    /// A data read.
    Read,
    /// A data write.
    Write,
}

/// The `PMSAv8` permission bits, mirroring QEMU's `PAGE_*` protection flags.
pub const PROT_READ: u8 = 0x1;
/// The `PMSAv8` permission bits, mirroring QEMU's `PAGE_*` protection flags.
pub const PROT_WRITE: u8 = 0x2;
/// The `PMSAv8` permission bits, mirroring QEMU's `PAGE_*` protection flags.
pub const PROT_EXEC: u8 = 0x4;

/// The `PMSAv8` MPU permission result for one address, mirroring QEMU's
/// `pmsav8_mpu_lookup`: the raw permission bits plus the matched region.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MpuLookup {
    /// The `PROT_READ`/`PROT_WRITE`/`PROT_EXEC` permission bits.
    pub prot: u8,
    /// The matched MPU region number, or `None` when the default map decided
    /// (MPU disabled, `PRIVDEFENA` background, or a multiple-region hit).
    pub region: Option<u8>,
}

impl MpuLookup {
    /// The M-profile default system address map permission bits, from QEMU's
    /// `get_phys_addr_pmsav7_default` (`ROM`/`SRAM`/`RAM`: read/write/execute;
    /// peripheral/device/system: read/write).
    #[must_use]
    pub const fn background_prot(addr: u32) -> u8 {
        match addr {
            // ROM / SRAM / two RAM ranges.
            0x0000_0000..=0x1FFF_FFFF
            | 0x2000_0000..=0x3FFF_FFFF
            | 0x6000_0000..=0x7FFF_FFFF
            | 0x8000_0000..=0x9FFF_FFFF => PROT_READ | PROT_WRITE | PROT_EXEC,
            // Peripheral / Device / System.
            0x4000_0000..=0x5FFF_FFFF
            | 0xA000_0000..=0xBFFF_FFFF
            | 0xC000_0000..=0xDFFF_FFFF
            | 0xE000_0000..=0xFFFF_FFFF => PROT_READ | PROT_WRITE,
        }
    }
}

/// An IDAU's security attribution for one address — the implementation-defined
/// half of the ARMv8-M security attribution.
///
/// The core consults this through `PeripheralBus` for the `TT` instruction
/// family. A `None` (no IDAU) machine falls back to the `irvalid = false`
/// case.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IdauAttribution {
    /// The IDAU region number (the address `Addr[31:28]` on the ARMSSE).
    pub region: u8,
    /// Whether the region is attributed Non-secure.
    pub ns: bool,
    /// Whether the region is a Non-secure-callable region.
    pub nsc: bool,
    /// Whether the IDAU exempts the address from the SAU/IDAU attribution
    /// (the ARMSSE exempts its system-address aliases).
    pub exempt: bool,
}

/// The SAU's region match for one address — the architecturally-defined half
/// of the ARMv8-M security attribution, consulted when `SAU_CTRL.ENABLE == 1`
/// (the `TT` family's security lookup, mirroring QEMU's `v8m_security_lookup`
/// region loop).
///
/// The core folds `SAU_CTRL.ALLNS` and the IDAU upgrade around the result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SauHit {
    /// No enabled SAU region covers the address (the result is then the
    /// default, which the QEMU oracle leaves Secure).
    None,
    /// Exactly one enabled region covers the address; `index` is its region
    /// number and `nsc` whether `SAU_RLAR.NSC` marks it Non-secure-callable.
    Region {
        /// Covering region number.
        index: u8,
        /// Whether `SAU_RLAR.NSC` marks it Non-secure-callable.
        nsc: bool,
    },
    /// Two or more enabled regions overlap the address: the result collapses
    /// to Secure with no valid region number.
    Multiple,
}

/// A `Bus` whose machine can also advance time and deliver interrupts.
///
/// Plain memory implements the default no-ops; a `SystemMemory` with an NVIC
/// and timer peripherals implements the real behavior. The interrupt
/// handshake is two-phase: `next_exception` *peeks* (side-effect free, may be
/// called repeatedly) and `acknowledge_exception` *consumes* after the core
/// commits to taking the exception.
pub trait PeripheralBus: Bus {
    /// Peek: the lowest-numbered exception that should be taken right now,
    /// honoring the core's mask (`PRIMASK`/`FAULTMASK`/`BASEPRI`) and current
    /// exception priority, or `None`. Must not consume.
    fn next_exception(
        &mut self,
        primask: bool,
        faultmask: bool,
        basepri: u8,
        current_ipsr: u16,
    ) -> Option<u8>;

    /// Consume: the core is taking exception `n`; drop the corresponding
    /// pending latch(es).
    fn acknowledge_exception(&mut self, n: u8);

    /// Entry: the core has entered exception `n` (including synchronous
    /// exceptions such as `SVC` and faults). Default: untracked.
    fn note_exception_entry(&mut self, _n: u16) {}

    /// Return: the core is leaving exception `n` via `EXC_RETURN`. A bus that
    /// masks re-pending while a line is active clears the mark here, so a
    /// still-asserted source may pend again. Default: untracked.
    fn note_exception_return(&mut self, _n: u16) {}

    /// Flash wait-state latency sampled for fetch-cycle accounting.
    /// Bare `FlatMemory` falls back to probing the legacy STM32 ACR addresses
    /// for synthetic cycle-count tests; `SystemMemory` overrides this to read
    /// only the board's actual attached STM32 Flash device (0 on non-STM32).
    fn flash_wait_states(&mut self) -> u64 {
        let ws_f1 = self
            .read_word(0x4002_2000)
            .map(|v| (v & 0x7) as u64)
            .unwrap_or(0);
        let ws_f4 = self
            .read_word(0x4002_3C00)
            .map(|v| (v & 0xF) as u64)
            .unwrap_or(0);
        let ws_h7 = self
            .read_word(0x5200_2000)
            .map(|v| (v & 0xF) as u64)
            .unwrap_or(0);
        ws_f1.max(ws_f4).max(ws_h7)
    }

    /// Advance all peripherals by one machine cycle.
    fn tick_cycle(&mut self) {}

    /// Advance all peripherals by `delta` machine cycles. Default is `delta`
    /// calls to `tick_cycle` for back-compat.
    fn tick_by(&mut self, delta: u64) {
        for _ in 0..delta {
            self.tick_cycle();
        }
    }

    /// Reset all peripheral state.
    fn reset_peripherals(&mut self) {}

    /// Host-side output channel: drain bytes the named device emitted since
    /// the last drain (see [`Peripheral::drain_output`](crate::device::Peripheral::drain_output)).
    /// Default: no named channels (plain memory).
    fn drain_channel(&mut self, _name: &str) -> Vec<u8> {
        Vec::new()
    }

    /// Whether the system control block has latched `AIRCR.SYSRESETREQ`; the
    /// machine performs a full reset when set. Default: no such request.
    fn reset_requested(&self) -> bool {
        false
    }

    /// The hook registry, if this memory fires hooks. Default: none (plain
    /// memories neither register nor fire; `FlatMemory` and `SystemMemory`
    /// both do).
    fn hooks(&self) -> Option<&Hooks> {
        None
    }

    /// Mutable hook registry. Default: none.
    fn hooks_mut(&mut self) -> Option<&mut Hooks> {
        None
    }

    /// Inject `bytes` into the named device's host-input channel (USART RX,
    /// CAN RX frames, SPI MISO, ...). Returns whether a device by that name
    /// exists. Default: no devices (plain memories decline).
    fn drive_device(&mut self, _name: &str, _bytes: &[u8]) -> bool {
        false
    }

    /// Record escalated-fault status into the SCB's `CFSR`/`HFSR` (the bits to
    /// OR in). The core calls this when it folds a fault into HardFault, so
    /// firmware can read the cause back. Default: no recording (plain memory).
    fn record_fault(&mut self, _cfsr_bits: u32, _hfsr_bits: u32) {}

    /// Record a precise data bus fault at `addr` (`BFSR.PRECISERR` +
    /// `BFARVALID`, `BFAR = addr`, plus the given `HFSR` bits). Default: no
    /// recording (plain memory).
    fn record_bus_fault(&mut self, _addr: u32, _hfsr_bits: u32) {}

    /// Record a `SecureFault` `SFSR` cause (`INVIS`/`INVER`, v8-M): a Secure
    /// exception return failed its integrity signature or `ES`/`DCRS`
    /// validity check. Default: no recording (plain memory, no `SecureFault`).
    fn record_secure_fault(&mut self, _bits: u32) {}

    /// Whether the memory-protection unit (if any) permits the core's `access`
    /// to `addr` in the given privilege and exception context. `privileged` is
    /// whether the core is executing privileged; `exception` is the current
    /// exception number (0 in Thread mode) so the NMI/HardFault bypass can be
    /// honored. The core calls this before every instruction fetch and data
    /// access. Default: always permitted (plain memory has no MPU).
    fn mpu_check(
        &mut self,
        _addr: u32,
        _access: MpuAccess,
        _privileged: bool,
        _exception: u16,
    ) -> bool {
        true
    }

    /// Whether the full 4 KiB page `[page_base, page_base + 0x1000)` has uniform
    /// MPU permissions and is safe to cache as a single JIT TLB entry.
    fn mpu_page_uniform(&self, _page_base: u32) -> bool {
        true
    }

    /// Generation of fetch-affecting configuration (MPU regions/enablement,
    /// SAU/IDAU attribution, and whatever else can change what an already-
    /// decoded block means). The JIT runner purges its cache when this
    /// changes and exits the running block when it changes mid-block, so a
    /// missed bump is silent wrong execution: any bus with fetch-affecting
    /// state MUST override this. Default `None` means untracked (the runner
    /// then assumes change at every block boundary: safe, slow).
    fn config_epoch(&self) -> Option<u64> {
        None
    }

    /// Generation of bus writes: bumped on every successful `write`
    /// (byte/halfword/word funnels through it, as do DMA/mailbox drains
    /// and debugger writes). The JIT runner skips content revalidation
    /// while this is unchanged since its last validation — no write means
    /// no byte could have changed — so a missed bump is silent wrong
    /// execution: every `Bus` implementation MUST bump this on a successful
    /// write (or override with `None`, which revalidates every entry:
    /// safe, slow).
    fn write_epoch(&self) -> Option<u64> {
        None
    }

    /// Record an MPU access violation at `addr` (an instruction fetch when
    /// `fetch` is true), so firmware reads the cause back through `MMFAR` and
    /// the `MMFSR` bits in `CFSR` plus `HFSR.FORCED` (the escalated-to-
    /// `HardFault` case). Default: no recording (plain memory).
    fn mpu_fault(&mut self, _addr: u32, _fetch: bool) {}

    /// Record an MPU access violation taken as a distinct `MemManage` fault
    /// at `addr` (an instruction fetch when `fetch` is true): the `MMFSR`/
    /// `MMFAR` recording without `HFSR.FORCED`. Default: no recording.
    fn mpu_violation(&mut self, _addr: u32, _fetch: bool) {}

    /// The IDAU's security attribution for `addr`, or `None` when the machine
    /// has no IDAU. The core consults this for the `TT` instruction family's
    /// security lookup. Default: no IDAU.
    fn idau_attribution(&mut self, _addr: u32) -> Option<IdauAttribution> {
        None
    }

    /// The SAU's region match for `addr` (see [`SauHit`]), consulted for the
    /// `TT` security lookup when `SAU_CTRL.ENABLE == 1`. Default: no SAU.
    fn sau_hit(&mut self, _addr: u32) -> SauHit {
        SauHit::None
    }

    /// The `PMSAv8` MPU permission lookup for `addr` in the `secure` register
    /// bank and `privileged` mode (QEMU's `pmsav8_mpu_lookup`, probed with a
    /// read), for the `TT` instruction family's permission bits. Default (no
    /// `PMSAv8` MPU): the M-profile default map with no matched region.
    fn mpu_lookup_v8(&mut self, addr: u32, _secure: bool, _privileged: bool) -> MpuLookup {
        MpuLookup {
            prot: MpuLookup::background_prot(addr),
            region: None,
        }
    }

    /// Mirror the core's current security state into a device that banks its
    /// registers on it (the `v8-M` MPU). Default: nothing.
    fn set_secure(&mut self, _secure: bool) {}

    /// The security state the external interrupt `line` targets (v8-M `ITNS`):
    /// true when the line is configured Secure, false (the reset default) when
    /// it targets Non-secure. A bus with no NVIC has no lines and always
    /// reports Secure.
    fn nvic_irq_targets_secure(&mut self, _line: u32) -> bool {
        true
    }

    /// The vector-table base for the given security state, from which the core
    /// reads exception `n`'s entry on exception entry. Default: the `VTOR`
    /// register (address 0 when no `SCB` is on the bus). A v8-M `SCB` answers
    /// with the banked `S_VTOR` when `secure` is set.
    fn vector_table_base(&mut self, _secure: bool) -> u32 {
        self.read_word(VTOR_ADDR).unwrap_or(0) & !0x7F
    }
}
