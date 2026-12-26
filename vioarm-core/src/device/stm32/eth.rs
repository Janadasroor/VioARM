//! The STM32F1/F4 Ethernet controller (`ETHERNET_MAC`/`Ethernet_MAC`), driven
//! by the SVD-generated register tables.
//!
//! The SVD splits one controller across four peripherals — MAC at
//! `0x4002_8000`, MMC at `0x4002_8100`, PTP at `0x4002_8700`, DMA at
//! `0x4002_9000` — so [`Eth`] reconnects them behind a single address space and
//! runs the parts the tables cannot: the descriptor-ring DMA engines and their
//! write-one-to-clear status, and the host channel that injects received
//! frames and drains transmitted ones.
//!
//! The controller has no view of the memory bus, so each descriptor fetch and
//! each frame store is queued into an [`EthMailbox`] shared with
//! [`crate::mem::system::SystemMemory`], which drains it after every device tick. At most one read
//! is outstanding at a time: a phased state machine walks the RX ring (read
//! the descriptor, write the frame into its buffer, write back the status word)
//! and the TX ring (read the descriptor, read the frame data, write back the
//! cleared ownership word). The engines run only while the MAC is enabled for
//! that direction (`MACCR.RE` + `DMAOMR.SR` for RX, `MACCR.TE` + `DMAOMR.ST`
//! for TX).
//!
//! The controller raises two NVIC lines: `ETH` and `ETH_WKUP`, found by name
//! in the MAC table (61/62 on both the F107 and the F407). Line 0 is the DMA
//! normal-interrupt summary gated by `DMAIER.NISE`; line 1 is a wakeup latch
//! from the magic-packet filter (`MACPMTCSR.MPE`), gated by `MACIMR.PMTIM`,
//! cleared by reading `MACPMTCSR`. `pending()` is level-based on the latches,
//! so the ISR must clear them with its write-back (no `acknowledge` latch).
//!
//! The host channel frames every frame with an opcode and a two-byte little-
//! endian length (Ethernet frames run to 1518 bytes, beyond one byte). Input:
//! `[CMD_RX, len_lo, len_hi, payload...]`; output: `[EVT_TX, len_lo, len_hi,
//! payload...]`.

use crate::device::svd::{Access, Device, PeripheralDef, RegisterDef};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

// MAC window register offsets.
const MACCR: u32 = 0x00;
#[allow(dead_code)] // frame filter, written through the generic path
const MACFFR: u32 = 0x04;
#[allow(dead_code)] // hash filters, written through the generic path
const MACHTHR: u32 = 0x08;
#[allow(dead_code)] // hash filters, written through the generic path
const MACHTLR: u32 = 0x0c;
const MACMIIAR: u32 = 0x10;
#[allow(dead_code)] // MII data register, no PHY behind the model
const MACMIIDR: u32 = 0x14;
const MACPMTCSR: u32 = 0x2c;
#[allow(dead_code)] // MAC wakeup source address, read through the generic path
const MACSR: u32 = 0x38;
const MACIMR: u32 = 0x3c;
const MACA0HR: u32 = 0x40;
const MACA0LR: u32 = 0x44;

// DMA window register offsets.
const DMABMR: u32 = 0x00;
const DMATPDR: u32 = 0x04;
const DMARPDR: u32 = 0x08;
const DMARDLAR: u32 = 0x0c;
const DMATDLAR: u32 = 0x10;
const DMASR: u32 = 0x14;
const DMAOMR: u32 = 0x18;
const DMAIER: u32 = 0x1c;
const DMACHTDR: u32 = 0x48;
const DMACHRDR: u32 = 0x4c;

// MACCR bits.
const RE: u32 = 1 << 2; // receiver enable
const TE: u32 = 1 << 3; // transmitter enable

// MACMIIAR bits: the MII busy bit is cleared as soon as the transaction
// "completes" (there is no PHY behind the model), so firmware's poll loop
// `while (ETH->MACMIIAR & MB)` can exit.
const MIIAR_MB: u32 = 1 << 0;
const MIIAR_MW: u32 = 1 << 1;
const PHY_BMCR: usize = 0;
const PHY_BMSR: usize = 1;
const PHY_ID1: usize = 2;
const PHY_ID2: usize = 3;

// MACPMTCSR / MACSR / MACIMR bits for the magic-packet wakeup line.
const PMTCSR_MPE: u32 = 1 << 1; // magic packet enable
const PMTCSR_MPR: u32 = 1 << 5; // magic packet received
const MACSR_PMTS: u32 = 1 << 3; // magic packet sent
const MACIMR_PMTIM: u32 = 1 << 3; // magic packet interrupt mask

// DMABMR bits.
const DMABMR_SR: u32 = 1 << 0; // software reset

// DMAOMR bits.
const DMAOMR_SR: u32 = 1 << 1; // receive start
const DMAOMR_ST: u32 = 1 << 13; // transmit start

// DMAIER bits.
const DMAIER_NISE: u32 = 1 << 16;
#[allow(dead_code)] // receive interrupt, enabled through the generic path
const DMAIER_RIE: u32 = 1 << 6;
#[allow(dead_code)] // transmit interrupt, enabled through the generic path
const DMAIER_TIE: u32 = 1 << 0;

// DMASR bits.
const DMASR_TS: u32 = 1 << 0; // transmit status
const DMASR_RS: u32 = 1 << 6; // receive status
const DMASR_NIS: u32 = 1 << 16; // normal interrupt summary
/// `RPS` read-only "running" encoding, shifted into place.
const DMASR_RPS_RUN: u32 = 0b01 << 17;
/// `TPS` read-only "running" encoding, shifted into place.
const DMASR_TPS_RUN: u32 = 0b001 << 20;

// Descriptor ring words.
const OWN: u32 = 0x8000_0000; // RDES0/TDES0 ownership bit
const RBS1_MASK: u32 = 0x1FFF; // RDES1 receive buffer 1 size
const TBS1_MASK: u32 = 0x1FFF; // TDES1 transmit buffer 1 size
const RX_FS: u32 = 0x0000_0200; // RDES0 first segment
const RX_LS: u32 = 0x0000_0100; // RDES0 last segment
#[allow(dead_code)] // frame length field, built inline in `rx_advance`
const RX_FL_MASK: u32 = 0x3FFF_0000; // RDES0 frame length (includes CRC)

// Host channel framing.
const CMD_RX: u8 = 0x01;
/// Output frame opcode for a transmitted frame.
const EVT_TX: u8 = 0x80;

fn eth_hash(mac: &[u8]) -> u32 {
    let mut crc = 0xFFFFFFFFu32;
    for &b in mac {
        crc ^= u32::from(b);
        for _ in 0..8 {
            if crc & 1 != 0 {
                crc = (crc >> 1) ^ 0xEDB88320;
            } else {
                crc >>= 1;
            }
        }
    }
    (!crc >> 26) & 0x3F
}

/// One's-complement sum of big-endian 16-bit words (odd tail padded).
fn csum_add(sum: u32, bytes: &[u8]) -> u32 {
    let mut acc = sum;
    let mut it = bytes.chunks_exact(2);
    for w in &mut it {
        acc += u32::from(u16::from_be_bytes([w[0], w[1]]));
    }
    if let Some(&last) = it.remainder().first() {
        acc += u32::from(last) << 8;
    }
    acc
}

/// Fold carries and complement: the checksum to store.
fn csum_fold(sum: u32) -> u16 {
    let mut acc = sum;
    while acc >> 16 != 0 {
        acc = (acc & 0xFFFF) + (acc >> 16);
    }
    !(acc as u16)
}

/// Whether `bytes` (checksum field included) sum to a valid one's
/// complement total.
fn csum_valid(bytes: &[u8]) -> bool {
    csum_fold(csum_add(0, bytes)) == 0
}

/// IPv4 header slice of an Ethernet frame: `(header, payload)` with the
/// header length from `IHL` (options included). `None` for non-IPv4, short,
/// or non-first fragments (only the first carries the transport header).
fn ipv4_split(frame: &[u8]) -> Option<(&[u8], &[u8])> {
    let ip = frame.get(14..)?;
    if ip.len() < 20 || ip[0] >> 4 != 4 {
        return None;
    }
    let ihl = usize::from(ip[0] & 0x0F) * 4;
    if ihl < 20 || ip.len() < ihl {
        return None;
    }
    // Fragment offset nonzero, or more-fragments with nonzero offset:
    // only the first fragment carries the transport header.
    if u16::from_be_bytes([ip[6], ip[7]]) & 0x1FFF != 0 {
        return None;
    }
    Some((&ip[..ihl], &ip[ihl..]))
}

/// Insert checksums per `TDES3.CIC`: 1 = IP header only; 2 = IP header +
/// transport checksum over the segment bytes (no pseudo-header); 3 = IP
/// header + transport checksum with pseudo-header. TCP/UDP/ICMP only;
/// anything else passes through untouched.
fn tx_insert_checksum(frame: &mut [u8], cic: u32) {
    if cic == 0 {
        return;
    }
    // Compute every checksum before touching the frame: the header and
    // segment slices borrow it immutably.
    let (ip_sum, l4_sum, seg_off, ck_off) = match ipv4_split(frame) {
        Some((hdr, seg)) => {
            let ip_sum = csum_fold(csum_add(0, &hdr_zeroed(hdr)));
            if cic == 1 {
                (Some(ip_sum), None, 0, 0)
            } else {
                let proto = hdr[9];
                let (ck_off, with_pseudo) = match proto {
                    6 => (16, cic == 3), // TCP checksum, pseudo iff CIC=3
                    17 => (6, cic == 3), // UDP checksum, pseudo iff CIC=3
                    1 => (2, false),     // ICMP checksum, never pseudo
                    _ => (usize::MAX, false),
                };
                if ck_off == usize::MAX || seg.len() < ck_off + 2 {
                    (Some(ip_sum), None, 0, 0)
                } else {
                    let mut sum = csum_add(0, &seg_zeroed(seg, ck_off));
                    if with_pseudo {
                        // IPv4 pseudo-header: src, dst, zero, proto, length.
                        sum = csum_add(sum, &hdr[12..20]);
                        sum += u32::from(proto);
                        sum += seg.len() as u32;
                    }
                    (Some(ip_sum), Some(csum_fold(sum)), 14 + hdr.len(), ck_off)
                }
            }
        }
        None => return,
    };
    if let Some(sum) = ip_sum {
        if frame.len() >= 14 + 12 {
            frame[14 + 10..14 + 12].copy_from_slice(&sum.to_be_bytes());
        }
    }
    if let Some(sum) = l4_sum {
        if frame.len() >= seg_off + ck_off + 2 {
            frame[seg_off + ck_off..seg_off + ck_off + 2].copy_from_slice(&sum.to_be_bytes());
        }
    }
}

/// Copy of `hdr` with its checksum field zeroed, for the header sum.
fn hdr_zeroed(hdr: &[u8]) -> Vec<u8> {
    let mut h = hdr.to_vec();
    if h.len() >= 12 {
        h[10] = 0;
        h[11] = 0;
    }
    h
}

/// Copy of `seg` with the 2-byte checksum at `ck_off` zeroed.
fn seg_zeroed(seg: &[u8], ck_off: usize) -> Vec<u8> {
    let mut s = seg.to_vec();
    if s.len() >= ck_off + 2 {
        s[ck_off] = 0;
        s[ck_off + 1] = 0;
    }
    s
}

/// Validate checksums with `MACCR.IPC` semantics: `None` when the frame is
/// not IPv4 (bypassed); otherwise `(header_ok, payload_ok, proto_known)`.
/// Payload covers TCP/UDP (with pseudo-header) and ICMP; other protocols
/// report no payload verdict.
fn rx_check_checksum(frame: &[u8]) -> Option<(bool, bool, bool)> {
    let (hdr, seg) = ipv4_split(frame)?;
    let header_ok = csum_valid(hdr);
    let proto = hdr[9];
    let (ck_off, pseudo) = match proto {
        6 => (16, true), // TCP
        17 => (6, true), // UDP
        1 => (2, false), // ICMP
        _ => return Some((header_ok, true, false)),
    };
    if seg.len() < ck_off + 2 {
        return Some((header_ok, false, true));
    }
    let stored = u16::from_be_bytes([seg[ck_off], seg[ck_off + 1]]);
    let mut sum = csum_add(0, &seg_zeroed(seg, ck_off));
    if pseudo {
        sum = csum_add(sum, &hdr[12..20]);
        sum += u32::from(proto);
        sum += seg.len() as u32;
    }
    // A stored zero means "not computed" (UDP may legally send zero):
    // accept without a verdict either way.
    if proto == 17 && stored == 0 {
        return Some((header_ok, true, true));
    }
    Some((header_ok, csum_fold(sum) == stored, true))
}

/// One memory request queued by the Ethernet controller for `SystemMemory` to
/// perform. Reads return their bytes through the mailbox's results FIFO.
#[derive(Debug)]
pub enum EthMemOp {
    /// Read `len` bytes at `addr`.
    Read {
        /// Byte address.
        addr: u32,
        /// Byte count.
        len: u16,
    },
    /// Write `bytes` at `addr`.
    Write {
        /// Byte address.
        addr: u32,
        /// Payload bytes.
        bytes: Vec<u8>,
    },
}

/// The shared Ethernet mailbox: the controller pushes memory requests here and
/// `SystemMemory` performs them after every device tick.
#[derive(Debug, Default)]
pub struct EthMailbox {
    /// Pending memory requests, drained by `SystemMemory`.
    pub ops: Vec<EthMemOp>,
    /// Bytes read back by `SystemMemory`, consumed by the controller.
    pub results: VecDeque<Vec<u8>>,
}

/// One window of the controller: the SVD register words under `def`, reloaded
/// from the table's reset values by a soft reset.
#[derive(Debug)]
struct Win {
    def: &'static PeripheralDef,
    words: Box<[u32]>,
    /// Offset bias added to relative offsets when slicing a unified `ETH` SVD
    /// peripheral (e.g. STM32H563 MTL at `+0x0C00`, DMA at `+0x1000`).
    bias: u32,
}

impl Win {
    fn new(def: &'static PeripheralDef) -> Self {
        Self::new_biased(def, 0)
    }

    fn new_biased(def: &'static PeripheralDef, bias: u32) -> Self {
        let words = def.registers.iter().map(|r| r.reset).collect();
        Self { def, words, bias }
    }

    fn index(&self, offset: u32) -> usize {
        let target = if self.bias != 0 && offset < self.bias {
            offset + self.bias
        } else {
            offset
        };
        self.def
            .registers
            .iter()
            .position(|r| r.offset == target)
            .unwrap_or_else(|| panic!("no register at offset 0x{target:x}"))
    }

    /// Whether the SVD table carries a register here (MMC counters exist
    /// on some tables only).
    fn has(&self, offset: u32) -> bool {
        let target = if self.bias != 0 && offset < self.bias {
            offset + self.bias
        } else {
            offset
        };
        self.def.registers.iter().any(|r| r.offset == target)
    }

    fn get(&self, offset: u32) -> u32 {
        self.words[self.index(offset)]
    }

    fn set(&mut self, offset: u32, value: u32) {
        let i = self.index(offset);
        self.words[i] = value;
    }

    fn merged(&self, offset: u32, val: u8, shift: u32) -> u32 {
        let current = self.get(offset);
        let mask = 0xFFu32 << shift;
        (current & !mask) | (u32::from(val) << shift)
    }

    /// The register covering byte offset `off` and its byte lane within it.
    fn reg_at(&self, off: u32) -> Result<(&'static RegisterDef, u32), BusError> {
        let target = off + self.bias;
        self.def
            .registers
            .iter()
            .find(|r| {
                let len = u32::from(r.width) / 8;
                target >= r.offset && target < r.offset + len
            })
            .map(|r| (r, 8 * (target - r.offset)))
            .ok_or(BusError::Reserved)
    }

    fn reload_reset(&mut self) {
        for (word, reg) in self.words.iter_mut().zip(self.def.registers) {
            *word = reg.reset;
        }
    }
}

/// Which descriptor fetch or frame move the DMA engine is waiting on.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum Phase {
    #[default]
    Idle,
    /// An RX descriptor read is in flight.
    AwaitRxDesc,
    /// A TX descriptor read is in flight.
    AwaitTxDesc,
    /// A TX frame-data read is in flight; the descriptor address to write back
    /// and its original status word are stashed until the data arrives.
    AwaitTxData { desc: u32, ctrlstat: u32, next: u32 },
}

/// Everything the SVD cannot describe about the controller.
#[derive(Debug, Default)]
struct EthState {
    /// The DMA engine's place in its descriptor walk.
    phase: Phase,
    /// The current RX descriptor address (from `DMARDLAR`, advanced by `Next`).
    rx_desc: u32,
    /// The current TX descriptor address (from `DMATDLAR`, advanced by `Next`).
    tx_desc: u32,
    /// A frame injected by the host, waiting for the RX engine to store it.
    rx_frame: Option<Vec<u8>>,
    /// Bytes of one host frame being accumulated.
    host_rx: Vec<u8>,
    /// A `DMATPDR` poll demand was written and the TX engine is enabled.
    tx_poll: bool,
    /// Completed TX frames, framed for the host channel.
    output: Vec<u8>,
}

/// A full Ethernet controller, reconnecting the SVD's four windows behind one
/// address space and the memory bus through a shared mailbox.
#[derive(Debug)]
pub struct Eth {
    ranges: [Region; 4],
    mac: Win,
    mmc: Win,
    ptp: Win,
    dma: Win,
    state: EthState,
    mailbox: Arc<Mutex<EthMailbox>>,
    exception: Option<u8>,
    exception_wkup: Option<u8>,
    name: &'static str,
    phy: [u16; 32],
    mii_pending: Option<(bool, usize)>,
    mii_ticks: u8,
    ptp_seconds: u32,
    ptp_subsec: u32,
    ptp_enabled: bool,
}

impl Eth {
    /// An Ethernet controller on another chip's device tables (base
    /// `0x4002_8000`, IRQ 61/62 on the connectivity and F4 lines), sharing
    /// `mailbox` with the memory bus.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain the four Ethernet
    /// peripherals.
    #[must_use]
    pub fn for_device<D: Device>(mailbox: Arc<Mutex<EthMailbox>>) -> Self {
        let mac = Win::new(eth_def::<D>("MAC"));
        let dma = Win::new(eth_def::<D>("DMA"));
        let exception = irq_number(&mac, "ETH").or_else(|| irq_number(&dma, "ETH"));
        let exception_wkup = irq_number(&mac, "ETH_WKUP").or_else(|| irq_number(&dma, "ETH_WKUP"));
        let mut phy = [0u16; 32];
        phy[PHY_BMCR] = 0x1000; // autoneg enable
        phy[PHY_BMSR] = 0x7809; // link up, autoneg complete, capable
        phy[PHY_ID1] = 0x0007;
        phy[PHY_ID2] = 0xC0F1;
        Self {
            mii_pending: None,
            mii_ticks: 0,
            ptp_seconds: 0,
            ptp_subsec: 0,
            ptp_enabled: false,
            ranges: [
                Region::new(mac.def.base, mac.def.window),
                Region::new(eth_def::<D>("MMC").base, eth_def::<D>("MMC").window),
                Region::new(eth_def::<D>("PTP").base, eth_def::<D>("PTP").window),
                Region::new(eth_def::<D>("DMA").base, eth_def::<D>("DMA").window),
            ],
            mac,
            mmc: Win::new(eth_def::<D>("MMC")),
            ptp: Win::new(eth_def::<D>("PTP")),
            dma,
            state: EthState::default(),
            mailbox,
            exception,
            exception_wkup,
            name: "eth",
            phy,
        }
    }
}

/// The generated name of the Ethernet controller's `which` window: the F1
/// tables use `ETHERNET_`, the F4 tables `Ethernet_`. Each chip has exactly
/// one controller, so the name lookup is unambiguous. H7 uses `Ethernet_MAC`
/// at 0x40028000 with `Ethernet_MTL`/`Ethernet_DMA` (no `MMC`/`PTP`), so fall
/// back to a dummy window when a table is missing.
fn eth_def<D: Device>(which: &str) -> &'static PeripheralDef {
    for prefix in ["ETHERNET", "Ethernet"] {
        if let Some(def) = D::peripheral(&format!("{prefix}_{which}")) {
            return def;
        }
    }
    // H7: MMC/PTP are part of MAC or absent; use a dummy 0-window so the
    // controller still constructs (reads/writes there will be Reserved, which
    // the generic latch path tolerates).
    static DUMMY: PeripheralDef = PeripheralDef {
        name: "Ethernet_DUMMY",
        base: 0,
        window: 0,
        irqs: &[],
        registers: &[],
    };
    &DUMMY
}

/// The exception number of a named interrupt in a peripheral's table.
fn irq_number(win: &Win, name: &str) -> Option<u8> {
    win.def
        .irqs
        .iter()
        .find(|irq| irq.name == name)
        .map(|irq| 16 + irq.number)
}

/// The byte lane of `off` inside a four-byte register starting at `reg`.
fn lane(off: u32, reg: u32) -> Option<u32> {
    if off >= reg && off < reg + 4 {
        Some(off - reg)
    } else {
        None
    }
}

/// A plain read: the stored word's byte, or zero for a write-only register.
fn read_latch(win: &Win, off: u32) -> Result<u8, BusError> {
    let (reg, shift) = win.reg_at(off)?;
    if reg.access == Access::WriteOnly {
        return Ok(0);
    }
    let word = win.get(reg.offset);
    Ok(((word >> shift) & 0xFF) as u8)
}

/// A plain byte-lane read-modify-write, ignoring writes to read-only registers.
fn write_latch(win: &mut Win, off: u32, val: u8) -> Result<(), BusError> {
    let (reg, shift) = win.reg_at(off)?;
    if reg.access == Access::ReadOnly {
        return Ok(());
    }
    win.set(reg.offset, win.merged(reg.offset, val, shift));
    Ok(())
}

impl Eth {
    /// The MAC window's byte-offset dispatch. The generic latch path covers
    /// every register except the wakeup pair, which the ISR reads to clear.
    fn read_mac(&mut self, off: u32) -> Result<u8, BusError> {
        if let Some(l) = lane(off, MACPMTCSR) {
            let word = self.mac.get(MACPMTCSR);
            // Reading the power-management register clears the wakeup flags
            // the ISR just handled, releasing the `ETH_WKUP` line.
            if l == 0 {
                self.clear_macsr(MACSR_PMTS);
                self.mac.set(MACPMTCSR, word & !PMTCSR_MPR);
            }
            return Ok(((word >> (8 * l)) & 0xFF) as u8);
        }
        read_latch(&self.mac, off)
    }

    fn write_mac(&mut self, off: u32, val: u8) -> Result<(), BusError> {
        if let Some(l) = lane(off, MACMIIAR) {
            let merged = self.mac.merged(MACMIIAR, val, 8 * l);
            // MII transaction: if MB set, queue PHY access with 1-tick latency.
            if merged & MIIAR_MB != 0 && self.mii_pending.is_none() {
                let mw = merged & MIIAR_MW != 0;
                let mr = ((merged >> 6) & 0x1F) as usize;
                self.mii_pending = Some((mw, mr));
                self.mii_ticks = 1;
            }
            self.mac.set(MACMIIAR, merged);
            return Ok(());
        }
        if let Some(l) = lane(off, MACPMTCSR) {
            let merged = self.mac.merged(MACPMTCSR, val, 8 * l);
            // Software enabling the wakeup filter clears the received latch.
            self.mac.set(MACPMTCSR, merged & !PMTCSR_MPR);
            return Ok(());
        }
        write_latch(&mut self.mac, off, val)
    }

    fn read_dma(&self, off: u32) -> Result<u8, BusError> {
        if let Some(l) = lane(off, DMASR) {
            // The status word is the latched bits plus the read-only running
            // state of whichever engine is enabled.
            let mut word = self.dma.get(DMASR);
            let omr = self.dma.get(DMAOMR);
            if omr & DMAOMR_SR != 0 {
                word |= DMASR_RPS_RUN;
            }
            if omr & DMAOMR_ST != 0 {
                word |= DMASR_TPS_RUN;
            }
            return Ok(((word >> (8 * l)) & 0xFF) as u8);
        }
        if let Some(l) = lane(off, DMACHTDR) {
            return Ok(((self.state.tx_desc >> (8 * l)) & 0xFF) as u8);
        }
        if let Some(l) = lane(off, DMACHRDR) {
            return Ok(((self.state.rx_desc >> (8 * l)) & 0xFF) as u8);
        }
        read_latch(&self.dma, off)
    }

    fn write_dma(&mut self, off: u32, val: u8) -> Result<(), BusError> {
        if let Some(l) = lane(off, DMABMR) {
            let merged = self.dma.merged(DMABMR, val, 8 * l);
            if l == 0 && merged & DMABMR_SR != 0 {
                self.soft_reset();
                return Ok(());
            }
            self.dma.set(DMABMR, merged);
            return Ok(());
        }
        if let Some(l) = lane(off, DMATPDR) {
            // A transmit poll demand; the engine picks it up while enabled.
            let _ = l;
            self.state.tx_poll = true;
            return Ok(());
        }
        if lane(off, DMARPDR).is_some() {
            // A receive poll demand: RX is host-driven, nothing to resume.
            return Ok(());
        }
        if let Some(l) = lane(off, DMARDLAR) {
            self.dma
                .set(DMARDLAR, self.dma.merged(DMARDLAR, val, 8 * l));
            self.state.rx_desc = self.dma.get(DMARDLAR);
            return Ok(());
        }
        if let Some(l) = lane(off, DMATDLAR) {
            self.dma
                .set(DMATDLAR, self.dma.merged(DMATDLAR, val, 8 * l));
            self.state.tx_desc = self.dma.get(DMATDLAR);
            return Ok(());
        }
        if let Some(l) = lane(off, DMASR) {
            // Write-one-to-clear of the latched status bits; NIS clears when
            // no normal status flags (TS|RS) remain active (RM0090 §33.8.5).
            let bits = u32::from(val) << (8 * l);
            let mut next = self.dma.get(DMASR) & !bits;
            if next & (DMASR_TS | DMASR_RS) == 0 {
                next &= !DMASR_NIS;
            }
            self.dma.set(DMASR, next);
            return Ok(());
        }
        write_latch(&mut self.dma, off, val)
    }

    fn read_ptp(&self, off: u32) -> Result<u8, BusError> {
        // PTPTSCR at 0x00, PTPTSHR 0x08, PTPTSLR 0x0C, PTPTSHUR 0x10, etc.
        // Time is free-running when ptp_enabled (TSE bit).
        // For simplicity, PTPTSHR/SLR return current seconds/subsec, others latch.
        if off == 0x08 || off == 0x09 || off == 0x0A || off == 0x0B {
            let l = (off - 0x08) as usize;
            return Ok(((self.ptp_seconds >> (8 * l)) & 0xFF) as u8);
        }
        if off == 0x0C || off == 0x0D || off == 0x0E || off == 0x0F {
            let l = (off - 0x0C) as usize;
            return Ok(((self.ptp_subsec >> (8 * l)) & 0xFF) as u8);
        }
        read_latch(&self.ptp, off)
    }

    fn write_ptp(&mut self, off: u32, val: u8) -> Result<(), BusError> {
        // PTPTSCR TSE bit 0 enables timestamp.
        if off == 0x00 {
            let merged = self.ptp.merged(0x00, val, 0);
            self.ptp_enabled = merged & 1 != 0;
            self.ptp.set(0x00, merged);
            return Ok(());
        }
        // PTPTSHUR/PTPTSLUR update time (add offset)
        if (0x10..0x18).contains(&off) {
            // Latch write then apply to current time on write to PTPTSLUR high byte
            write_latch(&mut self.ptp, off, val)?;
            if off == 0x17 {
                let sec = self.ptp.get(0x10);
                let nsec = self.ptp.get(0x14);
                self.ptp_seconds = self.ptp_seconds.wrapping_add(sec);
                self.ptp_subsec = self.ptp_subsec.wrapping_add(nsec);
                // Update readable time registers
                self.ptp.set(0x08, self.ptp_seconds);
                self.ptp.set(0x0C, self.ptp_subsec);
            }
            return Ok(());
        }
        write_latch(&mut self.ptp, off, val)
    }
}

impl Eth {
    /// The `MACSR` wakeup latch, stored in the MAC window's register word.
    fn macsr(&self) -> u32 {
        self.mac.get(MACSR)
    }

    fn set_macsr(&mut self, bits: u32) {
        let word = self.mac.get(MACSR) | bits;
        self.mac.set(MACSR, word);
    }

    fn clear_macsr(&mut self, bits: u32) {
        let word = self.mac.get(MACSR) & !bits;
        self.mac.set(MACSR, word);
    }

    /// Whether the MAC is receiving and its DMA engine is started.
    fn rx_enabled(&self) -> bool {
        self.mac.get(MACCR) & RE != 0 && self.dma.get(DMAOMR) & DMAOMR_SR != 0
    }

    /// Whether the MAC is transmitting and its DMA engine is started.
    fn tx_enabled(&self) -> bool {
        self.mac.get(MACCR) & TE != 0 && self.dma.get(DMAOMR) & DMAOMR_ST != 0
    }

    /// The next pending host frame, if any.
    fn take_frame(&mut self) -> Option<Vec<u8>> {
        self.state.rx_frame.take()
    }

    fn push_read(&self, addr: u32, len: u16) {
        self.mailbox
            .lock()
            .unwrap()
            .ops
            .push(EthMemOp::Read { addr, len });
    }

    fn push_write(&self, addr: u32, bytes: Vec<u8>) {
        self.mailbox
            .lock()
            .unwrap()
            .ops
            .push(EthMemOp::Write { addr, bytes });
    }

    /// Pop the one result expected by the phase machine, if it has arrived.
    fn pop_result(&self) -> Option<Vec<u8>> {
        self.mailbox
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .results
            .pop_front()
    }

    /// Advance the RX ring one frame: store the pending host frame into the
    /// descriptor's buffer and write back its status word.
    fn rx_advance(&mut self, bytes: &[u8]) {
        let w = |i: usize| {
            u32::from_le_bytes([
                bytes[4 * i],
                bytes[4 * i + 1],
                bytes[4 * i + 2],
                bytes[4 * i + 3],
            ])
        };
        let (stat, ctrl, buf, next) = (w(0), w(1), w(2), w(3));
        if stat & OWN == 0 {
            // The buffer is not owned by the DMA; drop the frame rather than
            // overwrite firmware's data. (The ISR resumes the ring with a poll.)
            self.state.rx_frame = None;
            self.state.phase = Phase::Idle;
            return;
        }
        if let Some(frame) = self.take_frame() {
            if self.accepts_frame(&frame) {
                let rbs1 = usize::try_from(ctrl & RBS1_MASK).unwrap_or(0);
                let n = frame.len().min(rbs1);
                if n > 0 {
                    self.push_write(buf, frame[..n].to_vec());
                }
                // Status word: ownership returned, first+last segment set, frame
                // length (with CRC) in the upper field — exactly what the driver's
                // `GetRxFrameSize` decodes back to `len`.
                let fl = (u32::try_from(frame.len()).unwrap_or(0).wrapping_add(4)) & 0x3FFF;
                self.push_write(
                    self.state.rx_desc,
                    ((fl << 16) | RX_FS | RX_LS).to_le_bytes().to_vec(),
                );
                // A magic packet wakes the `ETH_WKUP` line when the filter is on.
                if self.mac.get(MACPMTCSR) & PMTCSR_MPE != 0 && self.is_magic_packet(&frame) {
                    self.set_macsr(MACSR_PMTS);
                    let word = self.mac.get(MACPMTCSR) | PMTCSR_MPR;
                    self.mac.set(MACPMTCSR, word);
                }
            } else {
                // Filtered on real silicon: nothing is stored, no status word
                // is written back (the descriptor keeps CPU ownership), and
                // no RX interrupt latches — but the DMA still advances to the
                // next descriptor and returns to idle.
                self.state.rx_desc = next;
                self.state.phase = Phase::Idle;
                return;
            }
        }
        self.latch_rx_status();
        self.state.rx_desc = next;
        self.state.phase = Phase::Idle;
    }

    /// The MAC frame filter (RM0008 §27.6.2 `MACFFR`, layout from the pack
    /// SVD): promiscuous/RA pass everything; otherwise broadcast is dropped
    /// only when `BFD` is set; multicast passes via `PAM` or the `HM` hash
    /// table; unicast passes on a perfect station-address match or the `HU`
    /// hash table (`HPF` ORs hash and perfect); `DAIF` inverts the verdict
    /// for non-broadcast frames.
    fn accepts_frame(&self, frame: &[u8]) -> bool {
        let ffr = self.mac.get(MACFFR);
        // Promiscuous mode (PM) or receive-all (RA): everything passes.
        if ffr & 1 != 0 || ffr & (1 << 31) != 0 {
            return true;
        }
        let Some(dest) = frame.get(..6) else {
            return false;
        };
        let is_bcast = dest == [0xFF; 6];
        if is_bcast {
            return ffr & (1 << 5) == 0; // BFD rejects broadcast frames.
        }
        let is_mcast = dest[0] & 1 != 0;
        let hr = self.mac.get(MACA0HR);
        let lr = self.mac.get(MACA0LR);
        // `ADDRHI[15:8]`/`[7:0]` carry bytes 5/4, `ADDRLO` bytes 3..=0
        // big-endian: byte 0 leaves the wire first.
        let station = [
            (lr & 0xFF) as u8,
            ((lr >> 8) & 0xFF) as u8,
            ((lr >> 16) & 0xFF) as u8,
            ((lr >> 24) & 0xFF) as u8,
            (hr & 0xFF) as u8,
            ((hr >> 8) & 0xFF) as u8,
        ];
        let perfect = dest == station;
        let mut accepted = if is_mcast {
            ffr & (1 << 4) != 0 // PAM passes all multicast…
                || (ffr & (1 << 2) != 0 && self.hash_filters(dest)) // …or HM table.
        } else {
            perfect || (ffr & 1 << 1 != 0 && self.hash_filters(dest)) // HU table.
        };
        // HPF: hash OR perfect (perfect already folded into `accepted`).
        let _ = ffr & (1 << 10);
        if ffr & (1 << 3) != 0 {
            // DAIF: inverse destination filtering flips the verdict.
            accepted = !accepted;
        }
        accepted
    }

    /// Whether the destination's 6-bit CRC hash indexes a set bit across the
    /// 64-bit filter table (`MACHTLR` holds bits 31..=0, `MACHTHR` 63..=32).
    fn hash_filters(&self, dest: &[u8]) -> bool {
        let idx = eth_hash(dest);
        let word = if idx < 32 {
            self.mac.get(MACHTLR)
        } else {
            self.mac.get(MACHTHR)
        };
        word & (1 << (idx % 32)) != 0
    }

    /// Latch the receive-interrupt bits into `DMASR`.
    fn latch_rx_status(&mut self) {
        let word = self.dma.get(DMASR) | DMASR_RS | DMASR_NIS;
        self.dma.set(DMASR, word);
    }

    /// Latch the transmit-interrupt bits into `DMASR`.
    fn latch_tx_status(&mut self) {
        let word = self.dma.get(DMASR) | DMASR_TS | DMASR_NIS;
        self.dma.set(DMASR, word);
    }

    /// Whether `frame` is a magic packet: six bytes of `0xFF` followed by
    /// sixteen copies of the station address from `MACA0`.
    fn is_magic_packet(&self, frame: &[u8]) -> bool {
        if frame.len() < 6 + 96 {
            return false;
        }
        let hr = self.mac.get(MACA0HR);
        let lr = self.mac.get(MACA0LR);
        let mac = [
            (lr & 0xFF) as u8,
            ((lr >> 8) & 0xFF) as u8,
            ((lr >> 16) & 0xFF) as u8,
            ((lr >> 24) & 0xFF) as u8,
            (hr & 0xFF) as u8,
            ((hr >> 8) & 0xFF) as u8,
        ];
        frame[..6].iter().all(|&b| b == 0xFF) && frame[6..6 + 96].chunks_exact(6).all(|c| c == mac)
    }

    /// Complete a TX frame: drain the data to the host channel and return the
    /// descriptor's ownership to firmware.
    fn tx_complete(&mut self, data: &[u8]) {
        let len = u16::try_from(data.len()).unwrap_or(u16::MAX);
        self.state.output.push(EVT_TX);
        self.state.output.push((len & 0xFF) as u8);
        self.state.output.push((len >> 8) as u8);
        self.state.output.extend_from_slice(data);
        self.latch_tx_status();
        self.state.phase = Phase::Idle;
    }
}

impl Peripheral for Eth {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.mac.def.base);
        if off < self.mac.def.window {
            return self.read_mac(off);
        }
        let off = addr.wrapping_sub(self.mmc.def.base);
        if off < self.mmc.def.window {
            return read_latch(&self.mmc, off);
        }
        let off = addr.wrapping_sub(self.ptp.def.base);
        if off < self.ptp.def.window {
            return self.read_ptp(off);
        }
        let off = addr.wrapping_sub(self.dma.def.base);
        if off < self.dma.def.window {
            return self.read_dma(off);
        }
        Err(BusError::Reserved)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.mac.def.base);
        if off < self.mac.def.window {
            return self.write_mac(off, val);
        }
        let off = addr.wrapping_sub(self.mmc.def.base);
        if off < self.mmc.def.window {
            return write_latch(&mut self.mmc, off, val);
        }
        let off = addr.wrapping_sub(self.ptp.def.base);
        if off < self.ptp.def.window {
            return self.write_ptp(off, val);
        }
        let off = addr.wrapping_sub(self.dma.def.base);
        if off < self.dma.def.window {
            return self.write_dma(off, val);
        }
        Err(BusError::Reserved)
    }

    fn reset(&mut self) {
        self.soft_reset();
    }

    fn tick(&mut self, delta: u64) {
        // PTP timebase: when TSE enabled, time increments per tick (1 subsec per delta).
        if self.ptp_enabled && delta != 0 {
            let inc = delta as u32;
            let (ns, carry) = self.ptp_subsec.overflowing_add(inc.wrapping_mul(1000));
            self.ptp_subsec = ns;
            if carry || ns >= 1_000_000_000 {
                self.ptp_subsec %= 1_000_000_000;
                self.ptp_seconds = self.ptp_seconds.wrapping_add(1);
                // Reflect into readable registers
                self.ptp.set(0x08, self.ptp_seconds);
                self.ptp.set(0x0C, self.ptp_subsec);
            } else {
                self.ptp.set(0x0C, self.ptp_subsec);
            }
            // On TX complete, capture timestamp into target registers
            if self.state.phase == Phase::Idle && self.ptp.get(0x00) & 2 != 0 {
                // TSSAR? not needed
            }
        }
        // MII busy latency: 1-tick to complete PHY access, then clear MB.
        if let Some((mw, mr)) = self.mii_pending {
            if self.mii_ticks > 0 {
                let dec = delta.min(u64::from(self.mii_ticks));
                self.mii_ticks = self.mii_ticks.saturating_sub(dec as u8);
            }
            if self.mii_ticks == 0 {
                if mr < 32 {
                    if mw {
                        let data = (self.mac.get(MACMIIDR) & 0xFFFF) as u16;
                        self.phy[mr] = data;
                    } else {
                        let data = self.phy[mr];
                        self.mac.set(MACMIIDR, u32::from(data));
                    }
                }
                let cur = self.mac.get(MACMIIAR);
                self.mac.set(MACMIIAR, cur & !MIIAR_MB);
                self.mii_pending = None;
            }
        }
        // Consume the result of the in-flight read, if it has landed.
        if let Some(result) = self.pop_result() {
            match self.state.phase {
                Phase::AwaitRxDesc => self.rx_advance(&result),
                Phase::AwaitTxDesc => self.consume_tx_desc(&result),
                Phase::AwaitTxData {
                    desc,
                    ctrlstat,
                    next,
                } => {
                    let own_clear = ctrlstat & !OWN;
                    self.push_write(desc, own_clear.to_le_bytes().to_vec());
                    self.state.tx_desc = next;
                    self.tx_complete(&result);
                }
                Phase::Idle => {}
            }
            return;
        }
        // Nothing in flight: start new work.
        if self.state.phase == Phase::Idle {
            if self.rx_enabled() && self.state.rx_frame.is_some() {
                self.push_read(self.state.rx_desc, 16);
                self.state.phase = Phase::AwaitRxDesc;
            } else if self.tx_enabled() && self.state.tx_poll {
                self.state.tx_poll = false;
                self.push_read(self.state.tx_desc, 16);
                self.state.phase = Phase::AwaitTxDesc;
            }
        }
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn drive_inputs(&mut self, value: u32) {
        self.state.host_rx.push((value & 0xFF) as u8);
        let frame = core::mem::take(&mut self.state.host_rx);
        let opcode = frame.first().copied().unwrap_or(0);
        let len = usize::from(*frame.get(1).unwrap_or(&0))
            | (usize::from(*frame.get(2).unwrap_or(&0)) << 8);
        if opcode != CMD_RX {
            // Unknown opcode: the stream is out of sync, so drop the whole
            // frame rather than misparse a later byte.
            self.state.host_rx.clear();
            return;
        }
        let expected = 3 + len;
        if frame.len() < expected {
            self.state.host_rx = frame;
            return;
        }
        self.state.rx_frame = Some(frame[3..3 + len].to_vec());
    }

    fn drain_output(&mut self) -> Vec<u8> {
        core::mem::take(&mut self.state.output)
    }
}

impl Eth {
    fn consume_tx_desc(&mut self, bytes: &[u8]) {
        let w = |i: usize| {
            u32::from_le_bytes([
                bytes[4 * i],
                bytes[4 * i + 1],
                bytes[4 * i + 2],
                bytes[4 * i + 3],
            ])
        };
        let (ctrlstat, size, buf, next) = (w(0), w(1), w(2), w(3));
        if ctrlstat & OWN == 0 {
            // Nothing owned by the DMA; the poll was spurious.
            self.state.phase = Phase::Idle;
            return;
        }
        let tbs1 = size & TBS1_MASK;
        let len = u16::try_from(tbs1).unwrap_or(u16::MAX);
        let desc = self.state.tx_desc;
        self.push_read(buf, len);
        self.state.phase = Phase::AwaitTxData {
            desc,
            ctrlstat,
            next,
        };
    }
}

impl InterruptSource for Eth {
    fn exception_number(&self) -> Option<u8> {
        self.exception
    }

    fn pending(&self) -> u32 {
        let mut lines = 0u32;
        let dmasr = self.dma.get(DMASR);
        let ier = self.dma.get(DMAIER);
        if dmasr & DMASR_NIS != 0 && ier & DMAIER_NISE != 0 {
            lines |= 1 << 0;
        }
        let pmts = self.macsr() & MACSR_PMTS;
        if pmts != 0 && self.mac.get(MACIMR) & MACIMR_PMTIM == 0 {
            lines |= 1 << 1;
        }
        lines
    }

    fn lines(&self) -> u32 {
        0b11
    }

    fn exception_for_line(&self, line: u32) -> Option<u8> {
        match line {
            0 => self.exception,
            1 => self.exception_wkup,
            _ => None,
        }
    }
}

impl Eth {
    fn soft_reset(&mut self) {
        self.mac.reload_reset();
        self.mmc.reload_reset();
        self.ptp.reload_reset();
        self.dma.reload_reset();
        self.state = EthState::default();
        self.mii_pending = None;
        self.mii_ticks = 0;
        self.ptp_seconds = 0;
        self.ptp_subsec = 0;
        self.ptp_enabled = false;
        let mut mailbox = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
        mailbox.ops.clear();
        mailbox.results.clear();
    }
}

/// H7 Ethernet (MAC at `0x4002_8000`, MTL at `0x4002_8C00`, DMA at
/// `0x4002_9000`), driven by the SVD-generated register tables.
///
/// Like [`Eth`], the descriptor-ring DMA engines run through the shared
/// [`EthMailbox`]: RX stores one frame per owned descriptor (filter first,
/// then buffer, then the `FD|LD|PL` write-back), TX gathers buffer 1 (+2)
/// and clears `OWN` on completion. Register map and descriptor formats
/// follow RM0433 as the HAL programs them: `MACCR.RE/TE` at bits 0/1,
/// `MACPFR` filter bits, `MACHT0R/1R` hash table, `MACA0HR.AE`-gated
/// station address, `DMACTxCR.ST` / `DMACRxCR.SR` engine starts,
/// `DMACTDTPR` transmit kick, ring wrap from `DMACTxRLR`/`DMACRxRLR`,
/// and `DMACSR.TI/RI/NIS` (+`TBU/RBU/AIS`) gated by `DMACIER`.
///
/// Deliberate limits, all documented: TX frames chain across `FD`..`LD`
/// descriptors (one `TI` per frame, the `FD` descriptor's `CIC` applies)
/// and RX frames scatter across consecutive owned descriptors
/// (all-or-nothing — a mid-chain unowned descriptor latches `RBU` and the
/// frame drops, as does a frame larger than the whole ring); checksum
/// offload inserts IPv4 header + TCP/UDP/ICMP checksums per `TDES3.CIC`
/// (pseudo-header only for `CIC=3` on TCP/UDP) and validates them under
/// `MACCR.IPC` with `RDES1` `IPCB`/`IPHE`/`IPCE` + `RDES3.ES` write-back
/// (frames are still delivered, never dropped on checksum errors; FCS is
/// not modeled so `RX_CRC_ERROR` never counts); MMC unicast/TX-good packet
/// counters increment where the table carries them (broadcast/multicast
/// frame counters are absent from the SVD); context descriptors (VLAN/TSO)
/// are consumed without effect; MTL queue setup, MMC control/interrupts,
/// and PMT/magic-packet wakeup are latch-only (the H7 has a single `ETH`
/// line, no wakeup line).
// MAC window register offsets.
const H7_MACCR: u32 = 0x00;
const H7_MACPFR: u32 = 0x08;
const H7_MACHT0R: u32 = 0x10;
const H7_MACHT1R: u32 = 0x14;
const H7_MACMDIOAR: u32 = 0x200;
const H7_MACMDIODR: u32 = 0x204;
const H7_MACA0HR: u32 = 0x300;
const H7_MACA0LR: u32 = 0x304;
// DMA window register offsets.
const H7_DMAMR: u32 = 0x00;
const H7_DMACTXCR: u32 = 0x104;
const H7_DMACRXCR: u32 = 0x108;
const H7_DMACTXDLAR: u32 = 0x114;
const H7_DMACRXDLAR: u32 = 0x11c;
const H7_DMACTXDTPR: u32 = 0x120;
const H7_DMACRXDTPR: u32 = 0x128;
const H7_DMACTXRLR: u32 = 0x12c;
const H7_DMACRXRLR: u32 = 0x130;
const H7_DMACIER: u32 = 0x134;
const H7_DMACCATXDR: u32 = 0x144;
const H7_DMACCARXDR: u32 = 0x14c;
const H7_DMACSR: u32 = 0x160;
// MACCR bits.
const H7_RE: u32 = 1 << 0;
const H7_TE: u32 = 1 << 1;
// MACPFR bits.
const H7_PR: u32 = 1 << 0;
const H7_HUC: u32 = 1 << 1;
const H7_HMC: u32 = 1 << 2;
const H7_DAIF: u32 = 1 << 3;
const H7_PM: u32 = 1 << 4;
const H7_DBF: u32 = 1 << 5;
const H7_RA: u32 = 1 << 31;
// MACA0HR bits.
const H7_AE: u32 = 1 << 31;
// MACMDIOAR bits.
const H7_MDIO_MB: u32 = 1 << 0;
// DMAMR bits.
const H7_SWR: u32 = 1 << 0;
// DMACTxCR / DMACRxCR bits.
const H7_ST: u32 = 1 << 0;
const H7_SR: u32 = 1 << 0;
// DMACIER bits.
const H7_TIE: u32 = 1 << 0;
const H7_TBUE: u32 = 1 << 2;
const H7_RIE: u32 = 1 << 6;
const H7_RBUE: u32 = 1 << 7;
const H7_AIE: u32 = 1 << 14;
const H7_NIE: u32 = 1 << 15;
// DMACSR bits.
const H7_TI: u32 = 1 << 0;
const H7_TBU: u32 = 1 << 2;
const H7_RI: u32 = 1 << 6;
const H7_RBU: u32 = 1 << 7;
const H7_FBE: u32 = 1 << 12;
const H7_AIS: u32 = 1 << 14;
const H7_NIS: u32 = 1 << 15;
/// `DMACSR` write-one-to-clear event bits; every other bit ignores writes.
const H7_CSR_W1C: u32 =
    H7_TI | H7_TBU | H7_RI | H7_RBU | (1 << 9) | H7_FBE | (1 << 13) | H7_AIS | H7_NIS;
// Enhanced normal-descriptor bits (HAL `ETH_DMATXNDESCRF/RXNDESCWBF`).
const H7_TX_OWN: u32 = 1 << 31;
const H7_TX_CTXT: u32 = 1 << 30;
const H7_TX_FD: u32 = 1 << 29;
const H7_TX_LD: u32 = 1 << 28;
const H7_TX_BUF2V: u32 = 1 << 25;
/// `TDES3.CIC` checksum-insertion control (ST HAL `ETH_DMATXNDESCRF_CIC`):
/// 0 bypass, 1 IP header, 2 IP header + payload (no pseudo-header),
/// 3 IP header + payload with pseudo-header.
const H7_TX_CIC_SHIFT: u32 = 16;
const H7_TX_CIC_MASK: u32 = 0x3;
const H7_TX_FL_MASK: u32 = 0x7FFF;
const H7_TX_B1L_MASK: u32 = 0x3FFF;
const H7_RX_OWN: u32 = 1 << 31;
const H7_RX_IOC: u32 = 1 << 30;
const H7_RX_BUF1V: u32 = 1 << 24;
const H7_RX_FD: u32 = 1 << 29;
const H7_RX_LD: u32 = 1 << 28;
const H7_RX_PL_MASK: u32 = 0x7FFF;
/// `RDES3.ES` error summary (ST HAL `EMAC_DES3_ES`).
const H7_RX_ES: u32 = 1 << 15;
/// RX checksum write-back in `RDES1` (ST HAL `ETH_DMARXNDESCWBF_*`):
/// bypassed, IP header error, IP payload error.
const H7_RX_IPCB: u32 = 1 << 6;
const H7_RX_IPHE: u32 = 1 << 3;
const H7_RX_IPCE: u32 = 1 << 7;
/// `MACCR.IPC` checksum-offload enable (MicroPython `ETH_MACCR_IPC`).
const H7_MACCR_IPC: u32 = 1 << 27;
// MMC counter offsets in the MAC window (H7 SVD `Ethernet_MAC`).
const H7_MMC_TX_PKTS_GOOD: u32 = 0x768;
const H7_MMC_RX_UCAST_GOOD: u32 = 0x7C4;

/// Which descriptor fetch or frame move the H7 DMA engine is waiting on.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
enum H7Phase {
    #[default]
    Idle,
    /// An RX descriptor read is in flight.
    AwaitRxDesc,
    /// A TX descriptor read is in flight.
    AwaitTxDesc,
    /// A TX buffer-1 read is in flight; the descriptor address, its
    /// control word, and the optional buffer-2 address are stashed until
    /// the data arrives.
    AwaitTxData {
        desc: u32,
        tdes3: u32,
        next: u32,
        extra: u32,
        extra_len: usize,
        total: usize,
    },
    /// A TX buffer-2 read is in flight; buffer-1 bytes are stashed.
    AwaitTxData2 {
        desc: u32,
        tdes3: u32,
        next: u32,
        part1: Vec<u8>,
        total: usize,
    },
    /// RX scatter reads are in flight: descriptor addresses in ring order,
    /// the `(buffer, control)` pairs fetched so far, and the frame waiting
    /// for an all-owned chain.
    AwaitRxChain {
        addrs: Vec<u32>,
        fetched: Vec<(u32, u32)>,
        frame: Vec<u8>,
    },
}

/// Everything the SVD cannot describe about the H7 controller.
#[derive(Debug, Default)]
struct H7State {
    /// The DMA engine's place in its descriptor walk.
    phase: H7Phase,
    /// The current RX descriptor address (from `DMACRxDLAR`).
    rx_desc: u32,
    /// The current TX descriptor address (from `DMACTxDLAR`).
    tx_desc: u32,
    /// A frame injected by the host, waiting for the RX engine to store it.
    rx_frame: Option<Vec<u8>>,
    /// Bytes of one host frame being accumulated.
    host_rx: Vec<u8>,
    /// A `DMACTxDTPR` kick arrived and the TX engine is enabled.
    tx_poll: bool,
    /// The in-flight TX walk already produced a frame: reaching an
    /// unowned descriptor ends the walk quietly (no `TBU`).
    tx_chain: bool,
    /// Bytes of a multi-descriptor TX frame accumulated so far (`FD` to
    /// the current descriptor, emitted on `LD`).
    tx_accum: Vec<u8>,
    /// The `TDES3` of the `FD` descriptor (carries the frame's `CIC`).
    tx_fd_tdes3: u32,
    /// Completed TX frames, framed for the host channel.
    output: Vec<u8>,
}

/// A full H7 Ethernet controller: MAC + MTL + DMA windows behind one
/// address space and the memory bus through a shared mailbox.
#[derive(Debug)]
pub struct EthH7 {
    ranges: [Region; 3],
    mac: Win,
    mtl: Win,
    dma: Win,
    state: H7State,
    mailbox: Arc<Mutex<EthMailbox>>,
    exception: Option<u8>,
    name: &'static str,
    phy: [u16; 32],
    mii_pending: bool,
}

impl EthH7 {
    /// An H7 Ethernet controller on another chip's device tables
    /// (`Ethernet_MAC`/`Ethernet_MTL`/`Ethernet_DMA`), sharing `mailbox`
    /// with the memory bus.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain the three Ethernet
    /// peripherals.
    #[must_use]
    pub fn new_for<D: Device>(mailbox: Arc<Mutex<EthMailbox>>) -> Self {
        let mac = Win::new(h7_eth_def::<D>("MAC"));
        let exception = irq_number(&mac, "ETH");
        let mut phy = [0u16; 32];
        phy[PHY_BMCR] = 0x1000; // autoneg enable
        phy[PHY_BMSR] = 0x7809; // link up, autoneg complete, capable
        phy[PHY_ID1] = 0x0007;
        phy[PHY_ID2] = 0xC0F1;
        Self {
            ranges: [
                Region::new(mac.def.base, mac.def.window),
                Region::new(h7_eth_def::<D>("MTL").base, h7_eth_def::<D>("MTL").window),
                Region::new(h7_eth_def::<D>("DMA").base, h7_eth_def::<D>("DMA").window),
            ],
            mac,
            mtl: Win::new(h7_eth_def::<D>("MTL")),
            dma: Win::new(h7_eth_def::<D>("DMA")),
            state: H7State::default(),
            mailbox,
            exception,
            name: "eth",
            phy,
            mii_pending: false,
        }
    }
}

impl EthH7 {
    /// An H7/H5-generation Ethernet controller on a chip whose SVD exposes a
    /// single unified `ETH` peripheral (`MAC@+0x0000`, `MTL@+0x0C00`, `DMA@+0x1000`,
    /// e.g. STM32H563).
    #[must_use]
    pub fn new_unified_for<D: Device>(mailbox: Arc<Mutex<EthMailbox>>) -> Self {
        let def = D::peripheral("ETH").expect("generated tables contain ETH");
        let mac = Win::new_biased(def, 0);
        let mtl = Win::new_biased(def, 0x0C00);
        let dma = Win::new_biased(def, 0x1000);
        let exception = irq_number(&mac, "ETH");
        let mut phy = [0u16; 32];
        phy[PHY_BMCR] = 0x1000;
        phy[PHY_BMSR] = 0x7809;
        phy[PHY_ID1] = 0x0007;
        phy[PHY_ID2] = 0xC0F1;
        let dma_len = def.window.saturating_sub(0x1000).max(0x200);
        Self {
            ranges: [
                Region::new(def.base, 0x0C00),
                Region::new(def.base + 0x0C00, 0x0400),
                Region::new(def.base + 0x1000, dma_len),
            ],
            mac,
            mtl,
            dma,
            state: H7State::default(),
            mailbox,
            exception,
            name: "eth",
            phy,
            mii_pending: false,
        }
    }
}

/// The generated name of the H7 Ethernet controller's `which` window.
fn h7_eth_def<D: Device>(which: &str) -> &'static PeripheralDef {
    if let Some(def) = D::peripheral(&format!("Ethernet_{which}")) {
        return def;
    }
    panic!("generated tables contain Ethernet_{which}");
}

impl EthH7 {
    /// Whether the MAC is receiving and its DMA engine is started.
    fn rx_enabled(&self) -> bool {
        self.mac.get(H7_MACCR) & H7_RE != 0 && self.dma.get(H7_DMACRXCR) & H7_SR != 0
    }

    /// Whether the MAC is transmitting and its DMA engine is started.
    fn tx_enabled(&self) -> bool {
        self.mac.get(H7_MACCR) & H7_TE != 0 && self.dma.get(H7_DMACTXCR) & H7_ST != 0
    }

    /// Receive buffer size in bytes (`DMACRxCR.RBSZ`).
    fn rbsz(&self) -> usize {
        usize::try_from((self.dma.get(H7_DMACRXCR) >> 1) & 0x3FFF).unwrap_or(0)
    }

    /// Descriptors in a ring (`RLR` holds count − 1, 10 bits).
    fn ring_count(&self, rlr: u32) -> u32 {
        (rlr & 0x3FF) + 1
    }

    /// The descriptor after `cur` in the ring rooted at `base`.
    fn ring_next(&self, cur: u32, base: u32, rlr: u32) -> u32 {
        let count = self.ring_count(rlr);
        let next = cur.wrapping_add(16);
        if next.wrapping_sub(base) >= count.wrapping_mul(16) {
            base
        } else {
            next
        }
    }

    fn push_read(&self, addr: u32, len: u16) {
        self.mailbox
            .lock()
            .unwrap()
            .ops
            .push(EthMemOp::Read { addr, len });
    }

    fn push_write(&self, addr: u32, bytes: Vec<u8>) {
        self.mailbox
            .lock()
            .unwrap()
            .ops
            .push(EthMemOp::Write { addr, bytes });
    }

    /// Pop the one result expected by the phase machine, if it has arrived.
    fn pop_result(&self) -> Option<Vec<u8>> {
        self.mailbox
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .results
            .pop_front()
    }

    /// The H7 MAC frame filter (`MACPFR`, RM0433 §73.7.5): promiscuous or
    /// receive-all passes everything; broadcast drops only when `DBF` is
    /// set; multicast passes via `PM` or the `HMC` hash table; unicast
    /// passes on a perfect `MACA0` match (gated by `AE`) or the `HUC`
    /// hash table; `DAIF` inverts the verdict for non-broadcast frames.
    /// The hash index reuses the CRC32 upper-6-bit function shared with
    /// the F1 filter (`MACHT0R` holds bits 31..=0, `MACHT1R` 63..=32).
    fn accepts_frame(&self, frame: &[u8]) -> bool {
        let pfr = self.mac.get(H7_MACPFR);
        if pfr & H7_PR != 0 || pfr & H7_RA != 0 {
            return true;
        }
        let Some(dest) = frame.get(..6) else {
            return false;
        };
        if dest == [0xFF; 6] {
            return pfr & H7_DBF == 0;
        }
        let is_mcast = dest[0] & 1 != 0;
        let hr = self.mac.get(H7_MACA0HR);
        let lr = self.mac.get(H7_MACA0LR);
        let station = [
            (lr & 0xFF) as u8,
            ((lr >> 8) & 0xFF) as u8,
            ((lr >> 16) & 0xFF) as u8,
            ((lr >> 24) & 0xFF) as u8,
            (hr & 0xFF) as u8,
            ((hr >> 8) & 0xFF) as u8,
        ];
        let perfect = hr & H7_AE != 0 && dest == station;
        let hash = || {
            let idx = eth_hash(dest);
            let word = if idx < 32 {
                self.mac.get(H7_MACHT0R)
            } else {
                self.mac.get(H7_MACHT1R)
            };
            word & (1 << (idx % 32)) != 0
        };
        let mut accepted = if is_mcast {
            pfr & H7_PM != 0 || (pfr & H7_HMC != 0 && hash())
        } else {
            perfect || (pfr & H7_HUC != 0 && hash())
        };
        // HPF: hash OR perfect (perfect already folded into `accepted`).
        let _ = pfr & (1 << 10);
        if pfr & H7_DAIF != 0 {
            accepted = !accepted;
        }
        accepted
    }

    /// Advance the RX ring one frame: store the pending host frame into the
    /// descriptor's buffer and write back `FD|LD|PL` (keeping `IOC`) plus
    /// the `RDES1` checksum status. Frames larger than one buffer scatter
    /// across consecutive owned descriptors (all-or-nothing: a mid-chain
    /// unowned descriptor latches `RBU` and drops the frame).
    fn rx_advance(&mut self, bytes: &[u8]) {
        let w = |i: usize| {
            u32::from_le_bytes([
                bytes[4 * i],
                bytes[4 * i + 1],
                bytes[4 * i + 2],
                bytes[4 * i + 3],
            ])
        };
        let (buf1, rdes3) = (w(0), w(3));
        let next = self.ring_next(
            self.state.rx_desc,
            self.dma.get(H7_DMACRXDLAR),
            self.dma.get(H7_DMACRXRLR),
        );
        if rdes3 & H7_RX_OWN == 0 {
            // Owned by the CPU: no buffer available, drop and flag.
            self.state.rx_frame = None;
            self.latch_h7(H7_RBU);
            self.state.phase = H7Phase::Idle;
            return;
        }
        if let Some(frame) = self.state.rx_frame.take() {
            if !self.accepts_frame(&frame) {
                // Filtered on real silicon: nothing is stored and no
                // status is written back; the DMA takes the next descriptor.
                self.state.rx_desc = next;
                self.state.phase = H7Phase::Idle;
                return;
            }
            let rbsz = self.rbsz();
            if rbsz == 0 || frame.len() <= rbsz {
                self.rx_store_single(buf1, rdes3, &frame);
                self.latch_h7(H7_RI);
                self.state.rx_desc = next;
                self.state.phase = H7Phase::Idle;
                return;
            }
            // Multi-buffer scatter: the frame needs several descriptors.
            let base = self.dma.get(H7_DMACRXDLAR);
            let rlr = self.dma.get(H7_DMACRXRLR);
            let count = self.ring_count(rlr);
            let needed = u32::try_from(frame.len().div_ceil(rbsz)).unwrap_or(u32::MAX);
            if needed > count {
                // Larger than the whole ring: drop and flag (documented).
                self.latch_h7(H7_RBU);
                self.state.rx_desc = next;
                self.state.phase = H7Phase::Idle;
                return;
            }
            let mut addrs = Vec::with_capacity(needed as usize);
            let mut cur = self.state.rx_desc;
            for _ in 0..needed {
                addrs.push(cur);
                cur = self.ring_next(cur, base, rlr);
            }
            let fetched = vec![(buf1, rdes3)];
            for addr in addrs.iter().skip(1) {
                self.push_read(*addr, 16);
            }
            self.state.phase = H7Phase::AwaitRxChain {
                addrs,
                fetched,
                frame,
            };
            return;
        }
        self.latch_h7(H7_RI);
        self.state.rx_desc = next;
        self.state.phase = H7Phase::Idle;
    }

    /// Store a frame that fits one buffer; returns the `RDES3` write-back.
    fn rx_store_single(&mut self, buf1: u32, rdes3: u32, frame: &[u8]) {
        if !frame.is_empty() {
            self.push_write(buf1, frame.to_vec());
        }
        let status = self.rx_csum_status(frame);
        let mut wb = (rdes3 & H7_RX_IOC)
            | H7_RX_FD
            | H7_RX_LD
            | (u32::try_from(frame.len()).unwrap_or(u32::MAX) & H7_RX_PL_MASK);
        if status != 0 {
            wb |= H7_RX_ES;
        }
        self.push_write(self.state.rx_desc + 12, wb.to_le_bytes().to_vec());
        self.push_write(self.state.rx_desc + 4, status.to_le_bytes().to_vec());
        self.mmc_rx_count(frame);
    }

    /// Complete a scattered frame once every descriptor is fetched: all
    /// owned → store chunk per buffer with `FD`/`LD` ends and the checksum
    /// status on the last; any unowned → `RBU` and the frame drops.
    fn rx_chain_complete(&mut self, addrs: Vec<u32>, fetched: Vec<(u32, u32)>, frame: Vec<u8>) {
        let rbsz = self.rbsz().max(1);
        if fetched.iter().any(|(_, rdes3)| rdes3 & H7_RX_OWN == 0) {
            self.latch_h7(H7_RBU);
            self.state.rx_desc = self.ring_next(
                addrs[0],
                self.dma.get(H7_DMACRXDLAR),
                self.dma.get(H7_DMACRXRLR),
            );
            self.state.phase = H7Phase::Idle;
            return;
        }
        let status = self.rx_csum_status(&frame);
        for (i, (addr, (buf, rdes3))) in addrs.iter().zip(fetched.iter()).enumerate() {
            let start = i * rbsz;
            let end = (start + rbsz).min(frame.len());
            let chunk = &frame[start..end];
            if !chunk.is_empty() {
                self.push_write(*buf, chunk.to_vec());
            }
            let last = i + 1 == addrs.len();
            let mut wb = (rdes3 & H7_RX_IOC)
                | (u32::try_from(chunk.len()).unwrap_or(u32::MAX) & H7_RX_PL_MASK);
            if i == 0 {
                wb |= H7_RX_FD;
            }
            if last {
                wb |= H7_RX_LD;
                if status != 0 {
                    wb |= H7_RX_ES;
                }
            }
            self.push_write(addr + 12, wb.to_le_bytes().to_vec());
            if last {
                self.push_write(addr + 4, status.to_le_bytes().to_vec());
            }
        }
        self.mmc_rx_count(&frame);
        self.latch_h7(H7_RI);
        let last = addrs[addrs.len() - 1];
        self.state.rx_desc = self.ring_next(
            last,
            self.dma.get(H7_DMACRXDLAR),
            self.dma.get(H7_DMACRXRLR),
        );
        self.state.phase = H7Phase::Idle;
    }

    /// The `RDES1` checksum write-back for a received frame: bypassed when
    /// offload is off or the frame is not IPv4, else header/payload errors.
    fn rx_csum_status(&self, frame: &[u8]) -> u32 {
        if self.mac.get(H7_MACCR) & H7_MACCR_IPC == 0 {
            return H7_RX_IPCB;
        }
        match rx_check_checksum(frame) {
            None => H7_RX_IPCB,
            Some((header_ok, payload_ok, _)) => {
                let mut status = 0;
                if !header_ok {
                    status |= H7_RX_IPHE;
                }
                if !payload_ok {
                    status |= H7_RX_IPCE;
                }
                status
            }
        }
    }

    /// Count a received frame in MMC: unicast only (the table carries no
    /// broadcast/multicast frame counters).
    fn mmc_rx_count(&mut self, frame: &[u8]) {
        let unicast = frame.len() >= 6 && frame[0] & 1 == 0 && frame[..6] != [0xFF; 6];
        if unicast {
            self.mmc_add(H7_MMC_RX_UCAST_GOOD, 1);
        }
    }

    /// Consume one TX descriptor: gather buffer 1 (+2) and hand the bytes
    /// to the completion path. Context descriptors are consumed without
    /// effect (VLAN/TSO unmodeled); an unowned descriptor ends a chained
    /// walk quietly or latches `TBU` on a fresh kick.
    fn consume_tx_desc(&mut self, bytes: &[u8]) {
        let w = |i: usize| {
            u32::from_le_bytes([
                bytes[4 * i],
                bytes[4 * i + 1],
                bytes[4 * i + 2],
                bytes[4 * i + 3],
            ])
        };
        let (buf1, buf2, tdes2, tdes3) = (w(0), w(1), w(2), w(3));
        let desc = self.state.tx_desc;
        let next = self.ring_next(
            desc,
            self.dma.get(H7_DMACTXDLAR),
            self.dma.get(H7_DMACTXRLR),
        );
        if tdes3 & H7_TX_CTXT != 0 {
            // Context descriptor (VLAN tag, TSO MSS): owned back, no frame.
            self.push_write(desc + 12, (tdes3 & !H7_TX_OWN).to_le_bytes().to_vec());
            self.state.tx_desc = next;
            self.state.tx_poll = true; // keep walking the ring
            self.state.phase = H7Phase::Idle;
            return;
        }
        if tdes3 & H7_TX_OWN == 0 {
            if !self.state.tx_chain {
                self.latch_h7(H7_TBU);
            }
            self.state.tx_chain = false;
            self.state.phase = H7Phase::Idle;
            return;
        }
        let b1l = usize::try_from(tdes2 & H7_TX_B1L_MASK).unwrap_or(0);
        let b2l = usize::try_from((tdes2 >> 16) & H7_TX_B1L_MASK).unwrap_or(0);
        let fl = usize::try_from(tdes3 & H7_TX_FL_MASK).unwrap_or(0);
        if b2l > 0 && buf2 != 0 {
            let len = u16::try_from(b1l).unwrap_or(u16::MAX);
            self.push_read(buf1, len);
            self.state.phase = H7Phase::AwaitTxData {
                desc,
                tdes3,
                next,
                extra: buf2,
                extra_len: b2l,
                total: fl,
            };
        } else {
            let len = u16::try_from(b1l).unwrap_or(u16::MAX);
            self.push_read(buf1, len);
            self.state.phase = H7Phase::AwaitTxData {
                desc,
                tdes3,
                next,
                extra: 0,
                extra_len: 0,
                total: fl,
            };
        }
    }

    /// Append one TX descriptor's bytes to the in-flight frame and hand
    /// ownership back. A `FD` descriptor starts a new frame (its `TDES3`
    /// carries the frame's `CIC`); an `LD` descriptor emits the frame.
    fn tx_append(&mut self, desc: u32, tdes3: u32, next: u32, mut data: Vec<u8>, total: usize) {
        let want = if total != 0 { total } else { data.len() };
        data.truncate(want);
        if tdes3 & H7_TX_FD != 0 {
            self.state.tx_accum.clear();
            self.state.tx_fd_tdes3 = tdes3;
        }
        self.state.tx_accum.extend_from_slice(&data);
        self.push_write(desc + 12, (tdes3 & !H7_TX_OWN).to_le_bytes().to_vec());
        self.state.tx_desc = next;
        self.state.tx_chain = true;
        self.state.phase = H7Phase::Idle;
        if tdes3 & H7_TX_LD != 0 {
            let frame = core::mem::take(&mut self.state.tx_accum);
            let cic = self.state.tx_fd_tdes3;
            self.tx_emit(frame, cic);
        } else if self.tx_enabled() {
            // Keep walking while the next descriptor is already owned.
            self.push_read(next, 16);
            self.state.phase = H7Phase::AwaitTxDesc;
        }
    }

    /// Emit one TX frame: checksum-insert per the `FD` descriptor's `CIC`,
    /// frame it for the host channel, count it in MMC, and raise `TI`.
    fn tx_emit(&mut self, mut frame: Vec<u8>, fd_tdes3: u32) {
        let cic = (fd_tdes3 >> H7_TX_CIC_SHIFT) & H7_TX_CIC_MASK;
        tx_insert_checksum(&mut frame, cic);
        let len = u16::try_from(frame.len()).unwrap_or(u16::MAX);
        self.state.output.push(EVT_TX);
        self.state.output.push((len & 0xFF) as u8);
        self.state.output.push((len >> 8) as u8);
        self.state.output.extend_from_slice(&frame);
        self.mmc_add(H7_MMC_TX_PKTS_GOOD, 1);
        self.latch_h7(H7_TI);
        // Keep walking while the next descriptor is already owned.
        if self.tx_enabled() {
            self.push_read(self.state.tx_desc, 16);
            self.state.phase = H7Phase::AwaitTxDesc;
        }
    }

    /// Add `n` to an MMC counter (32-bit wrap, like silicon); a no-op on
    /// tables that do not carry the counter.
    fn mmc_add(&mut self, off: u32, n: u32) {
        if self.mac.has(off) {
            let cur = self.mac.get(off);
            self.mac.set(off, cur.wrapping_add(n));
        }
    }

    /// Latch a normal (`TI`/`RI`) or abnormal (`TBU`/`RBU`/`FBE`) event:
    /// abnormal events also raise `AIS`, normal ones `NIS`.
    fn latch_h7(&mut self, bit: u32) {
        let mut word = self.dma.get(H7_DMACSR) | bit;
        if bit == H7_TI || bit == H7_RI {
            word |= H7_NIS;
        } else {
            word |= H7_AIS;
        }
        self.dma.set(H7_DMACSR, word);
    }
}

impl Peripheral for EthH7 {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        if self.ranges[0].contains(addr) {
            return self.read_h7_mac(addr - self.ranges[0].base);
        }
        if self.ranges[1].contains(addr) {
            return read_latch(&self.mtl, addr - self.ranges[1].base);
        }
        if self.ranges[2].contains(addr) {
            return self.read_h7_dma(addr - self.ranges[2].base);
        }
        Err(BusError::Reserved)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        if self.ranges[0].contains(addr) {
            return self.write_h7_mac(addr - self.ranges[0].base, val);
        }
        if self.ranges[1].contains(addr) {
            return write_latch(&mut self.mtl, addr - self.ranges[1].base, val);
        }
        if self.ranges[2].contains(addr) {
            return self.write_h7_dma(addr - self.ranges[2].base, val);
        }
        Err(BusError::Reserved)
    }

    fn reset(&mut self) {
        self.soft_reset();
    }

    fn tick(&mut self, delta: u64) {
        // MII busy latency: one tick completes the PHY access.
        if self.mii_pending && delta != 0 {
            self.mii_pending = false;
            let cur = self.mac.get(H7_MACMDIOAR);
            self.mac.set(H7_MACMDIOAR, cur & !H7_MDIO_MB);
        }
        // Consume the result of the in-flight read, if it has landed.
        if let Some(result) = self.pop_result() {
            let phase = core::mem::replace(&mut self.state.phase, H7Phase::Idle);
            match phase {
                H7Phase::AwaitRxDesc => self.rx_advance(&result),
                H7Phase::AwaitTxDesc => self.consume_tx_desc(&result),
                H7Phase::AwaitTxData {
                    desc,
                    tdes3,
                    next,
                    extra,
                    extra_len,
                    total,
                } => {
                    if extra != 0 && extra_len > 0 {
                        let len = u16::try_from(extra_len).unwrap_or(u16::MAX);
                        self.push_read(extra, len);
                        self.state.phase = H7Phase::AwaitTxData2 {
                            desc,
                            tdes3,
                            next,
                            part1: result,
                            total,
                        };
                    } else {
                        self.tx_append(desc, tdes3, next, result, total);
                    }
                }
                H7Phase::AwaitTxData2 {
                    desc,
                    tdes3,
                    next,
                    mut part1,
                    total,
                } => {
                    part1.extend_from_slice(&result);
                    self.tx_append(desc, tdes3, next, part1, total);
                }
                H7Phase::AwaitRxChain {
                    addrs,
                    mut fetched,
                    frame,
                } => {
                    let w = |i: usize| {
                        u32::from_le_bytes([
                            result[4 * i],
                            result[4 * i + 1],
                            result[4 * i + 2],
                            result[4 * i + 3],
                        ])
                    };
                    fetched.push((w(0), w(3)));
                    if fetched.len() < addrs.len() {
                        self.state.phase = H7Phase::AwaitRxChain {
                            addrs,
                            fetched,
                            frame,
                        };
                    } else {
                        self.rx_chain_complete(addrs, fetched, frame);
                    }
                }
                H7Phase::Idle => {}
            }
            return;
        }
        // Nothing in flight: start new work.
        if self.state.phase == H7Phase::Idle {
            if self.rx_enabled() && self.state.rx_frame.is_some() {
                self.push_read(self.state.rx_desc, 16);
                self.state.phase = H7Phase::AwaitRxDesc;
            } else if self.tx_enabled() && self.state.tx_poll {
                self.state.tx_poll = false;
                self.state.tx_chain = false;
                self.state.tx_accum.clear();
                self.push_read(self.state.tx_desc, 16);
                self.state.phase = H7Phase::AwaitTxDesc;
            }
        }
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn drive_inputs(&mut self, value: u32) {
        self.state.host_rx.push((value & 0xFF) as u8);
        let frame = core::mem::take(&mut self.state.host_rx);
        let opcode = frame.first().copied().unwrap_or(0);
        let len = usize::from(*frame.get(1).unwrap_or(&0))
            | (usize::from(*frame.get(2).unwrap_or(&0)) << 8);
        if opcode != CMD_RX {
            // Unknown opcode: the stream is out of sync, so drop the whole
            // frame rather than misparse a later byte.
            self.state.host_rx.clear();
            return;
        }
        let expected = 3 + len;
        if frame.len() < expected {
            self.state.host_rx = frame;
            return;
        }
        self.state.rx_frame = Some(frame[3..3 + len].to_vec());
    }

    fn drain_output(&mut self) -> Vec<u8> {
        core::mem::take(&mut self.state.output)
    }
}

impl EthH7 {
    fn read_h7_mac(&mut self, off: u32) -> Result<u8, BusError> {
        if lane(off, H7_MACMDIOAR).is_some() {
            // The busy bit clears one tick after the transaction starts.
            let word = self.mac.get(H7_MACMDIOAR);
            let shift = 8 * (off - H7_MACMDIOAR);
            return Ok(((word >> shift) & 0xFF) as u8);
        }
        if lane(off, H7_MACMDIODR).is_some() {
            // No PHY behind the model: reads report link-up capability.
            let shift = 8 * (off - H7_MACMDIODR);
            return Ok(((0x7809u32 >> shift) & 0xFF) as u8);
        }
        read_latch(&self.mac, off)
    }

    fn write_h7_mac(&mut self, off: u32, val: u8) -> Result<(), BusError> {
        if let Some(l) = lane(off, H7_MACMDIOAR) {
            let merged = self.mac.merged(H7_MACMDIOAR, val, 8 * l);
            if merged & H7_MDIO_MB != 0 && !self.mii_pending {
                self.mii_pending = true;
            }
            self.mac.set(H7_MACMDIOAR, merged);
            return Ok(());
        }
        write_latch(&mut self.mac, off, val)
    }

    fn read_h7_dma(&self, off: u32) -> Result<u8, BusError> {
        if let Some(l) = lane(off, H7_DMACCATXDR) {
            let word = self.state.tx_desc;
            return Ok(((word >> (8 * l)) & 0xFF) as u8);
        }
        if let Some(l) = lane(off, H7_DMACCARXDR) {
            let word = self.state.rx_desc;
            return Ok(((word >> (8 * l)) & 0xFF) as u8);
        }
        read_latch(&self.dma, off)
    }

    #[allow(clippy::too_many_lines)]
    fn write_h7_dma(&mut self, off: u32, val: u8) -> Result<(), BusError> {
        if let Some(l) = lane(off, H7_DMAMR) {
            let merged = self.dma.merged(H7_DMAMR, val, 8 * l);
            if l == 0 && merged & H7_SWR != 0 {
                self.soft_reset();
                return Ok(());
            }
            self.dma.set(H7_DMAMR, merged);
            return Ok(());
        }
        if lane(off, H7_DMACRXDLAR).is_some() {
            // Keep the RX walk rooted while firmware programs the list.
            write_latch(&mut self.dma, off, val)?;
            self.state.rx_desc = self.dma.get(H7_DMACRXDLAR);
            return Ok(());
        }
        if lane(off, H7_DMACTXDLAR).is_some() {
            write_latch(&mut self.dma, off, val)?;
            self.state.tx_desc = self.dma.get(H7_DMACTXDLAR);
            return Ok(());
        }
        if lane(off, H7_DMACTXDTPR).is_some() {
            // A tail-pointer write is the transmit kick.
            write_latch(&mut self.dma, off, val)?;
            self.state.tx_poll = true;
            self.state.tx_chain = false;
            self.state.tx_accum.clear();
            return Ok(());
        }
        if let Some(l) = lane(off, H7_DMACSR) {
            // Write-one-to-clear of the latched event bits only.
            let bits = (u32::from(val) << (8 * l)) & H7_CSR_W1C;
            self.dma.set(H7_DMACSR, self.dma.get(H7_DMACSR) & !bits);
            return Ok(());
        }
        write_latch(&mut self.dma, off, val)
    }

    fn soft_reset(&mut self) {
        self.mac.reload_reset();
        self.mtl.reload_reset();
        self.dma.reload_reset();
        self.state = H7State::default();
        self.mii_pending = false;
        let mut mailbox = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
        mailbox.ops.clear();
        mailbox.results.clear();
    }
}

impl InterruptSource for EthH7 {
    fn exception_number(&self) -> Option<u8> {
        self.exception
    }

    /// The single `ETH` line: any event whose enable is set in `DMACIER`.
    fn pending(&self) -> u32 {
        let csr = self.dma.get(H7_DMACSR);
        let ier = self.dma.get(H7_DMACIER);
        let hit = (csr & H7_TI != 0 && ier & H7_TIE != 0)
            || (csr & H7_RI != 0 && ier & H7_RIE != 0)
            || (csr & H7_TBU != 0 && ier & H7_TBUE != 0)
            || (csr & H7_RBU != 0 && ier & H7_RBUE != 0)
            || (csr & H7_FBE != 0 && ier & (1 << 12) != 0)
            || (csr & H7_NIS != 0 && ier & H7_NIE != 0)
            || (csr & H7_AIS != 0 && ier & H7_AIE != 0);
        u32::from(hit)
    }

    fn acknowledge(&mut self, _lines: u32) {}
}

#[cfg(test)]
mod tests {
    use super::{Eth, EthMailbox, EVT_TX, MACA0HR, MACA0LR, MACCR, MACPMTCSR, OWN, RE, TE};
    use crate::device::{InterruptSource, Peripheral};
    use crate::error::BusError;
    use crate::mem::bus::Bus;
    use crate::mem::flat::FlatMemory;
    use crate::mem::system::SystemMemory;
    use std::sync::{Arc, Mutex};

    const MAC: u32 = 0x4002_8000;
    const DMA: u32 = 0x4002_9000;
    const RAM: u32 = 0x2000_0000;

    /// A `SystemMemory` over RAM with an attached Ethernet controller sharing
    /// the mailbox, plus the mailbox `Arc` for direct inspection.
    fn sys() -> (SystemMemory<FlatMemory>, Arc<Mutex<EthMailbox>>) {
        let backing = FlatMemory::with_layout(&[RAM], &[0x1000]);
        let mailbox = Arc::new(Mutex::new(EthMailbox::default()));
        let mut mem = SystemMemory::new(backing);
        mem.set_eth_mailbox(mailbox.clone());
        mem.attach(Box::new(Eth::for_device::<
            crate::device::svd::stm32f107::Stm32f107,
        >(mailbox.clone())));
        (mem, mailbox)
    }

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(sys: &mut SystemMemory<FlatMemory>, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            sys.write(addr.wrapping_add(u32::try_from(i).unwrap_or(u32::MAX)), *b)
                .unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(sys: &mut SystemMemory<FlatMemory>, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = sys
                .read(addr.wrapping_add(u32::try_from(i).unwrap_or(u32::MAX)))
                .unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    /// One full cycle: every device tick runs and the mailbox is drained.
    fn cycle(sys: &mut SystemMemory<FlatMemory>) {
        sys.tick_devices(1);
    }

    fn enable_rx(sys: &mut SystemMemory<FlatMemory>) {
        write_word(sys, MAC + MACCR, RE);
        write_word(sys, DMA + 0x18, 1 << 1); // DMAOMR SR
        write_word(sys, DMA + 0x1c, (1 << 16) | (1 << 6)); // DMAIER NISE|RIE
    }

    fn rx_ring(sys: &mut SystemMemory<FlatMemory>, buf: u32) {
        write_word(sys, RAM, 0x8000_0000); // OWN
        write_word(sys, RAM + 4, 0x4000 | 0x0600); // RCH | RBS1 (1536)
        write_word(sys, RAM + 8, buf);
        write_word(sys, RAM + 0x0c, RAM); // self-chained
        write_word(sys, DMA + 0x0c, RAM); // DMARDLAR
    }

    fn inject_frame(sys: &mut SystemMemory<FlatMemory>, frame: &[u8]) {
        let len = u32::try_from(frame.len()).unwrap_or(u32::MAX);
        sys.devices_mut()[0].drive_inputs(u32::from(super::CMD_RX));
        sys.devices_mut()[0].drive_inputs(len & 0xFF);
        sys.devices_mut()[0].drive_inputs((len >> 8) & 0xFF);
        for b in frame {
            sys.devices_mut()[0].drive_inputs(u32::from(*b));
        }
    }

    #[test]
    fn eth_f107_and_f407_share_layout_and_irqs() {
        let (mem, _mailbox) = sys();
        let e = mem.devices()[0].as_ref() as &dyn InterruptSource;
        assert_eq!(e.exception_number(), Some(16 + 61), "ETH");
        assert_eq!(e.exception_for_line(1), Some(16 + 62), "ETH_WKUP");
        assert_eq!(e.ranges()[0].base, MAC);
        let f407 = Eth::for_device::<crate::device::svd::stm32f407::Stm32f407>(Arc::new(
            Mutex::new(EthMailbox::default()),
        ));
        assert_eq!(f407.exception_number(), Some(16 + 61));
        assert_eq!(f407.exception_for_line(1), Some(16 + 62));
        assert_eq!(f407.ranges()[0].len, 0x61, "F407 MAC window");
        assert_eq!(f407.ranges()[1].base, 0x4002_8100, "MMC");
        assert_eq!(f407.ranges()[2].base, 0x4002_8700, "PTP");
        assert_eq!(f407.ranges()[3].base, 0x4002_9000, "DMA");
    }

    #[test]
    fn soft_reset_reloads_dma_bmr() {
        let (mut mem, _mailbox) = sys();
        // Writing the SWR bit reloads every window from the SVD reset values.
        mem.write(DMA, 0x01).unwrap();
        assert_eq!(read_word(&mut mem, DMA), 0x0002_0101);
    }

    #[test]
    fn rx_frame_walks_descriptor_and_latches_status() {
        let (mut mem, _mailbox) = sys();
        enable_rx(&mut mem);
        // Station address matches the injected frame's unicast destination.
        write_word(&mut mem, MAC + MACA0HR, 0x0605); // mac bytes 5:4
        write_word(&mut mem, MAC + MACA0LR, 0x0403_0202); // mac bytes 3..=0
        rx_ring(&mut mem, RAM + 0x400);
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 6]);
        cycle(&mut mem);
        // Second cycle consumes the descriptor read and lands the frame.
        cycle(&mut mem);
        assert_eq!(mem.devices()[0].pending() & 1, 1, "ETH line");
        assert_eq!(
            read_word(&mut mem, RAM + 0x400),
            0x0403_0202,
            "frame stored little-endian"
        );
        let stat = read_word(&mut mem, RAM);
        assert_eq!((stat >> 16) & 0x3FFF, 10, "FL = len + 4");
        assert_ne!(stat & 0x0000_0200, 0, "FS");
        assert_ne!(stat & 0x0000_0100, 0, "LS");
        assert_eq!(stat & OWN, 0, "ownership returned to CPU");
        // The ISR's write-back clears the latches.
        write_word(&mut mem, DMA + 0x14, 0xFFFF_FFFF);
        assert_eq!(mem.devices()[0].pending() & 1, 0);
    }

    #[test]
    fn tx_frame_walks_descriptor_and_drains() {
        let (mut mem, _mailbox) = sys();
        write_word(&mut mem, MAC + MACCR, TE);
        write_word(&mut mem, DMA + 0x18, 1 << 13); // DMAOMR ST
        write_word(&mut mem, DMA + 0x1c, (1 << 16) | 1); // DMAIER NISE|TIE
        write_word(&mut mem, RAM + 0x100, OWN | 0x3000_0000); // TDES0 OWN|LS|FS
        write_word(&mut mem, RAM + 0x104, 4); // TDES1 TBS1
        write_word(&mut mem, RAM + 0x108, RAM + 0x800); // TDES2 buffer
        write_word(&mut mem, RAM + 0x10c, RAM + 0x100); // TDES3 self
        write_word(&mut mem, DMA + 0x10, RAM + 0x100); // DMATDLAR
        write_word(&mut mem, RAM + 0x800, 0x4443_4241); // frame bytes
        write_word(&mut mem, DMA + 0x04, 0); // DMATPDR poll demand
        cycle(&mut mem);
        cycle(&mut mem);
        cycle(&mut mem);
        let out = mem.devices_mut()[0].drain_output();
        assert_eq!(out[0], EVT_TX);
        assert_eq!(out[1], 4);
        assert_eq!(out[2], 0);
        assert_eq!(&out[3..], &[0x41, 0x42, 0x43, 0x44]);
        assert_eq!(read_word(&mut mem, RAM + 0x100) & OWN, 0, "OWN cleared");
        assert_eq!(mem.devices()[0].pending() & 1, 1, "ETH line");
    }

    #[test]
    fn miir_busy_bit_clears_after_one_tick() {
        let (mut mem, _mailbox) = sys();
        write_word(&mut mem, MAC + 0x10, 1 | (2 << 2)); // MACMIIAR MB | CR
        assert_eq!(read_word(&mut mem, MAC + 0x10) & 1, 1, "MB set");
        mem.tick_devices(1);
        assert_eq!(
            read_word(&mut mem, MAC + 0x10) & 1,
            0,
            "MB cleared after 1 tick"
        );
    }

    #[test]
    fn magic_packet_wakes_the_wkup_line() {
        let (mut mem, _mailbox) = sys();
        enable_rx(&mut mem);
        write_word(&mut mem, MAC + MACA0HR, 0x0605); // mac bytes 5:4
        write_word(&mut mem, MAC + MACA0LR, 0x0403_0201); // mac bytes 3..=0
        write_word(&mut mem, MAC + MACPMTCSR, 1 << 1); // MPE
        rx_ring(&mut mem, RAM + 0x400);
        let mut frame = Vec::new();
        frame.extend([0xFF; 6]);
        for _ in 0..16 {
            frame.extend([0x01, 0x02, 0x03, 0x04, 0x05, 0x06]);
        }
        inject_frame(&mut mem, &frame);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_eq!(mem.devices()[0].pending() & 0b10, 0b10, "ETH_WKUP line");
        // The ISR reads MACPMTCSR to clear the wakeup.
        assert_eq!(
            read_word(&mut mem, MAC + MACPMTCSR) & (1 << 5),
            1 << 5,
            "MPR"
        );
        assert_eq!(mem.devices()[0].pending() & 0b10, 0, "wakeup cleared");
        // A non-magic frame never wakes.
        let (mut mem2, _mailbox2) = sys();
        enable_rx(&mut mem2);
        write_word(&mut mem2, MAC + MACPMTCSR, 1 << 1);
        rx_ring(&mut mem2, RAM + 0x400);
        inject_frame(&mut mem2, &[0xAA, 0xBB, 0xCC]);
        cycle(&mut mem2);
        cycle(&mut mem2);
        assert_eq!(mem2.devices()[0].pending() & 0b10, 0);
    }

    #[test]
    fn interrupts_gated_by_masks() {
        let (mut mem, _mailbox) = sys();
        write_word(&mut mem, MAC + MACCR, RE);
        write_word(&mut mem, DMA + 0x18, 1 << 1);
        // No NISE: the RX latch must not assert the line.
        write_word(&mut mem, DMA + 0x1c, 0);
        write_word(&mut mem, MAC + super::MACFFR, 1 << 31); // RA: receive all
        rx_ring(&mut mem, RAM + 0x400);
        inject_frame(&mut mem, &[1, 2, 3]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_eq!(mem.devices()[0].pending() & 1, 0, "NIS masked");
        write_word(&mut mem, DMA + 0x1c, 1 << 16);
        assert_eq!(mem.devices()[0].pending() & 1, 1, "NISE now enables");
    }

    /// A frame lands only when the filter accepts it: perfect unicast match
    /// passes, an unknown unicast is dropped with the descriptor untouched.
    #[test]
    fn frame_filter_perfect_match_and_drop() {
        let (mut mem, _mailbox) = sys();
        enable_rx(&mut mem);
        write_word(&mut mem, MAC + MACA0HR, 0x0605); // mac bytes 5:4
        write_word(&mut mem, MAC + MACA0LR, 0x0403_0202); // mac bytes 3..=0
        rx_ring(&mut mem, RAM + 0x400);
        // Unknown unicast destination: filtered, buffer untouched.
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 7]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_eq!(
            read_word(&mut mem, RAM) & OWN,
            OWN,
            "descriptor stays owned by DMA"
        );
        assert_eq!(
            read_word(&mut mem, RAM + 0x400),
            0,
            "filtered frame not stored"
        );
        // Perfect station-address match: stored and latched.
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 6]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_eq!(read_word(&mut mem, RAM + 0x400), 0x0403_0202, "stored");
    }

    /// `MACFFR.RA` (receive all) overrides every other filter bit.
    #[test]
    fn frame_filter_receive_all_and_broadcast_disable() {
        let (mut mem, _mailbox) = sys();
        enable_rx(&mut mem);
        // RA: unknown unicast passes.
        write_word(&mut mem, MAC + super::MACFFR, 1 << 31);
        rx_ring(&mut mem, RAM + 0x400);
        inject_frame(&mut mem, &[9, 9, 9, 9, 9, 8]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(read_word(&mut mem, RAM + 0x400), 0, "RA accepted");

        // BFD drops broadcast when not promiscuous.
        let (mut mem, _mailbox) = sys();
        enable_rx(&mut mem);
        write_word(&mut mem, MAC + super::MACFFR, 1 << 5); // BFD
        rx_ring(&mut mem, RAM + 0x400);
        inject_frame(&mut mem, &[0xFF; 6]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_eq!(
            read_word(&mut mem, RAM + 0x400),
            0,
            "broadcast dropped by BFD"
        );
        // …but PM (promiscuous) lets it through even with BFD set.
        write_word(&mut mem, MAC + super::MACFFR, 1 << 5 | 1);
        inject_frame(&mut mem, &[0xFF; 6]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(read_word(&mut mem, RAM + 0x400), 0, "PM overrides");
    }

    /// The multicast hash table (`HM` + `MACHTLR/MACHTHR`) admits a frame
    /// whose CRC hash indexes a set bit, and rejects one that misses.
    #[test]
    fn frame_filter_multicast_hash_table() {
        let (mut mem, _mailbox) = sys();
        enable_rx(&mut mem);
        let dest: [u8; 6] = [0x01, 0x00, 0x5E, 0x00, 0x00, 0x01]; // IPv4 mcast
        let idx = super::eth_hash(&dest);
        let word = if idx < 32 {
            super::MACHTLR
        } else {
            super::MACHTHR
        };
        // Program the hash bit for the frame's destination.
        write_word(
            &mut mem,
            MAC + word,
            if word == super::MACHTHR {
                1 << (idx - 32)
            } else {
                1 << idx
            },
        );
        write_word(&mut mem, MAC + super::MACFFR, 1 << 2); // HM
        rx_ring(&mut mem, RAM + 0x400);
        inject_frame(&mut mem, &dest);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(read_word(&mut mem, RAM + 0x400), 0, "hash hit accepted");
        // A different multicast group whose hash bit is clear is dropped.
        let miss: [u8; 6] = [0x01, 0x00, 0x5E, 0x00, 0x00, 0x02];
        let mi = super::eth_hash(&miss);
        if mi != idx {
            rx_ring(&mut mem, RAM + 0x800);
            inject_frame(&mut mem, &miss);
            cycle(&mut mem);
            cycle(&mut mem);
            assert_eq!(read_word(&mut mem, RAM + 0x800), 0, "hash miss dropped");
        }
    }

    // ---- H7 engine ----

    use super::{
        EthH7, H7_AIS, H7_NIS, H7_RBU, H7_RI, H7_RX_BUF1V, H7_RX_FD, H7_RX_IPCB, H7_RX_LD,
        H7_RX_OWN, H7_RX_PL_MASK, H7_TBU, H7_TI, H7_TX_FD, H7_TX_LD, H7_TX_OWN,
    };

    const H7MAC: u32 = 0x4002_8000;
    const H7DMA: u32 = 0x4002_9000;

    /// An H7 `SystemMemory` over RAM with the real `EthH7` attached.
    fn h7sys() -> SystemMemory<FlatMemory> {
        let backing = FlatMemory::with_layout(&[RAM], &[0x1000]);
        let mailbox = Arc::new(Mutex::new(EthMailbox::default()));
        let mut mem = SystemMemory::new(backing);
        mem.set_eth_mailbox(mailbox.clone());
        mem.attach(Box::new(EthH7::new_for::<
            crate::device::svd::stm32h743::Stm32h743,
        >(mailbox)));
        mem
    }

    /// Station address `02:02:03:04:05:06` with `AE` set.
    fn h7_station(sys: &mut SystemMemory<FlatMemory>) {
        write_word(sys, H7MAC + 0x300, (1 << 31) | 0x0605); // MACA0HR AE + bytes 5:4
        write_word(sys, H7MAC + 0x304, 0x0403_0202); // MACA0LR bytes 3..=0
    }

    /// MAC + DMA enables and channel interrupts, HAL-`Start` order.
    fn h7_enable(sys: &mut SystemMemory<FlatMemory>) {
        write_word(sys, H7MAC, (1 << 1) | 1); // MACCR TE|RE
        write_word(sys, H7DMA + 0x104, 1); // DMACTxCR ST
        write_word(sys, H7DMA + 0x108, 1 | (1536 << 1)); // DMACRxCR SR|RBSZ
        write_word(sys, H7DMA + 0x134, (1 << 15) | (1 << 6) | 1); // DMACIER NIE|RIE|TIE
    }

    /// An RX ring of `n` descriptors at `base` with `bufsize` buffers.
    fn h7_rx_ring(sys: &mut SystemMemory<FlatMemory>, base: u32, n: u32, buf0: u32, bufsize: u32) {
        for i in 0..n {
            let d = base + i * 16;
            write_word(sys, d, buf0 + i * bufsize); // DESC0 buffer
            write_word(sys, d + 12, H7_RX_OWN | H7_RX_BUF1V); // DESC3
        }
        write_word(sys, H7DMA + 0x11c, base); // DMACRxDLAR
        write_word(sys, H7DMA + 0x130, n - 1); // DMACRxRLR
        write_word(sys, H7DMA + 0x128, base + (n - 1) * 16); // DMACRDTPR tail
    }

    /// A TX ring of `n` descriptors at `base` (application-owned).
    fn h7_tx_ring(sys: &mut SystemMemory<FlatMemory>, base: u32, n: u32) {
        for i in 0..n {
            write_word(sys, base + i * 16 + 12, 0);
        }
        write_word(sys, H7DMA + 0x114, base); // DMACTxDLAR
        write_word(sys, H7DMA + 0x12c, n - 1); // DMACTxRLR
    }

    /// Program one TX descriptor and kick the tail pointer, as the HAL does.
    fn h7_tx_submit(sys: &mut SystemMemory<FlatMemory>, desc: u32, buf: u32, len: u32) {
        write_word(sys, desc, buf); // TDES0
        write_word(sys, desc + 4, 0); // TDES1
        write_word(sys, desc + 8, len & 0x3FFF); // TDES2 B1L
        write_word(
            sys,
            desc + 12,
            H7_TX_OWN | H7_TX_FD | H7_TX_LD | (len & 0x7FFF),
        );
        write_word(sys, H7DMA + 0x120, desc + 16); // DMACTxDTPR kick
    }

    #[test]
    fn h7_layout_and_single_irq() {
        let mem = h7sys();
        let e = mem.devices()[0].as_ref() as &dyn InterruptSource;
        assert_eq!(e.exception_number(), Some(16 + 61), "ETH");
        assert_eq!(e.ranges()[0].base, H7MAC);
        assert_eq!(e.ranges()[1].base, 0x4002_8c00, "MTL");
        assert_eq!(e.ranges()[2].base, H7DMA, "DMA");
        assert_eq!(e.pending(), 0);
    }

    #[test]
    fn h7_rx_stores_frame_and_latches_ri() {
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        h7_rx_ring(&mut mem, RAM + 0x100, 4, RAM + 0x400, 0x400);
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 6, 0x08, 0x00]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_eq!(mem.devices()[0].pending(), 1, "ETH line");
        assert_eq!(
            read_word(&mut mem, H7DMA + 0x160) & (H7_RI | H7_NIS),
            H7_RI | H7_NIS,
            "RI+NIS"
        );
        assert_eq!(
            read_word(&mut mem, RAM + 0x400),
            0x0403_0202,
            "frame stored little-endian"
        );
        let wb = read_word(&mut mem, RAM + 0x100 + 12);
        assert_eq!(wb & H7_RX_OWN, 0, "ownership returned");
        assert_ne!(wb & H7_RX_FD, 0, "FD");
        assert_ne!(wb & H7_RX_LD, 0, "LD");
        assert_eq!(wb & 0x7FFF, 8, "PL = frame length");
        // The ISR's write-back clears the latches.
        write_word(&mut mem, H7DMA + 0x160, 0xFFFF_FFFF);
        assert_eq!(mem.devices()[0].pending(), 0);
    }

    #[test]
    fn h7_tx_drains_and_latches_ti() {
        let mut mem = h7sys();
        h7_enable(&mut mem);
        h7_tx_ring(&mut mem, RAM + 0x100, 4);
        write_word(&mut mem, RAM + 0x800, 0x4443_4241); // frame bytes
        h7_tx_submit(&mut mem, RAM + 0x100, RAM + 0x800, 4);
        cycle(&mut mem);
        cycle(&mut mem);
        cycle(&mut mem);
        cycle(&mut mem);
        let out = mem.devices_mut()[0].drain_output();
        assert_eq!(out[0], EVT_TX);
        assert_eq!(out[1], 4);
        assert_eq!(out[2], 0);
        assert_eq!(&out[3..], &[0x41, 0x42, 0x43, 0x44]);
        assert_eq!(
            read_word(&mut mem, RAM + 0x100 + 12) & H7_TX_OWN,
            0,
            "OWN cleared"
        );
        assert_ne!(
            read_word(&mut mem, H7DMA + 0x160) & (H7_TI | H7_NIS),
            0,
            "TI+NIS"
        );
        assert_eq!(mem.devices()[0].pending(), 1, "ETH line");
    }

    #[test]
    fn h7_filter_drops_unknown_unicast() {
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        h7_rx_ring(&mut mem, RAM + 0x100, 4, RAM + 0x400, 0x400);
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 7, 0x08, 0x00]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_eq!(
            read_word(&mut mem, RAM + 0x100 + 12) & H7_RX_OWN,
            H7_RX_OWN,
            "descriptor stays owned by DMA"
        );
        assert_eq!(
            read_word(&mut mem, RAM + 0x400),
            0,
            "filtered frame not stored"
        );
        assert_eq!(mem.devices()[0].pending(), 0, "no interrupt");
    }

    #[test]
    fn h7_filter_receive_all_and_broadcast_disable() {
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        write_word(&mut mem, H7MAC + 0x08, 1 << 31); // MACPFR RA
        h7_rx_ring(&mut mem, RAM + 0x100, 4, RAM + 0x400, 0x400);
        inject_frame(&mut mem, &[9, 9, 9, 9, 9, 8]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(read_word(&mut mem, RAM + 0x400), 0, "RA accepted");

        // DBF drops broadcast when not promiscuous.
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        write_word(&mut mem, H7MAC + 0x08, 1 << 5); // DBF
        h7_rx_ring(&mut mem, RAM + 0x100, 4, RAM + 0x400, 0x400);
        inject_frame(&mut mem, &[0xFF; 6]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_eq!(
            read_word(&mut mem, RAM + 0x400),
            0,
            "broadcast dropped by DBF"
        );
    }

    #[test]
    fn h7_filter_multicast_hash_table() {
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        let dest: [u8; 6] = [0x01, 0x00, 0x5E, 0x00, 0x00, 0x01];
        let idx = super::eth_hash(&dest);
        if idx < 32 {
            write_word(&mut mem, H7MAC + 0x10, 1 << idx);
        } else {
            write_word(&mut mem, H7MAC + 0x14, 1 << (idx - 32));
        }
        write_word(&mut mem, H7MAC + 0x08, 1 << 2); // HMC
        h7_rx_ring(&mut mem, RAM + 0x100, 4, RAM + 0x400, 0x400);
        inject_frame(&mut mem, &dest);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(read_word(&mut mem, RAM + 0x400), 0, "hash hit accepted");
    }

    #[test]
    fn h7_tx_kick_without_owned_desc_latches_tbu() {
        let mut mem = h7sys();
        h7_enable(&mut mem);
        h7_tx_ring(&mut mem, RAM + 0x100, 4);
        // Kick with nothing owned by the DMA.
        write_word(&mut mem, H7DMA + 0x120, RAM + 0x100);
        cycle(&mut mem);
        cycle(&mut mem);
        let csr = read_word(&mut mem, H7DMA + 0x160);
        assert_ne!(csr & H7_TBU, 0, "TBU");
        assert_ne!(csr & H7_AIS, 0, "AIS summary");
    }

    #[test]
    fn h7_rx_unowned_desc_latches_rbu() {
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        // Ring owned by the CPU: no buffer available.
        write_word(&mut mem, RAM + 0x100 + 12, 0);
        write_word(&mut mem, H7DMA + 0x11c, RAM + 0x100);
        write_word(&mut mem, H7DMA + 0x130, 0);
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 6]);
        cycle(&mut mem);
        cycle(&mut mem);
        let csr = read_word(&mut mem, H7DMA + 0x160);
        assert_ne!(csr & H7_RBU, 0, "RBU");
        assert_ne!(csr & H7_AIS, 0, "AIS summary");
    }

    #[test]
    fn h7_ring_advances_and_wraps() {
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        h7_rx_ring(&mut mem, RAM + 0x100, 2, RAM + 0x400, 0x400);
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 6]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(read_word(&mut mem, RAM + 0x400), 0, "first frame in buf0");
        // Re-arm desc0 and land a second frame: it must use desc1.
        write_word(&mut mem, RAM + 0x100 + 12, H7_RX_OWN | H7_RX_BUF1V);
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 6]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(read_word(&mut mem, RAM + 0x800), 0, "second frame in buf1");
        // Third frame wraps back to desc0.
        write_word(&mut mem, RAM + 0x110 + 12, H7_RX_OWN | H7_RX_BUF1V);
        write_word(&mut mem, RAM + 0x400, 0);
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 6]);
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(read_word(&mut mem, RAM + 0x400), 0, "wrap to buf0");
    }

    #[test]
    fn h7_rx_frame_scatters_across_owned_descriptors() {
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        // Buffers smaller than the frame: two descriptors per frame.
        write_word(&mut mem, H7DMA + 0x108, 1 | (4 << 1)); // SR|RBSZ=4
        h7_rx_ring(&mut mem, RAM + 0x100, 4, RAM + 0x400, 0x400);
        inject_frame(&mut mem, &[2, 2, 3, 4, 5, 6, 7, 8]);
        for _ in 0..8 {
            cycle(&mut mem);
        }
        let s0 = read_word(&mut mem, RAM + 0x100 + 12);
        let s1 = read_word(&mut mem, RAM + 0x110 + 12);
        assert_eq!(s0 & H7_RX_OWN, 0, "desc0 complete");
        assert_ne!(s0 & H7_RX_FD, 0, "FD on first");
        assert_eq!(s0 & H7_RX_LD, 0, "no LD on first");
        assert_eq!(s0 & H7_RX_PL_MASK, 4, "PL0");
        assert_eq!(s1 & H7_RX_OWN, 0, "desc1 complete");
        assert_eq!(s1 & H7_RX_FD, 0, "no FD on last");
        assert_ne!(s1 & H7_RX_LD, 0, "LD on last");
        assert_eq!(s1 & H7_RX_PL_MASK, 4, "PL1");
        for (i, b) in [2u8, 2, 3, 4].iter().enumerate() {
            assert_eq!(mem.read(RAM + 0x400 + i as u32), Ok(*b), "chunk0");
        }
        for (i, b) in [5u8, 6, 7, 8].iter().enumerate() {
            assert_eq!(mem.read(RAM + 0x800 + i as u32), Ok(*b), "chunk1");
        }
        // Offload is off: the checksum status reports bypassed.
        assert_eq!(
            read_word(&mut mem, RAM + 0x110 + 4) & 0xFF,
            H7_RX_IPCB,
            "IPCB"
        );
        assert_ne!(read_word(&mut mem, H7DMA + 0x160) & H7_RI, 0, "RI");
        assert_eq!(read_word(&mut mem, H7DMA + 0x160) & H7_RBU, 0, "no RBU");
    }

    #[test]
    fn h7_frame_larger_than_ring_drops_with_rbu() {
        let mut mem = h7sys();
        h7_station(&mut mem);
        h7_enable(&mut mem);
        // Five 4-byte buffers needed, four in the ring: drop and flag.
        write_word(&mut mem, H7DMA + 0x108, 1 | (4 << 1)); // SR|RBSZ=4
        h7_rx_ring(&mut mem, RAM + 0x100, 4, RAM + 0x400, 0x400);
        inject_frame(
            &mut mem,
            &[2, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17],
        );
        cycle(&mut mem);
        cycle(&mut mem);
        assert_ne!(
            read_word(&mut mem, H7DMA + 0x160) & H7_RBU,
            0,
            "RBU on oversize"
        );
        assert_eq!(read_word(&mut mem, RAM + 0x400), 0, "nothing stored");
    }

    #[test]
    fn h7_mdio_busy_clears_after_one_tick() {
        let mut mem = h7sys();
        write_word(&mut mem, H7MAC + 0x200, 1 | (2 << 2)); // MACMDIOAR MB
        assert_eq!(read_word(&mut mem, H7MAC + 0x200) & 1, 1, "MB set");
        mem.tick_devices(1);
        assert_eq!(read_word(&mut mem, H7MAC + 0x200) & 1, 0, "MB cleared");
        assert_eq!(read_word(&mut mem, H7MAC + 0x204), 0x7809, "link-up PHY");
    }

    #[test]
    fn h7_swr_reloads_dma() {
        let mut mem = h7sys();
        write_word(&mut mem, H7DMA + 0x104, 1); // ST
        write_word(&mut mem, H7DMA, 0x01); // DMAMR SWR
        assert_eq!(read_word(&mut mem, H7DMA + 0x104), 0, "ST reloaded");
        assert_eq!(read_word(&mut mem, H7DMA + 0x160) & (H7_TI | H7_RI), 0);
    }

    #[test]
    fn addresses_outside_the_windows_are_reserved() {
        let (mut mem, _mailbox) = sys();
        assert!(matches!(mem.read(DMA + 0x400), Err(BusError::Reserved)));
        assert!(matches!(mem.write(MAC - 1, 0), Err(BusError::Reserved)));
        // Inside a window but past the last register is still reserved.
        assert!(matches!(mem.read(MAC + 0x60), Err(BusError::Reserved)));
        assert!(mem.read(MAC).is_ok(), "MAC window");
        assert!(mem.read(DMA).is_ok(), "DMA window");
    }
}
