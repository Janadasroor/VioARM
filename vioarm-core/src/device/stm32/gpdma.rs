//! STM32U5/H5 General-Purpose and Low-Power DMA controllers (`GPDMA1`,
//! `GPDMA2`, `LPDMA1`), RM0456 Ch. 16 & 17.
//!
//! Each channel `c` occupies a `0x80`-byte bank starting at `0x50`:
//! - `+0x00` `CxLBAR` (upper 16 bits of linked-list descriptor address)
//! - `+0x0C` `CxFCR` (W1C for `TCF@8..TOF@14`)
//! - `+0x10` `CxSR` (`IDLEF@0`, `TCF@8`, `HTF@9`, `DTEF@10`, `ULEF@11`,
//!   `USEF@12`, `SUSPF@13`, `TOF@14`)
//! - `+0x14` `CxCR` (`EN@0`, `RESET@1`, `SUSP@2`, `TCIE@8..TOIE@14`, `PRIO@23:22`)
//! - `+0x40` `CxTR1` (`SDW_LOG2@1:0`, `SINC@3`, `DDW_LOG2@17:16`, `DINC@19`)
//! - `+0x44` `CxTR2` (`REQSEL@6:0`, `SWREQ@9`, `DREQ@10`)
//! - `+0x48` `CxBR1` (`BNDT@15:0`, block byte count)
//! - `+0x4C` `CxSAR` (source address)
//! - `+0x50` `CxDAR` (destination address)
//! - `+0x7C` `CxLLR` (`LA@15:2`, `ULL@16`, `UDA@27`, `USA@28`, `UB1@29`,
//!   `UT2@30`, `UT1@31`)
//!
//! Data transfers push `(src, dst, len)` units into the shared `dma_mailbox`,
//! while linked-list descriptor fetches use [`GpdmaLliMailbox`] so multi-node
//! chains stored in SRAM execute automatically across ticks.

use crate::device::stm32::dma::{DmaRequests, DmaUnit};
use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};

const MISR: u32 = 0x0C;
const SMISR: u32 = 0x10;

const CH_BASE: u32 = 0x50;
const CH_STRIDE: u32 = 0x80;

const OFF_LBAR: u32 = 0x00;
const OFF_FCR: u32 = 0x0C;
const OFF_SR: u32 = 0x10;
const OFF_CR: u32 = 0x14;
const OFF_TR1: u32 = 0x40;
const OFF_TR2: u32 = 0x44;
const OFF_BR1: u32 = 0x48;
const OFF_SAR: u32 = 0x4C;
const OFF_DAR: u32 = 0x50;
const OFF_LLR: u32 = 0x7C;

const SR_IDLEF: u32 = 1 << 0;
const SR_TCF: u32 = 1 << 8;
const SR_HTF: u32 = 1 << 9;
const SR_SUSPF: u32 = 1 << 13;
const SR_FLAG_MASK: u32 = 0x7F << 8;

const CR_EN: u32 = 1 << 0;
const CR_RESET: u32 = 1 << 1;
const CR_SUSP: u32 = 1 << 2;

const TR1_SINC: u32 = 1 << 3;
const TR1_DINC: u32 = 1 << 19;

const TR2_SWREQ: u32 = 1 << 9;
const TR2_DREQ: u32 = 1 << 10;

const LLR_ULL: u32 = 1 << 16;
const LLR_UB2: u32 = 1 << 25;
const LLR_UT3: u32 = 1 << 26;
const LLR_UDA: u32 = 1 << 27;
const LLR_USA: u32 = 1 << 28;
const LLR_UB1: u32 = 1 << 29;
const LLR_UT2: u32 = 1 << 30;
const LLR_UT1: u32 = 1 << 31;
const LLR_UPDATE_MASK: u32 =
    LLR_ULL | LLR_UB2 | LLR_UT3 | LLR_UDA | LLR_USA | LLR_UB1 | LLR_UT2 | LLR_UT1;

const MAX_CHANNELS: usize = 16;

/// One linked-list descriptor read request: `(ctrl_id, channel, addr, words)`.
pub type GpdmaLliRead = (u8, u8, u32, u8);

/// Shared mailbox between `Gpdma` controllers and `SystemMemory` for fetching
/// linked-list descriptor words from RAM.
#[derive(Debug, Default)]
pub struct GpdmaLliMailbox {
    /// Descriptor reads queued by `Gpdma` during `tick`.
    pub reads: Vec<GpdmaLliRead>,
    /// Completed descriptor word vectors keyed by `(ctrl_id, channel)`.
    pub results: HashMap<(u8, u8), Vec<u32>>,
}

#[derive(Clone, Copy, Debug, Default)]
struct ChannelState {
    /// Initial `BNDT` programmed for the active block (for `HTF` threshold).
    initial_bndt: u32,
    /// `HTF` already latched for the current block.
    htf_latched: bool,
    /// Waiting for `SystemMemory` to return an LLI descriptor read.
    waiting_lli: bool,
    /// Pending `CxLLR` value captured when the LLI fetch was queued.
    pending_llr: u32,
}

#[derive(Debug)]
struct GpdmaBehavior {
    ctrl_id: u8,
    num_channels: usize,
    /// Virtual request bus ID (`DmaRequests::DMAMUX_BUS` for GPDMA,
    /// `DmaRequests::DMAMUX2_BUS` for LPDMA).
    req_bus: u8,
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    lli_mailbox: Arc<Mutex<GpdmaLliMailbox>>,
    requests: Arc<Mutex<DmaRequests>>,
    channels: [ChannelState; MAX_CHANNELS],
}

impl GpdmaBehavior {
    fn new(
        ctrl_id: u8,
        num_channels: usize,
        req_bus: u8,
        mailbox: Arc<Mutex<Vec<DmaUnit>>>,
        lli_mailbox: Arc<Mutex<GpdmaLliMailbox>>,
        requests: Arc<Mutex<DmaRequests>>,
    ) -> Self {
        Self {
            ctrl_id,
            num_channels: num_channels.min(MAX_CHANNELS),
            req_bus,
            mailbox,
            lli_mailbox,
            requests,
            channels: [ChannelState::default(); MAX_CHANNELS],
        }
    }

    const fn ch_base(ch: usize) -> u32 {
        CH_BASE + (ch as u32) * CH_STRIDE
    }

    fn channel_pending<W>(&self, view: &Registers<W>, ch: usize) -> bool
    where
        W: std::ops::Deref<Target = [u32]>,
    {
        let base = Self::ch_base(ch);
        let sr = view.try_get(base + OFF_SR).unwrap_or(0);
        let cr = view.try_get(base + OFF_CR).unwrap_or(0);
        ((sr & cr) & SR_FLAG_MASK) != 0
    }

    fn misr_value<W>(&self, view: &Registers<W>) -> u32
    where
        W: std::ops::Deref<Target = [u32]>,
    {
        let mut bits = 0u32;
        for ch in 0..self.num_channels {
            if self.channel_pending(view, ch) {
                bits |= 1u32 << ch;
            }
        }
        bits
    }

    fn lli_word_count(llr: u32) -> u8 {
        let mut n = 0u8;
        for bit in [
            LLR_UT1, LLR_UT2, LLR_UB1, LLR_USA, LLR_UDA, LLR_UT3, LLR_UB2, LLR_ULL,
        ] {
            if llr & bit != 0 {
                n += 1;
            }
        }
        n
    }

    fn queue_lli_fetch(&mut self, view: &Registers<&mut [u32]>, ch: usize) -> bool {
        let base = Self::ch_base(ch);
        let llr = view.try_get(base + OFF_LLR).unwrap_or(0);
        let words = Self::lli_word_count(llr);
        if words == 0 {
            return false;
        }
        let lbar = view.try_get(base + OFF_LBAR).unwrap_or(0);
        let addr = (lbar & 0xFFFF_0000) | (llr & 0x0000_FFFC);
        if addr == 0 {
            return false;
        }
        self.channels[ch].waiting_lli = true;
        self.channels[ch].pending_llr = llr;
        self.lli_mailbox
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .reads
            .push((self.ctrl_id, ch as u8, addr, words));
        true
    }

    fn apply_lli_words(&mut self, view: &mut Registers<&mut [u32]>, ch: usize, words: &[u32]) {
        let base = Self::ch_base(ch);
        let llr = self.channels[ch].pending_llr;
        let mut idx = 0usize;
        let mut next = || -> Option<u32> {
            let v = words.get(idx).copied();
            idx += 1;
            v
        };
        if llr & LLR_UT1 != 0 {
            if let Some(v) = next() {
                let _ = view.try_set(base + OFF_TR1, v);
            }
        }
        if llr & LLR_UT2 != 0 {
            if let Some(v) = next() {
                let _ = view.try_set(base + OFF_TR2, v);
            }
        }
        if llr & LLR_UB1 != 0 {
            if let Some(v) = next() {
                let _ = view.try_set(base + OFF_BR1, v);
                self.channels[ch].initial_bndt = v & 0xFFFF;
                self.channels[ch].htf_latched = false;
            }
        }
        if llr & LLR_USA != 0 {
            if let Some(v) = next() {
                let _ = view.try_set(base + OFF_SAR, v);
            }
        }
        if llr & LLR_UDA != 0 {
            if let Some(v) = next() {
                let _ = view.try_set(base + OFF_DAR, v);
            }
        }
        if llr & LLR_UT3 != 0 {
            let _ = next();
        }
        if llr & LLR_UB2 != 0 {
            let _ = next();
        }
        if llr & LLR_ULL != 0 {
            if let Some(v) = next() {
                let _ = view.try_set(base + OFF_LLR, v);
            }
        } else {
            // If ULL was not set, clear update bits to avoid infinite re-fetch.
            let _ = view.try_set(base + OFF_LLR, llr & !LLR_UPDATE_MASK);
        }
    }

    fn step_channel(&mut self, view: &mut Registers<&mut [u32]>, ch: usize) {
        let base = Self::ch_base(ch);
        let cr = view.try_get(base + OFF_CR).unwrap_or(0);
        if cr & CR_EN == 0 || cr & CR_SUSP != 0 {
            return;
        }

        // Complete pending LLI fetch if SystemMemory returned the descriptor words.
        if self.channels[ch].waiting_lli {
            let fetched = self
                .lli_mailbox
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .results
                .remove(&(self.ctrl_id, ch as u8));
            let Some(words) = fetched else {
                return;
            };
            self.channels[ch].waiting_lli = false;
            self.apply_lli_words(view, ch, &words);
        }

        let br1 = view.try_get(base + OFF_BR1).unwrap_or(0);
        let mut bndt = br1 & 0xFFFF;
        if bndt == 0 {
            // RM0456 §16.4.12: EN with BNDT=0 and valid LLR fetches node 0 first.
            if !self.queue_lli_fetch(view, ch) {
                let _ = view.try_set(base + OFF_CR, cr & !CR_EN);
                let sr = view.try_get(base + OFF_SR).unwrap_or(0);
                let _ = view.try_set(base + OFF_SR, sr | SR_IDLEF);
            }
            return;
        }

        let tr1 = view.try_get(base + OFF_TR1).unwrap_or(0);
        let tr2 = view.try_get(base + OFF_TR2).unwrap_or(0);
        let swreq = tr2 & TR2_SWREQ != 0;
        let sdw = (1u32 << ((tr1 & 0x3).min(2))) as u8;
        let ddw = (1u32 << (((tr1 >> 16) & 0x3).min(2))) as u8;
        let sinc = tr1 & TR1_SINC != 0;
        let dinc = tr1 & TR1_DINC != 0;

        let mut sar = view.try_get(base + OFF_SAR).unwrap_or(0);
        let mut dar = view.try_get(base + OFF_DAR).unwrap_or(0);

        if swreq {
            // Software-requested memory-to-memory block: transfer entire block now.
            let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
            let initial = self.channels[ch].initial_bndt.max(bndt);
            while bndt > 0 {
                let len = u32::from(sdw).min(bndt) as u8;
                mb.push((sar, dar, len));
                bndt -= u32::from(len);
                if sinc {
                    sar = sar.wrapping_add(u32::from(len));
                }
                if dinc {
                    dar = dar.wrapping_add(u32::from(ddw).min(u32::from(len)));
                }
                if !self.channels[ch].htf_latched && initial > 1 && bndt <= initial / 2 {
                    self.channels[ch].htf_latched = true;
                    let sr = view.try_get(base + OFF_SR).unwrap_or(0);
                    let _ = view.try_set(base + OFF_SR, sr | SR_HTF);
                }
            }
        } else {
            // Hardware peripheral request: consume one beat per matching request.
            let reqsel = (tr2 & 0x7F) as u8;
            let to_periph = tr2 & TR2_DREQ != 0;
            let triggered = {
                let mut reqs = self.requests.lock().unwrap_or_else(|e| e.into_inner());
                if reqs.asserted(self.req_bus, reqsel) {
                    reqs.release(self.req_bus, reqsel, to_periph);
                    true
                } else {
                    false
                }
            };
            if !triggered {
                return;
            }
            let len = u32::from(sdw).min(bndt) as u8;
            self.mailbox
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .push((sar, dar, len));
            bndt -= u32::from(len);
            if sinc {
                sar = sar.wrapping_add(u32::from(len));
            }
            if dinc {
                dar = dar.wrapping_add(u32::from(ddw).min(u32::from(len)));
            }
            let initial = self.channels[ch].initial_bndt.max(1);
            if !self.channels[ch].htf_latched && initial > 1 && bndt <= initial / 2 {
                self.channels[ch].htf_latched = true;
                let sr = view.try_get(base + OFF_SR).unwrap_or(0);
                let _ = view.try_set(base + OFF_SR, sr | SR_HTF);
            }
        }

        let _ = view.try_set(base + OFF_SAR, sar);
        let _ = view.try_set(base + OFF_DAR, dar);
        let _ = view.try_set(base + OFF_BR1, (br1 & !0xFFFF) | (bndt & 0xFFFF));

        if bndt == 0 {
            let sr = view.try_get(base + OFF_SR).unwrap_or(0);
            let _ = view.try_set(base + OFF_SR, sr | SR_TCF);
            // If linked-list update is armed, fetch the next node; else stop idle.
            if !self.queue_lli_fetch(view, ch) {
                let _ = view.try_set(base + OFF_CR, cr & !CR_EN);
                let sr = view.try_get(base + OFF_SR).unwrap_or(0);
                let _ = view.try_set(base + OFF_SR, sr | SR_IDLEF);
            }
        }
    }
}

impl Behavior for GpdmaBehavior {
    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let word = view.merged(offset, val, shift);
        if offset >= CH_BASE {
            let rel = offset - CH_BASE;
            let ch = (rel / CH_STRIDE) as usize;
            let reg = rel % CH_STRIDE;
            if ch < self.num_channels {
                let base = Self::ch_base(ch);
                match reg {
                    OFF_FCR => {
                        let clr = (u32::from(val) << shift) & SR_FLAG_MASK;
                        if clr != 0 {
                            let sr = view.try_get(base + OFF_SR).unwrap_or(0);
                            let _ = view.try_set(base + OFF_SR, sr & !clr);
                        }
                        return 0;
                    }
                    OFF_CR => {
                        if word & CR_RESET != 0 {
                            self.channels[ch] = ChannelState::default();
                            let _ = view.try_set(base + OFF_SR, SR_IDLEF);
                            return word & !(CR_EN | CR_RESET | CR_SUSP);
                        }
                        let before = view.try_get(base + OFF_CR).unwrap_or(0);
                        if word & CR_SUSP != 0 && before & CR_EN != 0 {
                            let sr = view.try_get(base + OFF_SR).unwrap_or(0);
                            let _ = view.try_set(base + OFF_SR, sr | SR_SUSPF | SR_IDLEF);
                        } else if before & CR_EN == 0 && word & CR_EN != 0 {
                            let bndt = view.try_get(base + OFF_BR1).unwrap_or(0) & 0xFFFF;
                            self.channels[ch].initial_bndt = bndt;
                            self.channels[ch].htf_latched = false;
                            self.channels[ch].waiting_lli = false;
                            let sr = view.try_get(base + OFF_SR).unwrap_or(0);
                            let _ = view.try_set(base + OFF_SR, sr & !SR_IDLEF);
                        }
                        return word;
                    }
                    OFF_SR => {
                        // Status register is read-only.
                        return view.try_get(base + OFF_SR).unwrap_or(SR_IDLEF);
                    }
                    _ => {}
                }
            }
        }
        word
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset == MISR || offset == SMISR {
            return self.misr_value(view);
        }
        value
    }

    fn tick(&mut self, view: &mut Registers<&mut [u32]>, delta: u64) {
        if delta == 0 {
            return;
        }
        // Arbitrate channels by priority (PRIO[23:22], higher first), then index.
        let mut order: Vec<(u8, usize)> = (0..self.num_channels)
            .filter_map(|ch| {
                let cr = view.try_get(Self::ch_base(ch) + OFF_CR).unwrap_or(0);
                if cr & CR_EN != 0 && cr & CR_SUSP == 0 {
                    Some((((cr >> 22) & 0x3) as u8, ch))
                } else {
                    None
                }
            })
            .collect();
        order.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
        for (_, ch) in order {
            self.step_channel(view, ch);
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        self.misr_value(view)
    }

    fn lines(&self) -> u32 {
        if self.num_channels >= 32 {
            u32::MAX
        } else {
            (1u32 << self.num_channels) - 1
        }
    }

    fn reset(&mut self) {
        self.channels = [ChannelState::default(); MAX_CHANNELS];
    }
}

/// STM32U5/H5 `GPDMA1` / `GPDMA2` / `LPDMA1` controller.
#[derive(Debug)]
pub struct Gpdma {
    inner: RegisterFile<GpdmaBehavior>,
    label: &'static str,
    /// Per-channel external IRQ numbers ordered by channel index `0..MAX_CHANNELS`,
    /// insulating against descending SVD IRQ tables (e.g. `stm32h533` `GPDMA`/`GPDMA2`).
    irq_map: [Option<u8>; MAX_CHANNELS],
}

impl Gpdma {
    /// Mount `peripheral` (`"GPDMA1"`, `"GPDMA2"`, or `"LPDMA1"`) from `D`.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain `peripheral`.
    #[must_use]
    pub fn for_device<D: Device>(
        peripheral: &str,
        label: &'static str,
        ctrl_id: u8,
        req_bus: u8,
        mailbox: Arc<Mutex<Vec<DmaUnit>>>,
        lli_mailbox: Arc<Mutex<GpdmaLliMailbox>>,
        requests: Arc<Mutex<DmaRequests>>,
    ) -> Self {
        let def = D::peripheral(peripheral).expect("GPDMA/LPDMA peripheral in SVD");
        let num_channels = def.irqs.len().clamp(1, MAX_CHANNELS);
        let mut irq_map = [None; MAX_CHANNELS];
        let mut nums: Vec<u8> = def.irqs.iter().map(|i| i.number).collect();
        nums.sort_unstable();
        for (idx, &num) in nums.iter().take(MAX_CHANNELS).enumerate() {
            irq_map[idx] = Some(num);
        }
        Self {
            inner: RegisterFile::new(
                def,
                GpdmaBehavior::new(
                    ctrl_id,
                    num_channels,
                    req_bus,
                    mailbox,
                    lli_mailbox,
                    requests,
                ),
            ),
            label,
            irq_map,
        }
    }
}

impl Peripheral for Gpdma {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn tick(&mut self, delta: u64) {
        self.inner.tick(delta);
    }

    fn name(&self) -> &'static str {
        self.label
    }
}

impl InterruptSource for Gpdma {
    fn exception_number(&self) -> Option<u8> {
        self.exception_for_line(0)
    }

    fn pending(&self) -> u32 {
        self.inner.pending()
    }

    fn acknowledge(&mut self, lines: u32) {
        self.inner.acknowledge(lines);
    }

    fn lines(&self) -> u32 {
        self.inner.lines()
    }

    fn exception_for_line(&self, line: u32) -> Option<u8> {
        self.irq_map
            .get(line as usize)
            .copied()
            .flatten()
            .map(|n| 16 + n)
    }
}
