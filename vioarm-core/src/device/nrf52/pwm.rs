//! Nordic nRF52840 `PWM0..PWM3` peripherals (IRQs 28, 33, 34, 45).
//!
//! 4-channel EasyDMA hardware PWM driven from the 16 MHz peripheral clock
//! divided by `2^PRESCALER`. Supports `DECODER.LOAD` Common (`0`), Grouped
//! (`1`), and Individual (`2`) modes, `MODE` Up (`0`) and UpAndDown (`1`),
//! `COUNTERTOP`, `SEQ[0..1].PTR`/`CNT`, and live `PSEL.OUT[0..3]` routing
//! directly into [`Nrf52GpioState`] (`P0.00..P0.31` and `P1.00..P1.15`).

use crate::device::nrf52::gpio::Nrf52GpioState;
use crate::device::nrf52::merge_byte;
use crate::device::stm32::dma::DmaUnit;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const TASKS_STOP: u32 = 0x004;
const TASKS_SEQSTART0: u32 = 0x008;
const TASKS_SEQSTART1: u32 = 0x00C;
const EVENTS_STOPPED: u32 = 0x104;
const EVENTS_SEQSTARTED0: u32 = 0x108;
const EVENTS_SEQSTARTED1: u32 = 0x10C;
const EVENTS_SEQEND0: u32 = 0x110;
const EVENTS_SEQEND1: u32 = 0x114;
const EVENTS_PWMPERIODEND: u32 = 0x118;
const EVENTS_LOOPSDONE: u32 = 0x11C;
const SHORTS: u32 = 0x200;
const INTEN: u32 = 0x300;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;
const ENABLE: u32 = 0x500;
const MODE: u32 = 0x504;
const COUNTERTOP: u32 = 0x508;
const PRESCALER: u32 = 0x50C;
const DECODER: u32 = 0x510;
const LOOP: u32 = 0x514;
const SEQ0_PTR: u32 = 0x520;
const SEQ0_CNT: u32 = 0x524;
const SEQ1_PTR: u32 = 0x540;
const SEQ1_CNT: u32 = 0x544;
const PSEL_OUT_BASE: u32 = 0x560;
/// Internal EasyDMA shadow compare slots (4 x 16-bit = 8 bytes at `0x700..0x708`).
const DMA_CMP_BASE: u32 = 0x700;

/// Nordic nRF52840 `PWM0..PWM3`.
#[derive(Debug)]
pub struct Nrf52Pwm {
    ranges: [Region; 1],
    base: u32,
    irq: u8,
    name: &'static str,
    gpio: Arc<Mutex<Nrf52GpioState>>,
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    enable: u32,
    mode: u32,
    countertop: u32,
    prescaler: u32,
    decoder: u32,
    loop_reg: u32,
    shorts: u32,
    inten: u32,
    seq_ptr: [u32; 2],
    seq_cnt: [u32; 2],
    psel_out: [u32; 4],
    /// Raw 16-bit compare entries (bit 15 = polarity: 0=falling, 1=rising).
    compare: [u16; 4],
    /// Staging buffer for incoming EasyDMA halfwords so Grouped mode does not clobber `compare[1]`.
    dma_raw: [u16; 4],
    running: bool,
    active_seq: Option<usize>,
    counter: u32,
    counting_down: bool,
    frac_cycles: u64,
    ev_stopped: u32,
    ev_seqstarted: [u32; 2],
    ev_seqend: [u32; 2],
    ev_periodend: u32,
    ev_loopsdone: u32,
}

impl Nrf52Pwm {
    /// Mount `PWM{idx}` at `base` with NVIC `irq`.
    #[must_use]
    pub fn new(
        base: u32,
        irq: u8,
        name: &'static str,
        gpio: Arc<Mutex<Nrf52GpioState>>,
        mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    ) -> Self {
        Self {
            ranges: [Region::new(base, 0x1000)],
            base,
            irq,
            name,
            gpio,
            mailbox,
            enable: 0,
            mode: 0,
            countertop: 0x03FF,
            prescaler: 0,
            decoder: 0,
            loop_reg: 0,
            shorts: 0,
            inten: 0,
            seq_ptr: [0; 2],
            seq_cnt: [0; 2],
            psel_out: [0xFFFF_FFFF; 4],
            compare: [0; 4],
            dma_raw: [0; 4],
            running: false,
            active_seq: None,
            counter: 0,
            counting_down: false,
            frac_cycles: 0,
            ev_stopped: 0,
            ev_seqstarted: [0; 2],
            ev_seqend: [0; 2],
            ev_periodend: 0,
            ev_loopsdone: 0,
        }
    }

    fn update_pins(&self) {
        let mut g = self.gpio.lock().unwrap();
        let active = (self.enable & 1) != 0 && self.running;
        let waveform = (self.decoder & 3) == 3;
        for ch in 0..4 {
            if waveform && ch == 3 {
                continue;
            }
            let psel = self.psel_out[ch];
            if (psel & (1 << 31)) != 0 {
                continue; // disconnected
            }
            let pin = (psel & 0x1F) as usize;
            let port = ((psel >> 5) & 1) as usize;
            let abs_pin = port * 32 + pin;
            let entry = self.compare[ch];
            let cmp = u32::from(entry & 0x7FFF);
            let polarity_rising = (entry & 0x8000) != 0;
            // On nRF52 PWM: polarity=0 (falling) starts high while counter < cmp;
            // polarity=1 (rising) starts low while counter < cmp, high when counter >= cmp.
            let high = if polarity_rising {
                self.counter >= cmp
            } else {
                self.counter < cmp
            };
            g.set_pwm_pin(abs_pin, active, high);
        }
    }

    fn start_seq(&mut self, seq: usize) {
        if (self.enable & 1) == 0 || self.seq_cnt[seq] == 0 {
            return;
        }
        let load_mode = self.decoder & 3;
        let words = match load_mode {
            0 => 1usize, // Common: 1 halfword applied to all 4 channels
            1 => 2usize, // Grouped: [0] -> ch0/1, [1] -> ch2/3
            _ => 4usize, // Individual: 4 halfwords -> ch0..3
        }
        .min(self.seq_cnt[seq] as usize);

        let mut mb = self.mailbox.lock().unwrap();
        for i in 0..words {
            let src = self.seq_ptr[seq].wrapping_add((i as u32) * 2);
            let dst = self.base + DMA_CMP_BASE + (i as u32) * 2;
            mb.push((src, dst, 2));
        }
        drop(mb);

        self.running = true;
        self.active_seq = Some(seq);
        self.counter = 0;
        self.ev_seqstarted[seq] = 1;
        self.update_pins();
    }

    fn complete_active_seq(&mut self) {
        let Some(seq) = self.active_seq.take() else {
            return;
        };
        self.ev_seqend[seq] = 1;
        // Apply SHORTS: bit 0 = SEQEND0_STOP, bit 1 = SEQEND1_STOP
        if (seq == 0 && (self.shorts & (1 << 0)) != 0)
            || (seq == 1 && (self.shorts & (1 << 1)) != 0)
        {
            self.running = false;
            self.ev_stopped = 1;
        }
        // LOOP register: when non-zero, sequence looping completes -> EVENTS_LOOPSDONE
        if self.loop_reg > 0 && seq == 1 {
            self.ev_loopsdone = 1;
            if (self.shorts & (1 << 4)) != 0 {
                self.running = false;
                self.ev_stopped = 1;
            }
        }
    }
}

impl Peripheral for Nrf52Pwm {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            EVENTS_STOPPED => self.ev_stopped,
            EVENTS_SEQSTARTED0 => self.ev_seqstarted[0],
            EVENTS_SEQSTARTED1 => self.ev_seqstarted[1],
            EVENTS_SEQEND0 => self.ev_seqend[0],
            EVENTS_SEQEND1 => self.ev_seqend[1],
            EVENTS_PWMPERIODEND => self.ev_periodend,
            EVENTS_LOOPSDONE => self.ev_loopsdone,
            SHORTS => self.shorts,
            INTEN | INTENSET | INTENCLR => self.inten,
            ENABLE => self.enable,
            MODE => self.mode,
            COUNTERTOP => self.countertop,
            PRESCALER => self.prescaler,
            DECODER => self.decoder,
            LOOP => self.loop_reg,
            SEQ0_PTR => self.seq_ptr[0],
            SEQ0_CNT => self.seq_cnt[0],
            SEQ1_PTR => self.seq_ptr[1],
            SEQ1_CNT => self.seq_cnt[1],
            r if (PSEL_OUT_BASE..PSEL_OUT_BASE + 16).contains(&r) => {
                self.psel_out[((r - PSEL_OUT_BASE) / 4) as usize]
            }
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        // Handle EasyDMA shadow compare writes (from dma_mailbox)
        if (DMA_CMP_BASE..DMA_CMP_BASE + 8).contains(&off) {
            let rel = (off - DMA_CMP_BASE) as usize;
            let idx = rel / 2;
            if (rel & 1) == 0 {
                self.dma_raw[idx] = (self.dma_raw[idx] & 0xFF00) | u16::from(val);
            } else {
                self.dma_raw[idx] = (self.dma_raw[idx] & 0x00FF) | (u16::from(val) << 8);
                let v = self.dma_raw[idx];
                let load_mode = self.decoder & 3;
                match (load_mode, idx) {
                    (0, 0) => self.compare = [v; 4],
                    (1, 0) => {
                        self.compare[0] = v;
                        self.compare[1] = v;
                    }
                    (1, 1) => {
                        self.compare[2] = v;
                        self.compare[3] = v;
                    }
                    (3, 3) => {
                        // WaveForm mode: 4th halfword sets COUNTERTOP (ch 0..2 are compare values)
                        self.countertop = u32::from(v) & 0x7FFF;
                    }
                    _ => self.compare[idx] = v,
                }
                self.update_pins();
            }
            return Ok(());
        }

        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            TASKS_STOP if shift == 0 && (val & 1) != 0 => {
                self.running = false;
                self.ev_stopped = 1;
                self.update_pins();
            }
            TASKS_SEQSTART0 if shift == 0 && (val & 1) != 0 => self.start_seq(0),
            TASKS_SEQSTART1 if shift == 0 && (val & 1) != 0 => self.start_seq(1),
            EVENTS_STOPPED => self.ev_stopped = merge_byte(self.ev_stopped, val, shift) & 1,
            EVENTS_SEQSTARTED0 => {
                self.ev_seqstarted[0] = merge_byte(self.ev_seqstarted[0], val, shift) & 1
            }
            EVENTS_SEQSTARTED1 => {
                self.ev_seqstarted[1] = merge_byte(self.ev_seqstarted[1], val, shift) & 1
            }
            EVENTS_SEQEND0 => self.ev_seqend[0] = merge_byte(self.ev_seqend[0], val, shift) & 1,
            EVENTS_SEQEND1 => self.ev_seqend[1] = merge_byte(self.ev_seqend[1], val, shift) & 1,
            EVENTS_PWMPERIODEND => {
                self.ev_periodend = merge_byte(self.ev_periodend, val, shift) & 1
            }
            EVENTS_LOOPSDONE => self.ev_loopsdone = merge_byte(self.ev_loopsdone, val, shift) & 1,
            SHORTS => self.shorts = merge_byte(self.shorts, val, shift),
            INTEN => self.inten = merge_byte(self.inten, val, shift),
            INTENSET => self.inten |= lane,
            INTENCLR => self.inten &= !lane,
            ENABLE => {
                self.enable = merge_byte(self.enable, val, shift) & 1;
                if self.enable == 0 {
                    self.running = false;
                    self.update_pins();
                }
            }
            MODE => self.mode = merge_byte(self.mode, val, shift) & 1,
            COUNTERTOP => self.countertop = merge_byte(self.countertop, val, shift) & 0x7FFF,
            PRESCALER => self.prescaler = merge_byte(self.prescaler, val, shift) & 7,
            DECODER => self.decoder = merge_byte(self.decoder, val, shift),
            LOOP => self.loop_reg = merge_byte(self.loop_reg, val, shift) & 0xFFFF,
            SEQ0_PTR => self.seq_ptr[0] = merge_byte(self.seq_ptr[0], val, shift),
            SEQ0_CNT => self.seq_cnt[0] = merge_byte(self.seq_cnt[0], val, shift) & 0x7FFF,
            SEQ1_PTR => self.seq_ptr[1] = merge_byte(self.seq_ptr[1], val, shift),
            SEQ1_CNT => self.seq_cnt[1] = merge_byte(self.seq_cnt[1], val, shift) & 0x7FFF,
            r if (PSEL_OUT_BASE..PSEL_OUT_BASE + 16).contains(&r) => {
                let ch = ((r - PSEL_OUT_BASE) / 4) as usize;
                self.psel_out[ch] = merge_byte(self.psel_out[ch], val, shift);
            }
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, delta: u64) {
        if !self.running || (self.enable & 1) == 0 {
            return;
        }
        let top = u64::from(self.countertop.max(3));
        // 64 MHz CPU / 16 MHz PWM base = 4 cycles * 2^PRESCALER
        let cycles_per_tick = 4u64 << (self.prescaler.min(7));
        let total = self.frac_cycles.saturating_add(delta);
        let steps = total / cycles_per_tick;
        self.frac_cycles = total % cycles_per_tick;
        if steps == 0 {
            return;
        }
        if (self.mode & 1) != 0 {
            let full_period = 2 * top;
            let phase = if self.counting_down {
                full_period.saturating_sub(u64::from(self.counter).min(top))
            } else {
                u64::from(self.counter).min(top)
            };
            let next_phase = phase.saturating_add(steps);
            if next_phase >= full_period {
                self.ev_periodend = 1;
                self.complete_active_seq();
            }
            let rem = next_phase % full_period;
            if rem <= top {
                self.counting_down = false;
                self.counter = rem as u32;
            } else {
                self.counting_down = true;
                self.counter = (full_period - rem) as u32;
            }
        } else {
            self.counting_down = false;
            let sum = u64::from(self.counter).saturating_add(steps);
            if sum >= top {
                self.ev_periodend = 1;
                self.complete_active_seq();
            }
            self.counter = (sum % top) as u32;
        }
        self.update_pins();
    }

    fn reset(&mut self) {
        {
            let mut g = self.gpio.lock().unwrap();
            for &psel in &self.psel_out {
                if (psel & 0x8000_0000) == 0 {
                    let pin = (psel & 0x1F) as usize;
                    let port = ((psel >> 5) & 1) as usize;
                    g.set_pwm_pin(port * 32 + pin, false, false);
                }
            }
        }
        self.enable = 0;
        self.mode = 0;
        self.countertop = 0x03FF;
        self.prescaler = 0;
        self.decoder = 0;
        self.loop_reg = 0;
        self.shorts = 0;
        self.inten = 0;
        self.seq_ptr = [0; 2];
        self.seq_cnt = [0; 2];
        self.psel_out = [0xFFFF_FFFF; 4];
        self.compare = [0; 4];
        self.dma_raw = [0; 4];
        self.running = false;
        self.active_seq = None;
        self.counter = 0;
        self.counting_down = false;
        self.frac_cycles = 0;
        self.ev_stopped = 0;
        self.ev_seqstarted = [0; 2];
        self.ev_seqend = [0; 2];
        self.ev_periodend = 0;
        self.ev_loopsdone = 0;
    }

    fn name(&self) -> &'static str {
        self.name
    }
}

impl InterruptSource for Nrf52Pwm {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + self.irq)
    }

    fn pending(&self) -> u32 {
        let mut raw = 0u32;
        if self.ev_stopped != 0 {
            raw |= 1 << 1;
        }
        if self.ev_seqstarted[0] != 0 {
            raw |= 1 << 2;
        }
        if self.ev_seqstarted[1] != 0 {
            raw |= 1 << 3;
        }
        if self.ev_seqend[0] != 0 {
            raw |= 1 << 4;
        }
        if self.ev_seqend[1] != 0 {
            raw |= 1 << 5;
        }
        if self.ev_periodend != 0 {
            raw |= 1 << 6;
        }
        if self.ev_loopsdone != 0 {
            raw |= 1 << 7;
        }
        u32::from((raw & self.inten) != 0)
    }
}
