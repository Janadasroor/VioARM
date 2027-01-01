//! Raspberry Pi RP2040 `PIO0` (`0x5020_0000`, IRQ 7/8) and `PIO1`
//! (`0x5030_0000`, IRQ 9/10) Programmable I/O behavioral models.
//!
//! - 32-slot 16-bit instruction memory (`INSTR_MEM0..31`), 4 state machines
//!   (`SM0..3`), 4-deep TX/RX FIFOs (`TXF0..3`, `RXF0..3`), fractional clock
//!   dividers (`CLKDIV`), wrap boundaries (`EXECCTRL`), and immediate
//!   instruction execution (`SMn_INSTR`).
//! - Executes all 9 RP2040 PIO opcodes (`JMP`, `WAIT`, `IN`, `OUT`, `PUSH`,
//!   `PULL`, `MOV`, `IRQ`, `SET`) with delay cycles and side-set pins.
//! - Drives `GP0..GP29` via [`Rp2040GpioState`] when `IO_BANK0.FUNCSEL` is
//!   `6` (`PIO0`) or `7` (`PIO1`).

use crate::device::rp2040::gpio::Rp2040GpioState;
#[derive(Clone, Copy, PartialEq, Eq)]
enum AtomicOp {
    Write,
    Xor,
    Set,
    Clear,
}

#[inline]
const fn decode_alias(off: u32) -> (AtomicOp, u32) {
    let op = match off >> 12 {
        1 => AtomicOp::Xor,
        2 => AtomicOp::Set,
        3 => AtomicOp::Clear,
        _ => AtomicOp::Write,
    };
    (op, off & 0x0FFF)
}

#[inline]
const fn merge_byte(cur: u32, val: u8, shift: u32) -> u32 {
    (cur & !(0xFFu32 << shift)) | ((val as u32) << shift)
}
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const PIO_WINDOW: u32 = 0x4000; // Normal + XOR + SET + CLR aliases

#[derive(Debug, Clone)]
struct PioSm {
    clkdiv: u32,
    execctrl: u32,
    shiftctrl: u32,
    pinctrl: u32,
    pc: u8,
    x: u32,
    y: u32,
    isr: u32,
    isr_count: u8,
    osr: u32,
    osr_count: u8,
    delay: u8,
    clk_acc: u64,
    tx_fifo: VecDeque<u32>,
    rx_fifo: VecDeque<u32>,
    stalled: bool,
    irq_wait_pending: Option<u8>,
    pending_exec: Option<u16>,
}

impl PioSm {
    #[inline]
    fn tx_depth(&self) -> usize {
        if (self.shiftctrl & (1 << 30)) != 0 {
            8 // FJOIN_TX
        } else if (self.shiftctrl & (1 << 31)) != 0 {
            0 // FJOIN_RX
        } else {
            4
        }
    }

    #[inline]
    fn rx_depth(&self) -> usize {
        if (self.shiftctrl & (1 << 31)) != 0 {
            8 // FJOIN_RX
        } else if (self.shiftctrl & (1 << 30)) != 0 {
            0 // FJOIN_TX
        } else {
            4
        }
    }
}

impl Default for PioSm {
    fn default() -> Self {
        Self {
            clkdiv: 0x0001_0000,    // 1.0
            execctrl: 0x0001_F000,  // WRAP_TOP = 31, WRAP_BOTTOM = 0
            shiftctrl: 0x000C_0000, // IN_SHIFTDIR=1, OUT_SHIFTDIR=1
            pinctrl: 0x1400_0000,   // SET_COUNT = 5
            pc: 0,
            x: 0,
            y: 0,
            isr: 0,
            isr_count: 0,
            osr: 0,
            osr_count: 32,
            delay: 0,
            clk_acc: 0,
            tx_fifo: VecDeque::new(),
            rx_fifo: VecDeque::new(),
            stalled: false,
            irq_wait_pending: None,
            pending_exec: None,
        }
    }
}

/// Raspberry Pi RP2040 `PIO0` / `PIO1` block.
#[derive(Debug)]
pub struct Rp2040Pio {
    ranges: [Region; 1],
    base: u32,
    idx: u8, // 0 = PIO0, 1 = PIO1, 2 = PIO2 (RP2350)
    is_rp2350: bool,
    intr_base: u32,
    irq0: u8,
    name: &'static str,
    gpio: Arc<Mutex<Rp2040GpioState>>,
    ctrl: u32,
    fdebug: u32,
    irq_flags: u8,
    input_sync_bypass: u32,
    pad_out: u32,
    pad_oe: u32,
    instr_mem: [u16; 32],
    sm: [PioSm; 4],
    irq0_inte: u32,
    irq0_intf: u32,
    irq1_inte: u32,
    irq1_intf: u32,
    rx_latch: [u32; 4],
    write_buf_addr: u32,
    write_buf_val: u32,
}

impl Rp2040Pio {
    /// Mount `PIO0` (`idx = 0`, `0x5020_0000`, IRQ 7/8) or `PIO1` (`idx = 1`, `0x5030_0000`, IRQ 9/10).
    #[must_use]
    pub fn new(idx: u8, gpio: Arc<Mutex<Rp2040GpioState>>) -> Self {
        let (base, irq0, name) = if idx == 0 {
            (0x5020_0000u32, 7u8, "pio0")
        } else {
            (0x5030_0000u32, 9u8, "pio1")
        };
        Self {
            ranges: [Region::new(base, PIO_WINDOW)],
            base,
            idx,
            is_rp2350: false,
            intr_base: 0x128,
            irq0,
            name,
            gpio,
            ctrl: 0,
            fdebug: 0,
            irq_flags: 0,
            input_sync_bypass: 0,
            pad_out: 0,
            pad_oe: 0,
            instr_mem: [0; 32],
            sm: core::array::from_fn(|_| PioSm::default()),
            irq0_inte: 0,
            irq0_intf: 0,
            irq1_inte: 0,
            irq1_intf: 0,
            rx_latch: [0; 4],
            write_buf_addr: u32::MAX,
            write_buf_val: 0,
        }
    }

    /// Mount RP2350 `PIO0` (`0x5020_0000`, IRQ 15/16), `PIO1` (`0x5030_0000`, IRQ 17/18),
    /// or `PIO2` (`0x5040_0000`, IRQ 19/20) with RP2350 `INTR` offsets (`0x16C..0x184`).
    #[must_use]
    pub fn new_rp2350(idx: u8, gpio: Arc<Mutex<Rp2040GpioState>>) -> Self {
        let (base, irq0, name) = match idx {
            0 => (0x5020_0000u32, 15u8, "pio0"),
            1 => (0x5030_0000u32, 17u8, "pio1"),
            _ => (0x5040_0000u32, 19u8, "pio2"),
        };
        let mut p = Self::new(idx, gpio);
        p.ranges = [Region::new(base, PIO_WINDOW)];
        p.base = base;
        p.is_rp2350 = true;
        p.intr_base = 0x16C;
        p.irq0 = irq0;
        p.name = name;
        p
    }

    fn sync_gpio(&self) {
        let mut g = self.gpio.lock().unwrap_or_else(|e| e.into_inner());
        match self.idx {
            0 => {
                g.pio0_out = self.pad_out & 0x3FFF_FFFF;
                g.pio0_oe = self.pad_oe & 0x3FFF_FFFF;
            }
            1 => {
                g.pio1_out = self.pad_out & 0x3FFF_FFFF;
                g.pio1_oe = self.pad_oe & 0x3FFF_FFFF;
            }
            _ => {
                g.pio2_out = self.pad_out & 0x3FFF_FFFF;
                g.pio2_oe = self.pad_oe & 0x3FFF_FFFF;
            }
        }
    }

    fn read_pins(&self) -> u32 {
        self.gpio
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .gpio_in_word()
    }

    fn write_pin_field(target: &mut u32, base_pin: u32, count: u32, val: u32) {
        for i in 0..count.min(32) {
            let pin = (base_pin + i) % 32;
            if ((val >> i) & 1) != 0 {
                *target |= 1u32 << pin;
            } else {
                *target &= !(1u32 << pin);
            }
        }
    }

    fn fstat(&self) -> u32 {
        let mut v = 0u32;
        for (i, sm) in self.sm.iter().enumerate() {
            let rx_cap = sm.rx_depth();
            let tx_cap = sm.tx_depth();
            if sm.rx_fifo.len() >= rx_cap {
                v |= 1 << i; // RXFULL
            }
            if sm.rx_fifo.is_empty() {
                v |= 1 << (8 + i); // RXEMPTY
            }
            if sm.tx_fifo.len() >= tx_cap {
                v |= 1 << (16 + i); // TXFULL
            }
            if sm.tx_fifo.is_empty() {
                v |= 1 << (24 + i); // TXEMPTY
            }
        }
        v
    }

    fn flevel(&self) -> u32 {
        let mut v = 0u32;
        for (i, sm) in self.sm.iter().enumerate() {
            let tx = (sm.tx_fifo.len().min(8) as u32) & 0xF;
            let rx = (sm.rx_fifo.len().min(8) as u32) & 0xF;
            v |= tx << (i * 8);
            v |= rx << (i * 8 + 4);
        }
        v
    }

    fn intr(&self) -> u32 {
        let mut v = 0u32;
        for (i, sm) in self.sm.iter().enumerate() {
            if !sm.rx_fifo.is_empty() {
                v |= 1 << i; // SMn_RXNEMPTY
            }
            if self.sm[i].tx_fifo.len() < self.sm[i].tx_depth() {
                v |= 1 << (4 + i); // SMn_TXNFULL
            }
        }
        let irq_mask = if self.is_rp2350 { 0xFF } else { 0x0F };
        v |= u32::from(self.irq_flags & irq_mask) << 8;
        v
    }

    fn exec_instr(&mut self, sm_idx: usize, instr: u16, from_mem: bool) {
        let pins_in = self.read_pins();
        let mut pad_out = self.pad_out;
        let mut pad_oe = self.pad_oe;
        let mut irq_flags = self.irq_flags;

        let sm = &mut self.sm[sm_idx];
        sm.stalled = false;

        // Decode side-set and delay bits [12:8]
        let sideset_count = (sm.pinctrl >> 29) & 7;
        let side_en = ((sm.execctrl >> 30) & 1) != 0;
        let side_pindirs = ((sm.execctrl >> 29) & 1) != 0;
        let delay_side = ((instr >> 8) & 0x1F) as u32;
        let delay_bits = 5u32.saturating_sub(sideset_count);
        let delay_mask = (1u32 << delay_bits) - 1;
        let delay_val = (delay_side & delay_mask) as u8;
        let side_bits = delay_side >> delay_bits;
        if sideset_count > 0 {
            let do_side = !side_en || ((side_bits >> (sideset_count - 1)) & 1) != 0;
            let actual_bits = if side_en {
                sideset_count - 1
            } else {
                sideset_count
            };
            if do_side && actual_bits > 0 {
                let side_base = (sm.pinctrl >> 10) & 0x1F;
                let side_val = side_bits & ((1 << actual_bits) - 1);
                if side_pindirs {
                    Self::write_pin_field(&mut pad_oe, side_base, actual_bits, side_val);
                } else {
                    Self::write_pin_field(&mut pad_out, side_base, actual_bits, side_val);
                }
            }
        }

        let op = (instr >> 13) & 7;
        let mut jumped = false;
        let mut stalled = false;

        match op {
            0 => {
                // JMP
                let cond = (instr >> 5) & 7;
                let target = (instr & 0x1F) as u8;
                let take = match cond {
                    0 => true,
                    1 => sm.x == 0,
                    2 => {
                        let prev = sm.x;
                        sm.x = sm.x.wrapping_sub(1);
                        prev != 0
                    }
                    3 => sm.y == 0,
                    4 => {
                        let prev = sm.y;
                        sm.y = sm.y.wrapping_sub(1);
                        prev != 0
                    }
                    5 => sm.x != sm.y,
                    6 => {
                        let jmp_pin = (sm.execctrl >> 24) & 0x1F;
                        ((pins_in >> jmp_pin) & 1) != 0
                    }
                    7 => {
                        let pull_thresh = ((sm.shiftctrl >> 25) & 0x1F) as u8;
                        let thresh = if pull_thresh == 0 { 32 } else { pull_thresh };
                        sm.osr_count < thresh
                    }
                    _ => false,
                };
                if take {
                    sm.pc = target;
                    jumped = true;
                }
            }
            1 => {
                // WAIT
                let pol = ((instr >> 7) & 1) != 0;
                let src = (instr >> 5) & 3;
                let idx = (instr & 0x1F) as u32;
                let cond_met = match src {
                    0 => (((pins_in >> idx) & 1) != 0) == pol,
                    1 => {
                        let in_base = (sm.pinctrl >> 15) & 0x1F;
                        (((pins_in >> ((in_base + idx) & 31)) & 1) != 0) == pol
                    }
                    2 => {
                        let bit = if (idx & 0x10) != 0 {
                            (idx & 0x04) | (((idx & 3) + (sm_idx as u32)) & 3)
                        } else {
                            idx & 7
                        };
                        let set = ((irq_flags >> bit) & 1) != 0;
                        if set && pol {
                            irq_flags &= !(1 << bit);
                            true
                        } else {
                            set == pol
                        }
                    }
                    _ => true,
                };
                if !cond_met {
                    stalled = true;
                }
            }
            2 => {
                // IN
                let src = (instr >> 5) & 7;
                let bc = (instr & 0x1F) as u32;
                let bits = if bc == 0 { 32 } else { bc };
                let in_base = (sm.pinctrl >> 15) & 0x1F;
                let val = match src {
                    0 => pins_in.rotate_right(in_base),
                    1 => sm.x,
                    2 => sm.y,
                    3 => 0,
                    6 => sm.isr,
                    7 => sm.osr,
                    _ => 0,
                };
                let mask = if bits == 32 {
                    u32::MAX
                } else {
                    (1u32 << bits) - 1
                };
                let autopush = ((sm.shiftctrl >> 16) & 1) != 0;
                let push_th = ((sm.shiftctrl >> 20) & 0x1F) as u8;
                let thresh = if push_th == 0 { 32 } else { push_th };
                let next_count = sm.isr_count.saturating_add(bits as u8).min(32);
                if autopush && next_count >= thresh && sm.rx_fifo.len() >= sm.rx_depth() {
                    stalled = true;
                    self.fdebug |= 1 << sm_idx; // RXSTALL
                } else {
                    let shift_right = ((sm.shiftctrl >> 18) & 1) != 0;
                    if shift_right {
                        sm.isr = (sm.isr.checked_shr(bits).unwrap_or(0))
                            | ((val & mask).checked_shl(32 - bits).unwrap_or(0));
                    } else {
                        sm.isr = (sm.isr.checked_shl(bits).unwrap_or(0)) | (val & mask);
                    }
                    sm.isr_count = next_count;
                    if autopush && sm.isr_count >= thresh {
                        sm.rx_fifo.push_back(sm.isr);
                        sm.isr = 0;
                        sm.isr_count = 0;
                    }
                }
            }
            3 => {
                // OUT
                let dst = (instr >> 5) & 7;
                let bc = (instr & 0x1F) as u32;
                let bits = if bc == 0 { 32 } else { bc };
                let autopull = ((sm.shiftctrl >> 17) & 1) != 0;
                let pull_th = ((sm.shiftctrl >> 25) & 0x1F) as u8;
                let thresh = if pull_th == 0 { 32 } else { pull_th };
                if autopull && sm.osr_count >= thresh {
                    if let Some(w) = sm.tx_fifo.pop_front() {
                        sm.osr = w;
                        sm.osr_count = 0;
                    } else {
                        stalled = true;
                        self.fdebug |= 1 << (24 + sm_idx); // TXSTALL
                    }
                }
                if !stalled {
                    let mask = if bits == 32 {
                        u32::MAX
                    } else {
                        (1u32 << bits) - 1
                    };
                    let shift_right = ((sm.shiftctrl >> 19) & 1) != 0;
                    let val = if shift_right {
                        let v = sm.osr & mask;
                        sm.osr = sm.osr.checked_shr(bits).unwrap_or(0);
                        v
                    } else {
                        let v = sm.osr.checked_shr(32 - bits).unwrap_or(0) & mask;
                        sm.osr = sm.osr.checked_shl(bits).unwrap_or(0);
                        v
                    };
                    sm.osr_count = sm.osr_count.saturating_add(bits as u8).min(32);
                    let out_base = sm.pinctrl & 0x1F;
                    let out_count = (sm.pinctrl >> 20) & 0x3F;
                    match dst {
                        0 => Self::write_pin_field(&mut pad_out, out_base, out_count, val),
                        1 => sm.x = val,
                        2 => sm.y = val,
                        3 => {} // NULL
                        4 => Self::write_pin_field(&mut pad_oe, out_base, out_count, val),
                        5 => {
                            sm.pc = (val & 0x1F) as u8;
                            jumped = true;
                        }
                        6 => {
                            sm.isr = val;
                            sm.isr_count = bits as u8;
                        }
                        7 => {
                            // OUT EXEC: execute 16-bit instruction on next cycle
                            sm.pending_exec = Some((val & 0xFFFF) as u16);
                        }
                        _ => {}
                    }
                }
            }
            4 => {
                // PUSH (bit 7 == 0) or PULL (bit 7 == 1)
                let is_pull = ((instr >> 7) & 1) != 0;
                let if_cond = ((instr >> 6) & 1) != 0;
                let block = ((instr >> 5) & 1) != 0;
                if !is_pull {
                    let push_th = ((sm.shiftctrl >> 20) & 0x1F) as u8;
                    let thresh = if push_th == 0 { 32 } else { push_th };
                    if !if_cond || sm.isr_count >= thresh {
                        if sm.rx_fifo.len() < sm.rx_depth() {
                            sm.rx_fifo.push_back(sm.isr);
                            sm.isr = 0;
                            sm.isr_count = 0;
                        } else if block {
                            stalled = true;
                            self.fdebug |= 1 << sm_idx; // RXSTALL
                        }
                    }
                } else {
                    let pull_th = ((sm.shiftctrl >> 25) & 0x1F) as u8;
                    let thresh = if pull_th == 0 { 32 } else { pull_th };
                    if !if_cond || sm.osr_count >= thresh {
                        if let Some(w) = sm.tx_fifo.pop_front() {
                            sm.osr = w;
                            sm.osr_count = 0;
                        } else if block {
                            stalled = true;
                            self.fdebug |= 1 << (24 + sm_idx); // TXSTALL
                        } else {
                            sm.osr = sm.x;
                            sm.osr_count = 0;
                        }
                    }
                }
            }
            5 => {
                // MOV
                let dst = (instr >> 5) & 7;
                let mop = (instr >> 3) & 3;
                let src = instr & 7;
                let in_base = (sm.pinctrl >> 15) & 0x1F;
                let raw = match src {
                    0 => pins_in.rotate_right(in_base),
                    1 => sm.x,
                    2 => sm.y,
                    3 => 0,
                    5 => {
                        // MOV STATUS: all-1s if selected FIFO level < STATUS_N, else 0
                        let status_n = (sm.execctrl & 0x0F) as usize;
                        let sel_rx = ((sm.execctrl >> 4) & 1) != 0;
                        let level = if sel_rx {
                            sm.rx_fifo.len()
                        } else {
                            sm.tx_fifo.len()
                        };
                        if level < status_n {
                            u32::MAX
                        } else {
                            0
                        }
                    }
                    6 => sm.isr,
                    7 => sm.osr,
                    _ => 0,
                };
                let val = match mop {
                    1 => !raw,
                    2 => raw.reverse_bits(),
                    _ => raw,
                };
                let out_base = sm.pinctrl & 0x1F;
                let out_count = (sm.pinctrl >> 20) & 0x3F;
                match dst {
                    0 => Self::write_pin_field(&mut pad_out, out_base, out_count, val),
                    1 => sm.x = val,
                    2 => sm.y = val,
                    4 => {
                        // MOV EXEC: execute 16-bit instruction on next cycle
                        sm.pending_exec = Some((val & 0xFFFF) as u16);
                    }
                    5 => {
                        sm.pc = (val & 0x1F) as u8;
                        jumped = true;
                    }
                    6 => {
                        sm.isr = val;
                        sm.isr_count = 0;
                    }
                    7 => {
                        sm.osr = val;
                        sm.osr_count = 0;
                    }
                    _ => {}
                }
            }
            6 => {
                // IRQ
                let clr = ((instr >> 6) & 1) != 0;
                let wait = ((instr >> 5) & 1) != 0;
                let idx = (instr & 0x1F) as u32;
                let bit = if (idx & 0x10) != 0 {
                    (idx & 0x04) | (((idx & 3) + (sm_idx as u32)) & 3)
                } else {
                    idx & 7
                };
                if clr {
                    irq_flags &= !(1 << bit);
                } else if wait {
                    if sm.irq_wait_pending == Some(bit as u8) {
                        if ((irq_flags >> bit) & 1) == 0 {
                            sm.irq_wait_pending = None;
                        } else {
                            stalled = true;
                        }
                    } else {
                        irq_flags |= 1 << bit;
                        sm.irq_wait_pending = Some(bit as u8);
                        stalled = true;
                    }
                } else {
                    irq_flags |= 1 << bit;
                }
            }
            7 => {
                // SET
                let dst = (instr >> 5) & 7;
                let data = u32::from(instr & 0x1F);
                let set_base = (sm.pinctrl >> 5) & 0x1F;
                let set_count = (sm.pinctrl >> 26) & 0x7;
                match dst {
                    0 => Self::write_pin_field(&mut pad_out, set_base, set_count, data),
                    1 => sm.x = data,
                    2 => sm.y = data,
                    4 => Self::write_pin_field(&mut pad_oe, set_base, set_count, data),
                    _ => {}
                }
            }
            _ => {}
        }

        sm.stalled = stalled;
        if !stalled {
            if from_mem && !jumped {
                let wrap_top = ((sm.execctrl >> 12) & 0x1F) as u8;
                let wrap_bot = ((sm.execctrl >> 7) & 0x1F) as u8;
                if sm.pc == wrap_top {
                    sm.pc = wrap_bot;
                } else {
                    sm.pc = (sm.pc + 1) & 0x1F;
                }
            }
            if sm.pending_exec.is_none() {
                sm.delay = delay_val;
            }
        }

        self.pad_out = pad_out;
        self.pad_oe = pad_oe;
        self.irq_flags = irq_flags;
        self.sync_gpio();
    }

    fn read_reg_word(&mut self, reg: u32) -> u32 {
        match reg {
            0x000 => self.ctrl & 0xF,
            0x004 => self.fstat(),
            0x008 => self.fdebug,
            0x00C => self.flevel(),
            0x020 | 0x024 | 0x028 | 0x02C => {
                let sm = ((reg - 0x020) / 4) as usize;
                let w = if let Some(v) = self.sm[sm].rx_fifo.pop_front() {
                    v
                } else {
                    self.fdebug |= 1 << (8 + sm); // RXUNDER
                    0
                };
                self.rx_latch[sm] = w;
                w
            }
            0x030 => u32::from(self.irq_flags),
            0x038 => self.input_sync_bypass,
            0x03C => self.pad_out,
            0x040 => self.pad_oe,
            0x044 => (32u32 << 16) | (4u32 << 8) | 4u32, // IMEM=32, SM=4, FIFO=4
            r if (0x0C8..0x128).contains(&r) => {
                let sm = ((r - 0x0C8) / 0x18) as usize;
                match (r - 0x0C8) % 0x18 {
                    0x00 => self.sm[sm].clkdiv,
                    0x04 => {
                        (self.sm[sm].execctrl & !(1u32 << 31))
                            | (u32::from(self.sm[sm].stalled) << 31)
                    }
                    0x08 => self.sm[sm].shiftctrl,
                    0x0C => u32::from(self.sm[sm].pc),
                    0x10 => u32::from(self.instr_mem[self.sm[sm].pc as usize]),
                    0x14 => self.sm[sm].pinctrl,
                    _ => 0,
                }
            }
            r if r == self.intr_base => self.intr(),
            r if r == self.intr_base + 0x04 => self.irq0_inte,
            r if r == self.intr_base + 0x08 => self.irq0_intf,
            r if r == self.intr_base + 0x0C => (self.intr() & self.irq0_inte) | self.irq0_intf,
            r if r == self.intr_base + 0x10 => self.irq1_inte,
            r if r == self.intr_base + 0x14 => self.irq1_intf,
            r if r == self.intr_base + 0x18 => (self.intr() & self.irq1_inte) | self.irq1_intf,
            _ => 0,
        }
    }

    fn write_reg_word(&mut self, reg: u32, op: AtomicOp, val: u32) {
        let apply = |cur: u32| -> u32 {
            match op {
                AtomicOp::Write => val,
                AtomicOp::Xor => cur ^ val,
                AtomicOp::Set => cur | val,
                AtomicOp::Clear => cur & !val,
            }
        };
        match reg {
            0x000 => {
                let next = apply(self.ctrl & 0xF);
                self.ctrl = next & 0xF;
                for (i, sm) in self.sm.iter_mut().enumerate() {
                    if (val & (1 << (4 + i))) != 0 && op != AtomicOp::Clear {
                        sm.isr = 0;
                        sm.isr_count = 0;
                        sm.osr_count = 32;
                        sm.delay = 0;
                        sm.stalled = false;
                        sm.irq_wait_pending = None;
                        sm.pending_exec = None;
                    }
                    if (val & (1 << (8 + i))) != 0 && op != AtomicOp::Clear {
                        sm.clk_acc = 0;
                    }
                }
            }
            0x008 => self.fdebug &= !val,
            0x010 | 0x014 | 0x018 | 0x01C => {
                let sm = ((reg - 0x010) / 4) as usize;
                if self.sm[sm].tx_fifo.len() < self.sm[sm].tx_depth() {
                    self.sm[sm].tx_fifo.push_back(val);
                } else {
                    self.fdebug |= 1 << (16 + sm);
                }
            }
            0x030 => self.irq_flags &= !(val as u8),
            0x034 => self.irq_flags |= val as u8,
            0x038 => self.input_sync_bypass = apply(self.input_sync_bypass),
            r if (0x048..0x0C8).contains(&r) => {
                let slot = ((r - 0x048) / 4) as usize;
                self.instr_mem[slot] = (val & 0xFFFF) as u16;
            }
            r if (0x0C8..0x128).contains(&r) => {
                let sm = ((r - 0x0C8) / 0x18) as usize;
                match (r - 0x0C8) % 0x18 {
                    0x00 => self.sm[sm].clkdiv = apply(self.sm[sm].clkdiv) & 0xFFFF_FF00,
                    0x04 => self.sm[sm].execctrl = apply(self.sm[sm].execctrl),
                    0x08 => {
                        let prev = self.sm[sm].shiftctrl;
                        let next = apply(prev);
                        self.sm[sm].shiftctrl = next;
                        if ((prev ^ next) & (0x3 << 30)) != 0 {
                            self.sm[sm].tx_fifo.clear();
                            self.sm[sm].rx_fifo.clear();
                        }
                    }
                    0x10 => self.exec_instr(sm, (val & 0xFFFF) as u16, false),
                    0x14 => self.sm[sm].pinctrl = apply(self.sm[sm].pinctrl),
                    _ => {}
                }
            }
            r if r == self.intr_base + 0x04 => {
                let m = if self.is_rp2350 { 0xFFFF } else { 0x0FFF };
                self.irq0_inte = apply(self.irq0_inte) & m;
            }
            r if r == self.intr_base + 0x08 => {
                let m = if self.is_rp2350 { 0xFFFF } else { 0x0FFF };
                self.irq0_intf = apply(self.irq0_intf) & m;
            }
            r if r == self.intr_base + 0x10 => {
                let m = if self.is_rp2350 { 0xFFFF } else { 0x0FFF };
                self.irq1_inte = apply(self.irq1_inte) & m;
            }
            r if r == self.intr_base + 0x14 => {
                let m = if self.is_rp2350 { 0xFFFF } else { 0x0FFF };
                self.irq1_intf = apply(self.irq1_intf) & m;
            }
            _ => {}
        }
    }
}

impl Peripheral for Rp2040Pio {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let (_, raw_off) = decode_alias(off);
        let reg = raw_off & !3;
        let shift = (raw_off & 3) * 8;
        let word = if shift == 0 || !matches!(reg, 0x020 | 0x024 | 0x028 | 0x02C) {
            self.read_reg_word(reg)
        } else {
            let sm = ((reg - 0x020) / 4) as usize;
            self.rx_latch[sm]
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        // RP2040 Datasheet §2.1.4: narrow 8-bit writes replicate byte across all 4 lanes.
        let off = addr.wrapping_sub(self.base);
        let (op, raw_off) = decode_alias(off);
        let reg = raw_off & !3;
        let rep = u32::from_ne_bytes([val; 4]);
        self.write_reg_word(reg, op, rep);
        Ok(())
    }

    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusError> {
        // RP2040 Datasheet §2.1.4: narrow 16-bit writes replicate halfword across both halves.
        let off = addr.wrapping_sub(self.base);
        let (op, raw_off) = decode_alias(off);
        let reg = raw_off & !3;
        let rep = u32::from(val) | (u32::from(val) << 16);
        self.write_reg_word(reg, op, rep);
        Ok(())
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        let (op, raw_off) = decode_alias(off);
        let reg = raw_off & !3;
        self.write_reg_word(reg, op, val);
        Ok(())
    }

    fn tick(&mut self, cycles: u64) {
        for sm_idx in 0..4 {
            if (self.ctrl & (1 << sm_idx)) == 0 {
                continue;
            }
            let div_int = ((self.sm[sm_idx].clkdiv >> 16) & 0xFFFF) as u64;
            let div_frac = ((self.sm[sm_idx].clkdiv >> 8) & 0xFF) as u64;
            let div_q8 = (if div_int == 0 { 65536 } else { div_int }) * 256 + div_frac;
            self.sm[sm_idx].clk_acc = self.sm[sm_idx]
                .clk_acc
                .saturating_add(cycles.saturating_mul(256));
            let steps = (self.sm[sm_idx].clk_acc / div_q8).min(64);
            self.sm[sm_idx].clk_acc -= steps * div_q8;
            for _ in 0..steps {
                if self.sm[sm_idx].delay > 0 {
                    self.sm[sm_idx].delay -= 1;
                    continue;
                }
                if let Some(exec_op) = self.sm[sm_idx].pending_exec.take() {
                    self.exec_instr(sm_idx, exec_op, false);
                } else {
                    let pc = self.sm[sm_idx].pc as usize;
                    let instr = self.instr_mem[pc];
                    self.exec_instr(sm_idx, instr, true);
                }
                if self.sm[sm_idx].stalled {
                    break;
                }
            }
        }
    }

    fn reset(&mut self) {
        let g = self.gpio.clone();
        *self = if self.is_rp2350 {
            Self::new_rp2350(self.idx, g)
        } else {
            Self::new(self.idx, g)
        };
        self.sync_gpio();
    }

    fn name(&self) -> &'static str {
        self.name
    }
}

impl InterruptSource for Rp2040Pio {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + self.irq0)
    }

    fn lines(&self) -> u32 {
        0b11 // IRQ0 + IRQ1
    }

    fn pending(&self) -> u32 {
        let intr = self.intr();
        let l0 = u32::from(((intr & self.irq0_inte) | self.irq0_intf) != 0);
        let l1 = u32::from(((intr & self.irq1_inte) | self.irq1_intf) != 0);
        l0 | (l1 << 1)
    }
}
