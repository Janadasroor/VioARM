//! RP2040 8-slice hardware `PWM` peripheral (`0x4005_0000`, IRQ 4 `PWM_IRQ_WRAP`).
//!
//! Each slice `0..7` has:
//! - `CH{n}_CSR` (`EN`, `PH_CORRECT`, `A_INV`, `B_INV`)
//! - `CH{n}_DIV` (8.4 fixed-point clock divider, reset `0x10` = 1.0)
//! - `CH{n}_CTR` (16-bit counter)
//! - `CH{n}_CC` (`A` in `[15:0]`, `B` in `[31:16]`)
//! - `CH{n}_TOP` (16-bit wrap value, reset `0xFFFF`)
//!
//! Outputs live PWM logic levels directly into [`Rp2040GpioState`] (`pwm_out`)
//! for `GP(2*s)`/`GP(2*s+16)` (Channel A) and `GP(2*s+1)`/`GP(2*s+17)`
//! (Channel B) so `IO_BANK0` `FUNCSEL = 4` pins drive SPICE nets in real time.

use crate::device::rp2040::gpio::Rp2040GpioState;
use crate::device::rp2040::AtomicRegisterFile;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const NUM_SLICES: usize = 8;
const SLICE_STRIDE: u32 = 0x14;
const OFF_CSR: u32 = 0x00;
const OFF_DIV: u32 = 0x04;
const OFF_CTR: u32 = 0x08;
const OFF_CC: u32 = 0x0C;
const OFF_TOP: u32 = 0x10;

const PWM_EN: u32 = 0xA0;
const PWM_INTR: u32 = 0xA4;
const PWM_INTE: u32 = 0xA8;
const PWM_INTF: u32 = 0xAC;
const PWM_INTS: u32 = 0xB0;

const CSR_EN: u32 = 1 << 0;
const CSR_PH_CORRECT: u32 = 1 << 1;
const CSR_A_INV: u32 = 1 << 2;
const CSR_B_INV: u32 = 1 << 3;

/// RP2040 8-slice PWM controller (`0x4005_0000`).
#[derive(Debug)]
pub struct Rp2040Pwm {
    inner: AtomicRegisterFile<PwmBehavior>,
}

#[derive(Debug)]
struct PwmBehavior {
    gpio: Arc<Mutex<Rp2040GpioState>>,
    /// Fractional cycle accumulators (in 1/16th cycles, matching 8.4 `DIV`).
    frac16: [u64; NUM_SLICES],
    /// Direction flag for `PH_CORRECT` mode (`false` = counting up, `true` = counting down).
    counting_down: [bool; NUM_SLICES],
    intr: u32,
}

impl PwmBehavior {
    fn new(gpio: Arc<Mutex<Rp2040GpioState>>) -> Self {
        Self {
            gpio,
            frac16: [0; NUM_SLICES],
            counting_down: [false; NUM_SLICES],
            intr: 0,
        }
    }

    fn update_slice_pins(&self, view: &Registers<&mut [u32]>, s: usize) {
        let base = (s as u32) * SLICE_STRIDE;
        let csr = view.get(base + OFF_CSR);
        let ctr = view.get(base + OFF_CTR) & 0xFFFF;
        let cc = view.get(base + OFF_CC);
        let cc_a = cc & 0xFFFF;
        let cc_b = (cc >> 16) & 0xFFFF;
        let a_inv = (csr & CSR_A_INV) != 0;
        let b_inv = (csr & CSR_B_INV) != 0;
        let out_a = (ctr < cc_a) ^ a_inv;
        let out_b = (ctr < cc_b) ^ b_inv;

        let mut g = self.gpio.lock().unwrap();
        let pin_a0 = 2 * s;
        let pin_b0 = 2 * s + 1;
        g.set_pwm_pin(pin_a0, out_a);
        g.set_pwm_pin(pin_b0, out_b);
        if pin_a0 + 16 < 30 {
            g.set_pwm_pin(pin_a0 + 16, out_a);
        }
        if pin_b0 + 16 < 30 {
            g.set_pwm_pin(pin_b0 + 16, out_b);
        }
    }
}

impl Behavior for PwmBehavior {
    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let next = view.merged(offset, val, shift);
        match offset {
            PWM_EN => {
                // Mirror global EN bits into each slice's CH{s}_CSR.EN.
                for s in 0..NUM_SLICES {
                    let csr_off = (s as u32) * SLICE_STRIDE + OFF_CSR;
                    let mut csr = view.get(csr_off);
                    if (next & (1u32 << s)) != 0 {
                        csr |= CSR_EN;
                    } else {
                        csr &= !CSR_EN;
                    }
                    view.set(csr_off, csr);
                }
                next & 0xFF
            }
            PWM_INTR => {
                let clear = u32::from(val) << shift;
                self.intr &= !clear;
                self.intr & 0xFF
            }
            off if off < (NUM_SLICES as u32) * SLICE_STRIDE => {
                let s = (off / SLICE_STRIDE) as usize;
                let reg = off % SLICE_STRIDE;
                view.set(off, next);
                if reg == OFF_CSR {
                    let mut en = view.get(PWM_EN);
                    if (next & CSR_EN) != 0 {
                        en |= 1u32 << s;
                    } else {
                        en &= !(1u32 << s);
                    }
                    view.set(PWM_EN, en);
                }
                if matches!(reg, OFF_CSR | OFF_CTR | OFF_CC | OFF_TOP) {
                    self.update_slice_pins(view, s);
                }
                next
            }
            _ => next,
        }
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            PWM_EN => {
                let mut en = 0u32;
                for s in 0..NUM_SLICES {
                    if (view.get((s as u32) * SLICE_STRIDE + OFF_CSR) & CSR_EN) != 0 {
                        en |= 1u32 << s;
                    }
                }
                en
            }
            PWM_INTR => self.intr & 0xFF,
            PWM_INTS => ((self.intr & view.get(PWM_INTE)) | view.get(PWM_INTF)) & 0xFF,
            _ => value,
        }
    }

    fn tick(&mut self, view: &mut Registers<&mut [u32]>, delta: u64) {
        if delta == 0 {
            return;
        }
        for s in 0..NUM_SLICES {
            let base = (s as u32) * SLICE_STRIDE;
            let csr = view.get(base + OFF_CSR);
            if (csr & CSR_EN) == 0 {
                continue;
            }
            // DIV is 8.4 fixed-point: 0x010 = 1.0; INT=0 means 256 per RP2040 datasheet §4.5.2.1.
            let div_raw = view.get(base + OFF_DIV) & 0xFFF;
            let div16 = if (div_raw >> 4) == 0 {
                (256u64 << 4) | u64::from(div_raw & 0xF)
            } else {
                u64::from(div_raw)
            };
            let total = self.frac16[s].saturating_add(delta.saturating_mul(16));
            let steps = total / div16;
            self.frac16[s] = total % div16;
            if steps == 0 {
                continue;
            }
            let top = u64::from(view.get(base + OFF_TOP) & 0xFFFF);
            let old_ctr = u64::from(view.get(base + OFF_CTR) & 0xFFFF);
            let new_ctr = if (csr & CSR_PH_CORRECT) != 0 && top > 0 {
                let full_period = 2 * top;
                let phase = if self.counting_down[s] {
                    full_period.saturating_sub(old_ctr.min(top))
                } else {
                    old_ctr.min(top)
                };
                let next_phase = phase.saturating_add(steps);
                if next_phase >= full_period {
                    self.intr |= 1u32 << s;
                }
                let rem = next_phase % full_period;
                if rem <= top {
                    self.counting_down[s] = false;
                    rem as u32
                } else {
                    self.counting_down[s] = true;
                    (full_period - rem) as u32
                }
            } else {
                self.counting_down[s] = false;
                let period = top + 1;
                let sum = old_ctr.saturating_add(steps);
                if sum >= period {
                    self.intr |= 1u32 << s;
                }
                (sum % period) as u32
            };
            view.set(base + OFF_CTR, new_ctr);
            self.update_slice_pins(view, s);
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        u32::from((((self.intr & view.get(PWM_INTE)) | view.get(PWM_INTF)) & 0xFF) != 0)
    }

    fn reset(&mut self) {
        self.frac16 = [0; NUM_SLICES];
        self.counting_down = [false; NUM_SLICES];
        self.intr = 0;
        if let Ok(mut g) = self.gpio.lock() {
            g.pwm_out = 0;
        }
    }
}

impl Rp2040Pwm {
    /// Mount `PWM` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(gpio: Arc<Mutex<Rp2040GpioState>>) -> Self {
        let def = D::peripheral("PWM").expect("RP2040 PWM missing in SVD");
        Self {
            inner: AtomicRegisterFile::new(def, PwmBehavior::new(gpio)).with_w1c_offsets(&[PWM_INTR]),
        }
    }
}

impl Peripheral for Rp2040Pwm {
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
        "pwm"
    }
}

impl InterruptSource for Rp2040Pwm {
    fn exception_number(&self) -> Option<u8> {
        self.inner.exception_number()
    }
    fn pending(&self) -> u32 {
        self.inner.pending()
    }
    fn acknowledge(&mut self, lines: u32) {
        self.inner.acknowledge(lines);
    }
}
