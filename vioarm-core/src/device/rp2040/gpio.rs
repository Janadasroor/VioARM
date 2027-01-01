//! RP2040 `SIO`, `IO_BANK0`, and `PADS_BANK0` GPIO subsystem.
//!
//! RP2040 exposes 30 user GPIO pins (`GP0..GP29`):
//! - `SIO` (`0xD000_0000`): single-cycle `GPIO_IN`, `GPIO_OUT` (`_SET`/`_CLR`/`_XOR`),
//!   `GPIO_OE` (`_SET`/`_CLR`/`_XOR`), `CPUID`, hardware signed/unsigned divider,
//!   and 32 hardware spinlocks. Exposed to co-simulation as port `A` (`"gpioa"`,
//!   pins `0..15` = `GP0..GP15`).
//! - `IO_BANK0` (`0x4001_4000`, IRQ 13 `IO_IRQ_BANK0`): per-pin `FUNCSEL`
//!   (`5` = SIO, `4` = PWM, `2` = UART, `31` = NULL), `GPIO{n}_STATUS`, and
//!   edge/level interrupt latches (`INTR0..3`, `PROC0_INTE0..3`, `PROC0_INTF0..3`,
//!   `PROC0_INTS0..3`). Exposed to co-simulation as port `B` (`"gpiob"`,
//!   pins `0..13` = `GP16..GP29`, so Pico onboard LED `GP25` is `PB9`).
//! - `PADS_BANK0` (`0x4001_C000`): per-pin `IE`, `OD`, `PUE`, `PDE` pad control.

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::svd::{Behavior, Device, PeripheralDef, RegisterFile, Registers};
use crate::device::{GpioPinMode, InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// Number of user GPIO pins on RP2040 (`GP0..GP29`).
pub const NUM_GPIOS: usize = 30;
const GPIO_MASK: u32 = (1u32 << NUM_GPIOS) - 1;

/// `IO_BANK0` `FUNCSEL` value for UART.
pub const FUNCSEL_UART: u8 = 2;
/// `IO_BANK0` `FUNCSEL` value for PWM.
pub const FUNCSEL_PWM: u8 = 4;
/// `IO_BANK0` `FUNCSEL` value for SIO (software GPIO).
pub const FUNCSEL_SIO: u8 = 5;
/// `IO_BANK0` `FUNCSEL` value for NULL (unconnected / reset).
pub const FUNCSEL_NULL: u8 = 31;

/// `PADS_BANK0` bit definitions.
const PAD_PDE: u32 = 1 << 2;
const PAD_PUE: u32 = 1 << 3;
const PAD_IE: u32 = 1 << 6;
const PAD_OD: u32 = 1 << 7;
const PAD_RESET: u32 = 0x0000_0056;

/// Shared state across `SIO`, `IO_BANK0`, `PADS_BANK0`, and `PWM`.
#[derive(Debug)]
pub struct Rp2040GpioState {
    /// SIO output latch (`GP0..GP29`).
    pub gpio_out: u32,
    /// SIO output enable (`GP0..GP29`).
    pub gpio_oe: u32,
    /// Externally driven host/SPICE input levels (`GP0..GP29`).
    pub host_in: u32,
    /// Live hardware PWM output levels (`GP0..GP29`), driven when `FUNCSEL == 4`.
    pub pwm_out: u32,
    /// Live PIO0 output levels (`GP0..GP29`), driven when `FUNCSEL == 6`.
    pub pio0_out: u32,
    /// Live PIO0 output enables (`GP0..GP29`), driven when `FUNCSEL == 6`.
    pub pio0_oe: u32,
    /// Live PIO1 output levels (`GP0..GP29`), driven when `FUNCSEL == 7`.
    pub pio1_out: u32,
    /// Live PIO1 output enables (`GP0..GP29`), driven when `FUNCSEL == 7`.
    pub pio1_oe: u32,
    /// Live PIO2 output levels (`GP0..GP29`, RP2350), driven when `FUNCSEL == 8`.
    pub pio2_out: u32,
    /// Live PIO2 output enables (`GP0..GP29`, RP2350), driven when `FUNCSEL == 8`.
    pub pio2_oe: u32,
    /// Per-pin `IO_BANK0.GPIO{n}_CTRL[4:0]` (`FUNCSEL`), reset to `31` (NULL).
    pub funcsel: [u8; NUM_GPIOS],
    /// Per-pin `OUTOVER` (`GPIO{n}_CTRL[9:8]`): 0=norm, 1=inv, 2=low, 3=high.
    pub outover: [u8; NUM_GPIOS],
    /// Per-pin `OEOVER` (`GPIO{n}_CTRL[13:12]`): 0=norm, 1=inv, 2=disable, 3=enable.
    pub oeover: [u8; NUM_GPIOS],
    /// Per-pin `INOVER` (`GPIO{n}_CTRL[17:16]`): 0=norm, 1=inv, 2=low, 3=high.
    pub inover: [u8; NUM_GPIOS],
    /// Per-pin `PADS_BANK0.GPIO{n}` control word (`0x56` on RP2040, `0x116` on RP2350).
    pub pad_ctrl: [u32; NUM_GPIOS],
    /// Power-on reset value for `pad_ctrl` (`0x56` on RP2040, `0x116` on RP2350).
    pub pad_reset: u32,
    /// Raw interrupt latches (`INTR0..3`), 4 bits per GPIO:
    /// `[0]=LEVEL_LOW, [1]=LEVEL_HIGH, [2]=EDGE_LOW, [3]=EDGE_HIGH`.
    pub intr: [u32; 4],
    /// `PROC0_INTE0..3` enable masks.
    pub inte: [u32; 4],
    /// `PROC0_INTF0..3` force masks.
    pub intf: [u32; 4],
    /// Previous effective input word for edge detection.
    prev_in: u32,
}

impl Default for Rp2040GpioState {
    fn default() -> Self {
        Self::new()
    }
}

impl Rp2040GpioState {
    /// Create a freshly reset RP2040 GPIO state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            gpio_out: 0,
            gpio_oe: 0,
            host_in: 0,
            pwm_out: 0,
            pio0_out: 0,
            pio0_oe: 0,
            pio1_out: 0,
            pio1_oe: 0,
            pio2_out: 0,
            pio2_oe: 0,
            funcsel: [FUNCSEL_NULL; NUM_GPIOS],
            outover: [0; NUM_GPIOS],
            oeover: [0; NUM_GPIOS],
            inover: [0; NUM_GPIOS],
            pad_ctrl: [PAD_RESET; NUM_GPIOS],
            pad_reset: PAD_RESET,
            intr: [0; 4],
            inte: [0; 4],
            intf: [0; 4],
            prev_in: 0,
        }
    }

    /// Create a shared handle.
    #[must_use]
    pub fn shared() -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self::new()))
    }

    /// Reset all GPIO state back to power-on defaults.
    pub fn reset(&mut self) {
        let pad_reset = self.pad_reset;
        *self = Self::new();
        self.pad_reset = pad_reset;
        self.pad_ctrl = [pad_reset; NUM_GPIOS];
    }

    fn apply_override(val: bool, over: u8) -> bool {
        match over & 3 {
            1 => !val,
            2 => false,
            3 => true,
            _ => val,
        }
    }

    /// Effective output-enable (`OETOPAD`) after `OEOVER` and pad `OD`.
    fn effective_oe(&self, pin: usize) -> bool {
        let pad = self.pad_ctrl[pin];
        if (pad & PAD_OD) != 0 {
            return false;
        }
        let bit = 1u32 << pin;
        let oe_from_peri = match self.funcsel[pin] {
            FUNCSEL_PWM | FUNCSEL_UART => true,
            FUNCSEL_SIO => (self.gpio_oe & bit) != 0,
            6 => (self.pio0_oe & bit) != 0,
            7 => (self.pio1_oe & bit) != 0,
            8 => (self.pio2_oe & bit) != 0,
            _ => false,
        };
        Self::apply_override(oe_from_peri, self.oeover[pin])
    }

    /// Effective output level (`OUTTOPAD`) after `OUTOVER`.
    fn effective_out(&self, pin: usize) -> bool {
        let bit = 1u32 << pin;
        let out_from_peri = match self.funcsel[pin] {
            FUNCSEL_PWM => (self.pwm_out & bit) != 0,
            FUNCSEL_SIO => (self.gpio_out & bit) != 0,
            6 => (self.pio0_out & bit) != 0,
            7 => (self.pio1_out & bit) != 0,
            8 => (self.pio2_out & bit) != 0,
            _ => false,
        };
        Self::apply_override(out_from_peri, self.outover[pin])
    }

    /// Effective mode of `GP{pin}` (`0..30`).
    #[must_use]
    pub fn pin_mode(&self, pin: usize) -> Option<GpioPinMode> {
        if pin >= NUM_GPIOS {
            return None;
        }
        let pad = self.pad_ctrl[pin];
        let ie = (pad & PAD_IE) != 0;
        let func = self.funcsel[pin];
        if self.effective_oe(pin) {
            return Some(match func {
                FUNCSEL_PWM | FUNCSEL_UART => GpioPinMode::AlternatePushPull,
                _ => GpioPinMode::OutputPushPull,
            });
        }
        if func == FUNCSEL_NULL && !ie {
            return Some(GpioPinMode::Analog);
        }
        Some(if (pad & PAD_PUE) != 0 {
            GpioPinMode::InputPullUp
        } else if (pad & PAD_PDE) != 0 {
            GpioPinMode::InputPullDown
        } else {
            GpioPinMode::InputFloating
        })
    }

    /// Effective logic level of `GP{pin}` (`0..30`) as seen on the pad.
    #[must_use]
    pub fn pin_level(&self, pin: usize) -> Option<bool> {
        if pin >= NUM_GPIOS {
            return None;
        }
        let bit = 1u32 << pin;
        let pad = self.pad_ctrl[pin];
        let pad_val = if self.effective_oe(pin) {
            self.effective_out(pin)
        } else if (pad & PAD_IE) != 0 {
            (self.host_in & bit) != 0
        } else {
            false
        };
        Some(pad_val)
    }

    /// Effective input seen by peripherals (`INTOPERI`) after `INOVER`.
    #[must_use]
    pub fn pin_in_to_peri(&self, pin: usize) -> bool {
        let pad_val = self.pin_level(pin).unwrap_or(false);
        Self::apply_override(pad_val, self.inover[pin])
    }

    /// Full 30-bit `SIO.GPIO_IN` word (reflecting `INOVER`).
    #[must_use]
    pub fn gpio_in_word(&self) -> u32 {
        let mut word = 0u32;
        for pin in 0..NUM_GPIOS {
            if self.pin_in_to_peri(pin) {
                word |= 1u32 << pin;
            }
        }
        word
    }

    /// Update externally driven host inputs for a 16-bit slice (`offset = 0`
    /// for `GP0..15`, `offset = 16` for `GP16..29`) and latch edge interrupts.
    pub fn set_host_slice(&mut self, offset: usize, mask: u32) {
        let width = (NUM_GPIOS - offset).min(16);
        let slice_mask = ((1u32 << width) - 1) << offset;
        let shifted = (mask << offset) & slice_mask;
        self.host_in = (self.host_in & !slice_mask) | shifted;
        self.update_edges();
    }

    /// Update PWM output bit for a single GPIO pin.
    pub fn set_pwm_pin(&mut self, pin: usize, high: bool) {
        if pin < NUM_GPIOS {
            let bit = 1u32 << pin;
            if high {
                self.pwm_out |= bit;
            } else {
                self.pwm_out &= !bit;
            }
        }
    }

    /// Evaluate rising/falling edges and update `INTR0..3` edge bits.
    pub fn update_edges(&mut self) {
        let cur = self.gpio_in_word();
        let rising = cur & !self.prev_in;
        let falling = !cur & self.prev_in;
        self.prev_in = cur;
        for pin in 0..NUM_GPIOS {
            let bit = 1u32 << pin;
            let reg = pin / 8;
            let shift = (pin % 8) * 4;
            if (falling & bit) != 0 {
                self.intr[reg] |= 1u32 << (shift + 2); // EDGE_LOW
            }
            if (rising & bit) != 0 {
                self.intr[reg] |= 1u32 << (shift + 3); // EDGE_HIGH
            }
        }
    }

    /// Compute effective `INTR[reg]` combining live level bits + latched edge bits.
    #[must_use]
    pub fn intr_word(&self, reg: usize) -> u32 {
        let cur = self.gpio_in_word();
        let mut word = self.intr[reg];
        let base_pin = reg * 8;
        for i in 0..8 {
            let pin = base_pin + i;
            if pin >= NUM_GPIOS {
                break;
            }
            let shift = i * 4;
            let high = (cur & (1u32 << pin)) != 0;
            if high {
                word |= 1u32 << (shift + 1); // LEVEL_HIGH
            } else {
                word |= 1u32 << shift; // LEVEL_LOW
            }
        }
        word
    }

    /// Effective `PROC0_INTS[reg]` = `(INTR & INTE) | INTF`.
    #[must_use]
    pub fn proc0_ints(&self, reg: usize) -> u32 {
        (self.intr_word(reg) & self.inte[reg]) | self.intf[reg]
    }

    /// Whether `IO_IRQ_BANK0` (IRQ 13) is asserted.
    #[must_use]
    pub fn irq_pending(&self) -> bool {
        (0..4).any(|r| self.proc0_ints(r) != 0)
    }
}

// ============================================================================
// SIO (0xD000_0000) — GPIO_IN/OUT/OE + Divider + Spinlocks + Co-sim Port A
// ============================================================================

const SIO_CPUID: u32 = 0x000;
const SIO_GPIO_IN: u32 = 0x004;
const SIO_GPIO_OUT: u32 = 0x010;
const SIO_GPIO_OUT_SET: u32 = 0x014;
const SIO_GPIO_OUT_CLR: u32 = 0x018;
const SIO_GPIO_OUT_XOR: u32 = 0x01C;
const SIO_GPIO_OE: u32 = 0x020;
const SIO_GPIO_OE_SET: u32 = 0x024;
const SIO_GPIO_OE_CLR: u32 = 0x028;
const SIO_GPIO_OE_XOR: u32 = 0x02C;
const SIO_FIFO_ST: u32 = 0x050;
const SIO_SPINLOCK_ST: u32 = 0x05C;
const SIO_DIV_UDIVIDEND: u32 = 0x060;
const SIO_DIV_UDIVISOR: u32 = 0x064;
const SIO_DIV_SDIVIDEND: u32 = 0x068;
const SIO_DIV_SDIVISOR: u32 = 0x06C;
const SIO_DIV_QUOTIENT: u32 = 0x070;
const SIO_DIV_REMAINDER: u32 = 0x074;
const SIO_DIV_CSR: u32 = 0x078;

const SIO_INTERP0_BASE: u32 = 0x080;
const SIO_INTERP1_END: u32 = 0x100;

/// RP2040 SIO hardware interpolator (`INTERP0` with BLEND, `INTERP1` with CLAMP).
#[derive(Clone, Copy, Debug, Default)]
struct Interp {
    accum: [u32; 2],
    base: [u32; 3],
    ctrl: [u32; 2],
}

impl Interp {
    fn shift_mask(val: u32, ctrl: u32) -> (u32, bool) {
        let shift = ctrl & 0x1F;
        let mask_lsb = (ctrl >> 5) & 0x1F;
        let mask_msb = (ctrl >> 10) & 0x1F;
        let signed = (ctrl & (1 << 15)) != 0;
        let shifted = val >> shift;
        let mask = if mask_msb < mask_lsb {
            0
        } else {
            let width = mask_msb - mask_lsb + 1;
            if width >= 32 {
                u32::MAX
            } else {
                ((1u32 << width) - 1) << mask_lsb
            }
        };
        let mut masked = shifted & mask;
        let overf = (shifted & !mask) != 0;
        if signed && mask_msb < 31 && (masked & (1u32 << mask_msb)) != 0 {
            masked |= !((1u32 << (mask_msb + 1)) - 1);
        }
        (masked, overf)
    }

    /// Compute `(res0, res1, full, overf0, overf1)` for `is_interp1`.
    fn eval(&self, is_interp1: bool) -> (u32, u32, u32, bool, bool) {
        let c0 = self.ctrl[0];
        let c1 = self.ctrl[1];
        let in0 = if (c0 & (1 << 16)) != 0 {
            self.accum[1]
        } else {
            self.accum[0]
        };
        let in1 = if (c1 & (1 << 16)) != 0 {
            self.accum[0]
        } else {
            self.accum[1]
        };
        let (sm0, ov0) = Self::shift_mask(in0, c0);
        let (sm1, ov1) = Self::shift_mask(in1, c1);

        let blend = !is_interp1 && (c0 & (1 << 21)) != 0;
        let lane0_in = if (c0 & (1 << 18)) != 0 { in0 } else { sm0 };
        let lane1_in = if (c1 & (1 << 18)) != 0 { in1 } else { sm1 };

        let r0 = if blend {
            // RP2040 Datasheet §2.3.1.6: in BLEND mode lane 0 outputs sm0/in0 directly (no BASE0 add).
            lane0_in
        } else if is_interp1 && (c0 & (1 << 22)) != 0 {
            // INTERP1 CLAMP mode on lane 0: clamp lane0_in to [base0, base1]
            if (c0 & (1 << 15)) != 0 {
                (lane0_in as i32).clamp(self.base[0] as i32, self.base[1] as i32) as u32
            } else {
                lane0_in.clamp(self.base[0], self.base[1])
            }
        } else {
            lane0_in.wrapping_add(self.base[0])
        };

        let r1 = if blend {
            // RP2040 Datasheet §2.3.1.6: alpha comes from lane 1 (sm1 & 0xFF).
            let alpha = sm1 & 0xFF;
            if (c1 & (1 << 15)) != 0 {
                let b0 = self.base[0] as i32;
                let b1 = self.base[1] as i32;
                let diff = i64::from(b1) - i64::from(b0);
                (i64::from(b0) + ((i64::from(alpha) * diff) >> 8)) as u32
            } else {
                let b0 = u64::from(self.base[0]);
                let b1 = u64::from(self.base[1]);
                let diff = b1.wrapping_sub(b0) as i64;
                (b0 as i64 + ((i64::from(alpha) * diff) >> 8)) as u32
            }
        } else {
            lane1_in.wrapping_add(self.base[1])
        };

        let full = if blend {
            // In BLEND mode, FULL = BASE2 + sm0 (lane 1 drives blend alpha instead).
            sm0.wrapping_add(self.base[2])
        } else {
            sm0.wrapping_add(sm1).wrapping_add(self.base[2])
        };
        (r0, r1, full, ov0, ov1)
    }

    fn pop(&mut self, is_interp1: bool) -> (u32, u32, u32) {
        let (r0, r1, full, _, _) = self.eval(is_interp1);
        let c0 = self.ctrl[0];
        let c1 = self.ctrl[1];
        let next0 = if (c0 & (1 << 17)) != 0 { r1 } else { r0 };
        let next1 = if (c1 & (1 << 17)) != 0 { r0 } else { r1 };
        self.accum[0] = next0;
        self.accum[1] = next1;
        (r0, r1, full)
    }
}

const SIO_SPINLOCK_BASE: u32 = 0x100;
const SIO_SPINLOCK_END: u32 = 0x180;

/// RP2040 Single-Cycle I/O (`SIO`) peripheral (`0xD000_0000`).
///
/// Note: `SIO` does **not** have `+0x1000/+0x2000/+0x3000` atomic aliases; it
/// provides dedicated `GPIO_OUT_SET/CLR/XOR` and `GPIO_OE_SET/CLR/XOR`
/// registers directly inside its `0x180`-byte window.
#[derive(Debug)]
pub struct Sio {
    ranges: [Region; 1],
    inner: RegisterFile<SioBehavior>,
    state: Arc<Mutex<Rp2040GpioState>>,
    latched_spinlock: u32,
    latched_interp_pop: u32,
}

#[derive(Debug)]
struct SioBehavior {
    state: Arc<Mutex<Rp2040GpioState>>,
    is_rp2350: bool,
    spinlocks: u32,
    div_signed: bool,
    div_dividend: u32,
    div_divisor: u32,
    div_quotient: u32,
    div_remainder: u32,
    div_dirty: bool,
    last_spinlock_read: u32,
    interp: [Interp; 2],
    last_interp_pop: u32,
}

impl SioBehavior {
    fn compute_div(&mut self) {
        if self.div_signed {
            let a = self.div_dividend as i32;
            let b = self.div_divisor as i32;
            if b == 0 {
                self.div_quotient = if a >= 0 { u32::MAX } else { 1 };
                self.div_remainder = self.div_dividend;
            } else if a == i32::MIN && b == -1 {
                self.div_quotient = i32::MIN as u32;
                self.div_remainder = 0;
            } else {
                self.div_quotient = (a / b) as u32;
                self.div_remainder = (a % b) as u32;
            }
        } else if let (Some(q), Some(r)) = (
            self.div_dividend.checked_div(self.div_divisor),
            self.div_dividend.checked_rem(self.div_divisor),
        ) {
            self.div_quotient = q;
            self.div_remainder = r;
        } else {
            self.div_quotient = u32::MAX;
            self.div_remainder = self.div_dividend;
        }
        self.div_dirty = true;
    }
}

impl Behavior for SioBehavior {
    fn needs_tick() -> bool {
        false
    }

    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let lane = u32::from(val) << shift;
        let lane_mask = 0xFFu32 << shift;
        // Map RP2350 SIO GPIO offsets (interleaved GPIO_HI_*) onto canonical RP2040 slots.
        let eff_off = if self.is_rp2350 {
            match offset {
                0x018 => SIO_GPIO_OUT_SET,
                0x020 => SIO_GPIO_OUT_CLR,
                0x028 => SIO_GPIO_OUT_XOR,
                0x030 => SIO_GPIO_OE,
                0x038 => SIO_GPIO_OE_SET,
                0x040 => SIO_GPIO_OE_CLR,
                0x048 => SIO_GPIO_OE_XOR,
                0x014 | 0x01C | 0x024 | 0x02C | 0x034 | 0x03C | 0x044 | 0x04C => 0xFFFF_FFFF, // GPIO_HI_* ignored for GP0..29
                0x060..=0x078 => 0xFFFF_FFFF, // DIV_* removed on RP2350
                _ => offset,
            }
        } else {
            offset
        };
        match eff_off {
            SIO_GPIO_OUT => {
                let mut st = self.state.lock().unwrap();
                st.gpio_out = ((st.gpio_out & !lane_mask) | lane) & GPIO_MASK;
                st.update_edges();
                st.gpio_out
            }
            SIO_GPIO_OUT_SET => {
                let mut st = self.state.lock().unwrap();
                st.gpio_out = (st.gpio_out | lane) & GPIO_MASK;
                st.update_edges();
                view.set(SIO_GPIO_OUT, st.gpio_out);
                0
            }
            SIO_GPIO_OUT_CLR => {
                let mut st = self.state.lock().unwrap();
                st.gpio_out = (st.gpio_out & !lane) & GPIO_MASK;
                st.update_edges();
                view.set(SIO_GPIO_OUT, st.gpio_out);
                0
            }
            SIO_GPIO_OUT_XOR => {
                let mut st = self.state.lock().unwrap();
                st.gpio_out = (st.gpio_out ^ lane) & GPIO_MASK;
                st.update_edges();
                view.set(SIO_GPIO_OUT, st.gpio_out);
                0
            }
            SIO_GPIO_OE => {
                let mut st = self.state.lock().unwrap();
                st.gpio_oe = ((st.gpio_oe & !lane_mask) | lane) & GPIO_MASK;
                st.update_edges();
                st.gpio_oe
            }
            SIO_GPIO_OE_SET => {
                let mut st = self.state.lock().unwrap();
                st.gpio_oe = (st.gpio_oe | lane) & GPIO_MASK;
                st.update_edges();
                view.set(SIO_GPIO_OE, st.gpio_oe);
                0
            }
            SIO_GPIO_OE_CLR => {
                let mut st = self.state.lock().unwrap();
                st.gpio_oe = (st.gpio_oe & !lane) & GPIO_MASK;
                st.update_edges();
                view.set(SIO_GPIO_OE, st.gpio_oe);
                0
            }
            SIO_GPIO_OE_XOR => {
                let mut st = self.state.lock().unwrap();
                st.gpio_oe = (st.gpio_oe ^ lane) & GPIO_MASK;
                st.update_edges();
                view.set(SIO_GPIO_OE, st.gpio_oe);
                0
            }
            SIO_DIV_UDIVIDEND => {
                let next = view.merged(offset, val, shift);
                self.div_signed = false;
                self.div_dividend = next;
                if shift == 24 {
                    self.compute_div();
                }
                next
            }
            SIO_DIV_UDIVISOR => {
                let next = view.merged(offset, val, shift);
                self.div_signed = false;
                self.div_divisor = next;
                if shift == 24 {
                    self.compute_div();
                }
                next
            }
            SIO_DIV_SDIVIDEND => {
                let next = view.merged(offset, val, shift);
                self.div_signed = true;
                self.div_dividend = next;
                if shift == 24 {
                    self.compute_div();
                }
                next
            }
            SIO_DIV_SDIVISOR => {
                let next = view.merged(offset, val, shift);
                self.div_signed = true;
                self.div_divisor = next;
                if shift == 24 {
                    self.compute_div();
                }
                next
            }
            SIO_DIV_QUOTIENT => {
                let next = view.merged(offset, val, shift);
                self.div_quotient = next;
                next
            }
            SIO_DIV_REMAINDER => {
                let next = view.merged(offset, val, shift);
                self.div_remainder = next;
                next
            }
            off if (SIO_INTERP0_BASE..SIO_INTERP1_END).contains(&off) && (off & 3) == 0 => {
                let idx = ((off - SIO_INTERP0_BASE) / 0x40) as usize;
                let reg = (off - SIO_INTERP0_BASE) % 0x40;
                let next = view.merged(offset, val, shift);
                match reg {
                    0x00 => self.interp[idx].accum[0] = next,
                    0x04 => self.interp[idx].accum[1] = next,
                    0x08 => self.interp[idx].base[0] = next,
                    0x0C => self.interp[idx].base[1] = next,
                    0x10 => self.interp[idx].base[2] = next,
                    0x2C => self.interp[idx].ctrl[0] = next & !(0x7 << 23),
                    0x30 => self.interp[idx].ctrl[1] = next,
                    0x34 if shift == 24 => {
                        // RP2040 §2.3.1.6.1: 24-bit value is sign-extended to 32 bits before adding.
                        #[allow(clippy::cast_possible_wrap, clippy::cast_sign_loss)]
                        let delta = (((next & 0x00FF_FFFF) as i32) << 8 >> 8) as u32;
                        self.interp[idx].accum[0] = self.interp[idx].accum[0].wrapping_add(delta);
                    }
                    0x38 if shift == 24 => {
                        #[allow(clippy::cast_possible_wrap, clippy::cast_sign_loss)]
                        let delta = (((next & 0x00FF_FFFF) as i32) << 8 >> 8) as u32;
                        self.interp[idx].accum[1] = self.interp[idx].accum[1].wrapping_add(delta);
                    }
                    0x3C if shift == 24 => {
                        let lo = next & 0xFFFF;
                        let hi = (next >> 16) & 0xFFFF;
                        self.interp[idx].base[0] = if (self.interp[idx].ctrl[0] & (1 << 15)) != 0 {
                            (lo as i16) as i32 as u32
                        } else {
                            lo
                        };
                        self.interp[idx].base[1] = if (self.interp[idx].ctrl[1] & (1 << 15)) != 0 {
                            (hi as i16) as i32 as u32
                        } else {
                            hi
                        };
                    }
                    _ => {}
                }
                next
            }
            off if (SIO_SPINLOCK_BASE..SIO_SPINLOCK_END).contains(&off) && (off & 3) == 0 => {
                let idx = (off - SIO_SPINLOCK_BASE) / 4;
                self.spinlocks &= !(1u32 << idx);
                0
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            SIO_CPUID => 0,
            SIO_GPIO_IN => self.state.lock().unwrap().gpio_in_word(),
            SIO_GPIO_OUT => self.state.lock().unwrap().gpio_out,
            off if off == (if self.is_rp2350 { 0x030 } else { SIO_GPIO_OE }) => {
                self.state.lock().unwrap().gpio_oe
            }
            SIO_FIFO_ST => 0x0000_0002, // RDY=1 (TX FIFO ready), VLD=0
            SIO_SPINLOCK_ST => self.spinlocks,
            SIO_DIV_QUOTIENT if !self.is_rp2350 => {
                self.div_dirty = false;
                self.div_quotient
            }
            SIO_DIV_REMAINDER if !self.is_rp2350 => self.div_remainder,
            SIO_DIV_CSR if !self.is_rp2350 => 1u32 | (u32::from(self.div_dirty) << 1), // READY=1
            off if (SIO_INTERP0_BASE..SIO_INTERP1_END).contains(&off) && (off & 3) == 0 => {
                let idx = ((off - SIO_INTERP0_BASE) / 0x40) as usize;
                let reg = (off - SIO_INTERP0_BASE) % 0x40;
                let is_i1 = idx == 1;
                match reg {
                    0x00 => self.interp[idx].accum[0],
                    0x04 => self.interp[idx].accum[1],
                    0x08 => self.interp[idx].base[0],
                    0x0C => self.interp[idx].base[1],
                    0x10 => self.interp[idx].base[2],
                    0x14 => {
                        let (r0, _, _) = self.interp[idx].pop(is_i1);
                        self.last_interp_pop = r0;
                        r0
                    }
                    0x18 => {
                        let (_, r1, _) = self.interp[idx].pop(is_i1);
                        self.last_interp_pop = r1;
                        r1
                    }
                    0x1C => {
                        let (_, _, full) = self.interp[idx].pop(is_i1);
                        self.last_interp_pop = full;
                        full
                    }
                    0x20 => self.interp[idx].eval(is_i1).0,
                    0x24 => self.interp[idx].eval(is_i1).1,
                    0x28 => self.interp[idx].eval(is_i1).2,
                    0x2C => {
                        let (_, _, _, ov0, ov1) = self.interp[idx].eval(is_i1);
                        let ov = (u32::from(ov0) << 23)
                            | (u32::from(ov1) << 24)
                            | (u32::from(ov0 || ov1) << 25);
                        (self.interp[idx].ctrl[0] & !(0x7 << 23)) | ov
                    }
                    0x30 => self.interp[idx].ctrl[1],
                    0x34 => {
                        Interp::shift_mask(self.interp[idx].accum[0], self.interp[idx].ctrl[0]).0
                    }
                    0x38 => {
                        Interp::shift_mask(self.interp[idx].accum[1], self.interp[idx].ctrl[1]).0
                    }
                    _ => 0,
                }
            }
            off if (SIO_SPINLOCK_BASE..SIO_SPINLOCK_END).contains(&off) && (off & 3) == 0 => {
                let idx = (off - SIO_SPINLOCK_BASE) / 4;
                let bit = 1u32 << idx;
                let res = if (self.spinlocks & bit) == 0 {
                    self.spinlocks |= bit;
                    bit
                } else {
                    0
                };
                self.last_spinlock_read = res;
                res
            }
            _ => value,
        }
    }

    fn reset(&mut self) {
        self.state.lock().unwrap().reset();
        self.spinlocks = 0;
        self.div_signed = false;
        self.div_dividend = 0;
        self.div_divisor = 0;
        self.div_quotient = 0;
        self.div_remainder = 0;
        self.div_dirty = false;
        self.interp = [Interp::default(); 2];
        self.last_interp_pop = 0;
    }

    fn drive_inputs(&mut self, _view: &mut Registers<&mut [u32]>, value: u32) {
        self.state.lock().unwrap().set_host_slice(0, value);
    }
}

impl Sio {
    /// Mount `SIO` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(state: Arc<Mutex<Rp2040GpioState>>) -> Self {
        let def: &'static PeripheralDef = D::peripheral("SIO").expect("RP2040 SIO missing in SVD");
        let is_rp2350 = def
            .registers
            .iter()
            .any(|r| r.name == "GPIO_OUT_SET" && r.offset == 0x18);
        let behavior = SioBehavior {
            state: state.clone(),
            is_rp2350,
            spinlocks: 0,
            div_signed: false,
            div_dividend: 0,
            div_divisor: 0,
            div_quotient: 0,
            div_remainder: 0,
            div_dirty: false,
            last_spinlock_read: 0,
            interp: [Interp::default(); 2],
            last_interp_pop: 0,
        };
        Self {
            ranges: [Region::new(def.base, def.window)],
            inner: RegisterFile::new(def, behavior),
            state,
            latched_spinlock: 0,
            latched_interp_pop: 0,
        }
    }
}

impl Peripheral for Sio {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.inner.def().base);
        if (SIO_INTERP0_BASE..SIO_INTERP1_END).contains(&off) {
            let reg = (off - SIO_INTERP0_BASE) % 0x40;
            if (0x14..0x20).contains(&reg) {
                let lane = off & 3;
                if lane == 0 {
                    let lo = self.inner.read(addr)?;
                    self.latched_interp_pop = self.inner.behavior().last_interp_pop;
                    return Ok(lo);
                }
                return Ok(((self.latched_interp_pop >> (lane * 8)) & 0xFF) as u8);
            }
        }
        if (SIO_SPINLOCK_BASE..SIO_SPINLOCK_END).contains(&off) {
            let lane = off & 3;
            if lane == 0 {
                let lo = self.inner.read(addr)?;
                self.latched_spinlock = self.inner.behavior().last_spinlock_read;
                return Ok(lo);
            }
            return Ok(((self.latched_spinlock >> (lane * 8)) & 0xFF) as u8);
        }
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn name(&self) -> &'static str {
        // Port A in co-simulation maps GP0..GP15.
        "gpioa"
    }

    fn drive_inputs(&mut self, value: u32) {
        self.inner.drive_inputs(value);
    }

    fn gpio_mode(&self, pin: u8) -> Option<GpioPinMode> {
        if pin >= 16 {
            return None;
        }
        self.state.lock().unwrap().pin_mode(usize::from(pin))
    }

    fn gpio_level(&self, pin: u8) -> Option<bool> {
        if pin >= 16 {
            return None;
        }
        self.state.lock().unwrap().pin_level(usize::from(pin))
    }
}

impl InterruptSource for Sio {}

// ============================================================================
// IO_BANK0 (0x4001_4000, IRQ 13) — FUNCSEL + Edge/Level IRQs + Co-sim Port B
// ============================================================================

const IO_INTR0: u32 = 0x0F0;
const IO_PROC0_INTE0: u32 = 0x100;
const IO_PROC0_INTF0: u32 = 0x110;
const IO_PROC0_INTS0: u32 = 0x120;

/// RP2040 `IO_BANK0` peripheral (`0x4001_4000`, IRQ 13 `IO_IRQ_BANK0`).
///
/// Exposed to co-simulation as port `B` (`"gpiob"`, pins `0..13` = `GP16..GP29`).
#[derive(Debug)]
pub struct IoBank0 {
    inner: AtomicRegisterFile<IoBank0Behavior>,
    state: Arc<Mutex<Rp2040GpioState>>,
}

#[derive(Debug)]
struct IoBank0Behavior {
    state: Arc<Mutex<Rp2040GpioState>>,
    intr0: u32,
    inte0: u32,
    intf0: u32,
    ints0: u32,
}

impl Behavior for IoBank0Behavior {
    fn needs_tick() -> bool {
        false
    }

    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let lane = u32::from(val) << shift;
        let next = view.merged(offset, val, shift);
        if offset < (NUM_GPIOS as u32) * 8 && (offset & 7) == 4 {
            // GPIO{n}_CTRL: FUNCSEL[4:0], OUTOVER[9:8], OEOVER[13:12], INOVER[17:16]
            let pin = (offset / 8) as usize;
            let mut st = self.state.lock().unwrap();
            st.funcsel[pin] = (next & 0x1F) as u8;
            st.outover[pin] = ((next >> 8) & 3) as u8;
            st.oeover[pin] = ((next >> 12) & 3) as u8;
            st.inover[pin] = ((next >> 16) & 3) as u8;
            st.update_edges();
            return next;
        }
        if (self.intr0..self.intr0 + 16).contains(&offset) {
            // W1C edge latches
            let reg = ((offset - self.intr0) / 4) as usize;
            let mut st = self.state.lock().unwrap();
            st.intr[reg] &= !lane;
            return st.intr[reg];
        }
        if (self.inte0..self.inte0 + 16).contains(&offset) {
            let reg = ((offset - self.inte0) / 4) as usize;
            self.state.lock().unwrap().inte[reg] = next;
            return next;
        }
        if (self.intf0..self.intf0 + 16).contains(&offset) {
            let reg = ((offset - self.intf0) / 4) as usize;
            self.state.lock().unwrap().intf[reg] = next;
            return next;
        }
        next
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset < (NUM_GPIOS as u32) * 8 && (offset & 7) == 0 {
            // GPIO{n}_STATUS: OUTFROMPERI(8), OUTTOPAD(9), OEFROMPERI(12), OETOPAD(13), INFROMPAD(17), INTOPERI(19)
            let pin = (offset / 8) as usize;
            let st = self.state.lock().unwrap();
            let bit = 1u32 << pin;
            let in_pad = u32::from(st.pin_level(pin).unwrap_or(false));
            let in_peri = u32::from(st.pin_in_to_peri(pin));
            let oe_pad = u32::from(st.effective_oe(pin));
            let out_pad = u32::from(st.effective_out(pin));
            let out_peri = u32::from((st.gpio_out & bit) != 0);
            let oe_peri = u32::from((st.gpio_oe & bit) != 0);
            return (out_peri << 8)
                | (out_pad << 9)
                | (oe_peri << 12)
                | (oe_pad << 13)
                | (in_pad << 17)
                | (in_peri << 19);
        }
        if (self.intr0..self.intr0 + 16).contains(&offset) {
            let reg = ((offset - self.intr0) / 4) as usize;
            return self.state.lock().unwrap().intr_word(reg);
        }
        if (self.ints0..self.ints0 + 16).contains(&offset) {
            let reg = ((offset - self.ints0) / 4) as usize;
            return self.state.lock().unwrap().proc0_ints(reg);
        }
        value
    }

    fn pending(&self, _view: &Registers<&[u32]>) -> u32 {
        u32::from(self.state.lock().unwrap().irq_pending())
    }

    fn drive_inputs(&mut self, _view: &mut Registers<&mut [u32]>, value: u32) {
        self.state.lock().unwrap().set_host_slice(16, value);
    }
}

impl IoBank0 {
    /// Mount `IO_BANK0` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(state: Arc<Mutex<Rp2040GpioState>>) -> Self {
        let def = D::peripheral("IO_BANK0").expect("RP2040 IO_BANK0 missing in SVD");
        let intr0 = def
            .registers
            .iter()
            .find(|r| r.name == "INTR0")
            .map_or(IO_INTR0, |r| r.offset);
        let inte0 = def
            .registers
            .iter()
            .find(|r| r.name == "PROC0_INTE0")
            .map_or(IO_PROC0_INTE0, |r| r.offset);
        let intf0 = def
            .registers
            .iter()
            .find(|r| r.name == "PROC0_INTF0")
            .map_or(IO_PROC0_INTF0, |r| r.offset);
        let ints0 = def
            .registers
            .iter()
            .find(|r| r.name == "PROC0_INTS0")
            .map_or(IO_PROC0_INTS0, |r| r.offset);
        let behavior = IoBank0Behavior {
            state: state.clone(),
            intr0,
            inte0,
            intf0,
            ints0,
        };
        let w1c = if intr0 == 0x230 {
            &[0x230u32, 0x234, 0x238, 0x23C][..]
        } else {
            &[0x0F0u32, 0x0F4, 0x0F8, 0x0FC][..]
        };
        let is_rp2350 = D::peripheral("PIO2").is_some();
        let exc = def
            .irqs
            .first()
            .map(|irq| 16 + irq.number)
            .or(Some(if is_rp2350 { 16 + 21 } else { 16 + 13 }));
        Self {
            inner: AtomicRegisterFile::new(def, behavior)
                .with_name("gpiob")
                .with_w1c_offsets(w1c)
                .with_exception(exc),
            state,
        }
    }
}

impl Peripheral for IoBank0 {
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

    fn name(&self) -> &'static str {
        // Port B in co-simulation maps GP16..GP29 (Pico LED GP25 = PB9).
        "gpiob"
    }

    fn drive_inputs(&mut self, value: u32) {
        self.inner.drive_inputs(value);
    }

    fn gpio_mode(&self, pin: u8) -> Option<GpioPinMode> {
        let gp = 16usize + usize::from(pin);
        self.state.lock().unwrap().pin_mode(gp)
    }

    fn gpio_level(&self, pin: u8) -> Option<bool> {
        let gp = 16usize + usize::from(pin);
        self.state.lock().unwrap().pin_level(gp)
    }
}

impl InterruptSource for IoBank0 {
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

// ============================================================================
// PADS_BANK0 (0x4001_C000) — Pad IE / OD / PUE / PDE control
// ============================================================================

/// RP2040 `PADS_BANK0` peripheral (`0x4001_C000`).
#[derive(Debug)]
pub struct PadsBank0 {
    inner: AtomicRegisterFile<PadsBank0Behavior>,
}

#[derive(Debug)]
struct PadsBank0Behavior {
    state: Arc<Mutex<Rp2040GpioState>>,
}

impl Behavior for PadsBank0Behavior {
    fn needs_tick() -> bool {
        false
    }

    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let next = view.merged(offset, val, shift);
        if (0x04..=0x78).contains(&offset) && (offset & 3) == 0 {
            let pin = ((offset - 0x04) / 4) as usize;
            if pin < NUM_GPIOS {
                self.state.lock().unwrap().pad_ctrl[pin] = next;
            }
        }
        next
    }
}

impl PadsBank0 {
    /// Mount `PADS_BANK0` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(state: Arc<Mutex<Rp2040GpioState>>) -> Self {
        let def = D::peripheral("PADS_BANK0").expect("RP2040 PADS_BANK0 missing in SVD");
        let pad_reset = def
            .registers
            .iter()
            .find(|r| r.offset == 0x04)
            .map_or(
                PAD_RESET,
                |r| if r.reset != 0 { r.reset } else { PAD_RESET },
            );
        {
            let mut st = state.lock().unwrap();
            st.pad_reset = pad_reset;
            st.pad_ctrl = [pad_reset; NUM_GPIOS];
        }
        Self {
            inner: AtomicRegisterFile::new(def, PadsBank0Behavior { state }),
        }
    }
}

impl Peripheral for PadsBank0 {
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

    fn name(&self) -> &'static str {
        "pads_bank0"
    }
}

impl InterruptSource for PadsBank0 {}
