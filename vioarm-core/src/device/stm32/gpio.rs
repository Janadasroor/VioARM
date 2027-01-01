//! The STM32F1 general-purpose I/O port (`GPIOx`, `0x4001_0800` +), driven by
//! the SVD-generated register tables.
//!
//! Register layout and resets come from the SVD: `CRL`/`CRH` hold a 4-bit
//! config nibble per pin (`MODE[1:0] | CNF[1:0]`, `MODE == 0` means input,
//! resetting to all-float-input `0x4444_4444`). The two things a table cannot
//! express live in `GpioBehavior`: `BSRR`/`BRR` writes set/reset `ODR` (a
//! cross-register side effect), and read-only `IDR` is synthesized from the
//! config nibbles, the output latch, and the host-injected input level.
//! With a shared analog bus wired (WP-R4), input pins instead follow the bus
//! millivolts through the Schmitt path (`analog::schmitt_level`) — one node,
//! every input coherent. Unset bus keeps the digital `drive_inputs` path.

use crate::device::analog::{schmitt_level, AnalogBusState};
use crate::device::svd::stm32f103;
use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{GpioPinMode, InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use core::ops::Deref;
use std::cell::Cell;
use std::sync::{Arc, Mutex};

/// Register offsets within the port, per the SVD.
const CRL: u32 = 0x00;
const CRH: u32 = 0x04;
const IDR: u32 = 0x08;
const ODR: u32 = 0x0C;
const BSRR: u32 = 0x10;
const BRR: u32 = 0x14;
const LCKR: u32 = 0x18;
const LCKK: u32 = 1 << 16;

/// The cross-register side effects the SVD cannot express.
#[derive(Clone, Debug, Default)]
struct GpioBehavior {
    input: u32,
    /// Shared analog bus (WP-R4): when wired and driven, input pins follow
    /// it through the Schmitt path instead of the digital `input` word.
    analog_bus: Option<Arc<Mutex<AnalogBusState>>>,
    /// Previous bus-derived level (Schmitt holds between thresholds;
    /// `Cell` so `&self` queries like `gpio_level` stay coherent).
    analog_prev: Cell<bool>,
    /// RM0008 §9.2.8 `LCKR` lock sequence FSM:
    /// 0 = idle, 1 = wrote LCKK=1, 2 = wrote LCKK=0, 3 = wrote LCKK=1 (awaiting read),
    /// 4 = locked until reset.
    lckr_step: u8,
    /// Pin bitmask staged during an in-progress `LCKR` lock sequence.
    lckr_staged: u16,
    /// Committed locked pin mask (`bits 0..15`) once `lckr_step == 4`.
    locked_mask: u16,
    /// Pins set by the low halfword of an in-flight 32-bit `BSRR` write
    /// so `BSx` takes priority over `BRx` in the high halfword (RM0008 §9.2.5).
    bsrr_set: u16,
}

impl GpioBehavior {
    /// Pin `p` (0..=15) config nibble: `MODE` in bits 0..1, `CNF` in 2..3.
    fn config<W>(view: &Registers<W>, p: u32) -> u32
    where
        W: Deref<Target = [u32]>,
    {
        let reg = if p < 8 { CRL } else { CRH };
        (view.get(reg) >> (4 * (p & 7))) & 0xF
    }

    /// The effective host-driven input word: the bus-derived level (all
    /// input pins share one node) once the bus is driven, else the digital
    /// `drive_inputs` latch. Updates the Schmitt hold state.
    fn effective_input(&self) -> u32 {
        let Some(bus) = self.analog_bus.clone() else {
            return self.input;
        };
        let Some(mv) = AnalogBusState::millivolts(&bus) else {
            return self.input;
        };
        let level = schmitt_level(mv, self.analog_prev.get());
        self.analog_prev.set(level);
        if level {
            0xFFFF
        } else {
            0
        }
    }

    /// Whether pin `p` is analog mode (reads 0 on the bus path).
    fn is_analog<W>(view: &Registers<W>, p: u32) -> bool
    where
        W: Deref<Target = [u32]>,
    {
        // F1 analog: `MODE == 0` and `CNF == 0` (nibble 0).
        Self::config(view, p) == 0
    }

    /// The level firmware observes on `IDR`: output pins read their own
    /// latch, input pins read the host-driven level.
    fn idr<W>(&self, view: &Registers<W>) -> u32
    where
        W: Deref<Target = [u32]>,
    {
        let input = self.effective_input();
        let bus_driven = self
            .analog_bus
            .clone()
            .is_some_and(|bus| AnalogBusState::millivolts(&bus).is_some());
        let mut v = 0;
        let mut p = 0;
        while p < 16 {
            // `MODE == 0` (the low two config bits clear) means input.
            let is_input = Self::config(view, p).trailing_zeros() >= 2;
            let src = if is_input {
                // On the bus path analog-mode pins read 0 (like F4).
                if bus_driven && Self::is_analog(view, p) {
                    0
                } else {
                    input
                }
            } else {
                view.get(ODR)
            };
            if (src >> p) & 1 != 0 {
                v |= 1 << p;
            }
            p += 1;
        }
        v
    }

    /// The host-driven input word, for co-simulation level queries.
    fn input_level(&self) -> u32 {
        self.effective_input()
    }
}

impl Behavior for GpioBehavior {
    // Pin state is synchronous on ODR/BSRR access.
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
        if offset != BSRR {
            self.bsrr_set = 0;
        }
        match offset {
            CRL | CRH => {
                let merged = view.merged(offset, val, shift);
                if self.lckr_step == 4 && self.locked_mask != 0 {
                    let old = view.get(offset);
                    let base_pin = if offset == CRL { 0u32 } else { 8u32 };
                    let mut out = merged;
                    for lane in 0..8u32 {
                        if (self.locked_mask >> (base_pin + lane)) & 1 != 0 {
                            let mask = 0xFu32 << (lane * 4);
                            out = (out & !mask) | (old & mask);
                        }
                    }
                    return out;
                }
                return merged;
            }
            BSRR => {
                // RM0008 §9.2.5: if both BSx and BRx are set, BSx has priority.
                let odr = view.get(ODR);
                if shift == 0 {
                    self.bsrr_set = (self.bsrr_set & 0xFF00) | u16::from(val);
                    view.set(ODR, odr | u32::from(val));
                } else if shift == 8 {
                    self.bsrr_set = (self.bsrr_set & 0x00FF) | (u16::from(val) << 8);
                    view.set(ODR, odr | (u32::from(val) << 8));
                } else if shift == 16 {
                    let clear = u32::from(val) & !u32::from(self.bsrr_set & 0xFF);
                    view.set(ODR, odr & !clear);
                } else if shift == 24 {
                    let clear = (u32::from(val) & !u32::from(self.bsrr_set >> 8)) << 8;
                    view.set(ODR, odr & !clear);
                    self.bsrr_set = 0;
                }
            }
            BRR => view.set(ODR, view.get(ODR) & !(u32::from(val) << shift)),
            LCKR => {
                // Once locked, LCKR is frozen until reset (RM0008 §9.2.8).
                if self.lckr_step == 4 {
                    return LCKK | u32::from(self.locked_mask);
                }
                let merged = view.merged(offset, val, shift) & 0x0001_FFFF;
                if shift == 16 {
                    let lckk = (val & 1) != 0;
                    let pins = (merged & 0xFFFF) as u16;
                    match (self.lckr_step, lckk) {
                        (0, true) => {
                            self.lckr_step = 1;
                            self.lckr_staged = pins;
                        }
                        (1, false) if pins == self.lckr_staged => {
                            self.lckr_step = 2;
                        }
                        (2, true) if pins == self.lckr_staged => {
                            self.lckr_step = 3;
                        }
                        (_, true) => {
                            self.lckr_step = 1;
                            self.lckr_staged = pins;
                        }
                        _ => {
                            self.lckr_step = 0;
                        }
                    }
                    // LCKK reads 0 until the sequence completes on read.
                    return merged & !LCKK;
                }
                return merged & !LCKK;
            }
            _ => {}
        }
        view.merged(offset, val, shift)
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset == IDR {
            self.idr(view)
        } else if offset == LCKR {
            if self.lckr_step == 3 {
                self.locked_mask = self.lckr_staged;
                self.lckr_step = 4;
                let locked = LCKK | u32::from(self.locked_mask);
                view.set(LCKR, locked);
                locked
            } else if self.lckr_step == 4 {
                LCKK | u32::from(self.locked_mask)
            } else {
                value & !LCKK
            }
        } else {
            value
        }
    }

    fn reset(&mut self) {
        self.input = 0;
        self.analog_prev.set(false);
        self.lckr_step = 0;
        self.lckr_staged = 0;
        self.locked_mask = 0;
        self.bsrr_set = 0;
        // The shared bus survives: it is host-owned.
    }

    fn drive_inputs(&mut self, _view: &mut Registers<&mut [u32]>, value: u32) {
        self.input = value;
    }
}

/// A 16-pin STM32F1 GPIO port.
#[derive(Debug)]
pub struct Gpio {
    inner: RegisterFile<GpioBehavior>,
    name: &'static str,
}

impl Gpio {
    /// A new port at the generated peripheral whose base is `base`, reported
    /// as `name`.
    ///
    /// # Panics
    /// Panics if the generated device tables do not contain a peripheral at
    /// `base` (a build-time invariant enforced by conformance tests).
    #[must_use]
    pub fn at(base: u32, name: &'static str) -> Self {
        Self::at_in::<stm32f103::Stm32f103>(base, name)
    }

    /// A new port on another chip's device tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain a peripheral at `base`.
    #[must_use]
    pub fn at_in<D: Device>(base: u32, name: &'static str) -> Self {
        let def = D::by_base(base).expect("generated tables contain a peripheral at base");
        Self {
            inner: RegisterFile::new(def, GpioBehavior::default()),
            name,
        }
    }

    /// The current output latch, for host inspection.
    #[must_use]
    pub fn output(&self) -> u32 {
        self.inner.word(ODR)
    }

    /// Share the analog bus: input pins follow its millivolts through the
    /// Schmitt path (WP-R4). Unset bus keeps the digital `drive_inputs` path.
    #[must_use]
    pub fn with_analog_bus(mut self, bus: Arc<Mutex<AnalogBusState>>) -> Self {
        self.inner.behavior_mut().analog_bus = Some(bus);
        self
    }
}

impl Peripheral for Gpio {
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
        self.name
    }

    fn drive_inputs(&mut self, value: u32) {
        self.inner.drive_inputs(value);
    }

    fn gpio_mode(&self, pin: u8) -> Option<GpioPinMode> {
        if pin >= 16 {
            return None;
        }
        // Nibble `MODE[1:0] | CNF[1:0]`; `MODE == 0` means input.
        let p = u32::from(pin);
        let reg = if p < 8 { CRL } else { CRH };
        let nibble = (self.inner.word(reg) >> (4 * (p & 7))) & 0xF;
        let (mode, cnf) = (nibble & 3, nibble >> 2);
        if mode == 0 {
            return Some(match cnf {
                // Pull direction comes from the latched ODR bit.
                2 if (self.inner.word(ODR) >> p) & 1 != 0 => GpioPinMode::InputPullUp,
                2 => GpioPinMode::InputPullDown,
                0 => GpioPinMode::Analog,
                // Floating, plus reserved (honest: reads float).
                _ => GpioPinMode::InputFloating,
            });
        }
        Some(match cnf {
            0 => GpioPinMode::OutputPushPull,
            1 => GpioPinMode::OutputOpenDrain,
            2 => GpioPinMode::AlternatePushPull,
            _ => GpioPinMode::AlternateOpenDrain,
        })
    }

    fn gpio_level(&self, pin: u8) -> Option<bool> {
        let mode = self.gpio_mode(pin)?;
        let p = u32::from(pin);
        let word = if mode.is_driven() {
            self.inner.word(ODR)
        } else {
            self.inner.behavior().input_level()
        };
        Some((word >> p) & 1 != 0)
    }
}

impl InterruptSource for Gpio {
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

#[cfg(test)]
mod tests {
    use super::{Gpio, BSRR, IDR, ODR};
    use crate::device::Peripheral;
    use crate::error::BusError;

    const BASE: u32 = 0x4001_0800;

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(g: &mut Gpio, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            g.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(g: &mut Gpio, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = g.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    /// `CRH` nibble for pin `p` (8..=15).
    fn crh_set(g: &mut Gpio, p: u32, nibble: u32) {
        let shift = 4 * (p - 8);
        let v = read_word(g, BASE + 0x04);
        write_word(g, BASE + 0x04, (v & !(0xF << shift)) | (nibble << shift));
    }

    #[test]
    fn bsrr_sets_and_resets_in_one_write() {
        let mut g = Gpio::at(BASE, "gpioa");
        write_word(&mut g, BASE + BSRR, 0x0000_000F); // set pins 0..3
        assert_eq!(g.output() & 0xF, 0xF);
        write_word(&mut g, BASE + BSRR, 0x0000_0001 << 16); // reset pin 0
        assert_eq!(g.output() & 0xF, 0xE);
    }

    #[test]
    fn brr_resets_outputs() {
        let mut g = Gpio::at(BASE, "gpioa");
        write_word(&mut g, BASE + BSRR, 0x0000_00FF);
        write_word(&mut g, BASE + 0x14, 0x0000_0081); // BRR pins 0, 7
        assert_eq!(g.output() & 0xFF, 0x7E);
    }

    #[test]
    fn idr_reflects_outputs_and_host_inputs() {
        let mut g = Gpio::at(BASE, "gpioa");
        // Pin 0 output push-pull, pin 1 input float.
        crh_set(&mut g, 8, 0b0011); // PA8 output
        crh_set(&mut g, 9, 0b0100); // PA9 input float
        write_word(&mut g, BASE + BSRR, 1 << 8); // PA8 high
        g.drive_inputs(1 << 9); // PA9 held high by host
        assert_eq!(read_word(&mut g, BASE + IDR) & 0x0300, 0x0300);
    }

    #[test]
    fn firmware_writes_to_idr_are_ignored() {
        let mut g = Gpio::at(BASE, "gpioa");
        write_word(&mut g, BASE + IDR, 0xFFFF_FFFF);
        assert_eq!(read_word(&mut g, BASE + IDR), 0);
    }

    #[test]
    fn reset_clears_all_registers() {
        let mut g = Gpio::at(BASE, "gpioa");
        write_word(&mut g, BASE + BSRR, 0xFFFF_FFFF);
        write_word(&mut g, BASE + ODR, 0xFFFF_FFFF);
        g.drive_inputs(0xFFFF_FFFF);
        g.reset();
        assert_eq!(read_word(&mut g, BASE + ODR), 0);
        assert_eq!(read_word(&mut g, BASE + IDR), 0);
    }

    #[test]
    fn addresses_outside_the_window_are_reserved() {
        let mut g = Gpio::at(BASE, "gpioa");
        assert!(matches!(g.read(BASE + 0x1C), Err(BusError::Reserved)));
        assert!(matches!(g.write(BASE - 1, 0), Err(BusError::Reserved)));
    }

    #[test]
    fn bus_drives_float_inputs_through_schmitt() {
        use crate::device::analog::AnalogBusState;
        let bus = AnalogBusState::shared();
        let mut g = Gpio::at(BASE, "gpioa").with_analog_bus(bus.clone());
        // All float-input: the bus wins over the digital latch once driven.
        write_word(&mut g, BASE, 0x4444_4444); // CRL
        write_word(&mut g, BASE + 0x04, 0x4444_4444); // CRH
        g.drive_inputs(0); // decoy
        AnalogBusState::set_millivolts(&bus, 2500);
        assert_eq!(read_word(&mut g, BASE + IDR) & 0xFFFF, 0xFFFF);
        AnalogBusState::set_millivolts(&bus, 500);
        assert_eq!(read_word(&mut g, BASE + IDR) & 0xFFFF, 0);
        // Mid-band holds the previous level (sampled on read).
        AnalogBusState::set_millivolts(&bus, 1200);
        assert_eq!(read_word(&mut g, BASE + IDR) & 0xFFFF, 0);
        AnalogBusState::set_millivolts(&bus, 2500);
        assert_eq!(read_word(&mut g, BASE + IDR) & 0xFFFF, 0xFFFF);
        AnalogBusState::set_millivolts(&bus, 1200);
        assert_eq!(read_word(&mut g, BASE + IDR) & 0xFFFF, 0xFFFF);
    }

    #[test]
    fn analog_mode_pins_read_zero_on_the_bus() {
        use crate::device::analog::AnalogBusState;
        let bus = AnalogBusState::shared();
        let mut g = Gpio::at(BASE, "gpioa").with_analog_bus(bus.clone());
        write_word(&mut g, BASE + 0x04, 0x4444_4444); // CRH float
        write_word(&mut g, BASE, 0x4444_4440); // CRL: PA0 analog (nibble 0)
        AnalogBusState::set_millivolts(&bus, 2500);
        assert_eq!(read_word(&mut g, BASE + IDR) & 0xFFFF, 0xFFFE);
    }

    /// RM0008 §9.2.5: when both BSx and BRx are set in the same 32-bit BSRR
    /// write, BSx takes priority over BRx.
    #[test]
    fn bsrr_set_has_priority_over_reset_on_same_pin() {
        let mut g = Gpio::at(0x4001_0800, "gpioa");
        let word: u32 = (1 << 3) | (1 << 10) | (1 << (16 + 3)) | (1 << (16 + 10));
        for (i, b) in word.to_le_bytes().iter().enumerate() {
            g.write(0x4001_0800 + BSRR + i as u32, *b).unwrap();
        }
        let mut odr_bytes = [0u8; 4];
        for (i, b) in odr_bytes.iter_mut().enumerate() {
            *b = g.read(0x4001_0800 + ODR + i as u32).unwrap();
        }
        let odr = u32::from_le_bytes(odr_bytes);
        assert_eq!(odr & ((1 << 3) | (1 << 10)), (1 << 3) | (1 << 10));
    }
}
