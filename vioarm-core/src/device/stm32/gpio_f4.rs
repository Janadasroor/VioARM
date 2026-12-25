//! The STM32F4 general-purpose I/O port (`GPIOx`, `0x4002_0000` +), driven by
//! the SVD-generated register tables.
//!
//! F4 splits pin configuration across `MODER` (a 2-bit mode per pin: input,
//! general output, alternate, analog), `OTYPER`, `OSPEEDR`, and `PUPDR`, with
//! `AFRL`/`AFRH` selecting the alternate function — unlike the F1 port's
//! single 4-bit `CRL`/`CRH` nibble. Layouts and resets come from the SVD; the
//! two things a table cannot express live in `Gpio4Behavior`: `BSRR` writes
//! set (low half) and reset (high half) `ODR` — there is no `BRR` on F4 — and
//! read-only `IDR` is synthesized from the mode nibbles, the output latch, and
//! the host-injected input level. With a shared analog bus wired (WP-R4),
//! input and alternate pins follow the bus through the Schmitt path.

use crate::device::analog::{schmitt_level, AnalogBusState};
use crate::device::svd::stm32f407;
use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{GpioPinMode, InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use core::ops::Deref;
use std::cell::Cell;
use std::sync::{Arc, Mutex};

/// Register offsets within the port, per the SVD.
const MODER: u32 = 0x00;
/// Output type register: bit set means open-drain.
const OTYPER: u32 = 0x04;
const OSPEEDR: u32 = 0x08;
/// Pull-up/pull-down register: 0 none, 1 up, 2 down per pin pair.
const PUPDR: u32 = 0x0C;
const IDR: u32 = 0x10;
const ODR: u32 = 0x14;
const BSRR: u32 = 0x18;
const LCKR: u32 = 0x1C;
const AFRL: u32 = 0x20;
const AFRH: u32 = 0x24;
const BRR: u32 = 0x28;
const LCKK: u32 = 1 << 16;

/// The cross-register side effects the SVD cannot express.
#[derive(Clone, Debug, Default)]
struct Gpio4Behavior {
    input: u32,
    /// Low-halfword BS bits from an in-progress 32-bit BSRR write so BS beats BR.
    bsrr_set: u16,
    /// Shared analog bus (WP-R4): when wired and driven, input and
    /// alternate pins follow it through the Schmitt path.
    analog_bus: Option<Arc<Mutex<AnalogBusState>>>,
    /// Previous bus-derived level (Schmitt holds between thresholds).
    analog_prev: Cell<bool>,
    /// RM0351 §8.5.8 / RM0090 §8.4.8 `LCKR` lock sequence FSM:
    /// 0 = idle, 1 = wrote LCKK=1, 2 = wrote LCKK=0, 3 = wrote LCKK=1 (awaiting read),
    /// 4 = locked until reset.
    lckr_step: u8,
    lckr_staged: u16,
    locked_mask: u16,
}

impl Gpio4Behavior {
    /// Pin `p` (0..=15) `MODER` mode: 0 input, 1 general output, 2 alternate,
    /// 3 analog.
    fn mode<W>(view: &Registers<W>, p: u32) -> u32
    where
        W: Deref<Target = [u32]>,
    {
        (view.get(MODER) >> (2 * p)) & 3
    }

    /// The effective host-driven input word: the bus-derived level once the
    /// bus is driven, else the digital `drive_inputs` latch.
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

    /// The level firmware observes on `IDR`: output pins read their own latch,
    /// input and alternate pins read the host-driven level, analog reads 0.
    fn idr<W>(&self, view: &Registers<W>) -> u32
    where
        W: Deref<Target = [u32]>,
    {
        let input = self.effective_input();
        let mut v = 0;
        let mut p = 0;
        while p < 16 {
            let src = match Self::mode(view, p) {
                0 | 2 => input,
                1 => view.get(ODR),
                _ => 0,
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

impl Behavior for Gpio4Behavior {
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
        if offset == BSRR {
            // RM0090 §8.4.7: if both BSy and BRy are set in the same BSRR write,
            // BSy takes priority over BRy.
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
        } else if offset == BRR {
            self.bsrr_set = 0;
            if shift < 16 {
                let odr = view.get(ODR);
                view.set(ODR, odr & !(u32::from(val) << shift));
            }
            return 0;
        } else if offset == LCKR {
            self.bsrr_set = 0;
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
                return merged & !LCKK;
            }
            return merged & !LCKK;
        } else {
            self.bsrr_set = 0;
            if self.lckr_step == 4 && self.locked_mask != 0 {
                let merged = view.merged(offset, val, shift);
                let old = view.get(offset);
                match offset {
                    MODER | OSPEEDR | PUPDR => {
                        let mut out = merged;
                        for pin in 0..16u32 {
                            if (self.locked_mask >> pin) & 1 != 0 {
                                let mask = 0x3u32 << (pin * 2);
                                out = (out & !mask) | (old & mask);
                            }
                        }
                        return out;
                    }
                    OTYPER => {
                        let mask = u32::from(self.locked_mask);
                        return (merged & !mask) | (old & mask);
                    }
                    AFRL | AFRH => {
                        let base_pin = if offset == AFRL { 0u32 } else { 8u32 };
                        let mut out = merged;
                        for lane in 0..8u32 {
                            if (self.locked_mask >> (base_pin + lane)) & 1 != 0 {
                                let mask = 0xFu32 << (lane * 4);
                                out = (out & !mask) | (old & mask);
                            }
                        }
                        return out;
                    }
                    _ => {}
                }
            }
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
        self.bsrr_set = 0;
        self.analog_prev.set(false);
        self.lckr_step = 0;
        self.lckr_staged = 0;
        self.locked_mask = 0;
        // The shared bus survives: it is host-owned.
    }

    fn drive_inputs(&mut self, _view: &mut Registers<&mut [u32]>, value: u32) {
        self.input = value;
    }
}

/// A 16-pin STM32F4 GPIO port.
#[derive(Debug)]
pub struct GpioF4 {
    inner: RegisterFile<Gpio4Behavior>,
    name: &'static str,
}

impl GpioF4 {
    /// A new port at the generated peripheral whose base is `base`, reported
    /// as `name`.
    ///
    /// # Panics
    /// Panics if the generated device tables do not contain a peripheral at
    /// `base` (a build-time invariant enforced by conformance tests).
    #[must_use]
    pub fn at(base: u32, name: &'static str) -> Self {
        Self::at_in::<stm32f407::Stm32f407>(base, name)
    }

    /// A new port on another chip's device tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain a peripheral at `base`.
    #[must_use]
    pub fn at_in<D: Device>(base: u32, name: &'static str) -> Self {
        let def = D::by_base(base).expect("generated tables contain a peripheral at base");
        Self {
            inner: RegisterFile::new(def, Gpio4Behavior::default()),
            name,
        }
    }

    /// The current output latch, for host inspection.
    #[must_use]
    pub fn output(&self) -> u32 {
        self.inner.word(ODR)
    }

    /// Share the analog bus: input and alternate pins follow its millivolts
    /// through the Schmitt path (WP-R4).
    #[must_use]
    pub fn with_analog_bus(mut self, bus: Arc<Mutex<AnalogBusState>>) -> Self {
        self.inner.behavior_mut().analog_bus = Some(bus);
        self
    }
}

impl Peripheral for GpioF4 {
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
        // `MODER`: 0 input, 1 output, 2 alternate, 3 analog.
        let p = u32::from(pin);
        let open_drain = (self.inner.word(OTYPER) >> p) & 1 != 0;
        Some(match (self.inner.word(MODER) >> (2 * p)) & 3 {
            0 => match (self.inner.word(PUPDR) >> (2 * p)) & 3 {
                1 => GpioPinMode::InputPullUp,
                2 => GpioPinMode::InputPullDown,
                // No pull, plus reserved (honest: reads float).
                _ => GpioPinMode::InputFloating,
            },
            1 if open_drain => GpioPinMode::OutputOpenDrain,
            1 => GpioPinMode::OutputPushPull,
            2 if open_drain => GpioPinMode::AlternateOpenDrain,
            2 => GpioPinMode::AlternatePushPull,
            _ => GpioPinMode::Analog,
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

impl InterruptSource for GpioF4 {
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
    use super::{GpioF4, BSRR, IDR, MODER, ODR};
    use crate::device::Peripheral;
    use crate::error::BusError;

    const BASE: u32 = 0x4002_0000;

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(g: &mut GpioF4, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            g.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(g: &mut GpioF4, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = g.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    fn new_port() -> GpioF4 {
        GpioF4::at(BASE, "gpioa")
    }

    /// `MODER` 2-bit mode for pin `p`.
    fn set_mode(g: &mut GpioF4, p: u32, mode: u32) {
        let shift = 2 * p;
        let v = read_word(g, BASE + MODER);
        write_word(g, BASE + MODER, (v & !(3 << shift)) | (mode << shift));
    }

    #[test]
    fn bsrr_sets_and_resets_in_one_write() {
        let mut g = new_port();
        write_word(&mut g, BASE + BSRR, 0x0000_000F); // set pins 0..3
        assert_eq!(g.output() & 0xF, 0xF);
        write_word(&mut g, BASE + BSRR, 1 << 16); // reset pin 0
        assert_eq!(g.output() & 0xF, 0xE);
    }

    #[test]
    fn no_brr_register() {
        let mut g = new_port();
        write_word(&mut g, BASE + BSRR, 0x0000_00FF);
        // On F1 the `BRR` slot resets pins; on F4 that slot is `ODR`, a latch.
        write_word(&mut g, BASE + ODR, 0x0000_0000);
        assert_eq!(g.output(), 0);
    }

    #[test]
    fn idr_reflects_modes_and_host_inputs() {
        let mut g = new_port();
        set_mode(&mut g, 0, 1); // PA0 general output
        set_mode(&mut g, 1, 0); // PA1 input
        write_word(&mut g, BASE + BSRR, 1); // PA0 high
        g.drive_inputs(1 << 1); // PA1 held high by host
        assert_eq!(read_word(&mut g, BASE + IDR) & 3, 3);
    }

    #[test]
    fn analog_pins_read_zero() {
        let mut g = new_port();
        set_mode(&mut g, 0, 3); // PA0 analog
        set_mode(&mut g, 1, 1); // PA1 output
        write_word(&mut g, BASE + BSRR, 0x0000_0003);
        g.drive_inputs(0xFFFF);
        assert_eq!(read_word(&mut g, BASE + IDR) & 3, 2);
    }

    #[test]
    fn firmware_writes_to_idr_are_ignored() {
        let mut g = new_port();
        write_word(&mut g, BASE + IDR, 0xFFFF_FFFF);
        assert_eq!(read_word(&mut g, BASE + IDR), 0);
    }

    #[test]
    fn reset_clears_all_registers() {
        let mut g = new_port();
        write_word(&mut g, BASE + BSRR, 0xFFFF_FFFF);
        write_word(&mut g, BASE + ODR, 0xFFFF_FFFF);
        g.drive_inputs(0xFFFF_FFFF);
        g.reset();
        assert_eq!(read_word(&mut g, BASE + ODR), 0);
        assert_eq!(read_word(&mut g, BASE + IDR), 0);
    }

    #[test]
    fn addresses_between_registers_are_reserved() {
        let mut g = new_port();
        // Registers run MODER..AFRH (0x00..0x28); the next slot is reserved.
        assert!(matches!(g.read(BASE + 0x28), Err(BusError::Reserved)));
        assert!(matches!(g.read(BASE - 1), Err(BusError::Reserved)));
    }

    #[test]
    fn bus_drives_input_and_alternate_pins() {
        use crate::device::analog::AnalogBusState;
        let bus = AnalogBusState::shared();
        let mut g = new_port().with_analog_bus(bus.clone());
        set_mode(&mut g, 0, 0); // input
        set_mode(&mut g, 1, 2); // alternate
        set_mode(&mut g, 2, 1); // output (latch-driven)
        set_mode(&mut g, 3, 3); // analog (reads 0)
        write_word(&mut g, BASE + BSRR, 1 << 2); // PA2 latch high
        g.drive_inputs(0); // decoy: the bus wins once driven
        AnalogBusState::set_millivolts(&bus, 2500);
        assert_eq!(read_word(&mut g, BASE + IDR) & 0xF, 0b0111);
        AnalogBusState::set_millivolts(&bus, 500);
        assert_eq!(read_word(&mut g, BASE + IDR) & 0xF, 0b0100);
    }
}
