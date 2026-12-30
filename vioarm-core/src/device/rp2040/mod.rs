//! Raspberry Pi RP2040 peripheral models (Raspberry Pi Pico).
//!
//! RP2040 APB/AHB peripherals sit in 16 KiB (`0x4000`) address slots that
//! expose four atomic register-access aliases:
//! - `base + 0x0000`: normal read/write
//! - `base + 0x1000`: atomic XOR on write
//! - `base + 0x2000`: atomic bitmask SET on write
//! - `base + 0x3000`: atomic bitmask CLEAR on write
//!
//! [`AtomicRegisterFile`] wraps any SVD-backed [`RegisterFile`] with all four
//! alias windows so both bare-metal and `pico-sdk` (`hw_set_bits`,
//! `hw_clear_bits`, `hw_xor_bits`) firmware run without modification.

pub mod adc;
pub mod clocks;
pub mod dma;
pub mod gpio;
pub mod i2c;
pub mod pio;
pub mod pwm;
pub mod rtc;
pub mod spi;
pub mod timer;
pub mod uart;
pub mod watchdog;

use crate::device::svd::{Behavior, PeripheralDef, RegisterFile};
use crate::device::{GpioPinMode, InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

/// Atomic register alias stride on RP2040 (`4 KiB`).
pub const ATOMIC_ALIAS_STRIDE: u32 = 0x1000;

/// An SVD-backed [`RegisterFile`] exposed through RP2040's four atomic alias
/// apertures (`+0x0000` RW, `+0x1000` XOR, `+0x2000` SET, `+0x3000` CLR).
#[derive(Debug)]
pub struct AtomicRegisterFile<B: Behavior> {
    ranges: [Region; 4],
    base: u32,
    inner: RegisterFile<B>,
    name_override: Option<&'static str>,
    exception: Option<u8>,
    w1c_offsets: &'static [u32],
}

impl<B: Behavior> AtomicRegisterFile<B> {
    /// Wrap `def` and `behavior` with the four RP2040 atomic alias windows.
    ///
    /// Windows are clamped to `<= 0x1000` per alias so the four apertures
    /// (`+0x0000`, `+0x1000`, `+0x2000`, `+0x3000`) remain disjoint.
    #[must_use]
    pub fn new(def: &'static PeripheralDef, behavior: B) -> Self {
        let win = def.window.min(ATOMIC_ALIAS_STRIDE);
        let base = def.base;
        let exception = def.irqs.first().map(|irq| 16u8.saturating_add(irq.number));
        Self {
            ranges: [
                Region::new(base, win),
                Region::new(base.wrapping_add(ATOMIC_ALIAS_STRIDE), win),
                Region::new(base.wrapping_add(2 * ATOMIC_ALIAS_STRIDE), win),
                Region::new(base.wrapping_add(3 * ATOMIC_ALIAS_STRIDE), win),
            ],
            base,
            inner: RegisterFile::new(def, behavior),
            name_override: None,
            exception,
            w1c_offsets: &[],
        }
    }

    /// Override `Peripheral::name()` (used to register `"adc"` or `"gpiob"` for
    /// host co-simulation discovery).
    #[must_use]
    pub const fn with_name(mut self, name: &'static str) -> Self {
        self.name_override = Some(name);
        self
    }

    /// Override the base ARMv6-M exception number (`16 + irq`).
    #[must_use]
    pub const fn with_exception(mut self, exception: Option<u8>) -> Self {
        self.exception = exception;
        self
    }

    /// Mark word-aligned register offsets that use Write-1-to-Clear (W1C)
    /// semantics so the RP2040 `+0x3000` (CLR) alias forwards `val` directly
    /// instead of inverting it via `cur & !val`.
    #[must_use]
    pub const fn with_w1c_offsets(mut self, offsets: &'static [u32]) -> Self {
        self.w1c_offsets = offsets;
        self
    }

    /// Borrow the wrapped [`RegisterFile`].
    #[must_use]
    pub const fn inner(&self) -> &RegisterFile<B> {
        &self.inner
    }

    /// Mutably borrow the wrapped [`RegisterFile`].
    #[must_use]
    pub fn inner_mut(&mut self) -> &mut RegisterFile<B> {
        &mut self.inner
    }

    #[inline]
    const fn decode_alias(&self, addr: u32) -> (u32, u32) {
        let rel = addr.wrapping_sub(self.base);
        let alias = rel >> 12;
        let off = rel & 0x0FFF;
        (alias, self.base.wrapping_add(off))
    }

    fn read_raw_byte(&mut self, norm_addr: u32) -> Result<u8, BusError> {
        let off = norm_addr.wrapping_sub(self.base);
        let reg_off = off & !3;
        let shift = (off & 3) * 8;
        let word = self.inner.with_view(|view, _| view.try_get(reg_off));
        match word {
            Some(w) => Ok(((w >> shift) & 0xFF) as u8),
            None => Err(BusError::Reserved),
        }
    }
}

impl<B: Behavior> Peripheral for AtomicRegisterFile<B> {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let (_alias, norm_addr) = self.decode_alias(addr);
        self.inner.read(norm_addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let (alias, norm_addr) = self.decode_alias(addr);
        match alias {
            0 => self.inner.write(norm_addr, val),
            1 => {
                let reg_off = norm_addr.wrapping_sub(self.base) & !3;
                if self.w1c_offsets.contains(&reg_off) {
                    self.inner.write(norm_addr, val)
                } else {
                    let cur = self.read_raw_byte(norm_addr)?;
                    self.inner.write(norm_addr, cur ^ val)
                }
            }
            2 => {
                let reg_off = norm_addr.wrapping_sub(self.base) & !3;
                if self.w1c_offsets.contains(&reg_off) {
                    self.inner.write(norm_addr, val)
                } else {
                    let cur = self.read_raw_byte(norm_addr)?;
                    self.inner.write(norm_addr, cur | val)
                }
            }
            3 => {
                let reg_off = norm_addr.wrapping_sub(self.base) & !3;
                if self.w1c_offsets.contains(&reg_off) {
                    self.inner.write(norm_addr, val)
                } else {
                    let cur = self.read_raw_byte(norm_addr)?;
                    self.inner.write(norm_addr, cur & !val)
                }
            }
            _ => Err(BusError::Reserved),
        }
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn tick(&mut self, delta: u64) {
        self.inner.tick(delta);
    }

    fn name(&self) -> &'static str {
        self.name_override.unwrap_or_else(|| self.inner.name())
    }

    fn behavior_kind(&self) -> &'static str {
        self.inner.behavior_kind()
    }

    fn drain_output(&mut self) -> Vec<u8> {
        self.inner.drain_output()
    }

    fn drive_inputs(&mut self, value: u32) {
        self.inner.drive_inputs(value);
    }

    fn gpio_mode(&self, pin: u8) -> Option<GpioPinMode> {
        self.inner.gpio_mode(pin)
    }

    fn gpio_level(&self, pin: u8) -> Option<bool> {
        self.inner.gpio_level(pin)
    }

    fn adc_resolution_bits(&self) -> u8 {
        self.inner.adc_resolution_bits()
    }
}

impl<B: Behavior> InterruptSource for AtomicRegisterFile<B> {
    fn exception_number(&self) -> Option<u8> {
        self.exception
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
}
