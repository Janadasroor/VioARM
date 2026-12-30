//! Nordic nRF52840 peripheral models (Arduino Nano 33 BLE, Adafruit Feather
//! nRF52840, Nordic nRF52840 DK).
//!
//! Nordic peripherals share a uniform TASKS / EVENTS / SHORTS / INTENSET /
//! INTENCLR register architecture. Each module implements [`Peripheral`] and
//! [`InterruptSource`] directly over its 4 KiB address aperture (or split
//! non-overlapping P0/P1 windows) so `<dim>` arrays and `<cluster>` offsets
//! match the nRF52840 Product Specification v1.11.

pub mod clock;
pub mod comp;
pub mod ficr;
pub mod gpio;
pub mod ppi;
pub mod pwm;
pub mod qspi;
pub mod rng_nvmc;
pub mod rtc;
pub mod saadc;
pub mod serial;
pub mod temp;
pub mod timer;
pub mod uart;
pub mod usbd;
pub mod wdt;

/// Helper to merge a single byte into a 32-bit little-endian register word.
#[inline]
pub const fn merge_byte(current: u32, val: u8, shift: u32) -> u32 {
    let mask = 0xFFu32 << shift;
    (current & !mask) | ((val as u32) << shift)
}
