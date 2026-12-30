//! Renesas RA4M1 (`R7FA4M1AB`) peripheral models for Arduino UNO R4 Minima
//! and Arduino UNO R4 WiFi (Cortex-M4F @ 48 MHz, 256 KiB Code Flash @ `0x0`,
//! 8 KiB Data Flash @ `0x4010_0000`, 32 KiB SRAM @ `0x2000_0000`).

pub mod analog;
pub mod dmac;
pub mod gpio;
pub mod icu;
pub mod iic;
pub mod sci;
pub mod spi;
pub mod system;
pub mod timers;
pub mod wdt_rtc;

/// Helper to merge a single byte into a 32-bit little-endian register word.
#[inline]
pub const fn merge_byte(current: u32, val: u8, shift: u32) -> u32 {
    let mask = 0xFFu32 << shift;
    (current & !mask) | ((val as u32) << shift)
}
