//! Peripheral devices that sit on the bus.
//!
//! A `Peripheral` owns one or more address windows and answers byte-granular
//! bus requests, just like a `Bus`. It differs from a passive memory region in
//! two ways: it advances in simulated time (`tick`) and it can raise
//! interrupts. A device-driven memory dispatch window routes address windows
//! to devices; the CPU never talks to devices directly.
//!
//! All devices are "lazy": the machine only calls `tick` at synchronization
//! points with the true elapsed delta since the device last ran, so devices
//! that are idle cost the host nothing.

use crate::error::BusError;
use crate::mem::bus::Region;

pub mod analog;
pub mod dwt;
pub mod gpio;
pub mod itm;
pub mod nrf52;
pub mod nvic;
pub mod ra4m1;
pub mod rp2040;
pub mod scb;
pub mod stm32;
pub mod svd;
pub mod systick;
pub mod ti;
pub mod uart;
pub mod vdd;

/// A time-advancing, addressable source of state on the memory bus.
///
/// Reads are `&mut self` by construction: on real silicon a read commonly has
/// side effects (read-to-clear status flags, FIFO pops), and modeling that as
/// the default keeps firmware behavior honest.
pub trait Peripheral: Send {
    /// The address windows this device services, in map order. Windows are
    /// kept small and disjoint so a linear scan by the dispatch bus is cheap.
    fn ranges(&self) -> &[Region];

    /// Whether clock to this device is currently gated off. A gated device is
    /// never `tick`ed and answers bus accesses as `Reserved`, like a part
    /// whose clock is off.
    fn gated(&self) -> bool {
        false
    }

    /// Handle a byte read inside one of `ranges()`. May have side effects.
    ///
    /// # Errors
    /// `BusError::Reserved` for an address the device does not service.
    fn read(&mut self, addr: u32) -> Result<u8, BusError>;

    /// Handle a byte write inside one of `ranges()`.
    ///
    /// # Errors
    /// `BusError::Reserved` for an address the device does not service.
    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError>;

    /// Handle a 16-bit halfword read inside one of `ranges()`. Defaults to
    /// two little-endian byte reads; width-sensitive peripherals (e.g. Renesas
    /// RA4M1 PORT/PFS halfword aliases) may override this directly.
    fn read_u16(&mut self, addr: u32) -> Result<u16, BusError> {
        let lo = self.read(addr)?;
        let hi = self.read(addr.wrapping_add(1))?;
        Ok(u16::from_le_bytes([lo, hi]))
    }

    /// Handle a 16-bit halfword write inside one of `ranges()`.
    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusError> {
        let [lo, hi] = val.to_le_bytes();
        self.write(addr, lo)?;
        self.write(addr.wrapping_add(1), hi)
    }

    /// Handle a 32-bit word read inside one of `ranges()`.
    fn read_u32(&mut self, addr: u32) -> Result<u32, BusError> {
        let b0 = self.read(addr)?;
        let b1 = self.read(addr.wrapping_add(1))?;
        let b2 = self.read(addr.wrapping_add(2))?;
        let b3 = self.read(addr.wrapping_add(3))?;
        Ok(u32::from_le_bytes([b0, b1, b2, b3]))
    }

    /// Handle a 32-bit word write inside one of `ranges()`.
    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusError> {
        let [b0, b1, b2, b3] = val.to_le_bytes();
        self.write(addr, b0)?;
        self.write(addr.wrapping_add(1), b1)?;
        self.write(addr.wrapping_add(2), b2)?;
        self.write(addr.wrapping_add(3), b3)
    }

    /// Restore the post-reset state. The no-op default suits stateless
    /// devices, or those whose registers are all reset by a bus write.
    fn reset(&mut self) {}

    /// Advance simulated time by `delta` cycles. Called exactly once per
    /// synchronization point with the true delta since the last `tick`, and
    /// never while the device is `gated()`.
    fn tick(&mut self, _delta: u64) {}

    /// A short diagnostic name for this device.
    fn name(&self) -> &'static str {
        ""
    }

    /// Audit hook (boards-roadmap Phase 0): `"latch"` for pure
    /// register-file windows with no behavior behind them,
    /// `"behavioral"` for everything else. The default suits
    /// hand-written devices; `RegisterFile` forwards its `Behavior`.
    fn behavior_kind(&self) -> &'static str {
        "behavioral"
    }

    /// Host-side output channel: bytes this device emitted since the last
    /// drain (e.g. UART transmissions). The machine never touches this; tools
    /// (CLI, tests, a future debugger) call it to observe what the firmware
    /// sent. The no-op default lets non-emitting devices opt out.
    fn drain_output(&mut self) -> Vec<u8> {
        Vec::new()
    }

    /// Host stimulus: set the device's externally-visible input level to
    /// `value` (e.g. GPIO input pins, future UART RX). Delivered through the
    /// same channel so a debugger can inject signals between steps. The no-op
    /// default lets devices without host inputs opt out.
    fn drive_inputs(&mut self, _value: u32) {}

    /// Co-simulation: the mode of GPIO `pin` (see [`GpioPinMode`]).
    /// The `None` default lets non-GPIO devices opt out.
    fn gpio_mode(&self, _pin: u8) -> Option<GpioPinMode> {
        None
    }

    /// Co-simulation: the externally-visible level of GPIO `pin`: the output
    /// latch for driven pins, the host-driven level for inputs. The `None`
    /// default lets non-GPIO devices opt out.
    fn gpio_level(&self, _pin: u8) -> Option<bool> {
        None
    }

    /// Native ADC resolution in bits for co-simulation voltage scaling.
    fn adc_resolution_bits(&self) -> u8 {
        12
    }
}

/// Co-simulation pin modes, shared by every GPIO flavor (generic, F1, F4).
/// The discriminants are the C ABI mode codes (`VIOARM_MODE_*`); new modes
/// append at the end so the wire stays backward compatible.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum GpioPinMode {
    /// Digital input, no pull.
    InputFloating = 0,
    /// Digital input with pull-up.
    InputPullUp = 1,
    /// Digital input with pull-down.
    InputPullDown = 2,
    /// Analog (ADC/DAC): never driven by the digital shim.
    Analog = 3,
    /// Push-pull output: the shim drives `{level, STRONG}`.
    OutputPushPull = 4,
    /// Open-drain output.
    OutputOpenDrain = 5,
    /// Alternate-function push-pull.
    AlternatePushPull = 6,
    /// Alternate-function open-drain.
    AlternateOpenDrain = 7,
}

impl GpioPinMode {
    /// Whether firmware (not the host) drives this pin on the net.
    #[must_use]
    pub const fn is_driven(self) -> bool {
        matches!(
            self,
            Self::OutputPushPull
                | Self::OutputOpenDrain
                | Self::AlternatePushPull
                | Self::AlternateOpenDrain
        )
    }
}

/// A device that raises one or more interrupt lines observed by the NVIC.
///
/// The handshake is deterministic and strictly two-phase, mirroring the
/// recommended hardware protocol:
///
/// 1. **peek** — `pending()` reports which lines are latched and must have no
///    side effects; the NVIC may call it repeatedly while arbitrating.
/// 2. **take** — after the NVIC decides which line to service (lowest vector
///    number wins on ARMv6-M), `acknowledge()` clears that source's latch so
///    the identical request is not delivered twice.
pub trait InterruptSource: Peripheral {
    /// The ARMv6-M exception number this device raises when its line is
    /// pending: 15 for the system tick, 16..=47 for external IRQ 0..=31.
    /// `None` (the default) means the device never interrupts.
    fn exception_number(&self) -> Option<u8> {
        None
    }

    /// Bit `L` set == interrupt line `L` is latched pending right now. The
    /// default of "no lines" lets a purely memory-mapped device opt out.
    fn pending(&self) -> u32 {
        0
    }

    /// Acknowledge (clear) the latched `lines` the NVIC is taking. Lines the
    /// NVIC is not taking stay pending. The default clears nothing.
    fn acknowledge(&mut self, _lines: u32) {}

    /// Which device-local lines the device can raise, as a bitmask of line
    /// indices (bit `L` set == line `L` exists). A device that raises one NVIC
    /// line keeps the default of a single line; a controller that raises one
    /// NVIC line per channel (the F1 DMA) reports its full set so the NVIC
    /// acknowledges the right line when it takes an exception.
    fn lines(&self) -> u32 {
        1
    }

    /// The exception number raised when device-local `line` is taken.
    ///
    /// Most devices raise one line, so the default maps `line` onto
    /// `exception_number() + line`. A controller whose lines are *not*
    /// consecutive — the F4 DMA1 puts streams 0..=6 on IRQ 11..=17 but stream
    /// 7 on IRQ 47 — overrides this per line.
    fn exception_for_line(&self, line: u32) -> Option<u8> {
        self.exception_number()
            .map(|base| base.wrapping_add(u8::try_from(line).unwrap_or(u8::MAX)))
    }
}

/// The lowest set bit index of `lines` — the NVIC's fixed-priority
/// arbitration picks the vector with the lowest number.
#[must_use]
pub const fn lowest_pending(lines: u32) -> Option<u32> {
    if lines == 0 {
        None
    } else {
        Some(lines.trailing_zeros())
    }
}

/// A device that reads as zero and discards writes: the "no peripheral
/// implemented" standby, mirroring zero-writes-ignored windows on many parts.
#[derive(Clone, Copy, Debug, Default)]
pub struct NullDevice {
    ranges: [Region; 1],
}

impl NullDevice {
    /// A null device covering one region.
    #[must_use]
    pub const fn new(region: Region) -> Self {
        Self { ranges: [region] }
    }
}

impl Peripheral for NullDevice {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, _addr: u32) -> Result<u8, BusError> {
        Ok(0)
    }

    fn write(&mut self, _addr: u32, _val: u8) -> Result<(), BusError> {
        Ok(())
    }

    fn name(&self) -> &'static str {
        "null"
    }
}

impl InterruptSource for NullDevice {}

#[cfg(test)]
mod tests {
    use super::lowest_pending;

    #[test]
    fn lowest_pending_selects_min_line() {
        assert_eq!(lowest_pending(0), None);
        assert_eq!(lowest_pending(1 << 3), Some(3));
        assert_eq!(lowest_pending(0x8000_0000), Some(31));
        assert_eq!(lowest_pending(0b1010), Some(1));
    }
}
