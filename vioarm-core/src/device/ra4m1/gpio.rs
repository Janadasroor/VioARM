//! Renesas RA4M1 `PORT0..PORT9` (`0x4004_0000..0x4004_0140`), `PFS`
//! (`0x4004_0800`), and `PMISC` (`0x4004_0D00`) GPIO / pin-mux models.
//!
//! - 32-bit `PCNTR1` (`0x00`): `PDR[15:0]` (direction: 1=out, 0=in) and
//!   `PODR[31:16]` (output data).
//! - 32-bit `PCNTR2` (`0x04`): `PIDR[15:0]` (live pin input state: driven
//!   output or external SPICE/host input) and `EIDR[31:16]`.
//! - 32-bit `PCNTR3` (`0x08`): `POSR[15:0]` (W1S `PODR`) and `PORR[31:16]`
//!   (W1C `PODR`).
//! - 32-bit `PCNTR4` (`0x0C`): `EOSR[15:0]` and `EORR[31:16]`.
//! - `PFS` (`PmnPFS` at `0x4004_0800 + port * 0x40 + pin * 4`) stays coherent
//!   with `PDR`/`PODR`/`PIDR` and tracks peripheral mux (`PMR` bit 16,
//!   `PSEL` bits `[28:24]`) so `GPT` PWM outputs drive pins directly.
//! - Co-sim port mapping: `PORT0` -> `"gpioa"`, `PORT1` -> `"gpiob"`
//!   (`PB11` = `P111` = Arduino UNO R4 Minima `D13` / `LED_BUILTIN`),
//!   `PORT3` -> `"gpioc"`, `PORT4` -> `"gpiod"`.

use crate::device::ra4m1::merge_byte;
use crate::device::{GpioPinMode, InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

const PORT_BASE: u32 = 0x4004_0000;
const PORT_STRIDE: u32 = 0x20;
const PFS_BASE: u32 = 0x4004_0800;
const PFS_SIZE: u32 = 0x0500;
const PMISC_BASE: u32 = 0x4004_0D00;
const PMISC_SIZE: u32 = 0x0010;

/// Shared state across `PORT0..PORT9`, `PFS`, `PMISC`, and `GPT` PWM pins.
#[derive(Debug)]
pub struct Ra4m1GpioState {
    /// Direction registers (`PDR`) per port.
    pub pdr: [u16; 10],
    /// Output data registers (`PODR`) per port.
    pub podr: [u16; 10],
    /// Event output data registers (`EIDR`/`EOSR`/`EORR`) per port.
    pub eodr: [u16; 10],
    /// External host/SPICE input levels per port.
    pub ext_in: [u16; 10],
    /// Pin Function Select (`PmnPFS`) registers.
    pub pfs: [[u32; 16]; 10],
    /// Peripheral-driven output enable mask (e.g. GPT PWM).
    pub periph_oe: [u16; 10],
    /// Peripheral-driven output level (e.g. GPT PWM).
    pub periph_out: [u16; 10],
    /// `PMISC.PWPR` write-protect register.
    pub pwpr: u8,
}

impl Default for Ra4m1GpioState {
    fn default() -> Self {
        Self::new()
    }
}

impl Ra4m1GpioState {
    /// Allocate shared RA4M1 GPIO state with SVD reset defaults.
    #[must_use]
    pub fn new() -> Self {
        let mut pfs = [[0u32; 16]; 10];
        // SWD pins default to peripheral mode per R7FA4M1AB SVD
        pfs[1][8] = 0x0001_0010;
        pfs[1][9] = 0x0001_0000;
        pfs[1][10] = 0x0001_0010;
        pfs[2][1] = 0x0000_0010;
        pfs[3][0] = 0x0001_0010; // SWCLK (R7FA4M1AB.svd)
        pfs[9][14] = 0x0001_0000;
        pfs[9][15] = 0x0001_0000;
        Self {
            pdr: [0; 10],
            podr: [0; 10],
            eodr: [0; 10],
            ext_in: [0; 10],
            pfs,
            periph_oe: [0; 10],
            periph_out: [0; 10],
            pwpr: 0x80, // B0WI = 1, PFSWE = 0
        }
    }

    /// Wrap in `Arc<Mutex<...>>` for sharing across ports, PFS, and timers.
    #[must_use]
    pub fn shared() -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self::new()))
    }

    /// Effective output-enable mask for `port` (GPIO outputs OR peripheral outputs).
    #[must_use]
    pub fn effective_oe(&self, port: usize) -> u16 {
        self.pdr[port] | self.periph_oe[port]
    }

    /// Effective output level for `port` (peripheral overrides GPIO when active).
    #[must_use]
    pub fn effective_out(&self, port: usize) -> u16 {
        let poe = self.periph_oe[port];
        (self.podr[port] & !poe) | (self.periph_out[port] & poe)
    }

    /// Effective `PIDR` readback for `port`.
    #[must_use]
    pub fn pidr(&self, port: usize) -> u16 {
        let oe = self.effective_oe(port);
        (self.effective_out(port) & oe) | (self.ext_in[port] & !oe)
    }

    /// Drive a peripheral output (such as GPT PWM) on `(port, pin)` if muxed.
    pub fn set_periph_pin(&mut self, port: usize, pin: u8, active: bool, high: bool) {
        if port >= 10 || pin >= 16 {
            return;
        }
        let bit = 1u16 << pin;
        if active {
            self.periph_oe[port] |= bit;
            if high {
                self.periph_out[port] |= bit;
            } else {
                self.periph_out[port] &= !bit;
            }
        } else {
            self.periph_oe[port] &= !bit;
            self.periph_out[port] &= !bit;
        }
    }
}

/// One Renesas RA4M1 GPIO port (`PORT0..PORT9`).
#[derive(Debug)]
pub struct Ra4m1Port {
    ranges: [Region; 1],
    port: usize,
    base: u32,
    name: &'static str,
    state: Arc<Mutex<Ra4m1GpioState>>,
}

impl Ra4m1Port {
    /// Mount `PORTn` (`0..=9`).
    #[must_use]
    pub fn new(port: usize, state: Arc<Mutex<Ra4m1GpioState>>) -> Self {
        let base = PORT_BASE + (port as u32) * PORT_STRIDE;
        let name = match port {
            0 => "gpioa",
            1 => "gpiob",
            2 => "port2",
            3 => "gpioc",
            4 => "gpiod",
            5 => "port5",
            6 => "port6",
            7 => "port7",
            8 => "port8",
            _ => "port9",
        };
        Self {
            ranges: [Region::new(base, PORT_STRIDE)],
            port,
            base,
            name,
            state,
        }
    }
}

impl Peripheral for Ra4m1Port {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let word = match reg {
            0x00 => u32::from(st.pdr[self.port]) | (u32::from(st.podr[self.port]) << 16),
            0x04 => u32::from(st.pidr(self.port)) | (u32::from(st.eodr[self.port]) << 16),
            0x0C if matches!(self.port, 1..=4) => u32::from(st.eodr[self.port]),
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let p = self.port;
        match reg {
            0x00 => {
                let cur = u32::from(st.pdr[p]) | (u32::from(st.podr[p]) << 16);
                let next = merge_byte(cur, val, shift);
                st.pdr[p] = (next & 0xFFFF) as u16;
                st.podr[p] = ((next >> 16) & 0xFFFF) as u16;
            }
            0x08 => {
                // PCNTR3: [15:0] = POSR (set PODR), [31:16] = PORR (clear PODR)
                let lane = u32::from(val) << shift;
                let set_bits = (lane & 0xFFFF) as u16;
                let clr_bits = ((lane >> 16) & 0xFFFF) as u16;
                st.podr[p] |= set_bits;
                st.podr[p] &= !clr_bits;
            }
            0x0C => {
                // PCNTR4: [15:0] = EOSR (set), [31:16] = EORR (clear)
                let lane = u32::from(val) << shift;
                let set_bits = (lane & 0xFFFF) as u16;
                let clr_bits = ((lane >> 16) & 0xFFFF) as u16;
                st.eodr[p] |= set_bits;
                st.eodr[p] &= !clr_bits;
            }
            _ => {}
        }
        Ok(())
    }

    fn read_u16(&mut self, addr: u32) -> Result<u16, BusError> {
        // Per R7FA4M1AB.svd 16-bit aliases: PODR=0x00, PDR=0x02, EIDR=0x04, PIDR=0x06
        let off = addr.wrapping_sub(self.base);
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let p = self.port;
        Ok(match off {
            0x00 => st.podr[p],
            0x02 => st.pdr[p],
            0x04 => st.eodr[p],
            0x06 => st.pidr(p),
            _ => 0,
        })
    }

    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusError> {
        // Per R7FA4M1AB.svd 16-bit aliases: PODR=0x00, PDR=0x02, PORR=0x08, POSR=0x0A, EORR=0x0C, EOSR=0x0E
        let off = addr.wrapping_sub(self.base);
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let p = self.port;
        match off {
            0x00 => st.podr[p] = val,
            0x02 => st.pdr[p] = val,
            0x08 => st.podr[p] &= !val,
            0x0A => st.podr[p] |= val,
            0x0C => st.eodr[p] &= !val,
            0x0E => st.eodr[p] |= val,
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.pdr[self.port] = 0;
        st.podr[self.port] = 0;
        st.eodr[self.port] = 0;
        st.periph_oe[self.port] = 0;
        st.periph_out[self.port] = 0;
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn gpio_mode(&self, pin: u8) -> Option<GpioPinMode> {
        if pin >= 16 {
            return None;
        }
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let bit = 1u16 << pin;
        if (st.effective_oe(self.port) & bit) != 0 {
            Some(GpioPinMode::OutputPushPull)
        } else {
            Some(GpioPinMode::InputFloating)
        }
    }

    fn gpio_level(&self, pin: u8) -> Option<bool> {
        if pin >= 16 {
            return None;
        }
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let bit = 1u16 << pin;
        Some((st.pidr(self.port) & bit) != 0)
    }

    fn drive_inputs(&mut self, value: u32) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.ext_in[self.port] = (value & 0xFFFF) as u16;
    }
}

/// Renesas RA4M1 `PFS` (`0x4004_0800`) Pin Function Select register bank.
#[derive(Debug)]
pub struct Ra4m1Pfs {
    ranges: [Region; 1],
    state: Arc<Mutex<Ra4m1GpioState>>,
}

impl Ra4m1Pfs {
    /// Mount `PFS` at `0x4004_0800`.
    #[must_use]
    pub fn new(state: Arc<Mutex<Ra4m1GpioState>>) -> Self {
        Self {
            ranges: [Region::new(PFS_BASE, PFS_SIZE)],
            state,
        }
    }
}

impl Peripheral for Ra4m1Pfs {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(PFS_BASE);
        let reg = off & !3;
        let lane = off & 3;
        let port = (reg / 0x40) as usize;
        let pin = ((reg % 0x40) / 4) as usize;
        if port >= 10 || pin >= 16 {
            return Ok(0);
        }
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let bit = 1u16 << pin;
        let mut word = st.pfs[port][pin] & !0x7;
        if (st.podr[port] & bit) != 0 {
            word |= 1 << 0; // PODR
        }
        if (st.pidr(port) & bit) != 0 {
            word |= 1 << 1; // PIDR
        }
        if (st.pdr[port] & bit) != 0 {
            word |= 1 << 2; // PDR
        }
        // Per R7FA4M1AB.svd: 8-bit PmnPFS_BY at +0x03 accesses bits [7:0] (NCODR..PODR).
        let shift = if lane == 3 { 0 } else { lane * 8 };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn read_u16(&mut self, addr: u32) -> Result<u16, BusError> {
        let off = addr.wrapping_sub(PFS_BASE);
        let reg = off & !3;
        let lane = off & 3;
        let port = (reg / 0x40) as usize;
        let pin = ((reg % 0x40) / 4) as usize;
        if port >= 10 || pin >= 16 {
            return Ok(0);
        }
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let bit = 1u16 << pin;
        let mut word = st.pfs[port][pin] & !0x7;
        if (st.podr[port] & bit) != 0 {
            word |= 1 << 0;
        }
        if (st.pidr(port) & bit) != 0 {
            word |= 1 << 1;
        }
        if (st.pdr[port] & bit) != 0 {
            word |= 1 << 2;
        }
        // Per R7FA4M1AB.svd: 16-bit PmnPFS_HA at +0x02 accesses bits [15:0].
        if lane == 2 {
            Ok((word & 0xFFFF) as u16)
        } else {
            Ok(((word >> (lane * 8)) & 0xFFFF) as u16)
        }
    }

    fn read_u32(&mut self, addr: u32) -> Result<u32, BusError> {
        let off = addr.wrapping_sub(PFS_BASE);
        let reg = off & !3;
        let port = (reg / 0x40) as usize;
        let pin = ((reg % 0x40) / 4) as usize;
        if port >= 10 || pin >= 16 {
            return Ok(0);
        }
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let bit = 1u16 << pin;
        let mut word = st.pfs[port][pin] & !0x7;
        if (st.podr[port] & bit) != 0 {
            word |= 1 << 0;
        }
        if (st.pidr(port) & bit) != 0 {
            word |= 1 << 1;
        }
        if (st.pdr[port] & bit) != 0 {
            word |= 1 << 2;
        }
        Ok(word)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(PFS_BASE);
        let reg = off & !3;
        let lane = off & 3;
        let port = (reg / 0x40) as usize;
        let pin = ((reg % 0x40) / 4) as usize;
        if port >= 10 || pin >= 16 {
            return Ok(());
        }
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if (st.pwpr & (1 << 6)) == 0 {
            return Ok(());
        }
        // Per R7FA4M1AB.svd: 8-bit PmnPFS_BY at +0x03 writes bits [7:0].
        let shift = if lane == 3 { 0 } else { lane * 8 };
        let next = merge_byte(st.pfs[port][pin], val, shift);
        st.pfs[port][pin] = next;
        if shift == 0 {
            let bit = 1u16 << pin;
            if (next & (1 << 0)) != 0 {
                st.podr[port] |= bit;
            } else {
                st.podr[port] &= !bit;
            }
            if (next & (1 << 2)) != 0 {
                st.pdr[port] |= bit;
            } else {
                st.pdr[port] &= !bit;
            }
        }
        Ok(())
    }

    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusError> {
        let off = addr.wrapping_sub(PFS_BASE);
        let reg = off & !3;
        let lane = off & 3;
        let port = (reg / 0x40) as usize;
        let pin = ((reg % 0x40) / 4) as usize;
        if port >= 10 || pin >= 16 {
            return Ok(());
        }
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if (st.pwpr & (1 << 6)) == 0 {
            return Ok(());
        }
        // Per R7FA4M1AB.svd: 16-bit PmnPFS_HA at +0x02 (and LE lane 0) writes bits [15:0].
        let next = if lane == 2 || lane == 0 {
            (st.pfs[port][pin] & 0xFFFF_0000) | u32::from(val)
        } else {
            (st.pfs[port][pin] & 0x0000_FFFF) | (u32::from(val) << 16)
        };
        st.pfs[port][pin] = next;
        if lane == 2 || lane == 0 {
            let bit = 1u16 << pin;
            if (next & (1 << 0)) != 0 {
                st.podr[port] |= bit;
            } else {
                st.podr[port] &= !bit;
            }
            if (next & (1 << 2)) != 0 {
                st.pdr[port] |= bit;
            } else {
                st.pdr[port] &= !bit;
            }
        }
        Ok(())
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusError> {
        let off = addr.wrapping_sub(PFS_BASE);
        let reg = off & !3;
        let port = (reg / 0x40) as usize;
        let pin = ((reg % 0x40) / 4) as usize;
        if port >= 10 || pin >= 16 {
            return Ok(());
        }
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if (st.pwpr & (1 << 6)) == 0 {
            return Ok(());
        }
        st.pfs[port][pin] = val;
        let bit = 1u16 << pin;
        if (val & (1 << 0)) != 0 {
            st.podr[port] |= bit;
        } else {
            st.podr[port] &= !bit;
        }
        if (val & (1 << 2)) != 0 {
            st.pdr[port] |= bit;
        } else {
            st.pdr[port] &= !bit;
        }
        Ok(())
    }

    fn reset(&mut self) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        *st = Ra4m1GpioState::new();
    }

    fn name(&self) -> &'static str {
        "pfs"
    }
}

/// Renesas RA4M1 `PMISC` (`0x4004_0D00`) write-protect register (`PWPR` at `0x03`).
#[derive(Debug)]
pub struct Ra4m1Pmisc {
    ranges: [Region; 1],
    state: Arc<Mutex<Ra4m1GpioState>>,
}

impl Ra4m1Pmisc {
    /// Mount `PMISC` at `0x4004_0D00`.
    #[must_use]
    pub fn new(state: Arc<Mutex<Ra4m1GpioState>>) -> Self {
        Self {
            ranges: [Region::new(PMISC_BASE, PMISC_SIZE)],
            state,
        }
    }
}

impl Peripheral for Ra4m1Pmisc {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(PMISC_BASE);
        if off == 0x03 {
            let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            return Ok(st.pwpr);
        }
        Ok(0)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(PMISC_BASE);
        if off == 0x03 {
            let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            // Per RA4M1 HM §19.2.6: B0WI (bit 7) must be 0 before PFSWE (bit 6) can change
            let b0wi_new = val & 0x80;
            let pfswe = if (st.pwpr & 0x80) == 0 {
                val & 0x40
            } else {
                st.pwpr & 0x40
            };
            st.pwpr = b0wi_new | pfswe;
        }
        Ok(())
    }

    fn reset(&mut self) {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.pwpr = 0x80;
    }

    fn name(&self) -> &'static str {
        "pmisc"
    }
}

impl InterruptSource for Ra4m1Port {}
impl InterruptSource for Ra4m1Pfs {}
impl InterruptSource for Ra4m1Pmisc {}
