//! Nordic nRF52840 `P0` (`0x5000_0000`), `P1` (`0x5000_0300`), and `GPIOTE`
//! (`0x4000_6000`, IRQ 6).
//!
//! nRF52840 exposes 48 GPIO pins (`P0.00..P0.31` and `P1.00..P1.15`):
//! - Co-simulation Port A (`"gpioa"`): `P0.00..P0.15` (Nano 33 BLE / DK LED `P0.13` = `PA13`)
//! - Co-simulation Port B (`"gpiob"`): `P0.16..P0.31`
//! - Co-simulation Port C (`"gpioc"`): `P1.00..P1.15` (Feather nRF52840 LED `P1.15` = `PC15`)
//!
//! Also supports `PWM0..3` live pin ownership (`pwm_en` / `pwm_out`) and
//! `GPIOTE` 8-channel `TASKS_OUT/SET/CLR` + `EVENTS_IN[0..7]` edge interrupts.

use crate::device::nrf52::merge_byte;
use crate::device::{GpioPinMode, InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// Total user GPIO pins on nRF52840 (`32` on P0 + `16` on P1).
pub const NUM_GPIOS: usize = 48;

const PIN_CNF_RESET: u32 = 0x0000_0002; // Input disconnected

/// Shared state across `P0`, `P1`, `GPIOTE`, and `PWM0..3`.
#[derive(Debug)]
pub struct Nrf52GpioState {
    /// Output latches: `[0]` = P0 (32 bits), `[1]` = P1 (16 bits).
    pub out: [u32; 2],
    /// Direction bits (`1` = output): `[0]` = P0, `[1]` = P1.
    pub dir: [u32; 2],
    /// Host/SPICE externally driven inputs: `[0]` = P0, `[1]` = P1.
    pub host_in: [u32; 2],
    /// Per-pin `PIN_CNF[0..47]`.
    pub pin_cnf: [u32; NUM_GPIOS],
    /// PWM ownership mask (`1` = driven by `PWM0..3`): `[0]` = P0, `[1]` = P1.
    pub pwm_en: [u32; 2],
    /// Live PWM output level: `[0]` = P0, `[1]` = P1.
    pub pwm_out: [u32; 2],
    /// GPIOTE `CONFIG[0..7]`.
    pub gpiote_cfg: [u32; 8],
    /// `P0.LATCH` / `P1.LATCH` (W1C) set when `PIN_CNF.SENSE` matches.
    pub latch: [u32; 2],
    /// `P0.DETECTMODE` / `P1.DETECTMODE`.
    pub detectmode: [u32; 2],
    /// GPIOTE `EVENTS_IN[0..7]`.
    pub gpiote_ev_in: [u32; 8],
    /// GPIOTE `EVENTS_PORT` (`0x17C`).
    pub gpiote_ev_port: u32,
    /// Previous effective input state for GPIOTE edge detection.
    prev_in: [u32; 2],
}

impl Default for Nrf52GpioState {
    fn default() -> Self {
        Self::new()
    }
}

impl Nrf52GpioState {
    /// Freshly reset nRF52840 GPIO state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            out: [0; 2],
            dir: [0; 2],
            host_in: [0; 2],
            pin_cnf: [PIN_CNF_RESET; NUM_GPIOS],
            pwm_en: [0; 2],
            pwm_out: [0; 2],
            latch: [0; 2],
            detectmode: [0; 2],
            gpiote_cfg: [0; 8],
            gpiote_ev_in: [0; 8],
            gpiote_ev_port: 0,
            prev_in: [0; 2],
        }
    }

    /// Create a shared handle.
    #[must_use]
    pub fn shared() -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self::new()))
    }

    /// Reset to power-on state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Update PWM ownership and live output level for absolute pin `0..48`
    /// (`0..31` = P0.0..P0.31, `32..47` = P1.0..P1.15).
    pub fn set_pwm_pin(&mut self, abs_pin: usize, enabled: bool, high: bool) {
        if abs_pin >= NUM_GPIOS {
            return;
        }
        let port = abs_pin / 32;
        let bit = 1u32 << (abs_pin % 32);
        if enabled {
            self.pwm_en[port] |= bit;
            if high {
                self.pwm_out[port] |= bit;
            } else {
                self.pwm_out[port] &= !bit;
            }
        } else {
            self.pwm_en[port] &= !bit;
        }
    }

    /// Effective mode of absolute pin `0..48`.
    #[must_use]
    pub fn pin_mode(&self, abs_pin: usize) -> Option<GpioPinMode> {
        if abs_pin >= NUM_GPIOS {
            return None;
        }
        let port = abs_pin / 32;
        let bit = 1u32 << (abs_pin % 32);
        if (self.pwm_en[port] & bit) != 0 {
            return Some(GpioPinMode::AlternatePushPull);
        }
        let cnf = self.pin_cnf[abs_pin];
        if (self.dir[port] & bit) != 0 || (cnf & 1) != 0 {
            return Some(GpioPinMode::OutputPushPull);
        }
        let pull = (cnf >> 2) & 3;
        Some(match pull {
            1 => GpioPinMode::InputPullDown,
            3 => GpioPinMode::InputPullUp,
            _ => GpioPinMode::InputFloating,
        })
    }

    /// Effective logic level of absolute pin `0..48`.
    #[must_use]
    pub fn pin_level(&self, abs_pin: usize) -> Option<bool> {
        if abs_pin >= NUM_GPIOS {
            return None;
        }
        let port = abs_pin / 32;
        let bit = 1u32 << (abs_pin % 32);
        if (self.pwm_en[port] & bit) != 0 {
            return Some((self.pwm_out[port] & bit) != 0);
        }
        if (self.dir[port] & bit) != 0 || (self.pin_cnf[abs_pin] & 1) != 0 {
            return Some((self.out[port] & bit) != 0);
        }
        // INPUT bit 1 == 0 means input buffer connected.
        if (self.pin_cnf[abs_pin] & 2) == 0 {
            Some((self.host_in[port] & bit) != 0)
        } else {
            Some(false)
        }
    }

    /// Full 32-bit `IN` word for `port` (`0` = P0, `1` = P1).
    #[must_use]
    pub fn in_word(&self, port: usize) -> u32 {
        let count = if port == 0 { 32 } else { 16 };
        let mut word = 0u32;
        for i in 0..count {
            if self.pin_level(port * 32 + i).unwrap_or(false) {
                word |= 1u32 << i;
            }
        }
        word
    }

    /// Update a 16-bit slice of host inputs (`port_idx`: 0=P0.0..15, 1=P0.16..31, 2=P1.0..15).
    pub fn set_host_slice(&mut self, cosim_port: usize, mask: u32) {
        match cosim_port {
            0 => self.host_in[0] = (self.host_in[0] & 0xFFFF_0000) | (mask & 0xFFFF),
            1 => self.host_in[0] = (self.host_in[0] & 0x0000_FFFF) | ((mask & 0xFFFF) << 16),
            2 => self.host_in[1] = mask & 0xFFFF,
            _ => {}
        }
        self.update_gpiote_edges();
    }

    /// Evaluate GPIOTE event channels `0..7` for LoToHi / HiToLo / Toggle transitions.
    pub fn update_gpiote_edges(&mut self) {
        let cur = [self.in_word(0), self.in_word(1)];
        let rising = [cur[0] & !self.prev_in[0], cur[1] & !self.prev_in[1]];
        let falling = [!cur[0] & self.prev_in[0], !cur[1] & self.prev_in[1]];
        self.prev_in = cur;
        for ch in 0..8 {
            let cfg = self.gpiote_cfg[ch];
            if (cfg & 3) != 1 {
                continue; // MODE != Event
            }
            let psel = ((cfg >> 8) & 0x1F) as usize;
            let port = ((cfg >> 13) & 1) as usize;
            let pol = (cfg >> 16) & 3;
            let bit = 1u32 << psel;
            let hit = match pol {
                1 => (rising[port] & bit) != 0,
                2 => (falling[port] & bit) != 0,
                3 => ((rising[port] | falling[port]) & bit) != 0,
                _ => false,
            };
            if hit {
                self.gpiote_ev_in[ch] = 1;
            }
        }
        // Evaluate PIN_CNF.SENSE[17:16] (2=High, 3=Low) -> LATCH + GPIOTE.EVENTS_PORT
        for pin in 0..NUM_GPIOS {
            let sense = (self.pin_cnf[pin] >> 16) & 3;
            if sense < 2 {
                continue;
            }
            let port = pin / 32;
            let bit = 1u32 << (pin % 32);
            let high = (cur[port] & bit) != 0;
            if (sense == 2 && high) || (sense == 3 && !high) {
                self.latch[port] |= bit;
                self.gpiote_ev_port = 1;
            }
        }
    }
}

// ============================================================================
// P0 (0x5000_0000..0x5000_0800) & P1 (0x5000_0800..0x5000_0B00)
// ============================================================================

const OFF_OUT: u32 = 0x504;
const OFF_OUTSET: u32 = 0x508;
const OFF_OUTCLR: u32 = 0x50C;
const OFF_IN: u32 = 0x510;
const OFF_DIR: u32 = 0x514;
const OFF_DIRSET: u32 = 0x518;
const OFF_DIRCLR: u32 = 0x51C;
const OFF_LATCH: u32 = 0x520;
const OFF_DETECTMODE: u32 = 0x524;
const OFF_PIN_CNF_BASE: u32 = 0x700;

/// Nordic nRF52840 GPIO port (`P0` or `P1`).
///
/// `P0` is exposed to co-sim as `"gpioa"` (`P0.00..P0.15`); `P1` is exposed as
/// `"gpioc"` (`P1.00..P1.15`). `P0HighBridge` exposes `P0.16..P0.31` as `"gpiob"`.
#[derive(Debug)]
pub struct Nrf52GpioPort {
    ranges: [Region; 1],
    logical_base: u32,
    port: usize,
    state: Arc<Mutex<Nrf52GpioState>>,
}

impl Nrf52GpioPort {
    /// Mount `P0` (`0x5000_0000..0x5000_0800`).
    #[must_use]
    pub fn p0(state: Arc<Mutex<Nrf52GpioState>>) -> Self {
        Self {
            ranges: [Region::new(0x5000_0000, 0x0800)],
            logical_base: 0x5000_0000,
            port: 0,
            state,
        }
    }

    /// Mount `P1` (`0x5000_0800..0x5000_0B00`, logical base `0x5000_0300`).
    #[must_use]
    pub fn p1(state: Arc<Mutex<Nrf52GpioState>>) -> Self {
        Self {
            ranges: [Region::new(0x5000_0800, 0x0300)],
            logical_base: 0x5000_0300,
            port: 1,
            state,
        }
    }

    fn port_mask(&self) -> u32 {
        if self.port == 0 {
            0xFFFF_FFFF
        } else {
            0x0000_FFFF
        }
    }
}

impl Peripheral for Nrf52GpioPort {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(self.logical_base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let st = self.state.lock().unwrap();
        let count = if self.port == 0 { 32 } else { 16 };
        let word = match reg {
            OFF_OUT | OFF_OUTSET | OFF_OUTCLR => st.out[self.port],
            OFF_IN => st.in_word(self.port),
            OFF_DIR | OFF_DIRSET | OFF_DIRCLR => st.dir[self.port],
            OFF_LATCH => st.latch[self.port],
            OFF_DETECTMODE => st.detectmode[self.port],
            r if (OFF_PIN_CNF_BASE..OFF_PIN_CNF_BASE + count * 4).contains(&r) => {
                let pin = ((r - OFF_PIN_CNF_BASE) / 4) as usize;
                st.pin_cnf[self.port * 32 + pin]
            }
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(self.logical_base);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = (u32::from(val) << shift) & self.port_mask();
        let lane_mask = (0xFFu32 << shift) & self.port_mask();
        let count = if self.port == 0 { 32 } else { 16 };
        let mut st = self.state.lock().unwrap();
        match reg {
            OFF_OUT => {
                st.out[self.port] = (st.out[self.port] & !lane_mask) | lane;
                st.update_gpiote_edges();
            }
            OFF_OUTSET => {
                st.out[self.port] |= lane;
                st.update_gpiote_edges();
            }
            OFF_OUTCLR => {
                st.out[self.port] &= !lane;
                st.update_gpiote_edges();
            }
            OFF_DIR => {
                st.dir[self.port] = (st.dir[self.port] & !lane_mask) | lane;
                for i in 0..count as usize {
                    let bit = 1u32 << i;
                    if (lane_mask & bit) != 0 {
                        let idx = self.port * 32 + i;
                        if (st.dir[self.port] & bit) != 0 {
                            st.pin_cnf[idx] |= 1;
                        } else {
                            st.pin_cnf[idx] &= !1;
                        }
                    }
                }
            }
            OFF_DIRSET => {
                st.dir[self.port] |= lane;
                for i in 0..count as usize {
                    if (lane & (1u32 << i)) != 0 {
                        st.pin_cnf[self.port * 32 + i] |= 1;
                    }
                }
            }
            OFF_DIRCLR => {
                st.dir[self.port] &= !lane;
                for i in 0..count as usize {
                    if (lane & (1u32 << i)) != 0 {
                        st.pin_cnf[self.port * 32 + i] &= !1;
                    }
                }
            }
            OFF_LATCH => {
                st.latch[self.port] &= !lane;
            }
            OFF_DETECTMODE => {
                st.detectmode[self.port] = merge_byte(st.detectmode[self.port], val, shift) & 1;
            }
            r if (OFF_PIN_CNF_BASE..OFF_PIN_CNF_BASE + count * 4).contains(&r) => {
                let pin = ((r - OFF_PIN_CNF_BASE) / 4) as usize;
                let idx = self.port * 32 + pin;
                st.pin_cnf[idx] = merge_byte(st.pin_cnf[idx], val, shift);
                if (st.pin_cnf[idx] & 1) != 0 {
                    st.dir[self.port] |= 1u32 << pin;
                } else {
                    st.dir[self.port] &= !(1u32 << pin);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        if self.port == 0 {
            self.state.lock().unwrap().reset();
        }
    }

    fn name(&self) -> &'static str {
        if self.port == 0 {
            "gpioa"
        } else {
            "gpioc"
        }
    }

    fn drive_inputs(&mut self, value: u32) {
        let slice = if self.port == 0 { 0 } else { 2 };
        self.state.lock().unwrap().set_host_slice(slice, value);
    }

    fn gpio_mode(&self, pin: u8) -> Option<GpioPinMode> {
        if pin >= 16 {
            return None;
        }
        let abs_pin = if self.port == 0 {
            usize::from(pin)
        } else {
            32 + usize::from(pin)
        };
        self.state.lock().unwrap().pin_mode(abs_pin)
    }

    fn gpio_level(&self, pin: u8) -> Option<bool> {
        if pin >= 16 {
            return None;
        }
        let abs_pin = if self.port == 0 {
            usize::from(pin)
        } else {
            32 + usize::from(pin)
        };
        self.state.lock().unwrap().pin_level(abs_pin)
    }
}

impl InterruptSource for Nrf52GpioPort {}

// ============================================================================
// GPIOTE (0x4000_6000, IRQ 6) — also exposes P0.16..P0.31 as co-sim "gpiob"
// ============================================================================

const GPIOTE_BASE: u32 = 0x4000_6000;

/// Nordic nRF52840 `GPIOTE` (`0x4000_6000`, IRQ 6), also bridging `P0.16..P0.31`
/// to co-simulation port `B` (`"gpiob"`).
#[derive(Debug)]
pub struct Nrf52Gpiote {
    ranges: [Region; 1],
    state: Arc<Mutex<Nrf52GpioState>>,
    inten: u32,
}

impl Nrf52Gpiote {
    /// Mount `GPIOTE` linked to `state`.
    #[must_use]
    pub fn new(state: Arc<Mutex<Nrf52GpioState>>) -> Self {
        Self {
            ranges: [Region::new(GPIOTE_BASE, 0x1000)],
            state,
            inten: 0,
        }
    }
}

impl Peripheral for Nrf52Gpiote {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(GPIOTE_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let st = self.state.lock().unwrap();
        let word = match reg {
            r if (0x100..0x120).contains(&r) => st.gpiote_ev_in[((r - 0x100) / 4) as usize],
            0x17C => st.gpiote_ev_port,
            0x304 | 0x308 => self.inten,
            r if (0x510..0x530).contains(&r) => st.gpiote_cfg[((r - 0x510) / 4) as usize],
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(GPIOTE_BASE);
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        let mut st = self.state.lock().unwrap();
        match reg {
            r if (0x000..0x020).contains(&r) && shift == 0 && (val & 1) != 0 => {
                // TASKS_OUT[ch]
                let ch = (r / 4) as usize;
                let cfg = st.gpiote_cfg[ch];
                if (cfg & 3) == 3 {
                    let psel = ((cfg >> 8) & 0x1F) as usize;
                    let port = ((cfg >> 13) & 1) as usize;
                    if port * 32 + psel < NUM_GPIOS {
                        let pol = (cfg >> 16) & 3;
                        let bit = 1u32 << psel;
                        match pol {
                            1 => st.out[port] |= bit,
                            2 => st.out[port] &= !bit,
                            3 => st.out[port] ^= bit,
                            _ => {}
                        }
                    }
                }
            }
            r if (0x030..0x050).contains(&r) && shift == 0 && (val & 1) != 0 => {
                let ch = ((r - 0x030) / 4) as usize;
                let cfg = st.gpiote_cfg[ch];
                if (cfg & 3) == 3 {
                    let psel = ((cfg >> 8) & 0x1F) as usize;
                    let port = ((cfg >> 13) & 1) as usize;
                    if port * 32 + psel < NUM_GPIOS {
                        st.out[port] |= 1u32 << psel;
                    }
                }
            }
            r if (0x060..0x080).contains(&r) && shift == 0 && (val & 1) != 0 => {
                let ch = ((r - 0x060) / 4) as usize;
                let cfg = st.gpiote_cfg[ch];
                if (cfg & 3) == 3 {
                    let psel = ((cfg >> 8) & 0x1F) as usize;
                    let port = ((cfg >> 13) & 1) as usize;
                    if port * 32 + psel < NUM_GPIOS {
                        st.out[port] &= !(1u32 << psel);
                    }
                }
            }
            r if (0x100..0x120).contains(&r) => {
                let ch = ((r - 0x100) / 4) as usize;
                st.gpiote_ev_in[ch] = merge_byte(st.gpiote_ev_in[ch], val, shift) & 1;
            }
            0x17C => st.gpiote_ev_port = merge_byte(st.gpiote_ev_port, val, shift) & 1,
            0x304 => self.inten |= lane,
            0x308 => self.inten &= !lane,
            r if (0x510..0x530).contains(&r) => {
                let ch = ((r - 0x510) / 4) as usize;
                st.gpiote_cfg[ch] = merge_byte(st.gpiote_cfg[ch], val, shift);
                let cfg = st.gpiote_cfg[ch];
                if (cfg & 3) == 3 && shift == 24 {
                    // MODE=Task: configure pin as output with OUTINIT
                    let psel = ((cfg >> 8) & 0x1F) as usize;
                    let port = ((cfg >> 13) & 1) as usize;
                    let abs_pin = port * 32 + psel;
                    if abs_pin < NUM_GPIOS {
                        let bit = 1u32 << psel;
                        st.dir[port] |= bit;
                        st.pin_cnf[abs_pin] |= 1;
                        if (cfg & (1 << 20)) != 0 {
                            st.out[port] |= bit;
                        } else {
                            st.out[port] &= !bit;
                        }
                    }
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.inten = 0;
    }

    fn name(&self) -> &'static str {
        // Exposes P0.16..P0.31 as co-sim port B.
        "gpiob"
    }

    fn drive_inputs(&mut self, value: u32) {
        self.state.lock().unwrap().set_host_slice(1, value);
    }

    fn gpio_mode(&self, pin: u8) -> Option<GpioPinMode> {
        if pin >= 16 {
            return None;
        }
        self.state.lock().unwrap().pin_mode(16 + usize::from(pin))
    }

    fn gpio_level(&self, pin: u8) -> Option<bool> {
        if pin >= 16 {
            return None;
        }
        self.state.lock().unwrap().pin_level(16 + usize::from(pin))
    }
}

impl InterruptSource for Nrf52Gpiote {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + 6) // IRQ 6 GPIOTE
    }

    fn pending(&self) -> u32 {
        let st = self.state.lock().unwrap();
        let mut raw = 0u32;
        for (ch, &ev) in st.gpiote_ev_in.iter().enumerate() {
            if ev != 0 {
                raw |= 1u32 << ch;
            }
        }
        if st.gpiote_ev_port != 0 {
            raw |= 1 << 31;
        }
        u32::from((raw & self.inten) != 0)
    }
}
