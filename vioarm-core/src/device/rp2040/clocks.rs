//! RP2040 `RESETS`, `XOSC`, `ROSC`, `PLL_SYS`, `PLL_USB`, and `CLOCKS`.
//!
//! Together these model the standard Raspberry Pi Pico clock bring-up:
//! 1. Release peripherals from reset via `RESETS.RESET` (normal or `_CLR`
//!    atomic alias); `RESETS.RESET_DONE` immediately reflects `!RESET`.
//! 2. Enable the 12 MHz crystal via `XOSC.CTRL` (`ENABLE = 0xFAB`);
//!    `XOSC.STATUS` reports `STABLE | ENABLED`.
//! 3. Configure `PLL_SYS` (`FBDIV_INT`, `PRIM`, `PWR`) — e.g. `12 MHz * 125 / (6 * 2) = 125 MHz`
//!    — and observe `PLL_SYS.CS.LOCK`.
//! 4. Switch `CLOCKS.CLK_SYS_CTRL` to aux (`SRC = 1, AUXSRC = 0`), updating
//!    `CLOCKS.CLK_SYS_SELECTED` and the shared [`ClockState`] (`sysclk_hz`)
//!    so `SysTick`, `TIMER`, and SPICE co-simulation run at the live PLL rate.

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::stm32::rcc::ClockState;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// Default Raspberry Pi Pico XOSC crystal frequency (12 MHz).
pub const RP2040_XOSC_HZ: u32 = 12_000_000;
/// Default RP2040 boot clock frequency before PLL bring-up (12 MHz nominal).
pub const RP2040_BOOT_HZ: u32 = 12_000_000;

/// Shared RP2040 clock tree state across `XOSC`, `PLL_SYS`, `PLL_USB`, and `CLOCKS`.
#[derive(Debug)]
pub struct Rp2040ClockTree {
    /// Shared VioARM CPU clock handle.
    pub clock: Arc<Mutex<ClockState>>,
    /// True on RP2350 (`CLK_REF_DIV`/`CLK_SYS_DIV` INT at bit 16, unity `0x1_0000`).
    pub is_rp2350: bool,
    /// External crystal oscillator rate (Hz).
    pub xosc_hz: u32,
    /// `PLL_SYS` locked output rate (Hz), `0` if powered down.
    pub pll_sys_hz: u32,
    /// `PLL_USB` locked output rate (Hz), `0` if powered down.
    pub pll_usb_hz: u32,
    /// `CLK_REF_CTRL` value (`SRC` bits 1:0).
    pub clk_ref_ctrl: u32,
    /// `CLK_REF_DIV` value (`INT` bits 9:8, reset `0x100` = 1).
    pub clk_ref_div: u32,
    /// `CLK_SYS_CTRL` value.
    pub clk_sys_ctrl: u32,
    /// `CLK_SYS_DIV` value (24.8 fixed point, reset `0x100` = 1.0).
    pub clk_sys_div: u32,
}

impl Rp2040ClockTree {
    /// Create a shared RP2040 clock tree linked to `clock`.
    #[must_use]
    pub fn shared(clock: Arc<Mutex<ClockState>>) -> Arc<Mutex<Self>> {
        Self::shared_with_variant(clock, false)
    }

    /// Create a shared RP2350 clock tree (`CLK_REF_DIV` / `CLK_SYS_DIV` INT at bit 16, unity `0x1_0000`).
    #[must_use]
    pub fn shared_rp2350(clock: Arc<Mutex<ClockState>>) -> Arc<Mutex<Self>> {
        Self::shared_with_variant(clock, true)
    }

    fn shared_with_variant(clock: Arc<Mutex<ClockState>>, is_rp2350: bool) -> Arc<Mutex<Self>> {
        {
            let mut c = clock.lock().unwrap();
            c.sysclk_hz = RP2040_BOOT_HZ;
            c.hse_hz = RP2040_XOSC_HZ;
            c.hsi_hz = RP2040_BOOT_HZ;
        }
        let div_reset = if is_rp2350 { 0x0001_0000 } else { 0x0000_0100 };
        Arc::new(Mutex::new(Self {
            clock,
            is_rp2350,
            xosc_hz: RP2040_XOSC_HZ,
            pll_sys_hz: 0,
            pll_usb_hz: 0,
            clk_ref_ctrl: 0,
            clk_ref_div: div_reset,
            clk_sys_ctrl: 0,
            clk_sys_div: div_reset,
        }))
    }

    /// Recompute `sysclk_hz` from `CLK_REF`, `CLK_SYS_CTRL`, `CLK_SYS_DIV`, and PLL rates.
    pub fn recompute(&self) {
        let ref_src = self.clk_ref_ctrl & 3;
        let ref_base = match ref_src {
            2 => self.xosc_hz,
            1 if self.pll_usb_hz > 0 => self.pll_usb_hz,
            _ => RP2040_BOOT_HZ,
        };
        let ref_div = if self.is_rp2350 {
            ((self.clk_ref_div >> 16) & 0xFF).max(1)
        } else {
            ((self.clk_ref_div >> 8) & 3).max(1)
        };
        let clk_ref_hz = (ref_base / ref_div).max(1);

        let src = self.clk_sys_ctrl & 1;
        let auxsrc = (self.clk_sys_ctrl >> 5) & 7;
        let base_hz = if src == 0 {
            clk_ref_hz
        } else {
            match auxsrc {
                0 if self.pll_sys_hz > 0 => self.pll_sys_hz,
                1 if self.pll_usb_hz > 0 => self.pll_usb_hz,
                2 => RP2040_BOOT_HZ, // rosc_clksrc
                3 => self.xosc_hz,   // xosc_clksrc
                _ => RP2040_BOOT_HZ,
            }
        };
        let hz = if self.is_rp2350 {
            // RP2350 CLK_SYS_DIV: 16.16 fixed-point (INT[31:16] + FRAC[15:0]/65536).
            let div_q16 = u64::from(self.clk_sys_div).max(1 << 16);
            ((u64::from(base_hz) << 16) / div_q16).clamp(1, u64::from(u32::MAX)) as u32
        } else {
            // RP2040 CLK_SYS_DIV: 24.8 fixed-point (INT[31:8] + FRAC[7:0]/256).
            let div_q8 = u64::from(self.clk_sys_div).max(1 << 8);
            ((u64::from(base_hz) << 8) / div_q8).clamp(1, u64::from(u32::MAX)) as u32
        };
        self.clock.lock().unwrap().sysclk_hz = hz;
    }

    /// Reset to power-on 12 MHz boot state.
    pub fn reset(&mut self) {
        self.pll_sys_hz = 0;
        self.pll_usb_hz = 0;
        self.clk_ref_ctrl = 0;
        let div_reset = if self.is_rp2350 {
            0x0001_0000
        } else {
            0x0000_0100
        };
        self.clk_ref_div = div_reset;
        self.clk_sys_ctrl = 0;
        self.clk_sys_div = div_reset;
        self.recompute();
    }
}

// ============================================================================
// RESETS (0x4000_C000)
// ============================================================================

const RESETS_RESET: u32 = 0x00;
const RESETS_RESET_DONE: u32 = 0x08;
const RESETS_MASK: u32 = 0x01FF_FFFF;

/// RP2040 `RESETS` peripheral (`0x4000_C000`).
#[derive(Debug)]
pub struct Resets {
    inner: AtomicRegisterFile<ResetsBehavior>,
}

#[derive(Debug)]
struct ResetsBehavior {
    reset_mask: u32,
}

impl Behavior for ResetsBehavior {
    fn needs_tick() -> bool {
        false
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset == RESETS_RESET_DONE {
            return (!view.get(RESETS_RESET)) & self.reset_mask;
        }
        value
    }
}

impl Resets {
    /// Mount `RESETS` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>() -> Self {
        let def = D::peripheral("RESETS").expect("RP2040 RESETS missing in SVD");
        let is_rp2350 = def
            .registers
            .iter()
            .any(|r| r.name == "RESET" && r.reset == 0x1FFF_FFFF);
        let reset_mask = if is_rp2350 { 0x1FFF_FFFF } else { RESETS_MASK };
        Self {
            inner: AtomicRegisterFile::new(def, ResetsBehavior { reset_mask }),
        }
    }
}

impl Peripheral for Resets {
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
        "resets"
    }
}

impl InterruptSource for Resets {}

// ============================================================================
// XOSC (0x4002_4000) & ROSC (0x4006_0000)
// ============================================================================

const XOSC_CTRL: u32 = 0x00;
const XOSC_STATUS: u32 = 0x04;
const XOSC_ENABLE_MAGIC: u32 = 0xFAB;
const OSC_STATUS_STABLE: u32 = 1 << 31;
const OSC_STATUS_ENABLED: u32 = 1 << 12;

/// RP2040 `XOSC` crystal oscillator (`0x4002_4000`).
#[derive(Debug)]
pub struct Xosc {
    inner: AtomicRegisterFile<XoscBehavior>,
}

#[derive(Debug, Default)]
struct XoscBehavior {
    enabled: bool,
}

impl Behavior for XoscBehavior {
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
        if offset == XOSC_CTRL {
            let en = (next >> 12) & 0xFFF;
            if en == XOSC_ENABLE_MAGIC {
                self.enabled = true;
            } else if en == 0xD1E {
                self.enabled = false;
            }
        }
        next
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset == XOSC_STATUS {
            return if self.enabled {
                OSC_STATUS_STABLE | OSC_STATUS_ENABLED
            } else {
                0
            };
        }
        value
    }

    fn reset(&mut self) {
        self.enabled = false;
    }
}

impl Xosc {
    /// Mount `XOSC` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>() -> Self {
        let def = D::peripheral("XOSC").expect("RP2040 XOSC missing in SVD");
        Self {
            inner: AtomicRegisterFile::new(def, XoscBehavior::default()),
        }
    }
}

impl Peripheral for Xosc {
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
        "xosc"
    }
}

impl InterruptSource for Xosc {}

const ROSC_STATUS: u32 = 0x18;
const ROSC_RANDOMBIT: u32 = 0x1C;
const ROSC_LFSR_SEED: u32 = 0xA5A5_5A5A;

/// RP2040 `ROSC` ring oscillator (`0x4006_0000`), stable on reset.
#[derive(Debug)]
pub struct Rosc {
    inner: AtomicRegisterFile<RoscBehavior>,
}

#[derive(Debug)]
struct RoscBehavior {
    status_off: u32,
    randombit_off: u32,
    lfsr: u32,
}

impl Behavior for RoscBehavior {
    fn needs_tick() -> bool {
        false
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset == self.status_off {
            return OSC_STATUS_STABLE | OSC_STATUS_ENABLED;
        }
        if offset == self.randombit_off {
            let mut x = self.lfsr;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            self.lfsr = if x == 0 { ROSC_LFSR_SEED } else { x };
            return self.lfsr & 1;
        }
        value
    }

    fn reset(&mut self) {
        self.lfsr = ROSC_LFSR_SEED;
    }
}

impl Rosc {
    /// Mount `ROSC` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>() -> Self {
        let def = D::peripheral("ROSC").expect("RP2040 ROSC missing in SVD");
        let status_off = def
            .registers
            .iter()
            .find(|r| r.name == "STATUS")
            .map_or(ROSC_STATUS, |r| r.offset);
        let randombit_off = def
            .registers
            .iter()
            .find(|r| r.name == "RANDOMBIT")
            .map_or(ROSC_RANDOMBIT, |r| r.offset);
        Self {
            inner: AtomicRegisterFile::new(
                def,
                RoscBehavior {
                    status_off,
                    randombit_off,
                    lfsr: ROSC_LFSR_SEED,
                },
            ),
        }
    }
}

impl Peripheral for Rosc {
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
        "rosc"
    }
}

impl InterruptSource for Rosc {}

// ============================================================================
// PLL_SYS (0x4002_8000) & PLL_USB (0x4002_C000)
// ============================================================================

const PLL_CS: u32 = 0x00;
const PLL_PWR: u32 = 0x04;
const PLL_FBDIV_INT: u32 = 0x08;
const PLL_PRIM: u32 = 0x0C;
const PLL_CS_LOCK: u32 = 1 << 31;
const PLL_PWR_PD: u32 = 1 << 0;
const PLL_PWR_POSTDIVPD: u32 = 1 << 3;
const PLL_PWR_VCOPD: u32 = 1 << 5;

/// RP2040 PLL (`PLL_SYS` or `PLL_USB`).
#[derive(Debug)]
pub struct Pll {
    inner: AtomicRegisterFile<PllBehavior>,
    name: &'static str,
}

#[derive(Debug)]
struct PllBehavior {
    tree: Arc<Mutex<Rp2040ClockTree>>,
    is_sys: bool,
}

impl PllBehavior {
    fn update_tree(&self, view: &Registers<&mut [u32]>) {
        let cs = view.get(PLL_CS);
        let pwr = view.get(PLL_PWR);
        let fbdiv = view.get(PLL_FBDIV_INT) & 0xFFF;
        let prim = view.get(PLL_PRIM);
        let refdiv = (cs & 0x3F).max(1);
        let postdiv1 = ((prim >> 16) & 7).max(1);
        let postdiv2 = ((prim >> 12) & 7).max(1);
        let vco_on = (pwr & (PLL_PWR_PD | PLL_PWR_VCOPD)) == 0 && fbdiv > 0;
        let post_on = (pwr & PLL_PWR_POSTDIVPD) == 0;
        let bypass = (cs & (1 << 8)) != 0;
        let mut tree = self.tree.lock().unwrap();
        let hz = if bypass {
            (tree.xosc_hz / refdiv).max(1)
        } else if vco_on && post_on {
            let vco = (u64::from(tree.xosc_hz) / u64::from(refdiv)) * u64::from(fbdiv);
            (vco / (u64::from(postdiv1) * u64::from(postdiv2))) as u32
        } else {
            0
        };
        if self.is_sys {
            tree.pll_sys_hz = hz;
        } else {
            tree.pll_usb_hz = hz;
        }
        tree.recompute();
    }
}

impl Behavior for PllBehavior {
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
        view.set(offset, next);
        self.update_tree(view);
        next
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset == PLL_CS {
            let pwr = view.get(PLL_PWR);
            let fbdiv = view.get(PLL_FBDIV_INT) & 0xFFF;
            let locked = (pwr & (PLL_PWR_PD | PLL_PWR_VCOPD)) == 0 && fbdiv > 0;
            return if locked {
                value | PLL_CS_LOCK
            } else {
                value & !PLL_CS_LOCK
            };
        }
        value
    }
}

impl Pll {
    /// Mount `PLL_SYS` or `PLL_USB` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(
        svd_name: &'static str,
        tree: Arc<Mutex<Rp2040ClockTree>>,
    ) -> Self {
        let def = D::peripheral(svd_name).expect("RP2040 PLL missing in SVD");
        let is_sys = svd_name == "PLL_SYS";
        Self {
            inner: AtomicRegisterFile::new(def, PllBehavior { tree, is_sys }),
            name: if is_sys { "pll_sys" } else { "pll_usb" },
        }
    }
}

impl Peripheral for Pll {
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
}

impl InterruptSource for Pll {}

// ============================================================================
// CLOCKS (0x4000_8000, IRQ 17)
// ============================================================================

const CLK_REF_CTRL: u32 = 0x30;
const CLK_REF_DIV: u32 = 0x34;
const CLK_REF_SELECTED: u32 = 0x38;
const CLK_SYS_CTRL: u32 = 0x3C;
const CLK_SYS_DIV: u32 = 0x40;
const CLK_SYS_SELECTED: u32 = 0x44;
const CLK_PERI_SELECTED: u32 = 0x50;
const CLK_USB_SELECTED: u32 = 0x5C;
const CLK_ADC_SELECTED: u32 = 0x68;
const CLK_RTC_SELECTED: u32 = 0x74;
const WAKE_EN0: u32 = 0xA0;
const WAKE_EN1: u32 = 0xA4;
const ENABLED0: u32 = 0xB0;
const ENABLED1: u32 = 0xB4;

/// RP2040 `CLOCKS` controller (`0x4000_8000`).
#[derive(Debug)]
pub struct Clocks {
    inner: AtomicRegisterFile<ClocksBehavior>,
}

#[derive(Debug)]
struct ClocksBehavior {
    tree: Arc<Mutex<Rp2040ClockTree>>,
    clk_usb_selected: u32,
    clk_adc_selected: u32,
    clk_rtc_selected: Option<u32>,
    wake_en0: u32,
    wake_en1: u32,
    enabled0: u32,
    enabled1: u32,
}

impl Behavior for ClocksBehavior {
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
        match offset {
            CLK_REF_CTRL => {
                let mut tree = self.tree.lock().unwrap();
                tree.clk_ref_ctrl = next;
                tree.recompute();
            }
            CLK_REF_DIV => {
                let mut tree = self.tree.lock().unwrap();
                tree.clk_ref_div = next;
                tree.recompute();
            }
            CLK_SYS_CTRL => {
                let mut tree = self.tree.lock().unwrap();
                tree.clk_sys_ctrl = next;
                tree.recompute();
            }
            CLK_SYS_DIV => {
                let mut tree = self.tree.lock().unwrap();
                tree.clk_sys_div = next;
                tree.recompute();
            }
            _ => {}
        }
        next
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            CLK_REF_SELECTED => 1u32 << (view.get(CLK_REF_CTRL) & 3),
            CLK_SYS_SELECTED => 1u32 << (view.get(CLK_SYS_CTRL) & 1),
            off if off == CLK_PERI_SELECTED
                || off == self.clk_usb_selected
                || off == self.clk_adc_selected
                || self.clk_rtc_selected == Some(off) =>
            {
                1
            }
            off if off == self.enabled0 => view.get(self.wake_en0),
            off if off == self.enabled1 => view.get(self.wake_en1),
            _ => value,
        }
    }

    fn reset(&mut self) {
        self.tree.lock().unwrap().reset();
    }
}

impl Clocks {
    /// Mount `CLOCKS` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>(tree: Arc<Mutex<Rp2040ClockTree>>) -> Self {
        let def = D::peripheral("CLOCKS").expect("RP2040 CLOCKS missing in SVD");
        let is_rp2350 = def.registers.iter().any(|r| r.name == "CLK_HSTX_CTRL");
        let beh = ClocksBehavior {
            tree,
            clk_usb_selected: if is_rp2350 { 0x68 } else { CLK_USB_SELECTED },
            clk_adc_selected: if is_rp2350 { 0x74 } else { CLK_ADC_SELECTED },
            clk_rtc_selected: if is_rp2350 {
                None
            } else {
                Some(CLK_RTC_SELECTED)
            },
            wake_en0: if is_rp2350 { 0xAC } else { WAKE_EN0 },
            wake_en1: if is_rp2350 { 0xB0 } else { WAKE_EN1 },
            enabled0: if is_rp2350 { 0xBC } else { ENABLED0 },
            enabled1: if is_rp2350 { 0xC0 } else { ENABLED1 },
        };
        Self {
            inner: AtomicRegisterFile::new(def, beh),
        }
    }
}

impl Peripheral for Clocks {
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
        "clocks"
    }
}

impl InterruptSource for Clocks {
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
