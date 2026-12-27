//! The STM32F1 external interrupt controller (`EXTI`, `0x4001_0400`), driven
//! by the SVD-generated register tables.
//!
//! The full 16-line register file comes from the SVD (`IMR`/`EMR`/`RTSR`/
//! `FTSR`/`SWIER`/`PR`); the table cannot express the edge-detection logic, so
//! `ExtiBehavior` runs it. Hosts raise lines through the stimulus channel to
//! simulate a button or GPIO pin; software can also self-trigger via `SWIER`.
//! Pending bits are cleared the silicon way: writing 1 to `PR`. Only line 0 is
//! wired to an exception (IRQ 6), which the SVD lists as `EXTI0`.
//! With a shared analog bus wired (WP-R4), line levels derive from the bus
//! millivolts through the Schmitt path (same thresholds as GPIO) and edges
//! latch in `tick`; unset bus keeps the digital `drive_inputs` path.

use crate::device::analog::{schmitt_level, AnalogBusState};
use crate::device::svd::stm32f103;
use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// Register offsets within the F1/F4 controller, per the SVD.
const IMR: u32 = 0x00;
const RTSR: u32 = 0x08;
const FTSR: u32 = 0x0C;
const SWIER: u32 = 0x10;
const PR: u32 = 0x14;
/// L4 Bank 2 registers (RM0351 §14.5): lines 32..=40.
const SWIER2: u32 = 0x30;
const PR2: u32 = 0x34;

/// Register offsets within the STM32H7 3-bank EXTI controller (RM0433 §20).
const H7_RTSR1: u32 = 0x00;
const H7_FTSR1: u32 = 0x04;
const H7_SWIER1: u32 = 0x08;
const H7_SWIER2: u32 = 0x28;
const H7_SWIER3: u32 = 0x48;
const H7_CPUIMR1: u32 = 0x80;
const H7_CPUPR1: u32 = 0x88;
const H7_CPUPR2: u32 = 0x98;
const H7_CPUPR3: u32 = 0xA8;

/// Register offsets within the STM32G0 EXTI controller (RM0444 §13).
const G0_RTSR1: u32 = 0x00;
const G0_FTSR1: u32 = 0x04;
const G0_SWIER1: u32 = 0x08;
const G0_RPR1: u32 = 0x0C;
const G0_FPR1: u32 = 0x10;
const G0_RTSR2: u32 = 0x20;
const G0_FTSR2: u32 = 0x24;
const G0_SWIER2: u32 = 0x28;
const G0_RPR2: u32 = 0x2C;
const G0_FPR2: u32 = 0x30;
const G0_IMR1: u32 = 0x80;

/// Register offsets within the STM32WL/WB EXTI controller (RM0453 §13 / RM0434 §15).
const WL_RTSR1: u32 = 0x00;
const WL_FTSR1: u32 = 0x04;
const WL_SWIER1: u32 = 0x08;
const WL_PR1: u32 = 0x0C;
const WL_SWIER2: u32 = 0x28;
const WL_PR2: u32 = 0x2C;
const WL_IMR1: u32 = 0x80;

/// The edge-detection logic the SVD cannot express.
#[derive(Clone, Debug, Default)]
struct ExtiBehavior {
    /// The last sampled host input level, to edge against.
    level: u32,
    /// Whether `level` is the first sample; there is no prior level yet.
    level_valid: bool,
    /// Shared analog bus (WP-R4): when wired and driven, line levels derive
    /// from it through the Schmitt path and latch in `tick`.
    analog_bus: Option<Arc<Mutex<AnalogBusState>>>,
    /// Previous bus-derived digital level (all lines share one node).
    analog_prev: bool,
    /// Whether `analog_prev` has been established against the bus yet.
    analog_valid: bool,
    /// STM32H7 3-bank EXTI (`CPUIMR1` present at `0x80`).
    is_h7: bool,
    /// STM32G0/U5 EXTI (`RPR1@0x0C` & `FPR1@0x10` separate rising/falling pending).
    is_g0: bool,
    /// STM32MP157 AIEC EXTI (3-bank RPR/FPR + Cortex-M4 mask `C2IMR1@0xC0`).
    is_mp1: bool,
    /// STM32WL/WB EXTI (`PR1@0x0C`, `PR2@0x2C`, `IMR1@0x80`, multiline CM4 IRQs).
    is_wl_wb: bool,
    /// STM32U5/L5 EXTI with 16 individual `EXTI0`..`EXTI15` IRQs.
    has_16_irqs: bool,
    /// STM32F0 Cortex-M0 shared EXTI IRQs (`EXTI0_1`=5, `EXTI2_3`=6, `EXTI4_15`=7, `PVD`=1).
    is_f0_shared: bool,
    has_bank2: bool,
    /// STM32F3 SVD erratum: Bank 2 registers are at `0x18..0x2C` in the SVD
    /// instead of RM0316 `0x20..0x34`; remap addresses in `Exti::read/write`.
    f3_bank2_remap: bool,
    swier2_off: u32,
    pr2_off: u32,
}

impl ExtiBehavior {
    /// Edge-detect `value` against the stored digital level and latch `PR`.
    fn edge(&mut self, view: &mut Registers<&mut [u32]>, value: u32) {
        if self.level_valid {
            let old = self.level;
            let rising = value & !old;
            let falling = old & !value;
            if self.is_h7 {
                let pr = view.get(H7_CPUPR1)
                    | (rising & view.get(H7_RTSR1))
                    | (falling & view.get(H7_FTSR1));
                view.set(H7_CPUPR1, pr);
            } else if self.is_wl_wb {
                let pr = view.get(WL_PR1)
                    | (rising & view.get(WL_RTSR1))
                    | (falling & view.get(WL_FTSR1));
                view.set(WL_PR1, pr);
            } else if self.is_g0 {
                let r = rising & view.get(G0_RTSR1);
                let f = falling & view.get(G0_FTSR1);
                if r != 0 {
                    view.set(G0_RPR1, view.get(G0_RPR1) | r);
                }
                if f != 0 {
                    view.set(G0_FPR1, view.get(G0_FPR1) | f);
                }
            } else {
                let pr = view.get(PR) | (rising & view.get(RTSR)) | (falling & view.get(FTSR));
                view.set(PR, pr);
            }
        }
        self.level = value;
        self.level_valid = true;
    }
}

impl Behavior for ExtiBehavior {
    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        if self.is_h7 {
            let bits = u32::from(val) << shift;
            match offset {
                H7_SWIER1 => {
                    view.set(H7_CPUPR1, view.get(H7_CPUPR1) | bits);
                    return 0;
                }
                H7_SWIER2 => {
                    view.set(H7_CPUPR2, view.get(H7_CPUPR2) | bits);
                    return 0;
                }
                H7_SWIER3 => {
                    view.set(H7_CPUPR3, view.get(H7_CPUPR3) | bits);
                    return 0;
                }
                H7_CPUPR1 | H7_CPUPR2 | H7_CPUPR3 => return view.get(offset) & !bits,
                _ => return view.merged(offset, val, shift),
            }
        }
        if self.is_wl_wb {
            let bits = u32::from(val) << shift;
            match offset {
                WL_SWIER1 => {
                    view.set(WL_PR1, view.get(WL_PR1) | bits);
                    return 0;
                }
                WL_SWIER2 => {
                    if let Some(pr2) = view.try_get(WL_PR2) {
                        view.try_set(WL_PR2, pr2 | bits);
                    }
                    return 0;
                }
                WL_PR1 | WL_PR2 => return view.get(offset) & !bits,
                _ => return view.merged(offset, val, shift),
            }
        }
        if self.is_g0 {
            let bits = u32::from(val) << shift;
            match offset {
                G0_SWIER1 => {
                    let rtsr = view.get(G0_RTSR1);
                    let ftsr = view.get(G0_FTSR1);
                    let r = bits & rtsr;
                    let f = bits & ftsr;
                    if r != 0 {
                        view.set(G0_RPR1, view.get(G0_RPR1) | r);
                    }
                    if f != 0 {
                        view.set(G0_FPR1, view.get(G0_FPR1) | f);
                    }
                    let neither = bits & !(rtsr | ftsr);
                    if neither != 0 {
                        view.set(G0_RPR1, view.get(G0_RPR1) | neither);
                    }
                    return 0;
                }
                G0_SWIER2 => {
                    let rtsr = view.try_get(G0_RTSR2).unwrap_or(0);
                    let ftsr = view.try_get(G0_FTSR2).unwrap_or(0);
                    let r = bits & rtsr;
                    let f = bits & ftsr;
                    if r != 0 {
                        if let Some(rpr2) = view.try_get(G0_RPR2) {
                            view.try_set(G0_RPR2, rpr2 | r);
                        }
                    }
                    if f != 0 {
                        if let Some(fpr2) = view.try_get(G0_FPR2) {
                            view.try_set(G0_FPR2, fpr2 | f);
                        }
                    }
                    let neither = bits & !(rtsr | ftsr);
                    if neither != 0 {
                        if let Some(rpr2) = view.try_get(G0_RPR2) {
                            view.try_set(G0_RPR2, rpr2 | neither);
                        }
                    }
                    return 0;
                }
                0x48 if self.is_mp1 => {
                    let rtsr = view.try_get(0x40).unwrap_or(0);
                    let ftsr = view.try_get(0x44).unwrap_or(0);
                    let r = bits & rtsr;
                    let f = bits & ftsr;
                    if r != 0 {
                        if let Some(rpr3) = view.try_get(0x4C) {
                            view.try_set(0x4C, rpr3 | r);
                        }
                    }
                    if f != 0 {
                        if let Some(fpr3) = view.try_get(0x50) {
                            view.try_set(0x50, fpr3 | f);
                        }
                    }
                    let neither = bits & !(rtsr | ftsr);
                    if neither != 0 {
                        if let Some(rpr3) = view.try_get(0x4C) {
                            view.try_set(0x4C, rpr3 | neither);
                        }
                    }
                    return 0;
                }
                G0_RPR1 | G0_FPR1 | G0_RPR2 | G0_FPR2 => return view.get(offset) & !bits,
                0x4C | 0x50 if self.is_mp1 => return view.get(offset) & !bits,
                _ => return view.merged(offset, val, shift),
            }
        }
        match offset {
            // SWIER: writing 1 to a line sets that line pending.
            SWIER => view.set(PR, view.get(PR) | (u32::from(val) << shift)),
            // PR is write-1-to-clear: only the written byte's bits clear.
            PR => return view.get(PR) & !(u32::from(val) << shift),
            off if self.has_bank2 && off == self.swier2_off => {
                if let Some(pr2) = view.try_get(self.pr2_off) {
                    view.try_set(self.pr2_off, pr2 | (u32::from(val) << shift));
                }
            }
            off if self.has_bank2 && off == self.pr2_off => {
                if let Some(pr2) = view.try_get(self.pr2_off) {
                    return pr2 & !(u32::from(val) << shift);
                }
            }
            _ => {}
        }
        view.merged(offset, val, shift)
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        if self.is_wl_wb {
            let active = view.get(WL_PR1) & view.get(WL_IMR1);
            let mut mask = active & 0x1F; // lines 0..=4 -> EXTI0..EXTI4
            if active & 0x03E0 != 0 {
                mask |= 1 << 5; // lines 5..=9 -> EXTI9_5
            }
            if active & 0xFC00 != 0 {
                mask |= 1 << 6; // lines 10..=15 -> EXTI15_10
            }
            return mask;
        }
        // Only EXTI line 0 is wired; it asserts while masked and pending.
        if self.is_h7 {
            u32::from(view.get(H7_CPUPR1) & view.get(H7_CPUIMR1) & 1 != 0)
        } else if self.is_g0 {
            let imr = if self.is_mp1 {
                view.try_get(0xC0).unwrap_or(0)
            } else {
                view.get(G0_IMR1)
            };
            let active = (view.get(G0_RPR1) | view.get(G0_FPR1)) & imr;
            if self.has_16_irqs {
                active & 0xFFFF
            } else if self.is_f0_shared {
                let mut mask = 0u32;
                if active & 0x0003 != 0 {
                    mask |= 1 << 0; // lines 0..=1 -> EXTI0_1 (IRQ 5)
                }
                if active & 0x000C != 0 {
                    mask |= 1 << 1; // lines 2..=3 -> EXTI2_3 (IRQ 6)
                }
                if active & 0xFFF0 != 0 {
                    mask |= 1 << 2; // lines 4..=15 -> EXTI4_15 (IRQ 7)
                }
                mask
            } else {
                u32::from(active & 0x3 != 0)
            }
        } else if self.is_f0_shared {
            let active = view.get(PR) & view.get(IMR);
            let mut mask = 0u32;
            if active & 0x0003 != 0 {
                mask |= 1 << 0; // lines 0..=1 -> EXTI0_1 (IRQ 5)
            }
            if active & 0x000C != 0 {
                mask |= 1 << 1; // lines 2..=3 -> EXTI2_3 (IRQ 6)
            }
            if active & 0xFFF0 != 0 {
                mask |= 1 << 2; // lines 4..=15 -> EXTI4_15 (IRQ 7)
            }
            if active & (1 << 16) != 0 {
                mask |= 1 << 3; // line 16 -> PVD (IRQ 1)
            }
            mask
        } else {
            let active = view.get(PR) & view.get(IMR);
            let mut mask = active & 0x1F; // lines 0..=4 -> EXTI0..EXTI4
            if active & 0x03E0 != 0 {
                mask |= 1 << 5; // lines 5..=9 -> EXTI9_5
            }
            if active & 0xFC00 != 0 {
                mask |= 1 << 6; // lines 10..=15 -> EXTI15_10
            }
            mask
        }
    }

    fn tick(&mut self, view: &mut Registers<&mut [u32]>, _delta: u64) {
        // Bus path: derive the digital level from the bus and edge-detect.
        // The digital `drive_inputs` path stays the fallback while unset.
        let Some(bus) = self.analog_bus.clone() else {
            return;
        };
        let Some(mv) = AnalogBusState::millivolts(&bus) else {
            return;
        };
        let level = schmitt_level(mv, self.analog_prev);
        self.analog_prev = level;
        if !self.analog_valid {
            // First bus sample establishes both references; no edge yet.
            self.analog_valid = true;
            let word = if level { 0xFFFF_FFFF } else { 0 };
            self.level = word;
            self.level_valid = true;
            return;
        }
        let word = if level { 0xFFFF_FFFF } else { 0 };
        self.edge(view, word);
    }

    fn drive_inputs(&mut self, view: &mut Registers<&mut [u32]>, value: u32) {
        // While the bus drives, digital stimulus is ignored (single-driver
        // convention: the bus is the node).
        if let Some(bus) = self.analog_bus.clone() {
            if AnalogBusState::millivolts(&bus).is_some() {
                return;
            }
        }
        self.edge(view, value);
    }

    fn reset(&mut self) {
        self.level = 0;
        self.level_valid = false;
        self.analog_prev = false;
        self.analog_valid = false;
        // The shared bus survives: it is host-owned.
    }
}

/// The `EXTI` controller. Line 0 drives the interrupt line.
#[derive(Debug)]
pub struct Exti {
    inner: RegisterFile<ExtiBehavior>,
}

impl Exti {
    /// A new `EXTI` at its STM32F1 base address.
    ///
    /// # Panics
    /// Panics if the generated device tables do not contain the `EXTI`
    /// peripheral (a build-time invariant enforced by conformance tests).
    #[must_use]
    pub fn new() -> Self {
        Self::for_device::<stm32f103::Stm32f103>()
    }

    /// A new `EXTI` on another chip's device tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain the `EXTI`
    /// peripheral.
    #[must_use]
    pub fn for_device<D: Device>() -> Self {
        let def = D::peripheral("EXTI").expect("generated tables contain EXTI");
        let mut behavior = ExtiBehavior::default();
        behavior.is_h7 = def.registers.iter().any(|r| r.name == "CPUIMR1");
        behavior.is_g0 = def
            .registers
            .iter()
            .any(|r| r.name == "RPR1" || r.name == "EXTI_RPR1");
        behavior.is_mp1 = behavior.is_g0
            && def
                .registers
                .iter()
                .any(|r| r.name == "C2IMR1" && r.offset == 0xC0);
        behavior.has_16_irqs = def.irqs.iter().any(|i| i.name == "EXTI15");
        behavior.is_f0_shared = def.irqs.iter().any(|i| i.name == "EXTI0_1");
        behavior.is_wl_wb = !behavior.is_h7
            && !behavior.is_g0
            && def
                .registers
                .iter()
                .any(|r| r.name == "PR1" && r.offset == WL_PR1)
            && def
                .registers
                .iter()
                .any(|r| r.name == "IMR1" && r.offset == WL_IMR1);
        behavior.has_bank2 = !behavior.is_h7
            && !behavior.is_g0
            && !behavior.is_wl_wb
            && def.registers.iter().any(|r| r.name == "PR2");
        behavior.f3_bank2_remap = behavior.has_bank2
            && def
                .registers
                .iter()
                .any(|r| r.name == "PR2" && r.offset == 0x2C);
        behavior.swier2_off = if behavior.f3_bank2_remap {
            0x28
        } else {
            SWIER2
        };
        behavior.pr2_off = if behavior.f3_bank2_remap { 0x2C } else { PR2 };
        Self {
            inner: RegisterFile::new(def, behavior),
        }
    }

    /// Force STM32F0 Cortex-M0 shared EXTI IRQs (`EXTI0_1`=5, `EXTI2_3`=6,
    /// `EXTI4_15`=7, `PVD`=1) when the SVD IRQ list is scrambled (e.g. `stm32f030`).
    #[must_use]
    pub fn with_f0_irqs(mut self) -> Self {
        self.inner.behavior_mut().is_f0_shared = true;
        self
    }

    /// Share the analog bus: line levels derive from its millivolts through
    /// the Schmitt path (WP-R4). Unset bus keeps the digital path.
    #[must_use]
    pub fn with_analog_bus(mut self, bus: Arc<Mutex<AnalogBusState>>) -> Self {
        self.inner.behavior_mut().analog_bus = Some(bus);
        self
    }
}

impl Default for Exti {
    fn default() -> Self {
        Self::new()
    }
}

impl Peripheral for Exti {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        if self.inner.behavior().f3_bank2_remap {
            let off = addr.wrapping_sub(self.inner.def().base);
            if (0x18..0x20).contains(&off) {
                return Ok(0);
            }
            if (0x20..0x38).contains(&off) {
                return self.inner.read(addr.wrapping_sub(8));
            }
        }
        self.inner.read(addr)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        if self.inner.behavior().f3_bank2_remap {
            let off = addr.wrapping_sub(self.inner.def().base);
            if (0x18..0x20).contains(&off) {
                return Ok(());
            }
            if (0x20..0x38).contains(&off) {
                return self.inner.write(addr.wrapping_sub(8), val);
            }
        }
        self.inner.write(addr, val)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    fn tick(&mut self, delta: u64) {
        self.inner.tick(delta);
    }

    fn name(&self) -> &'static str {
        "exti"
    }

    fn drive_inputs(&mut self, value: u32) {
        self.inner.drive_inputs(value);
    }
}

impl InterruptSource for Exti {
    fn exception_number(&self) -> Option<u8> {
        if self.inner.behavior().is_f0_shared {
            self.exception_for_line(0)
        } else {
            self.inner.irq_exception("EXTI0")
        }
    }

    fn lines(&self) -> u32 {
        if self.inner.behavior().has_16_irqs {
            0xFFFF
        } else if self.inner.behavior().is_f0_shared {
            0x0F
        } else {
            0x7F
        }
    }

    fn exception_for_line(&self, line: u32) -> Option<u8> {
        if self.inner.behavior().has_16_irqs {
            const NAMES: [&str; 16] = [
                "EXTI0", "EXTI1", "EXTI2", "EXTI3", "EXTI4", "EXTI5", "EXTI6", "EXTI7", "EXTI8",
                "EXTI9", "EXTI10", "EXTI11", "EXTI12", "EXTI13", "EXTI14", "EXTI15",
            ];
            return NAMES
                .get(line as usize)
                .and_then(|n| self.inner.irq_exception(n));
        }
        if self.inner.behavior().is_f0_shared {
            return match line {
                0 => self.inner.irq_exception("EXTI0_1").or(Some(16 + 5)),
                1 => self.inner.irq_exception("EXTI2_3").or(Some(16 + 6)),
                2 => self.inner.irq_exception("EXTI4_15").or(Some(16 + 7)),
                3 => self
                    .inner
                    .irq_exception("PVD")
                    .or_else(|| self.inner.irq_exception("PVD_VDDIO2"))
                    .or(Some(16 + 1)),
                _ => None,
            };
        }
        if line == 2 {
            return self
                .inner
                .irq_exception("EXTI2")
                .or_else(|| self.inner.irq_exception("EXTI2_TSC"))
                .or_else(|| self.inner.irq_exception("EXTI2_TS"));
        }
        let (name, fallback) = match line {
            0 => ("EXTI0", Some(16 + 6)),
            1 => ("EXTI1", Some(16 + 7)),
            3 => ("EXTI3", Some(16 + 9)),
            4 => ("EXTI4", Some(16 + 10)),
            5 => ("EXTI9_5", Some(16 + 23)),
            6 => ("EXTI15_10", Some(16 + 40)),
            _ => return None,
        };
        self.inner.irq_exception(name).or(fallback)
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
    use super::{Exti, FTSR, IMR, PR, RTSR, SWIER};
    use crate::device::{InterruptSource, Peripheral};
    use crate::error::BusError;

    const BASE: u32 = 0x4001_0400;

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(e: &mut Exti, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            e.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(e: &mut Exti, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = e.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    #[test]
    fn rising_and_falling_edges() {
        let mut e = Exti::new();
        write_word(&mut e, BASE + RTSR, 0b101); // rising on 0, 2
        write_word(&mut e, BASE + FTSR, 0b010); // falling on 1
                                                // The first sample only establishes the reference level.
        e.drive_inputs(0);
        assert_eq!(read_word(&mut e, BASE + PR) & 0b111, 0);
        // Rising on lines 0 and 2 (both configured) sets pending.
        e.drive_inputs(0b101);
        assert_eq!(read_word(&mut e, BASE + PR) & 0b111, 0b101);
        // Falling on 0,2 and rising on 1 are not configured: no change.
        e.drive_inputs(0b010);
        assert_eq!(read_word(&mut e, BASE + PR) & 0b111, 0b101);
        // Falling on line 1 (configured) now sets its bit.
        e.drive_inputs(0);
        assert_eq!(read_word(&mut e, BASE + PR) & 0b111, 0b111);
    }

    #[test]
    fn pending_requires_imr_and_line_zero() {
        let mut e = Exti::new();
        write_word(&mut e, BASE + RTSR, 1);
        write_word(&mut e, BASE + SWIER, 1); // software self-trigger line 0
        assert_eq!(e.pending(), 0); // not masked
        write_word(&mut e, BASE + IMR, 1);
        assert_eq!(e.pending(), 1);
        // Clearing PR (write 1) drops the request.
        write_word(&mut e, BASE + PR, 1);
        assert_eq!(e.pending(), 0);
    }

    #[test]
    fn pr_is_write_one_to_clear() {
        let mut e = Exti::new();
        write_word(&mut e, BASE + RTSR, 1);
        e.drive_inputs(0); // establish reference level
        e.drive_inputs(1);
        assert_eq!(read_word(&mut e, BASE + PR) & 1, 1);
        write_word(&mut e, BASE + PR, 0xFFFF_FFFF);
        assert_eq!(read_word(&mut e, BASE + PR), 0);
    }

    #[test]
    fn addresses_outside_the_window_are_reserved() {
        let mut e = Exti::new();
        assert!(matches!(e.read(BASE + 0x18), Err(BusError::Reserved)));
        assert!(matches!(e.write(BASE - 1, 0), Err(BusError::Reserved)));
    }

    #[test]
    fn bus_rising_edge_latches_pr() {
        use crate::device::analog::AnalogBusState;
        let bus = AnalogBusState::shared();
        let mut e = Exti::new().with_analog_bus(bus.clone());
        write_word(&mut e, BASE + RTSR, 1);
        write_word(&mut e, BASE + IMR, 1);
        AnalogBusState::set_millivolts(&bus, 500);
        e.tick(1); // establishes the low reference; no edge yet
        assert_eq!(read_word(&mut e, BASE + PR) & 1, 0);
        AnalogBusState::set_millivolts(&bus, 2500);
        e.tick(1);
        assert_eq!(read_word(&mut e, BASE + PR) & 1, 1);
        assert_eq!(e.pending(), 1);
        // Digital stimulus is ignored while the bus drives the node.
        e.drive_inputs(0);
        assert_eq!(read_word(&mut e, BASE + PR) & 1, 1);
    }
}
