//! STM32 PWR (`PWR`, `0x4000_7000`) — power control, SVD latch.
//! `CR` (`DBP`/`PVDE`/`PLS`/`PDDS`/`CWUF`) and `CSR` (`WUF`/`PVDO`/`EWUP`)
//! are plain storage; `DBP` gates backup domain (RTC/BKP) on silicon but the
//! current `RTC`/`BKP` latches ignore it — firmware that sets `DBP` before
//! touching `BKP` still works, and the window no longer `HardFault`s.

use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::vdd::VddState;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// PVD threshold ladder in millivolts by `PLS[2:0]` (F1/F4 class:
/// RM0008/RM0090 PVD levels; H7/G0/U5 ladders differ and follow in
/// phase 2).
const PVD_LADDER_MV: [u32; 8] = [2200, 2300, 2400, 2500, 2600, 2700, 2800, 2900];
/// RM0351 §5.4.2 L4/G4 PVD threshold ladder in millivolts by `CR2.PLS[3:1]`.
const PVD_L4_LADDER_MV: [u32; 8] = [2000, 2200, 2400, 2500, 2600, 2800, 2900, 2900];

#[derive(Debug, Default)]
struct PwrBehavior {
    vdd: Option<Arc<Mutex<VddState>>>,
    /// STM32H7 PWR (`D3CR` present at `0x18`): `CSR1.ACTVOSRDY@13`,
    /// `D3CR.VOSRDY@13`, `CR2.BRRDY@16`, `CR3.USB33RDY@26`, `CPUCR.CSSF@9`.
    is_h7: bool,
    /// STM32MP157 PWR (`MCUCR` at `0x14`, `WKUPCR` at `0x20`, `WKUPFR` at `0x24`).
    is_mp1: bool,
    /// New-gen `SR1@0x10`/`SR2@0x14`/`SCR@0x18` PWR (G0/G4/L4): `CR1@0x00`
    /// and `CR2@0x04` do not carry F1/F4 `CWUF`/`CSR` semantics.
    is_sr2: bool,
    /// STM32G0 `SR2.FLASH_RDY` (bit 7): synthesized ready in `SR2`.
    has_flash_rdy: bool,
    /// STM32U5 PWR (`PWR_VOSR@0x0C`, `PWR_SVMCR@0x10`, `PWR_SR@0x38`, `PWR_SVMSR@0x3C`).
    is_u5: bool,
    is_wba: bool,
    is_l0: bool,
    /// STM32H5 PWR (RM0481/RM0492): `PMCR@0x00`, `PMSR@0x04`, `VOSCR@0x10`,
    /// `VOSSR@0x14` (`VOSRDY@3`, `ACTVOSRDY@13`, `ACTVOS[15:14]`), `WUSCR@0x40`/`WUSR@0x44`.
    is_h5: bool,
    /// F7 layout (`CR1@0x00`/`CSR1@0x04`/`CR2@0x08`/`CSR2@0x0C`): CR1 bit 2 is reserved,
    /// and `CR2[5:0]` (`CWUPF1..6`) W1C-clears `CSR2[5:0]` (`WUPF1..6`).
    is_f7: bool,
    /// Synthesize F4/F7 voltage-scaling (`VOSRDY`) and over-drive (`ODRDY`/`ODSWRDY`) flags.
    /// Defaults to `true`; opt out via `Pwr::without_vos()` on STM32F2 (RM0033 lacks VOS/OD).
    has_vos: bool,
}

impl PwrBehavior {
    /// Whether the rail is under the `PLS`-selected PVD threshold.
    fn pvd_tripped(&self, view: &Registers<&mut [u32]>) -> bool {
        let Some(vdd) = self.vdd.as_ref() else {
            return false;
        };
        let (pvde, pls, ladder) = if self.is_u5 {
            // RM0456 §10.8.5: U5 PVD lives in PWR_SVMCR@0x10 (PVDE@4, PVDLS[7:5]).
            let svmcr = view.try_get(0x10).unwrap_or(0);
            (
                svmcr & (1 << 4) != 0,
                ((svmcr >> 5) & 7) as usize,
                &PVD_L4_LADDER_MV,
            )
        } else if self.is_sr2 {
            // RM0351 §5.4.2: L4/G4 PVD lives in CR2@0x04 (PVDE@0, PLS[3:1]).
            let cr2 = view.try_get(0x04).unwrap_or(0);
            (cr2 & 1 != 0, ((cr2 >> 1) & 7) as usize, &PVD_L4_LADDER_MV)
        } else {
            let cr = view.get(0x00);
            (cr & (1 << 4) != 0, ((cr >> 5) & 7) as usize, &PVD_LADDER_MV)
        };
        if !pvde {
            return false; // PVDE clear.
        }
        let rail = vdd.lock().unwrap_or_else(|poison| poison.into_inner());
        rail.millivolts() < ladder[pls]
    }
}
impl Behavior for PwrBehavior {
    // Power control latches; no time-driven state.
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
        if self.is_h5 {
            let word = view.merged(offset, val, shift);
            // RM0481 §10.10.1: PMCR@0x00 CSSF@7 W1 clears PMSR@0x04 STOPF@5 & SBF@6.
            if offset == 0x00 && (u32::from(val) << shift) & (1 << 7) != 0 {
                if let Some(pmsr) = view.try_get(0x04) {
                    view.try_set(0x04, pmsr & !((1 << 5) | (1 << 6)));
                }
                return word & !(1 << 7);
            }
            // RM0481 §10.10.15: WUSCR@0x40 W1C clears WUSR@0x44 wakeup flags.
            if offset == 0x40 {
                let clr = u32::from(val) << shift;
                if let Some(wusr) = view.try_get(0x44) {
                    view.try_set(0x44, wusr & !clr);
                }
                return 0;
            }
            return word;
        }
        if self.is_u5 {
            let word = view.merged(offset, val, shift);
            // RM0456 §10.8.15: PWR_SR@0x38 CSSF@0 W1 clears STOPF@1 and SBF@2.
            if offset == 0x38 && (u32::from(val) << shift) & 1 != 0 {
                return word & !0x7;
            }
            // RM0456 §10.8.19: PWR_WUSCR@0x48 W1C clears PWR_WUSR@0x44.
            if offset == 0x48 {
                let clr = u32::from(val) << shift;
                if let Some(wusr) = view.try_get(0x44) {
                    view.try_set(0x44, wusr & !clr);
                }
                return 0;
            }
            return word;
        }
        if self.is_mp1 {
            let word = view.merged(offset, val, shift);
            let bits = u32::from(val) << shift;
            match offset {
                // MPUCR@0x10 / MCUCR@0x14: CSSF@9 W1C clears STOPF@5 & SBF@6 and self-clears.
                0x10 | 0x14 => {
                    if bits & (1 << 9) != 0 {
                        return word & !((1 << 5) | (1 << 6) | (1 << 9));
                    }
                    return word;
                }
                // WKUPCR@0x20: bits [5:0] W1C clear WKUPFR@0x24 and self-clear.
                0x20 => {
                    let clr = bits & 0x3F;
                    if clr != 0 {
                        if let Some(fr) = view.try_get(0x24) {
                            view.try_set(0x24, fr & !clr);
                        }
                    }
                    return word & !0x3F;
                }
                _ => return word,
            }
        }
        if self.is_h7 {
            let word = view.merged(offset, val, shift);
            // H7 CPUCR@0x10 CSSF (bit 9): write-1 clears STOPF/SBF and self-clears.
            if offset == 0x10 && word & (1 << 9) != 0 {
                return word & !(1 << 9);
            }
            return word;
        }
        if self.is_sr2 {
            if offset == 0x18 {
                let bits = u32::from(val) << shift;
                if let Some(sr1) = view.try_get(0x10) {
                    view.try_set(0x10, sr1 & !bits);
                }
                return 0;
            }
            return view.merged(offset, val, shift);
        }
        if self.is_f7 && offset == 0x08 {
            // RM0385/RM0410 §4.4.3–4.4.4: CR2.CWUPF1..6 (bits 5:0) W1C-clear CSR2.WUPF1..6.
            let word = view.merged(offset, val, shift);
            let clr = word & 0x3F;
            if clr != 0 {
                if let Some(csr2) = view.try_get(0x0C) {
                    view.try_set(0x0C, csr2 & !clr);
                }
            }
            return word & !0x3F;
        }
        // CWUF (CR bit 2) write-1 clears WUF (CSR bit 0) — handle generically
        // by inspecting the tables: CR at offset 0x00, CSR at 0x04 on F1.
        if offset == 0x00 {
            let word = view.merged(offset, val, shift);
            if !self.is_f7 && word & (1 << 2) != 0 {
                if let Some(csr) = view.try_get(0x04) {
                    view.try_set(0x04, csr & !(1 << 0));
                }
            }
            if word & (1 << 3) != 0 {
                if let Some(csr) = view.try_get(0x04) {
                    view.try_set(0x04, csr & !(1 << 1));
                }
            }
            // CWUF@2 (non-F7) and CSBF@3 are write-only clear bits and always read 0.
            let clear_mask = if self.is_f7 {
                1 << 3
            } else {
                (1 << 2) | (1 << 3)
            };
            return word & !clear_mask;
        }
        view.merged(offset, val, shift)
    }
    fn drive_inputs(&mut self, view: &mut Registers<&mut [u32]>, value: u32) {
        // Bit 0 drives WUF (wake-up pin), bit 1 drives PVDO (PVD output) when PVDE is set.
        if value & 1 != 0 {
            if let Some(csr) = view.try_get(0x04) {
                view.try_set(0x04, csr | (1 << 0));
            }
        }
        if value & (1 << 1) != 0 {
            if let Some(cr) = view.try_get(0x00) {
                if cr & (1 << 4) != 0 {
                    // PVDE set — latch PVDO
                    if let Some(csr) = view.try_get(0x04) {
                        view.try_set(0x04, csr | (1 << 2));
                    }
                }
            }
        }
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if self.is_h5 {
            return match offset {
                // RM0481 §10.10.5: VOSSR@0x14 VOSRDY@3=1, ACTVOSRDY@13=1,
                // ACTVOS[15:14] mirrors VOSCR@0x10 VOS[5:4].
                0x14 => {
                    let vos = (view.try_get(0x10).unwrap_or(0) >> 4) & 0x3;
                    (value & !(0x3 << 14)) | (vos << 14) | (1 << 3) | (1 << 13)
                }
                _ => value,
            };
        }
        if self.is_l0 {
            return match offset {
                // RM0367 §6.4.2: PWR_CSR@0x04 VOSF@4=0 (ready), VREFINTRDYF@3=1,
                // REGLPF@5 mirrors CR.LPSDSR@0, PVDO@2 reflects rail under PLS.
                0x04 => {
                    let cr = view.try_get(0x00).unwrap_or(0);
                    let mut out = (value & !((1 << 2) | (1 << 4) | (1 << 5))) | (1 << 3);
                    if cr & (1 << 0) != 0 {
                        out |= 1 << 5;
                    }
                    if self.pvd_tripped(view) {
                        out |= 1 << 2;
                    }
                    out
                }
                _ => value,
            };
        }
        if self.is_wba {
            return match offset {
                // RM0493 §11.10.4: PWR_VOSR@0x0C VOSRDY@15=1 (no BOOSTRDY@14).
                0x0C => value | (1 << 15),
                // RM0493 §11.10.11: PWR_SVMSR@0x3C mirrors CR3.REGSEL@1, PVDO@4,
                // ACTVOSRDY@15=1, and 1-bit VOS@16 -> ACTVOS@16 (no U5 VDD*RDY bits).
                0x3C => {
                    let cr3 = view.try_get(0x08).unwrap_or(0);
                    let vosr = view.try_get(0x0C).unwrap_or(0);
                    let mut out = (value & !((1 << 1) | (1 << 4) | (1 << 16)))
                        | (cr3 & (1 << 1))
                        | (1 << 15)
                        | (vosr & (1 << 16));
                    if self.pvd_tripped(view) {
                        out |= 1 << 4;
                    }
                    out
                }
                _ => value,
            };
        }
        if self.is_u5 {
            return match offset {
                // RM0456 §10.8.4: VOSR@0x0C VOSRDY@15=1, BOOSTRDY@14 follows BOOSTEN@18.
                0x0C => {
                    let boost_rdy = if value & (1 << 18) != 0 { 1 << 14 } else { 0 };
                    (value & !(1 << 14)) | (1 << 15) | boost_rdy
                }
                // RM0456 §10.8.16: SVMSR@0x3C mirrors CR3.REGSEL, VOSR.VOS, SVMCR monitors.
                0x3C => {
                    let cr3 = view.try_get(0x08).unwrap_or(0);
                    let vosr = view.try_get(0x0C).unwrap_or(0);
                    let svmcr = view.try_get(0x10).unwrap_or(0);
                    let mut out = (value & !((1 << 1) | (1 << 4) | (0x3 << 16) | (0xF << 24)))
                        | (cr3 & (1 << 1))
                        | (1 << 15)
                        | (vosr & (0x3 << 16));
                    if self.pvd_tripped(view) {
                        out |= 1 << 4;
                    }
                    if svmcr & ((1 << 24) | (1 << 28)) != 0 {
                        out |= 1 << 24; // VDDUSBRDY
                    }
                    if svmcr & ((1 << 25) | (1 << 29)) != 0 {
                        out |= 1 << 25; // VDDIO2RDY
                    }
                    if svmcr & ((1 << 26) | (1 << 30)) != 0 {
                        out |= 1 << 26; // VDDA1RDY
                    }
                    if svmcr & ((1 << 27) | (1 << 30)) != 0 {
                        out |= 1 << 27; // VDDA2RDY
                    }
                    out
                }
                _ => value,
            };
        }
        if self.is_mp1 {
            return match offset {
                // CSR1@0x04: PVDO@4 when PVD tripped.
                0x04 => {
                    let mut out = value;
                    if self.pvd_tripped(view) {
                        out |= 1 << 4;
                    }
                    out
                }
                // CR2@0x08: BREN@0 -> BRRDY@16, RREN@1 -> RRRDY@17.
                0x08 => {
                    let mut out = value & !((1 << 16) | (1 << 17));
                    if value & (1 << 0) != 0 {
                        out |= 1 << 16;
                    }
                    if value & (1 << 1) != 0 {
                        out |= 1 << 17;
                    }
                    out
                }
                // CR3@0x0C: USB33DEN@24 -> USB33RDY@26, REG18EN@28 -> REG18RDY@29, REG11EN@30 -> REG11RDY@31.
                0x0C => {
                    let mut out = value & !((1 << 26) | (1 << 29) | (1 << 31));
                    if value & (1 << 24) != 0 {
                        out |= 1 << 26;
                    }
                    if value & (1 << 28) != 0 {
                        out |= 1 << 29;
                    }
                    if value & (1 << 30) != 0 {
                        out |= 1 << 31;
                    }
                    out
                }
                _ => value,
            };
        }
        if self.is_h7 {
            return match offset {
                // CSR1@0x04: ACTVOSRDY (bit 13) + ACTVOS[15:14] mirrored from D3CR.VOS[15:14].
                0x04 => {
                    let vos = view.try_get(0x18).unwrap_or(0) & (0x3 << 14);
                    let mut out = (value & !(0x3 << 14)) | vos | (1 << 13);
                    if self.pvd_tripped(view) {
                        out |= 1 << 4;
                    }
                    out
                }
                // CR2@0x08: BREN (bit 0) -> BRRDY (bit 16).
                0x08 => {
                    if value & 1 != 0 {
                        value | (1 << 16)
                    } else {
                        value & !(1 << 16)
                    }
                }
                // CR3@0x0C: USB33DEN (bit 24) -> USB33RDY (bit 26).
                0x0C => {
                    if value & (1 << 24) != 0 {
                        value | (1 << 26)
                    } else {
                        value & !(1 << 26)
                    }
                }
                // D3CR@0x18: VOSRDY (bit 13) ready for voltage scaling loops.
                0x18 => value | (1 << 13),
                _ => value,
            };
        }
        if self.is_sr2 {
            if offset == 0x14 {
                let mut out = value & !(1 << 10);
                if self.has_flash_rdy {
                    out |= 1 << 7;
                }
                // RM0351 §5.4.6: SR2.REGLPF@9 mirrors CR1.LPR@14.
                if view.try_get(0x00).unwrap_or(0) & (1 << 14) != 0 {
                    out |= 1 << 9;
                } else {
                    out &= !(1 << 9);
                }
                if self.pvd_tripped(view) {
                    out |= 1 << 11;
                }
                return out;
            }
            return value;
        }
        if offset != 0x04 {
            return value;
        }
        let mut out = value;
        // Live PVD: with PVDE set, a rail under the PLS threshold reads
        // PVDO set on CSR byte 0 — alongside (never instead of) the
        // host-latched bit, so host-driven tests are unaffected.
        if self.pvd_tripped(view) {
            out |= 1 << 2;
        }
        // STM32F4 CSR ready flags (RM0090 §5.4.1–5.4.2): only synthesized
        // when the corresponding control bit is set, so F1 (where those CR/CSR
        // bits are reserved 0) is unaffected.
        if let Some(cr) = view.try_get(0x00) {
            // F4/F7 voltage-scaling & over-drive ready flags (absent on F1/F2, which lack VOS).
            if self.has_vos {
                if cr & (0x3 << 14) != 0 {
                    out |= 1 << 14;
                }
                if cr & (1 << 16) != 0 {
                    out |= 1 << 16;
                }
                if cr & (1 << 17) != 0 {
                    out |= 1 << 17;
                }
            }
        }
        // CSR.BRE (bit 9) -> CSR.BRR (bit 3).
        if out & (1 << 9) != 0 {
            out |= 1 << 3;
        }
        out
    }
}

/// Power controller.
#[derive(Debug)]
pub struct Pwr {
    inner: RegisterFile<PwrBehavior>,
}
impl Pwr {
    /// A new `Pwr` on another chip's device tables.
    #[must_use]
    pub fn new_for<D: Device>() -> Self {
        let def = D::peripheral("PWR").expect("generated tables contain PWR");
        let is_h5 = def
            .registers
            .iter()
            .any(|r| r.name == "PWR_VOSCR" || r.name == "VOSCR");
        let has_vosr = def
            .registers
            .iter()
            .any(|r| r.name == "PWR_VOSR" || r.name == "VOSR");
        let has_radioscr = def.registers.iter().any(|r| r.name == "PWR_RADIOSCR");
        let mut behavior = PwrBehavior {
            is_h5,
            is_wba: !is_h5 && has_vosr && has_radioscr,
            is_u5: !is_h5 && has_vosr && !has_radioscr,
            ..PwrBehavior::default()
        };
        behavior.is_mp1 = !behavior.is_h5
            && !behavior.is_u5
            && !behavior.is_wba
            && def
                .registers
                .iter()
                .any(|r| r.name == "MCUCR" && r.offset == 0x14);
        behavior.is_h7 = !behavior.is_h5
            && !behavior.is_u5
            && !behavior.is_wba
            && !behavior.is_mp1
            && def.registers.iter().any(|r| r.name == "D3CR");
        let sr2 = def
            .registers
            .iter()
            .find(|r| r.name == "SR2" || r.name == "PWR_SR2");
        behavior.is_sr2 = !behavior.is_h5
            && !behavior.is_u5
            && !behavior.is_wba
            && !behavior.is_h7
            && sr2.is_some();
        behavior.is_f7 = !behavior.is_h5
            && !behavior.is_u5
            && !behavior.is_wba
            && !behavior.is_h7
            && !behavior.is_sr2
            && def
                .registers
                .iter()
                .any(|r| r.name == "CR1" && r.offset == 0x00)
            && def
                .registers
                .iter()
                .any(|r| r.name == "CSR2" && r.offset == 0x0C);
        behavior.is_l0 = !behavior.is_h5
            && !behavior.is_u5
            && !behavior.is_wba
            && !behavior.is_h7
            && !behavior.is_sr2
            && !behavior.is_f7
            && def.registers.iter().any(|r| {
                r.name == "CSR" && r.offset == 0x04 && r.fields.iter().any(|f| f.name == "VOSF")
            });
        behavior.has_vos = true;
        behavior.has_flash_rdy = sr2.is_some_and(|r| {
            r.fields.iter().any(|f| f.name == "FLASH_RDY")
                || def
                    .registers
                    .iter()
                    .any(|x| x.name == "PUCRF" || x.name == "PWR_PUCRF")
        });
        Self {
            inner: RegisterFile::new(def, behavior),
        }
    }

    /// Share the supply rail: `CSR.PVDO` then also reflects a rail under
    /// the `PLS` threshold (live, alongside the host-driven latch).
    /// Brown-out needs no wiring: it is evaluated rail-side.
    #[must_use]
    pub fn with_vdd(mut self, vdd: Arc<Mutex<VddState>>) -> Self {
        self.inner.behavior_mut().vdd = Some(vdd);
        self
    }

    /// Disable F4/F7 `VOSRDY`/`ODRDY`/`ODSWRDY` synthesis on families (such as STM32F2,
    /// RM0033) whose `PWR_CR`/`PWR_CSR` omit voltage scaling and over-drive bits.
    #[must_use]
    pub fn without_vos(mut self) -> Self {
        self.inner.behavior_mut().has_vos = false;
        self
    }
}
impl Peripheral for Pwr {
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
        "pwr"
    }
}
impl InterruptSource for Pwr {
    fn exception_number(&self) -> Option<u8> {
        None
    }
    fn pending(&self) -> u32 {
        0
    }
    fn acknowledge(&mut self, _lines: u32) {}
}
#[cfg(test)]
mod tests {
    use super::Pwr;
    use crate::device::svd::stm32f103::Stm32f103;
    use crate::device::vdd::VddState;
    use crate::device::Peripheral;
    const BASE: u32 = 0x4000_7000;
    fn write_word(p: &mut Pwr, off: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            p.write(BASE + off + i as u32, *b).unwrap();
        }
    }
    fn read_word(p: &mut Pwr, off: u32) -> u32 {
        let mut b = [0u8; 4];
        for (i, v) in b.iter_mut().enumerate() {
            *v = p.read(BASE + off + i as u32).unwrap();
        }
        u32::from_le_bytes(b)
    }
    #[test]
    fn pwr_registers_do_not_fault() {
        let mut p = Pwr::new_for::<Stm32f103>();
        write_word(&mut p, 0x00, 0x0000_0100); // CR DBP
        assert_eq!(read_word(&mut p, 0x00) & 0x100, 0x100);
        assert!(matches!(
            p.read(BASE + 0x500),
            Err(crate::error::BusError::Reserved)
        ));
    }

    #[test]
    fn pvdo_follows_rail_under_pls_threshold() {
        let vdd = VddState::shared();
        let mut p = Pwr::new_for::<Stm32f103>().with_vdd(vdd.clone());
        // PVDE + PLS=000 (2.2 V ladder bottom).
        write_word(&mut p, 0x00, 0x10);
        // Nominal rail: clear.
        assert_eq!(read_word(&mut p, 0x04) & (1 << 2), 0);
        // Dip under 2.2 V: live assert, no latch involved.
        vdd.lock().unwrap().set_millivolts(1500);
        assert_eq!(read_word(&mut p, 0x04) & (1 << 2), 1 << 2);
        // Recovery clears (live comparison, not sticky).
        vdd.lock().unwrap().set_millivolts(3300);
        assert_eq!(read_word(&mut p, 0x04) & (1 << 2), 0);
        // PVDE clear: rail dip no longer visible.
        write_word(&mut p, 0x00, 0x00);
        vdd.lock().unwrap().set_millivolts(1500);
        assert_eq!(read_word(&mut p, 0x04) & (1 << 2), 0);
    }

    #[test]
    fn pvdo_honors_pls_selection() {
        let vdd = VddState::shared();
        let mut p = Pwr::new_for::<Stm32f103>().with_vdd(vdd.clone());
        // PLS=111 (2.9 V top): a 2.5 V rail trips.
        write_word(&mut p, 0x00, 0x10 | (0x7 << 5));
        vdd.lock().unwrap().set_millivolts(2500);
        assert_eq!(read_word(&mut p, 0x04) & (1 << 2), 1 << 2);
        // Same rail under PLS=000 (2.2 V): clear.
        write_word(&mut p, 0x00, 0x10);
        assert_eq!(read_word(&mut p, 0x04) & (1 << 2), 0);
    }
}
