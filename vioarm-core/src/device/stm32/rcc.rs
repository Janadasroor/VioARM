//! The STM32F1 reset and clock control unit (`RCC`, `0x4002_1000`), driven by
//! the SVD-generated register tables.
//!
//! Every clock enable and status bit from the SVD is latched and readable; the
//! internal HSI oscillator reads as always on and ready (so
//! `while (!(RCC->CR & RCC_CR_HSIRDY))` terminates). `HSE` and the PLLs lock
//! after a modeled startup delay counted in device ticks (`HSE_STARTUP_TICKS`
//! / `PLL_STARTUP_TICKS` — deterministic, not datasheet-exact: real crystal
//! startup is millisecond-scale and component-dependent, while firmware only
//! observes poll loops) — both expressed as a [`Behavior`] hook on
//! the otherwise table-driven [`RegisterFile`]. Clock gating of the downstream
//! peripherals is not enforced here — see the `stm32` module docs.

use crate::device::svd::stm32f103;
use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::sync::{Arc, Mutex};

/// HSION bit in `CR`.
const HSION: u32 = 1 << 0;
/// HSIRDY bit in `CR` — F1 is bit 1, H7 is bit 2.
const HSIRDY_F1: u32 = 1 << 1;
const HSIRDY_H7: u32 = 1 << 2;
/// STM32G0 `CR` bits: `HSION@8`, `HSIRDY@10`, `HSI48ON@22`, `HSI48RDY@23`.
const HSION_G0: u32 = 1 << 8;
const HSIRDY_G0: u32 = 1 << 10;
const HSI48ON_G0: u32 = 1 << 22;
const HSI48RDY_G0: u32 = 1 << 23;
/// HSEON/HSERDY bits (H7 `CR` 16/17).
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
/// PLLON / PLL1ON bit in `CR`.
const PLLON: u32 = 1 << 24;
/// PLLRDY / PLL1RDY bit in `CR`.
const PLLRDY: u32 = 1 << 25;
/// H7 PLL2/PLL3.
const PLL2ON: u32 = 1 << 26;
const PLL2RDY: u32 = 1 << 27;
const PLL3ON: u32 = 1 << 28;
const PLL3RDY: u32 = 1 << 29;
/// CSI comparable (H7 CSION 7 / CSIRDY 8).
const CSION: u32 = 1 << 7;
const CSIRDY: u32 = 1 << 8;

/// `CR` lives at register offset `0x00` on every family.
const CR_OFFSET: u32 = 0x00;
/// F1-family `CFGR` (SW/HPRE/PPRE1/PPRE2/PLLSRC/PLLMUL) at `0x04`.
const CFGR_F1_OFFSET: u32 = 0x04;
/// F4-family `CFGR` (SW/HPRE/PPRE1/PPRE2) at `0x08`; `0x04` is `PLLCFGR`.
const CFGR_F4_OFFSET: u32 = 0x08;
/// F4-family `PLLCFGR` (PLLM/PLLN/PLLP/PLLSRC) at `0x04`.
const PLLCFGR_F4_OFFSET: u32 = 0x04;
/// H7 `CFGR` (SW/SWS/`TIMPRE`) at `0x10`.
const CFGR_H7_OFFSET: u32 = 0x10;
/// G0 `CFGR` (3-bit SW/SWS, `HPRE` at 11:8, single `PPRE` at 14:12) at `0x08`,
/// plus `PLLSYSCFGR` (PLLSRC/PLLM/PLLN/PLLR) at `0x0C`.
const CFGR_G0_OFFSET: u32 = 0x08;
const PLLSYSCFGR_OFFSET: u32 = 0x0C;
/// H7 `D1CFGR`/`D2CFGR`/`D3CFGR` live at `0x18`/`0x1C`/`0x20`.
const D1CFGR_OFFSET: u32 = 0x18;
const D2CFGR_OFFSET: u32 = 0x1C;
const D3CFGR_OFFSET: u32 = 0x20;
/// H7 `PLLCKSELR` (PLLSRC/DIVM1..3), `PLLCFGR` (DIVxEN), and `PLL1DIVR`.
const PLLCKSELR_OFFSET: u32 = 0x28;
const PLLCFGR_H7_OFFSET: u32 = 0x2C;
const PLLCFGR_H7_RESET: u32 = 0x01FF_0000;
const PLL1DIVR_OFFSET: u32 = 0x30;
/// H7 `PLL2DIVR` (`DIVN2`/`DIVP2`/`DIVQ2`/`DIVR2`) and `PLL3DIVR`.
const PLL2DIVR_OFFSET: u32 = 0x38;
const PLL3DIVR_OFFSET: u32 = 0x40;
/// Modeled `HSE` startup delay in device ticks (deterministic stand-in for
/// millisecond-scale crystal startup; firmware observes poll loops only).
const HSE_STARTUP_TICKS: u32 = 512;
/// LSI RC startup delay (same order as HSE; deterministic, not exact).
const LSI_STARTUP_TICKS: u32 = 512;
/// F1 `RCC_CSR` offset (LSION/LSIRDY live here on all modeled families
/// with this layout; other families ignore the CSR arm).
const BDCR_F1_OFFSET: u32 = 0x20;
const CSR_F1_OFFSET: u32 = 0x24;
/// F4 `RCC_BDCR` and `RCC_CSR` offsets (RM0090 §7.3.19–20).
const BDCR_F4_OFFSET: u32 = 0x70;
const CSR_F4_OFFSET: u32 = 0x74;
const BDCR_G0_OFFSET: u32 = 0x5C;
const CSR_G0_OFFSET: u32 = 0x60;
const BDCR_G4_OFFSET: u32 = 0x90;
const CSR_G4_OFFSET: u32 = 0x94;
const CRRCR_G4_OFFSET: u32 = 0x98;
const CSR_G4_RMVF: u32 = 1 << 23;
/// `CSR` LSION / LSIRDY / RMVF bits and reset-flag mask (bits 31:25).
const LSION: u32 = 1 << 0;
const LSIRDY: u32 = 1 << 1;
const CSR_RMVF: u32 = 1 << 24;
const CSR_RESET_FLAGS: u32 = 0xFE00_0000;
/// `BDCR` LSEON / LSERDY bits.
const LSEON: u32 = 1 << 0;
const LSERDY: u32 = 1 << 1;
/// Modeled PLL lock delay in device ticks (all three PLLs).
const PLL_STARTUP_TICKS: u32 = 128;

/// Fixed oscillator rates: the HSE default is the common 8 MHz part on
/// F-families (F0/F1/F3/F4/G4/L4) and the usual 25 MHz crystal on H7; `CSI`
/// is the H7 4 MHz RC. `HSI` is per-family. The HSE rate is host-settable
/// (`Rcc::set_hse_hz`) for boards with another crystal; firmware cannot
/// program it (no crystal-rate register exists on silicon either).
pub const HSE_HZ: u32 = 8_000_000;
/// Assumed HSE frequency on H7, in Hz.
pub const HSE_H7_HZ: u32 = 25_000_000;
/// Assumed HSE crystal frequency on STM32WBA5xxx (RM0493 §12.2), in Hz.
pub const HSE_WBA_HZ: u32 = 32_000_000;
/// CSI oscillator frequency, in Hz.
pub const CSI_HZ: u32 = 4_000_000;
/// HSI oscillator frequency on F1, in Hz.
pub const HSI_F1_HZ: u32 = 8_000_000;
/// HSI oscillator frequency on F4, in Hz.
pub const HSI_F4_HZ: u32 = 16_000_000;
/// STM32C0 internal 48 MHz oscillator (`HSI48`, RM0490 §5.2.2).
const HSI_C0_HZ: u32 = 48_000_000;
/// STM32L4 MSI frequency ladder by `CR.MSIRANGE[3:0]` (RM0351 §6.4.1).
const MSI_L4_HZ: [u32; 12] = [
    100_000, 200_000, 400_000, 800_000, 1_000_000, 2_000_000, 4_000_000, 8_000_000, 16_000_000,
    24_000_000, 32_000_000, 48_000_000,
];
const MSI_L4_DEFAULT_RANGE: u32 = 6; // 4 MHz reset value (CR = 0x63)
const MSI_L4_DEFAULT_HZ: u32 = MSI_L4_HZ[MSI_L4_DEFAULT_RANGE as usize];
/// HSI oscillator frequency on H7, in Hz.
pub const HSI_H7_HZ: u32 = 64_000_000;

/// Which `CFGR`/`PLL` register layout (and `HSI` rate) an `RCC` decodes.
/// Detected from the mounted tables in [`Rcc::for_device`]: H7 by base,
/// F4 by the `PLLCFGR` window, G4/L4 by `AHB2ENR` (F4 positions, 16 MHz
/// `HSI`), G0 by `PLLSYSCFGR` (own layout, 16 MHz `HSI`), everything else
/// (F0/F1/F3) by the F1 layout at 8 MHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum RccFamily {
    /// F0/F1/F3: `CFGR` at `0x04`, `HSI` 8 MHz.
    #[default]
    F1,
    /// F4/G4/L4: `CFGR` at `0x08` + `PLLCFGR`, `HSI` 16 MHz.
    F4,
    /// H7: `CFGR` at `0x10` + `D1CFGR`/`D2CFGR` + PLL1, `HSI` 64 MHz.
    H7,
    /// G0: `CFGR` at `0x08` (HPRE at 11:8, single PPRE) + `PLLSYSCFGR`
    /// (the `R` output drives `SYSCLK`), `HSI` 16 MHz.
    G0,
    /// G4: `CFGR@0x08` + `PLLCFGR@0x0C` + `BDCR@0x90` + `CSR@0x94` + `CRRCR@0x98`.
    G4,
    /// L4: `CR` MSI@0/HSI16@8, `CFGR@0x08` MSI/HSI16/HSE/PLL, `PLLCFGR@0x0C`, `BDCR@0x90`, `CSR@0x94` RMVF@23.
    L4,
    /// U5 (RM0456 §11): `CR@0x00`, `ICSCR1@0x08`, `CFGR1@0x1C`, `CFGR2@0x20`,
    /// `PLL1CFGR@0x28`, `PLL1DIVR@0x34`, `BDCR@0xF0`, `CSR@0xF4`.
    U5,
    /// H5 (RM0481 §11 / RM0492 §10): `CR@0x00` (`HSION@0`/`HSIRDY@1`, `HSIDIV[4:3]`,
    /// `CSION@8`/`CSIRDY@9`, `HSI48ON@12`/`HSI48RDY@13`, `HSEON@16`/`HSERDY@17`,
    /// `PLL1..3`), `CFGR1@0x1C` (3-bit `SW`/`SWS`), `CFGR2@0x20`,
    /// `PLL1CFGR@0x28` (6-bit `DIVM1`), `PLL1DIVR@0x34` (`PLL1P`), `BDCR@0xF0`, `RSR@0xF4`.
    H5,
    /// WBA (RM0493 §12): `CR@0x00` (`HSION@8`/`HSIRDY@10`, `HSEON@16`/`HSERDY@17`,
    /// `PLL1ON@24`/`PLL1RDY@25` — no MSI/HSI48/PLL2/PLL3), `CFGR1@0x1C` (`SW[1:0]`),
    /// `CFGR2@0x20`, `PLL1CFGR@0x28` (3-bit `PLL1M[10:8]`), `PLL1DIVR@0x34`,
    /// `BDCR1@0xF0` (`LSEON@0`, `LSESYSEN@7`, `LSI1ON@26`, `LSI2ON@29`), `CSR@0xF4`.
    Wba,
    /// L0 (RM0367 §7): `CR@0x00` (`HSION@0`/`HSIRDY@2`, `MSION@8`/`MSIRDY@9`,
    /// `HSEON@16`/`HSERDY@17`, `PLLON@24`/`PLLRDY@25`), `ICSCR@0x04` (`MSIRANGE[15:13]`),
    /// `CRRCR@0x08` (`HSI48ON@0`/`HSI48RDY@1`), `CFGR@0x0C` (`SW[1:0]`/`SWS[3:2]`/`PLLMUL`/`PLLDIV`),
    /// `IOPENR@0x2C`, `CSR@0x50` (`LSION@0`/`LSIRDY@1`, `LSEON@8`/`LSERDY@9`, `RMVF@23`).
    L0,
    /// STM32C0 (`RM0490` §5: 48 MHz `HSI48` with `HSIDIV[13:11]` reset `0b010`
    /// -> 12 MHz default, no PLL, `CFGR@0x08`, `CSR1@0x5C`, `CSR2@0x60`).
    C0,
    /// STM32L1 (`RM0038` §6: `CR@0x00` `HSION@0`/`HSIRDY@1`, `MSION@8`/`MSIRDY@9`,
    /// `HSEON@16`/`HSERDY@17`, `PLLON@24`/`PLLRDY@25`; `ICSCR@0x04` `MSIRANGE[15:13]`;
    /// `CFGR@0x08` `SW[1:0]`/`PLLMUL`/`PLLDIV`; `CSR@0x34` `LSION@0`/`LSEON@8`/`RMVF@24`).
    L1,
    /// STM32MP157 (`RM0436` §10.7: SET/CLR oscillator & peripheral clock gates at `0x5000_0000`).
    Mp1,
}

/// STM32L0 MSI frequency ladder by `ICSCR.MSIRANGE[15:13]` (RM0367 §7.3.2).
const MSI_L0_HZ: [u32; 7] = [
    65_536, 131_072, 262_144, 524_288, 1_048_576, 2_097_152, 4_194_304,
];
const MSI_L0_DEFAULT_HZ: u32 = MSI_L0_HZ[5]; // 2.097 MHz reset value (ICSCR = 0xB000)
const L0_ICSCR_OFFSET: u32 = 0x04;
const L0_CRRCR_OFFSET: u32 = 0x08;
const L0_CFGR_OFFSET: u32 = 0x0C;
const L0_CSR_OFFSET: u32 = 0x50;
const L1_CFGR_OFFSET: u32 = 0x08;
const L1_CSR_OFFSET: u32 = 0x34;

/// STM32U5 MSIS frequency table by `ICSCR1.MSISRANGE[31:28]` (RM0456 §11.8.2).
const MSIS_U5_HZ: [u32; 16] = [
    48_000_000, 24_000_000, 16_000_000, 12_000_000, 4_000_000, 2_000_000, 1_330_000, 1_000_000,
    3_072_000, 1_536_000, 1_024_000, 768_000, 400_000, 200_000, 133_000, 100_000,
];
const U5_ICSCR1_OFFSET: u32 = 0x08;
const U5_CFGR1_OFFSET: u32 = 0x1C;
const U5_CFGR2_OFFSET: u32 = 0x20;
const U5_PLL1CFGR_OFFSET: u32 = 0x28;
const U5_PLL1DIVR_OFFSET: u32 = 0x34;
const U5_BDCR_OFFSET: u32 = 0xF0;
const U5_CSR_OFFSET: u32 = 0xF4;

/// AHB/APB prescaler and frequency state decoded from RCC clock-configuration
/// registers, shared with the bus so timer tick scaling tracks firmware's
/// `CFGR` writes.
///
/// On F1/F4-family parts the core runs `HCLK` and `HPRE` cancels out of the
/// timer ratio; on H7 the core runs `cpu_ck = sys_ck/D1CPRE` while timers run
/// off `HCLK`, hence `d1cpre`. Absolute frequencies come from the `SW` source
/// selection plus PLL math over the oscillators (`HSI` family-fixed, `HSE`
/// host-settable, `CSI` fixed); oscillators/PLLs report ready after modeled
/// startup delays. Peripheral baud timing is NOT derived from these rates
/// (USART TX completes into the mailbox); they pin `PCLK`-relative ratios
/// and host-side inspection.
///
/// Clock gating of downstream peripherals is deliberately not enforced (see
/// `Known limitations`): every HAL enables clocks before touching a
/// peripheral, and faulting unclocked accesses would churn the 500-board
/// suite for no firmware-visible gain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClockState {
    /// AHB divider from `HPRE` (F1/F4 `CFGR`, H7 `D1CFGR`).
    pub hpre: u32,
    /// H7 CPU divider from `D1CPRE`; always 1 off-H7.
    pub d1cpre: u32,
    /// APB1 divider (`PPRE1`, H7 `D2PPRE1`).
    pub ppre1: u32,
    /// APB2 divider (`PPRE2`, H7 `D2PPRE2`).
    pub ppre2: u32,
    /// H7 D3 domain APB4 divider (`D3CFGR.D3PPRE`); always 1 off-H7.
    pub d3ppre: u32,
    /// H7 `CFGR.TIMPRE`: with divided `PPRE`, timers run 4x `PCLK`.
    pub timpre: bool,
    /// `SYSCLK` in Hz, from `SW` + PLL math over the oscillators below.
    pub sysclk_hz: u32,
    /// `HSE` crystal rate in Hz (host-settable; family default at reset).
    pub hse_hz: u32,
    /// `HSI` rate of the family this handle was stamped for.
    pub hsi_hz: u32,
    /// H7 PLL2 P output in Hz (`0` while PLL2 is off).
    pub pll2_p_hz: u32,
    /// H7 PLL2 Q output in Hz (`0` while PLL2 is off).
    pub pll2_q_hz: u32,
    /// H7 PLL2 R output in Hz (`0` while PLL2 is off).
    pub pll2_r_hz: u32,
    /// H7 PLL3 P output in Hz (`0` while PLL3 is off).
    pub pll3_p_hz: u32,
    /// H7 PLL3 Q output in Hz (`0` while PLL3 is off).
    pub pll3_q_hz: u32,
    /// H7 PLL3 R output in Hz (`0` while PLL3 is off).
    pub pll3_r_hz: u32,
    /// Jitter seed (host hook; `0` disables jitter reporting).
    pub jitter_seed: u64,
    /// Jitter depth in parts per million (clamped to 100_000 = 10%).
    pub jitter_ppm: u32,
    /// Jitter phase: advances once per frequency push, so the offset steps
    /// only when firmware reconfigures clocks (stable reads between).
    jitter_phase: u64,
    h7: bool,
}

impl ClockState {
    /// Reset state: every prescaler divides by 1 and `SW` selects `HSI`,
    /// matching SVD reset words.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            hpre: 1,
            d1cpre: 1,
            ppre1: 1,
            ppre2: 1,
            d3ppre: 1,
            timpre: false,
            sysclk_hz: HSI_F1_HZ,
            hse_hz: HSE_HZ,
            hsi_hz: HSI_F1_HZ,
            pll2_p_hz: 0,
            pll2_q_hz: 0,
            pll2_r_hz: 0,
            pll3_p_hz: 0,
            pll3_q_hz: 0,
            pll3_r_hz: 0,
            jitter_seed: 0,
            jitter_ppm: 0,
            jitter_phase: 0,
            h7: false,
        }
    }

    /// A fresh shared handle for one board: the `Rcc` writes it, the bus
    /// reads it. `Send` so it can live on the bus next to the other mailboxes.
    #[must_use]
    pub fn shared() -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self::new()))
    }

    /// Restore divider-neutral state, keeping the family stamp and the
    /// host configuration (crystal rate, jitter): mirrors the SVD reset
    /// words, which reset every prescaler to /1 and `SW` to `HSI`.
    pub fn reset_dividers(&mut self) {
        let (h7, hsi_hz, hse_hz, seed, ppm, phase) = (
            self.h7,
            self.hsi_hz,
            self.hse_hz,
            self.jitter_seed,
            self.jitter_ppm,
            self.jitter_phase,
        );
        *self = Self::new();
        self.h7 = h7;
        self.hsi_hz = hsi_hz;
        self.hse_hz = hse_hz;
        self.jitter_seed = seed;
        self.jitter_ppm = ppm;
        self.jitter_phase = phase;
        self.sysclk_hz = hsi_hz;
    }

    /// Arm deterministic frequency jitter (host/test hook): reported
    /// frequencies wobble by ±`ppm` parts per million, drawn from a PRNG
    /// seeded by `seed` and stepped once per frequency push, so reads are
    /// stable between reconfigurations and reruns are byte-identical for
    /// the same seed. `ppm` clamps to 100_000 (10%); `0` disables.
    /// Ratios (`tim_factor`) are untouched — jitter reports through the Hz
    /// getters only, until the absolute-time model (roadmap N2) consumes it.
    pub fn set_jitter(&mut self, seed: u64, ppm: u32) {
        self.jitter_seed = seed;
        self.jitter_ppm = ppm.min(100_000);
        self.jitter_phase = 0;
    }

    /// SplitMix64 finalizer over `(seed, phase)`: the deterministic draw.
    fn jitter_draw(&self) -> u64 {
        let mut x = self
            .jitter_seed
            .wrapping_add(self.jitter_phase.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        x ^= x >> 30;
        x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 27;
        x = x.wrapping_mul(0x94D0_49BB_1331_11EB);
        x ^ (x >> 31)
    }

    /// Apply the configured jitter to a computed frequency, advancing the
    /// phase. Exact (and phase-stable) while `jitter_ppm` is `0`.
    fn apply_jitter(&mut self, hz: u32) -> u32 {
        if self.jitter_ppm == 0 {
            return hz;
        }
        let ppm = i64::from(self.jitter_ppm);
        let span = 2 * ppm + 1;
        let draw = (self.jitter_draw() % span as u64) as i64 - ppm;
        self.jitter_phase = self.jitter_phase.wrapping_add(1);
        let shifted = hz as i64 + hz as i64 * draw / 1_000_000;
        u32::try_from(shifted.max(0)).unwrap_or(u32::MAX)
    }

    /// `(numerator, denominator)` of the APB `apb` (1 or 2) timer-kernel
    /// clock relative to core cycles, including the STM32 ×2 rule (timers
    /// run at twice `PCLKx` when the APB prescaler divides) and H7
    /// `CFGR.TIMPRE` (RM0433: set with a divided `PPRE`, timers run at
    /// `HCLK` for /1-/2-/4, else 4x `PCLK`).
    #[must_use]
    pub fn tim_factor(&self, apb: u8) -> (u64, u64) {
        let ppre = if apb == 2 { self.ppre2 } else { self.ppre1 };
        let d1cpre = u64::from(self.d1cpre.max(1));
        let hpre = u64::from(self.hpre.max(1));
        let ppre = u64::from(ppre.max(1));
        if self.h7 && self.timpre {
            if ppre <= 4 {
                return (d1cpre, hpre);
            }
            return (4 * d1cpre, hpre * ppre);
        }
        let k = if ppre <= 1 { 1u64 } else { 2u64 };
        if self.h7 {
            (d1cpre * k, hpre * ppre)
        } else {
            (k, ppre)
        }
    }

    /// Core clock in Hz (`HCLK` off-H7, `cpu_ck` on H7).
    #[must_use]
    pub fn cpu_hz(&self) -> u32 {
        if self.h7 {
            self.sysclk_hz / self.d1cpre.max(1)
        } else {
            self.hclk_hz()
        }
    }

    /// AHB clock in Hz.
    #[must_use]
    pub fn hclk_hz(&self) -> u32 {
        self.sysclk_hz / self.hpre.max(1)
    }

    /// APB1 clock in Hz.
    #[must_use]
    pub fn pclk1_hz(&self) -> u32 {
        self.hclk_hz() / self.ppre1.max(1)
    }

    /// APB2 clock in Hz.
    #[must_use]
    pub fn pclk2_hz(&self) -> u32 {
        self.hclk_hz() / self.ppre2.max(1)
    }

    /// D3 domain APB4 clock (`HCLK / D3PPRE`) in Hz on H7.
    #[must_use]
    pub fn pclk4_hz(&self) -> u32 {
        self.hclk_hz() / self.d3ppre.max(1)
    }

    /// `(numerator, denominator)` of the `SysTick` rate relative to core
    /// cycles: the processor clock (`HCLK`, `d1cpre`x core on H7), or that
    /// divided by 8 when firmware clears `CLKSOURCE` (`external`).
    #[must_use]
    pub fn systick_factor(&self, external: bool) -> (u64, u64) {
        let num = u64::from(if self.h7 { self.d1cpre.max(1) } else { 1 });
        (num, if external { 8 } else { 1 })
    }
}

impl Default for ClockState {
    fn default() -> Self {
        Self::new()
    }
}

/// `HPRE`-style 4-bit divider encoding (F1/F4 `CFGR`, H7 `D1CFGR`/`D1CPRE`).
fn decode_hpre(v: u32) -> u32 {
    match v {
        0..=7 => 1,
        8 => 2,
        9 => 4,
        10 => 8,
        11 => 16,
        12 => 64,
        13 => 128,
        14 => 256,
        _ => 512,
    }
}

/// `PPRE`-style 3-bit divider encoding (`PPRE1/2`, H7 `D1PPRE`/`D2PPREx`).
/// Single-APB families (F0/G0) have no `PPRE2`; those bits read 0 → /1, which
/// is exactly their undivided APB2.
fn decode_ppre(v: u32) -> u32 {
    match v {
        0..=3 => 1,
        4 => 2,
        5 => 4,
        6 => 8,
        _ => 16,
    }
}

/// RCC's synthesis: clock-ready bits in `CR`, `CFGR` SW/SWS, prescaler and
/// PLL decoding into the shared [`ClockState`].
#[derive(Clone, Debug)]
struct RccBehavior {
    hsi_rdy: u32,
    h7: bool,
    family: RccFamily,
    clock: Option<Arc<Mutex<ClockState>>>,
    /// Cached `SW` source selection (F1/F4 2 bits, H7 3 bits).
    sw: u32,
    /// F1-family PLL inputs: `PLLSRC`, `PLLXTPRE`, `PLLMUL`.
    pll_f1: (bool, bool, u32),
    /// Whether this F1-layout table has `CFGR2@0x2C` (`PREDIV[3:0]`, e.g. F3/F0).
    has_cfgr2: bool,
    /// `CFGR2.PREDIV[3:0] + 1` divider (`1..=16`, default `1`).
    prediv_f3: u32,
    /// STM32F0 `CR2@0x34` (`HSI14ON@0`/`HSI14RDY@1`, 2-bit `CFGR.PLLSRC[16:15]`).
    has_cr2_f0: bool,
    /// STM32F0 `CR2.HSI48ON@16`/`HSI48RDY@17` + `CFGR.SW=3` (48 MHz `HSI48`).
    has_hsi48_f0: bool,
    /// STM32WL/WB RCC (`EXTCFGR@0x108` with `SHDHPREF@16`/`C2HPREF@17`, 32 MHz HSE).
    is_wl_wb: bool,
    /// Cached STM32F0 2-bit `CFGR.PLLSRC[16:15]`.
    pllsrc_f0: u32,
    /// F4-family PLL inputs: `PLLM`, `PLLN`, `PLLP` divider, `PLLSRC`.
    pll_f4: (u32, u32, u32, bool),
    /// H7 PLL1 inputs: `PLLSRC`, `DIVM1`, `DIVN1`, `DIVP1`.
    pll_h7: (u32, u32, u32, u32),
    /// H7 PLL2 inputs: `DIVM2`, `DIVN2`, `DIVP2`, `DIVQ2`, `DIVR2`.
    pll2_h7: (u32, u32, u32, u32, u32),
    /// H7 PLL3 inputs: `DIVM3`, `DIVN3`, `DIVP3`, `DIVQ3`, `DIVR3`.
    pll3_h7: (u32, u32, u32, u32, u32),
    /// G0 PLL inputs: `PLLSRC`, `PLLM` (factor), `PLLN` (factor), `PLLR`
    /// (factor driving `SYSCLK`).
    pll_g0: (u32, u32, u32, u32),
    /// Host-configured `HSE` crystal rate in Hz (family default at reset;
    /// [`Rcc::set_hse_hz`]).
    hse_hz: u32,
    /// Remaining `HSE` startup ticks (`0` = ready).
    hse_startup: u32,
    lsi_startup: u32,
    /// Remaining PLL1 lock ticks (`0` = ready).
    pll_startup: u32,
    /// Remaining PLL2 lock ticks (`0` = ready).
    pll2_startup: u32,
    /// Remaining PLL3 lock ticks (`0` = ready).
    pll3_startup: u32,
    /// Cached H7 `PLLCFGR@0x2C` (`DIVP1EN..DIVR3EN`, bits 16..=24; reset `0x01FF_0000`).
    pllcfgr_h7: u32,
    /// Cached G0 `CR.HSIDIV[13:11]` exponent (`HSISYS = HSI16 >> hsidiv_g0`).
    hsidiv_g0: u32,
    msi_range_l4: u32,
    pllsrc_l4: u32,
    /// U5 `ICSCR1.MSISRANGE[31:28]` (reset 4 = 4 MHz).
    msis_range_u5: u32,
    msi_range_l0: u32,
    pll_l0: (bool, u32, u32),
    /// U5 PLL1 parameters: `(pll1src, pll1m, pll1n, pll1r)`.
    pll_u5: (u32, u32, u32, u32),
    /// H5 `CR.HSIDIV[4:3]` exponent (`HSI = 64 MHz >> hsidiv_h5`).
    hsidiv_h5: u32,
    /// H5 PLL1 parameters: `(pll1src, pll1m, pll1n, pll1p)`.
    pll_h5: (u32, u32, u32, u32),
}

impl Default for RccBehavior {
    fn default() -> Self {
        Self {
            hsi_rdy: HSIRDY_F1,
            h7: false,
            family: RccFamily::F1,
            clock: None,
            sw: 0,
            pll_f1: (false, false, 0),
            has_cfgr2: false,
            prediv_f3: 1,
            has_cr2_f0: false,
            has_hsi48_f0: false,
            is_wl_wb: false,
            pllsrc_f0: 0,
            pll_f4: (16, 192, 2, false),
            pll_h7: (0, 32, 128, 1),
            pll2_h7: (32, 128, 1, 1, 1),
            pll3_h7: (32, 128, 1, 1, 1),
            hse_hz: HSE_HZ,
            hse_startup: 0,
            lsi_startup: 0,
            pll_startup: 0,
            pll2_startup: 0,
            pll3_startup: 0,
            pllcfgr_h7: PLLCFGR_H7_RESET,
            hsidiv_g0: 0,
            msi_range_l4: MSI_L4_DEFAULT_RANGE,
            pllsrc_l4: 0,
            msis_range_u5: 4,
            msi_range_l0: 5,
            pll_l0: (false, 3, 2),
            pll_u5: (0, 1, 129, 2),
            hsidiv_h5: 0,
            pll_h5: (0, 0, 129, 2),
            pll_g0: (1, 1, 16, 1),
        }
    }
}

/// F1 `PLLMUL` field → multiplication factor (×(v+2), ×16 at the top).
fn decode_pllmul(v: u32) -> u32 {
    if v >= 14 {
        16
    } else {
        v + 2
    }
}

impl RccBehavior {
    fn push(&self, f: impl FnOnce(&mut ClockState)) {
        if let Some(clock) = &self.clock {
            f(&mut clock.lock().unwrap_or_else(|e| e.into_inner()));
        }
    }

    /// Recompute `SYSCLK` from the cached source selection + PLL inputs.
    /// Invalid PLL programming (zero dividers, unselected source) falls back
    /// to `HSI` rather than dividing by zero: silicon would misbehave, the
    /// simulator stays observable.
    fn push_sysclk(&self) {
        let hse = self.hse_hz;
        let sysclk = match self.family {
            RccFamily::F1 => {
                let (pllsrc, pllxtpre, pllmul) = self.pll_f1;
                let prediv = self.prediv_f3.max(1);
                let hse_div = if self.has_cfgr2 {
                    hse / prediv
                } else {
                    hse >> u32::from(pllxtpre)
                };
                match self.sw {
                    1 => hse,
                    2 => {
                        let src = if self.has_cr2_f0 {
                            // RM0091 §6.4.2: PLLSRC[16:15]: 00=HSI/2, 01=HSI/PREDIV, 10=HSE/PREDIV, 11=HSI48/PREDIV.
                            match self.pllsrc_f0 {
                                0 => HSI_F1_HZ / 2,
                                1 => HSI_F1_HZ / prediv,
                                2 => hse_div,
                                _ => 48_000_000 / prediv,
                            }
                        } else if pllsrc {
                            hse_div
                        } else {
                            HSI_F1_HZ / 2
                        };
                        src.saturating_mul(decode_pllmul(pllmul))
                    }
                    3 if self.has_hsi48_f0 => 48_000_000,
                    _ => HSI_F1_HZ,
                }
            }
            RccFamily::F4 => {
                let (pllm, plln, pllp, pllsrc) = self.pll_f4;
                match self.sw {
                    1 => hse,
                    2 => {
                        let src = if pllsrc { hse } else { HSI_F4_HZ };
                        let ref_ck = src / pllm.max(1);
                        ref_ck.saturating_mul(plln) / pllp.max(1)
                    }
                    _ => HSI_F4_HZ,
                }
            }
            RccFamily::G4 => {
                let (pllm, plln, pllr, pllsrc) = self.pll_f4;
                match self.sw {
                    2 => hse,
                    3 => {
                        let src = if pllsrc { hse } else { HSI_F4_HZ };
                        let ref_ck = src / pllm.max(1);
                        ref_ck.saturating_mul(plln) / pllr.max(1)
                    }
                    _ => HSI_F4_HZ,
                }
            }
            RccFamily::L4 => {
                let msi = MSI_L4_HZ[(self.msi_range_l4 as usize).min(MSI_L4_HZ.len() - 1)];
                let (pllm, plln, pllr, _) = self.pll_f4;
                match self.sw {
                    1 => HSI_F4_HZ,
                    2 => hse,
                    3 => {
                        let src = match self.pllsrc_l4 {
                            1 => msi,
                            2 => HSI_F4_HZ,
                            3 => hse,
                            _ => 0,
                        };
                        let ref_ck = src / pllm.max(1);
                        ref_ck.saturating_mul(plln) / pllr.max(1)
                    }
                    _ => msi,
                }
            }
            RccFamily::H7 => match self.sw {
                // H7 PLL DIVM/DIVN/DIVP hold the factor directly (min 1).
                1 => CSI_HZ,
                2 => hse,
                3 => {
                    if self.pllcfgr_h7 & (1 << 16) == 0 {
                        0
                    } else {
                        let (pllsrc, divm, divn, divp) = self.pll_h7;
                        let src = match pllsrc {
                            0 => HSI_H7_HZ,
                            1 => CSI_HZ,
                            2 => hse,
                            _ => 0,
                        };
                        src.checked_div(divm)
                            .map_or(0, |ref_ck| ref_ck.saturating_mul(divn.max(1)) / divp.max(1))
                    }
                }
                _ => HSI_H7_HZ,
            },
            RccFamily::G0 => match self.sw {
                // G0 `SYSCLK` runs the PLL `R` output; M/P/R are +1 encoded,
                // N direct (RM0444). LSI fallback is outside the model.
                1 => hse,
                2 => {
                    let (pllsrc, m, n, r) = self.pll_g0;
                    let src = match pllsrc {
                        2 => hse,
                        _ => HSI_F4_HZ,
                    };
                    let vco = src / m.max(1) * n.max(1);
                    vco / r.max(1)
                }
                _ => HSI_F4_HZ >> self.hsidiv_g0.min(7),
            },
            RccFamily::C0 => match self.sw {
                1 => hse,
                3 => 32_000,
                4 => 32_768,
                _ => HSI_C0_HZ >> self.hsidiv_g0.min(7),
            },
            RccFamily::U5 => {
                let msis = MSIS_U5_HZ[(self.msis_range_u5 as usize).min(MSIS_U5_HZ.len() - 1)];
                match self.sw {
                    1 => HSI_F4_HZ,
                    2 => hse,
                    3 => {
                        let (pllsrc, m, n, r) = self.pll_u5;
                        let src = match pllsrc {
                            1 => msis,
                            2 => HSI_F4_HZ,
                            3 => hse,
                            _ => 0,
                        };
                        let ref_ck = src / m.max(1);
                        ref_ck.saturating_mul(n.max(1)) / r.max(1)
                    }
                    _ => msis,
                }
            }
            RccFamily::L0 => {
                let msi = MSI_L0_HZ[(self.msi_range_l0 as usize).min(MSI_L0_HZ.len() - 1)];
                match self.sw {
                    1 => HSI_F4_HZ,
                    2 => hse,
                    3 => {
                        let (src_hse, mul, div) = self.pll_l0;
                        let src = if src_hse { hse } else { HSI_F4_HZ };
                        src.saturating_mul(mul.max(3)) / div.max(2)
                    }
                    _ => msi,
                }
            }
            RccFamily::L1 => {
                let msi = MSI_L0_HZ[(self.msi_range_l0 as usize).min(MSI_L0_HZ.len() - 1)];
                match self.sw {
                    1 => HSI_F4_HZ,
                    2 => hse,
                    3 => {
                        let (src_hse, mul, div) = self.pll_l0;
                        let src = if src_hse { hse } else { HSI_F4_HZ };
                        src.saturating_mul(mul.max(3)) / div.max(1)
                    }
                    _ => msi,
                }
            }
            RccFamily::Wba => match self.sw {
                2 => hse,
                3 => {
                    let (pllsrc, m, n, r) = self.pll_u5;
                    let src = match pllsrc {
                        2 => HSI_F4_HZ,
                        3 => hse,
                        _ => 0,
                    };
                    let ref_ck = src / m.max(1);
                    ref_ck.saturating_mul(n.max(1)) / r.max(1)
                }
                _ => HSI_F4_HZ,
            },
            RccFamily::H5 => {
                let hsi = HSI_H7_HZ >> self.hsidiv_h5.min(3);
                match self.sw {
                    1 => CSI_HZ,
                    2 => hse,
                    3 => {
                        let (pllsrc, divm, n, p) = self.pll_h5;
                        let src = match pllsrc {
                            1 => hsi,
                            2 => CSI_HZ,
                            3 => hse,
                            _ => 0,
                        };
                        src.checked_div(divm)
                            .map_or(0, |ref_ck| ref_ck.saturating_mul(n.max(1)) / p.max(1))
                    }
                    _ => hsi,
                }
            }
            RccFamily::Mp1 => {
                // RM0436 §10.7.15: MSSCKSELR.MCUSSRC[1:0]: 0=HSI (64 MHz), 1=HSE (24 MHz),
                // 2=CSI (4 MHz), 3=PLL3_P (default 209 MHz).
                match self.sw {
                    1 => hse,
                    2 => CSI_HZ,
                    3 => 209_000_000,
                    _ => HSI_H7_HZ,
                }
            }
        };
        self.push(|clock| {
            clock.sysclk_hz = clock.apply_jitter(sysclk);
            clock.hse_hz = hse;
        });
    }

    /// Recompute the H7 PLL2/PLL3 P/Q/R outputs from the cached dividers.
    /// Outputs read `0` while their PLL is off or still locking; fractional
    /// mode (`FRACN`) truncates to the integer divider (documented
    /// approximation). Takes the merged `CR` word explicitly: `on_write`
    /// runs before the store lands, so reading `CR` back would see the
    /// previous byte.
    fn push_pll23(&self, cr: u32) {
        if self.family != RccFamily::H7 {
            return;
        }
        let (pllsrc, _, _, _) = self.pll_h7;
        let src = match pllsrc {
            0 => HSI_H7_HZ,
            1 => CSI_HZ,
            2 => self.hse_hz,
            _ => 0,
        };
        let out = |divm: u32, divn: u32, divx: u32| {
            src.checked_div(divm)
                .map_or(0, |ref_ck| ref_ck.saturating_mul(divn.max(1)) / divx.max(1))
        };
        let (divm2, divn2, divp2, divq2, divr2) = self.pll2_h7;
        let (divm3, divn3, divp3, divq3, divr3) = self.pll3_h7;
        let cfg = self.pllcfgr_h7;
        let (p2, q2, r2) = if cr & PLL2ON != 0 && self.pll2_startup == 0 {
            (
                if cfg & (1 << 19) != 0 {
                    out(divm2, divn2, divp2)
                } else {
                    0
                },
                if cfg & (1 << 20) != 0 {
                    out(divm2, divn2, divq2)
                } else {
                    0
                },
                if cfg & (1 << 21) != 0 {
                    out(divm2, divn2, divr2)
                } else {
                    0
                },
            )
        } else {
            (0, 0, 0)
        };
        let (p3, q3, r3) = if cr & PLL3ON != 0 && self.pll3_startup == 0 {
            (
                if cfg & (1 << 22) != 0 {
                    out(divm3, divn3, divp3)
                } else {
                    0
                },
                if cfg & (1 << 23) != 0 {
                    out(divm3, divn3, divq3)
                } else {
                    0
                },
                if cfg & (1 << 24) != 0 {
                    out(divm3, divn3, divr3)
                } else {
                    0
                },
            )
        } else {
            (0, 0, 0)
        };
        self.push(|clock| {
            clock.pll2_p_hz = clock.apply_jitter(p2);
            clock.pll2_q_hz = clock.apply_jitter(q2);
            clock.pll2_r_hz = clock.apply_jitter(r2);
            clock.pll3_p_hz = clock.apply_jitter(p3);
            clock.pll3_q_hz = clock.apply_jitter(q3);
            clock.pll3_r_hz = clock.apply_jitter(r3);
        });
    }

    /// F1-family `CFGR` at `0x04`: SW/HPRE/PPRE1/PPRE2 + PLL inputs.
    fn note_cfgr_f1(&mut self, word: u32) {
        self.sw = word & 0x3;
        self.pllsrc_f0 = (word >> 15) & 0x3;
        let pll = (
            (word >> 16) & 1 != 0,
            (word >> 17) & 1 != 0,
            (word >> 18) & 0xF,
        );
        self.pll_f1 = pll;
        if self.has_cfgr2 {
            // RM0316 §9.4.2: CFGR.PLLXTPRE (bit 17) aliases CFGR2.PREDIV[0].
            if pll.1 && self.prediv_f3 == 1 {
                self.prediv_f3 = 2;
            } else if !pll.1 && self.prediv_f3 == 2 {
                self.prediv_f3 = 1;
            }
        }
        self.push(|clock| {
            clock.hpre = decode_hpre((word >> 4) & 0xF);
            clock.ppre1 = decode_ppre((word >> 8) & 0x7);
            clock.ppre2 = decode_ppre((word >> 11) & 0x7);
        });
        self.push_sysclk();
    }

    /// F4-family `CFGR` at `0x08`: SW/HPRE/PPRE1/PPRE2 (F4 bit positions).
    fn note_cfgr_f4(&mut self, word: u32) {
        self.sw = word & 0x3;
        self.push(|clock| {
            clock.hpre = decode_hpre((word >> 4) & 0xF);
            clock.ppre1 = decode_ppre((word >> 10) & 0x7);
            clock.ppre2 = decode_ppre((word >> 13) & 0x7);
        });
        self.push_sysclk();
    }

    /// F4-family `PLLCFGR` at `0x04`: PLLM/PLLN/PLLP/PLLSRC. (This offset is
    /// `CFGR` on F1: decoding by family, not offset alone, is what keeps F4
    /// `PLLCFGR` writes from corrupting the prescalers.)
    fn note_pllcfgr_f4(&mut self, word: u32) {
        let pllp = [2, 4, 6, 8][((word >> 16) & 0x3) as usize];
        self.pll_f4 = (
            word & 0x3F,
            (word >> 6) & 0x1FF,
            pllp,
            (word >> 22) & 1 != 0,
        );
        self.push_sysclk();
    }

    /// H7 `CFGR` at `0x10`: 3-bit SW + `TIMPRE`.
    fn note_cfgr_h7(&mut self, word: u32) {
        self.sw = word & 0x7;
        let timpre = (word >> 15) & 1 != 0;
        self.push(|clock| clock.timpre = timpre);
        self.push_sysclk();
    }

    /// G0 `CFGR` at `0x08`: 3-bit SW, `HPRE` at 11:8, one `PPRE` at 14:12
    /// driving both APB domains (G0 has a single APB for timers).
    fn note_cfgr_g0(&mut self, word: u32) {
        self.sw = word & 0x7;
        let ppre = decode_ppre((word >> 12) & 0x7);
        self.push(|clock| {
            clock.hpre = decode_hpre((word >> 8) & 0xF);
            clock.ppre1 = ppre;
            clock.ppre2 = ppre;
        });
        self.push_sysclk();
    }

    /// G0 `PLLSYSCFGR` at `0x0C`: PLLSRC/PLLM(+1)/PLLN/PLLR(+1).
    fn note_pllsyscfgr(&mut self, word: u32) {
        self.pll_g0 = (
            word & 0x3,
            ((word >> 4) & 0x7) + 1,
            (word >> 8) & 0x7F,
            ((word >> 29) & 0x7) + 1,
        );
        self.push_sysclk();
    }

    /// H7 `PLLCKSELR` at `0x28`: PLLSRC/DIVM1/DIVM2/DIVM3.
    fn note_pllckselr(&mut self, word: u32, view: &mut Registers<&mut [u32]>) {
        let (_, _, divn, divp) = self.pll_h7;
        self.pll_h7 = (word & 0x3, (word >> 4) & 0x3F, divn, divp);
        let (divm2, divn2, divp2, divq2, divr2) = self.pll2_h7;
        let (divm3, divn3, divp3, divq3, divr3) = self.pll3_h7;
        self.pll2_h7 = ((word >> 12) & 0x3F, divn2, divp2, divq2, divr2);
        self.pll3_h7 = ((word >> 20) & 0x3F, divn3, divp3, divq3, divr3);
        self.push_sysclk();
        self.push_pll23(view.get(CR_OFFSET));
    }

    /// H7 `PLL2DIVR` at `0x38` / `PLL3DIVR` at `0x40`: RM0433 encodes
    /// DIVNx/DIVPx/DIVQx/DIVRx as (factor - 1).
    fn note_pll23divr(&mut self, pll2: bool, word: u32, view: &mut Registers<&mut [u32]>) {
        let div = (
            (word & 0x1FF) + 1,
            ((word >> 9) & 0x7F) + 1,
            ((word >> 16) & 0x7F) + 1,
            ((word >> 24) & 0x7F) + 1,
        );
        if pll2 {
            let (divm, _, _, _, _) = self.pll2_h7;
            self.pll2_h7 = (divm, div.0, div.1, div.2, div.3);
        } else {
            let (divm, _, _, _, _) = self.pll3_h7;
            self.pll3_h7 = (divm, div.0, div.1, div.2, div.3);
        }
        self.push_pll23(view.get(CR_OFFSET));
    }

    /// H7 `PLL1DIVR` at `0x30`: RM0433 encodes DIVN1/DIVP1 as (factor - 1).
    fn note_pll1divr(&mut self, word: u32) {
        let (pllsrc, divm, _, _) = self.pll_h7;
        self.pll_h7 = (pllsrc, divm, (word & 0x1FF) + 1, ((word >> 9) & 0x7F) + 1);
        self.push_sysclk();
    }

    /// Push a decoded H7 `D1CFGR` word (`HPRE`/`D1CPRE`; `D1PPRE` feeds no
    /// general timer and is intentionally ignored).
    fn note_d1cfgr(&mut self, word: u32) {
        self.push(|clock| {
            clock.hpre = decode_hpre(word & 0xF);
            clock.d1cpre = decode_hpre((word >> 8) & 0xF);
        });
    }

    /// Push a decoded H7 `D2CFGR` word (`D2PPRE1/2`).
    fn note_d2cfgr(&mut self, word: u32) {
        self.push(|clock| {
            clock.ppre1 = decode_ppre((word >> 4) & 0x7);
            clock.ppre2 = decode_ppre((word >> 8) & 0x7);
        });
    }

    /// Push a decoded H7 `D3CFGR` word (`D3PPRE[6:4]`).
    fn note_d3cfgr(&mut self, word: u32) {
        self.push(|clock| {
            clock.d3ppre = decode_ppre((word >> 4) & 0x7);
        });
    }

    /// Update cached H7 `PLLCFGR@0x2C` enable bits and recompute PLL outputs.
    fn note_pllcfgr_h7(&mut self, word: u32, view: &mut Registers<&mut [u32]>) {
        self.pllcfgr_h7 = word;
        self.push_sysclk();
        self.push_pll23(view.get(CR_OFFSET));
    }
}

impl Behavior for RccBehavior {
    // Clock math is computed on access; the shared state ticks elsewhere.
    // Startup countdowns need device ticks: the tick body early-outs on a
    // single mask check when nothing is pending (~ns per step).
    fn needs_tick() -> bool {
        true
    }
    /// Count down pending oscillator/PLL startups by `delta` device ticks.
    /// PLL2/3 outputs recompute as their locks land (nothing else would
    /// refresh them: no register write happens at expiry).
    fn tick(&mut self, view: &mut Registers<&mut [u32]>, delta: u64) {
        if self.hse_startup
            | self.lsi_startup
            | self.pll_startup
            | self.pll2_startup
            | self.pll3_startup
            == 0
        {
            return;
        }
        let dt = u32::try_from(delta).unwrap_or(u32::MAX);
        self.hse_startup = self.hse_startup.saturating_sub(dt);
        self.lsi_startup = self.lsi_startup.saturating_sub(dt);
        self.pll_startup = self.pll_startup.saturating_sub(dt);
        let was2 = self.pll2_startup;
        let was3 = self.pll3_startup;
        self.pll2_startup = self.pll2_startup.saturating_sub(dt);
        self.pll3_startup = self.pll3_startup.saturating_sub(dt);
        if (was2 != 0 && self.pll2_startup == 0) || (was3 != 0 && self.pll3_startup == 0) {
            // `tick` borrows `self` mutably and `view` separately: read CR
            // first so the recompute below does not alias.
            let cr = view.get(CR_OFFSET);
            self.push_pll23(cr);
        }
    }
    /// Fresh boot: no startup pending (register words reload to OFF, and
    /// `on_read` gates ready bits on the ON bits anyway).
    fn reset(&mut self) {
        self.sw = 0;
        self.pll_f1 = (false, false, 0);
        self.pllsrc_f0 = 0;
        self.pll_f4 = (16, 192, 2, false);
        self.pll_h7 = (0, 32, 128, 1);
        self.pll2_h7 = (32, 128, 1, 1, 1);
        self.pll3_h7 = (32, 128, 1, 1, 1);
        self.hse_startup = 0;
        self.lsi_startup = 0;
        self.pll_startup = 0;
        self.pll2_startup = 0;
        self.pll3_startup = 0;
        self.pllcfgr_h7 = PLLCFGR_H7_RESET;
        self.hsidiv_g0 = if self.family == RccFamily::C0 { 2 } else { 0 };
        self.msi_range_l4 = MSI_L4_DEFAULT_RANGE;
        self.pllsrc_l4 = 0;
        self.msis_range_u5 = 4;
        self.msi_range_l0 = 5;
        self.pll_l0 = (false, 3, 2);
        self.pll_u5 = (0, 1, 129, 2);
        self.hsidiv_h5 = 0;
        self.pll_h5 = (0, 0, 129, 2);
        self.pll_g0 = (1, 1, 16, 1);
        self.prediv_f3 = 1;
    }
    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if self.family == RccFamily::Mp1 {
            return match offset {
                // OCENCLRR@0x10 reads the same state as OCENSETR@0x0C.
                0x10 => view.try_get(0x0C).unwrap_or(0),
                // OCRDYR@0x808: HSIRDY@0, HSIDIVRDY@2, CSIRDY@4, HSERDY@8 mirror OCENSETR@0x0C.
                0x808 => {
                    let en = view.try_get(0x0C).unwrap_or(0);
                    let mut rdy = 0u32;
                    if en & (1 << 0) != 0 {
                        rdy |= (1 << 0) | (1 << 2);
                    }
                    if en & (1 << 4) != 0 {
                        rdy |= 1 << 4;
                    }
                    if en & (1 << 8) != 0 {
                        rdy |= 1 << 8;
                    }
                    rdy
                }
                // MSSCKSELR@0x48, MPCKSELR@0x20, ASSCKSELR@0x24, RCK12SELR@0x28: bit 31 RDY.
                0x20 | 0x24 | 0x28 | 0x48 | 0x2C | 0x30 | 0x3C | 0x40 | 0x830 | 0x834 | 0x838
                | 0x83C => value | (1 << 31),
                // PLL1..4 CR: PLLON@0 -> PLLRDY@1.
                0x80 | 0x94 | 0x880 | 0x894 => {
                    if value & 1 != 0 {
                        value | (1 << 1)
                    } else {
                        value & !(1 << 1)
                    }
                }
                // BDCR@0x140: LSEON@0 -> LSERDY@2.
                0x140 => {
                    if value & 1 != 0 {
                        value | (1 << 2)
                    } else {
                        value & !(1 << 2)
                    }
                }
                // RDLSICR@0x144: LSION@0 -> LSIRDY@1.
                0x144 => {
                    if value & 1 != 0 {
                        value | (1 << 1)
                    } else {
                        value & !(1 << 1)
                    }
                }
                // ENCLRR / RSTCLRR registers read the paired ENSETR / RSTSETR at offset - 4.
                0x184 | 0x18C | 0x194 | 0x19C | 0x204 | 0x20C | 0x214 | 0x21C | 0xA84 | 0xA8C
                | 0xA94 | 0xA9C | 0xAA4 | 0xAAC | 0xAB4 | 0xABC | 0xAC4 | 0xACC | 0xAD4 | 0xADC => {
                    view.try_get(offset - 4).unwrap_or(0)
                }
                _ => value,
            };
        }
        if offset == CR_OFFSET {
            // Ready follows ON after the modeled startup delay; HSI/CSI
            // (internal RCs) stay instant.
            let hse = if value & HSEON != 0 && self.hse_startup == 0 {
                HSERDY
            } else {
                0
            };
            let pll = if value & PLLON != 0 && self.pll_startup == 0 {
                PLLRDY
            } else {
                0
            };
            let pll2 = if value & PLL2ON != 0 && self.pll2_startup == 0 {
                PLL2RDY
            } else {
                0
            };
            let pll3 = if value & PLL3ON != 0 && self.pll3_startup == 0 {
                PLL3RDY
            } else {
                0
            };
            let csi = if value & CSION != 0 { CSIRDY } else { 0 };
            if self.family == RccFamily::G0 {
                let hsi48 = if value & HSI48ON_G0 != 0 {
                    HSI48RDY_G0
                } else {
                    0
                };
                return value | HSION_G0 | HSIRDY_G0 | hse | pll | hsi48;
            }
            if self.family == RccFamily::C0 {
                // RM0490 §5.4.1: HSION@8->HSIRDY@10, HSEON@16->HSERDY@17 (no PLL, no HSI48ON).
                let hsi = if value & HSION_G0 != 0 { HSIRDY_G0 } else { 0 };
                let rdy_mask = HSIRDY_G0 | HSERDY;
                return (value & !rdy_mask) | hsi | hse;
            }
            if self.family == RccFamily::L4 {
                // RM0351 §6.4.1: MSION@0->MSIRDY@1, HSION@8->HSIRDY@10.
                let msi_rdy = if value & (1 << 0) != 0 { 1 << 1 } else { 0 };
                let hsi_rdy = if value & (1 << 8) != 0 { 1 << 10 } else { 0 };
                return (value & !((1 << 1) | (1 << 10)))
                    | msi_rdy
                    | hsi_rdy
                    | hse
                    | pll
                    | pll2
                    | pll3;
            }
            if self.family == RccFamily::H5 {
                // RM0481 §11.8.1: HSION@0->HSIRDY@1, HSIDIVF@5=1, CSION@8->CSIRDY@9,
                // HSI48ON@12->HSI48RDY@13, HSEON@16->HSERDY@17, PLL1..3 ON@24/26/28->RDY@25/27/29.
                let hsi = if value & (1 << 0) != 0 { 1 << 1 } else { 0 };
                let csi_h5 = if value & (1 << 8) != 0 { 1 << 9 } else { 0 };
                let hsi48 = if value & (1 << 12) != 0 { 1 << 13 } else { 0 };
                let rdy_mask =
                    (1 << 1) | (1 << 9) | (1 << 13) | HSERDY | PLLRDY | PLL2RDY | PLL3RDY;
                return (value & !rdy_mask)
                    | (1 << 5)
                    | hsi
                    | csi_h5
                    | hsi48
                    | hse
                    | pll
                    | pll2
                    | pll3;
            }
            if self.family == RccFamily::L0 {
                // RM0367 §7.3.1: HSION@0->HSIRDY@2, MSION@8->MSIRDY@9,
                // HSEON@16->HSERDY@17, PLLON@24->PLLRDY@25.
                let hsi = if value & (1 << 0) != 0 { 1 << 2 } else { 0 };
                let msi = if value & (1 << 8) != 0 { 1 << 9 } else { 0 };
                let rdy_mask = (1 << 2) | (1 << 9) | HSERDY | PLLRDY;
                return (value & !rdy_mask) | hsi | msi | hse | pll;
            }
            if self.family == RccFamily::L1 {
                // RM0038 §6.3.1: HSION@0->HSIRDY@1, MSION@8->MSIRDY@9,
                // HSEON@16->HSERDY@17, PLLON@24->PLLRDY@25.
                let hsi = if value & (1 << 0) != 0 { 1 << 1 } else { 0 };
                let msi = if value & (1 << 8) != 0 { 1 << 9 } else { 0 };
                let rdy_mask = (1 << 1) | (1 << 9) | HSERDY | PLLRDY;
                return (value & !rdy_mask) | hsi | msi | hse | pll;
            }
            if self.family == RccFamily::Wba {
                // RM0493 §12.8.1: HSION@8->HSIRDY@10, HSEON@16->HSERDY@17,
                // PLL1ON@24->PLL1RDY@25 (no MSI, HSI48, SHSI, PLL2, or PLL3).
                let hsi = if value & (1 << 8) != 0 { 1 << 10 } else { 0 };
                let rdy_mask = (1 << 10) | HSERDY | PLLRDY;
                return (value & !rdy_mask) | hsi | hse | pll;
            }
            if self.family == RccFamily::U5 {
                // RM0456 §11.8.1: MSISON@0->MSISRDY@2, MSIKON@4->MSIKRDY@5,
                // HSION@8->HSIRDY@10, HSI48ON@12->HSI48RDY@13, SHSION@14->SHSIRDY@15,
                // HSEON@16->HSERDY@17, PLL1..3 ON@24/26/28->RDY@25/27/29.
                let msis = if value & (1 << 0) != 0 { 1 << 2 } else { 0 };
                let msik = if value & (1 << 4) != 0 { 1 << 5 } else { 0 };
                let hsi = if value & (1 << 8) != 0 { 1 << 10 } else { 0 };
                let hsi48 = if value & (1 << 12) != 0 { 1 << 13 } else { 0 };
                let shsi = if value & (1 << 14) != 0 { 1 << 15 } else { 0 };
                let rdy_mask = (1 << 2)
                    | (1 << 5)
                    | (1 << 10)
                    | (1 << 13)
                    | (1 << 15)
                    | HSERDY
                    | PLLRDY
                    | PLL2RDY
                    | PLL3RDY;
                return (value & !rdy_mask)
                    | msis
                    | msik
                    | hsi
                    | hsi48
                    | shsi
                    | hse
                    | pll
                    | pll2
                    | pll3;
            }
            let h7_extra = if self.family == RccFamily::H7 {
                let hsi48 = if value & (1 << 12) != 0 { 1 << 13 } else { 0 };
                // D1CKRDY (bit 14) and D2CKRDY (bit 15) are ready on active domains.
                hsi48 | (1 << 14) | (1 << 15)
            } else {
                0
            };
            value | HSION | self.hsi_rdy | hse | pll | pll2 | pll3 | csi | h7_extra
        } else if (offset == CSR_F1_OFFSET && self.family == RccFamily::F1)
            || (offset == CSR_F4_OFFSET && self.family == RccFamily::F4)
            || (offset == CSR_G0_OFFSET && matches!(self.family, RccFamily::G0 | RccFamily::C0))
            || (offset == CSR_G4_OFFSET && matches!(self.family, RccFamily::G4 | RccFamily::L4))
            || (offset == 0x74 && self.family == RccFamily::H7)
        {
            // LSI ready follows LSION after the modeled startup delay.
            let mut out = if value & LSION != 0 && self.lsi_startup == 0 {
                value | LSIRDY
            } else {
                value & !LSIRDY
            };
            // RM0434 §8.4.27: STM32WB55 CSR.LSI2ON@2 -> LSI2RDY@3.
            if self.is_wl_wb && offset == CSR_G4_OFFSET {
                if out & (1 << 2) != 0 {
                    out |= 1 << 3;
                } else {
                    out &= !(1 << 3);
                }
            }
            out
        } else if offset == L0_CRRCR_OFFSET && self.family == RccFamily::L0 {
            // RM0367 §7.3.3: HSI48ON@0 -> HSI48RDY@1.
            if value & (1 << 0) != 0 {
                value | (1 << 1)
            } else {
                value & !(1 << 1)
            }
        } else if (offset == L0_CSR_OFFSET && self.family == RccFamily::L0)
            || (offset == L1_CSR_OFFSET && self.family == RccFamily::L1)
        {
            // RM0367 §7.3.21: LSION@0 -> LSIRDY@1, LSEON@8 -> LSERDY@9.
            let mut v = value & !((1 << 1) | (1 << 9));
            if value & (1 << 0) != 0 && self.lsi_startup == 0 {
                v |= 1 << 1;
            }
            if value & (1 << 8) != 0 {
                v |= 1 << 9;
            }
            v
        } else if offset == U5_BDCR_OFFSET && self.family == RccFamily::Wba {
            // RM0493 §12.8.23: BDCR1 LSEON@0->LSERDY@1, LSESYSEN@7->LSESYSRDY@11,
            // LSI1ON@26->LSI1RDY@27, LSI2ON@29->LSI2RDY@30.
            let mut v = value & !((1 << 1) | (1 << 11) | (1 << 27) | (1 << 30));
            if value & LSEON != 0 {
                v |= LSERDY;
            }
            if value & (1 << 7) != 0 {
                v |= 1 << 11;
            }
            if value & (1 << 26) != 0 && self.lsi_startup == 0 {
                v |= 1 << 27;
            }
            if value & (1 << 29) != 0 {
                v |= 1 << 30;
            }
            v
        } else if offset == U5_BDCR_OFFSET && matches!(self.family, RccFamily::U5 | RccFamily::H5) {
            // RM0456 §11.8.40: LSEON@0->LSERDY@1, LSION@26->LSIRDY@27.
            let mut out = if value & LSEON != 0 {
                value | LSERDY
            } else {
                value & !LSERDY
            };
            if value & (1 << 26) != 0 && self.lsi_startup == 0 {
                out |= 1 << 27;
            } else {
                out &= !(1 << 27);
            }
            out
        } else if (offset == BDCR_F1_OFFSET && self.family == RccFamily::F1)
            || (offset == BDCR_F4_OFFSET && self.family == RccFamily::F4)
            || (offset == BDCR_G0_OFFSET && matches!(self.family, RccFamily::G0 | RccFamily::C0))
            || (offset == BDCR_G4_OFFSET && matches!(self.family, RccFamily::G4 | RccFamily::L4))
            || (offset == CRRCR_G4_OFFSET && matches!(self.family, RccFamily::G4 | RccFamily::L4))
            || (offset == 0x70 && self.family == RccFamily::H7)
        {
            // LSE ready follows LSEON on F4 BDCR so HAL_RCC_OscConfig exits.
            if value & LSEON != 0 {
                value | LSERDY
            } else {
                value & !LSERDY
            }
        } else if offset == 0x34 && self.has_cr2_f0 {
            // RM0091 §6.4.14: CR2.HSI14ON@0 -> HSI14RDY@1; HSI48ON@16 -> HSI48RDY@17 (F072/F042/F091).
            let hsi14 = if value & (1 << 0) != 0 { 1 << 1 } else { 0 };
            let hsi48 = if self.has_hsi48_f0 && value & (1 << 16) != 0 {
                1 << 17
            } else {
                0
            };
            (value & !((1 << 1) | (1 << 17))) | hsi14 | hsi48
        } else if offset == 0x108 && self.is_wl_wb {
            // RM0453 §7.4.30 / RM0434 §8.4.30: EXTCFGR SHDHPREF@16 and C2HPREF@17 always ready.
            value | (1 << 16) | (1 << 17)
        } else if offset == self.cfgr_offset() {
            // SW selects SYSCLK; SWS reports it on the next read.
            match self.family {
                RccFamily::H7 | RccFamily::G0 | RccFamily::C0 | RccFamily::H5 => {
                    let sw = value & 0x7;
                    (value & !0x38) | (sw << 3)
                }
                _ => {
                    let sw = value & 0x3;
                    (value & !0xC) | (sw << 2)
                }
            }
        } else {
            value
        }
    }

    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        // Decode prescalers from the merged word (byte-lane writes merge
        // with the stored lanes first) so the shared clock tracks firmware.
        // CFGR is fully writable; SW/SWS handling is in on_read.
        let word = view.merged(offset, val, shift);
        if self.family == RccFamily::Mp1 {
            let bits = u32::from(val) << shift;
            match offset {
                // OCENSETR@0x0C: write-1-to-set oscillator enables.
                0x0C => {
                    let cur = view.try_get(0x0C).unwrap_or(0) | bits;
                    return cur;
                }
                // OCENCLRR@0x10: write-1-to-clear bits in OCENSETR@0x0C.
                0x10 => {
                    let cur = view.try_get(0x0C).unwrap_or(0) & !bits;
                    view.try_set(0x0C, cur);
                    return 0;
                }
                // MSSCKSELR@0x48: select MCU subsystem clock source (0=HSI,1=HSE,2=CSI,3=PLL3).
                0x48 => {
                    self.sw = word & 0x3;
                    self.push_sysclk();
                    return word | (1 << 31);
                }
                // MCUDIVR@0x830: MCU prescaler 1 << (div & 0xF).
                0x830 => {
                    let div = 1u32 << (word & 0xF).min(9);
                    if let Some(ref clk) = self.clock {
                        if let Ok(mut c) = clk.lock() {
                            c.hpre = div;
                        }
                    }
                    return word | (1 << 31);
                }
                // SET registers: write-1-to-set.
                0x180 | 0x188 | 0x190 | 0x198 | 0x200 | 0x208 | 0x210 | 0x218 | 0xA80 | 0xA88
                | 0xA90 | 0xA98 | 0xAA0 | 0xAA8 | 0xAB0 | 0xAB8 | 0xAC0 | 0xAC8 | 0xAD0 | 0xAD8 => {
                    return view.try_get(offset).unwrap_or(0) | bits;
                }
                // CLR registers: write-1-to-clear paired SET register at offset - 4.
                0x184 | 0x18C | 0x194 | 0x19C | 0x204 | 0x20C | 0x214 | 0x21C | 0xA84 | 0xA8C
                | 0xA94 | 0xA9C | 0xAA4 | 0xAAC | 0xAB4 | 0xABC | 0xAC4 | 0xACC | 0xAD4 | 0xADC => {
                    let cur = view.try_get(offset - 4).unwrap_or(0) & !bits;
                    view.try_set(offset - 4, cur);
                    return 0;
                }
                // MC_RSTSCLRR@0xC00: write-1-to-clear reset status flags.
                0xC00 => {
                    return view.try_get(0xC00).unwrap_or(0) & !bits;
                }
                _ => return word,
            }
        }
        match (self.family, offset) {
            (RccFamily::F1, 0x2C) if self.has_cfgr2 => {
                // RM0316 §9.4.12: CFGR2.PREDIV[3:0] divides HSE by 1..=16.
                self.prediv_f3 = (word & 0xF) + 1;
                self.pll_f1.1 = (word & 1) != 0;
                self.push_sysclk();
            }
            (RccFamily::F1, CSR_F1_OFFSET) => {
                let old = view.get(CSR_F1_OFFSET);
                if old & LSION == 0 && word & LSION != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
                if word & CSR_RMVF != 0 {
                    return word & !(CSR_RESET_FLAGS | CSR_RMVF);
                }
            }
            (RccFamily::F4, CSR_F4_OFFSET) => {
                let old = view.get(CSR_F4_OFFSET);
                if old & LSION == 0 && word & LSION != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
                if word & CSR_RMVF != 0 {
                    return word & !(CSR_RESET_FLAGS | CSR_RMVF);
                }
            }
            (RccFamily::G0 | RccFamily::C0, CSR_G0_OFFSET) => {
                let old = view.get(CSR_G0_OFFSET);
                if old & LSION == 0 && word & LSION != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
                if word & CSR_G4_RMVF != 0 {
                    return word & !(CSR_RESET_FLAGS | CSR_G4_RMVF);
                }
            }
            (RccFamily::G4 | RccFamily::L4, CSR_G4_OFFSET) => {
                let old = view.get(CSR_G4_OFFSET);
                if old & LSION == 0 && word & LSION != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
                if word & CSR_G4_RMVF != 0 {
                    return word & !(CSR_RESET_FLAGS | CSR_G4_RMVF);
                }
            }
            (RccFamily::H7, 0x74) => {
                let old = view.get(0x74);
                if old & LSION == 0 && word & LSION != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
            }
            (RccFamily::H7, 0xD0) => {
                // H7 RSR@0xD0 RMVF (bit 16): clears reset cause flags (bits 17..31).
                if word & (1 << 16) != 0 {
                    return word & 0x0000_FFFF;
                }
            }
            (RccFamily::G4 | RccFamily::L4, CFGR_F4_OFFSET) => {
                let f4_equiv =
                    (word & 0xFF) | (((word >> 8) & 0x7) << 10) | (((word >> 11) & 0x7) << 13);
                self.note_cfgr_f4(f4_equiv);
            }
            (RccFamily::G4, PLLSYSCFGR_OFFSET) => {
                let pllm = ((word >> 4) & 0xF) + 1;
                let plln = (word >> 8) & 0x7F;
                let pllr = (((word >> 25) & 0x3) + 1) * 2;
                let src_hse = (word & 0x3) == 3;
                self.pll_f4 = (pllm, plln, pllr, src_hse);
                self.push_sysclk();
            }
            (RccFamily::L4, PLLSYSCFGR_OFFSET) => {
                // RM0351 §6.4.4 / RM0438 §9.8.4: PLLM[7:4] (4-bit on L5, bit 7 reserved 0 on L4),
                // PLLN[14:8], PLLR[26:25] (/2,/4,/6,/8).
                let pllm = ((word >> 4) & 0xF) + 1;
                let plln = (word >> 8) & 0x7F;
                let pllr = (((word >> 25) & 0x3) + 1) * 2;
                self.pllsrc_l4 = word & 0x3;
                self.pll_f4 = (pllm, plln, pllr, self.pllsrc_l4 == 3);
                self.push_sysclk();
            }
            (_, CR_OFFSET) => {
                // Rising ON edges arm the modeled startup delays.
                let old = view.get(CR_OFFSET);
                if old & HSEON == 0 && word & HSEON != 0 {
                    self.hse_startup = HSE_STARTUP_TICKS;
                }
                if old & PLLON == 0 && word & PLLON != 0 {
                    self.pll_startup = PLL_STARTUP_TICKS;
                }
                if old & PLL2ON == 0 && word & PLL2ON != 0 {
                    self.pll2_startup = PLL_STARTUP_TICKS;
                }
                if old & PLL3ON == 0 && word & PLL3ON != 0 {
                    self.pll3_startup = PLL_STARTUP_TICKS;
                }
                if matches!(self.family, RccFamily::G0 | RccFamily::C0) {
                    self.hsidiv_g0 = (word >> 11) & 0x7;
                    self.push_sysclk();
                }
                if self.family == RccFamily::L4 && word & (1 << 3) != 0 {
                    self.msi_range_l4 = (word >> 4) & 0xF;
                    self.push_sysclk();
                }
                if self.family == RccFamily::H5 {
                    self.hsidiv_h5 = (word >> 3) & 0x3;
                    self.push_sysclk();
                }
                self.push_pll23(word);
            }
            (RccFamily::F1, CFGR_F1_OFFSET) => self.note_cfgr_f1(word),
            (RccFamily::F4, CFGR_F4_OFFSET) => self.note_cfgr_f4(word),
            (RccFamily::F4, PLLCFGR_F4_OFFSET) => self.note_pllcfgr_f4(word),
            (RccFamily::H7, CFGR_H7_OFFSET) => self.note_cfgr_h7(word),
            (RccFamily::H7, D1CFGR_OFFSET) => self.note_d1cfgr(word),
            (RccFamily::H7, D2CFGR_OFFSET) => self.note_d2cfgr(word),
            (RccFamily::H7, D3CFGR_OFFSET) => self.note_d3cfgr(word),
            (RccFamily::H7, PLLCKSELR_OFFSET) => self.note_pllckselr(word, view),
            (RccFamily::H7, PLLCFGR_H7_OFFSET) => self.note_pllcfgr_h7(word, view),
            (RccFamily::H7, PLL1DIVR_OFFSET) => self.note_pll1divr(word),
            (RccFamily::H7, PLL2DIVR_OFFSET) => self.note_pll23divr(true, word, view),
            (RccFamily::H7, PLL3DIVR_OFFSET) => self.note_pll23divr(false, word, view),
            (RccFamily::G0 | RccFamily::C0, CFGR_G0_OFFSET) => self.note_cfgr_g0(word),
            (RccFamily::G0, PLLSYSCFGR_OFFSET) => self.note_pllsyscfgr(word),
            (RccFamily::U5, U5_ICSCR1_OFFSET) => {
                if word & (1 << 23) != 0 {
                    self.msis_range_u5 = (word >> 28) & 0xF;
                    self.push_sysclk();
                }
            }
            (RccFamily::L0 | RccFamily::L1, L0_ICSCR_OFFSET) => {
                self.msi_range_l0 = (word >> 13) & 0x7;
                self.push_sysclk();
            }
            (RccFamily::L0, L0_CFGR_OFFSET) => {
                const L0_PLLMUL: [u32; 9] = [3, 4, 6, 8, 12, 16, 24, 32, 48];
                self.sw = word & 0x3;
                let hpre = decode_hpre((word >> 4) & 0xF);
                let ppre1 = decode_ppre((word >> 8) & 0x7);
                let ppre2 = decode_ppre((word >> 11) & 0x7);
                let src_hse = word & (1 << 16) != 0;
                let mul_idx = ((word >> 18) & 0xF) as usize;
                let mul = *L0_PLLMUL.get(mul_idx).unwrap_or(&3);
                let div = (((word >> 22) & 0x3) + 1).max(2);
                self.pll_l0 = (src_hse, mul, div);
                self.push(|clock| {
                    clock.hpre = hpre;
                    clock.ppre1 = ppre1;
                    clock.ppre2 = ppre2;
                });
                self.push_sysclk();
            }
            (RccFamily::L1, L1_CFGR_OFFSET) => {
                const L1_PLLMUL: [u32; 9] = [3, 4, 6, 8, 12, 16, 24, 32, 48];
                self.sw = word & 0x3;
                let hpre = decode_hpre((word >> 4) & 0xF);
                let ppre1 = decode_ppre((word >> 8) & 0x7);
                let ppre2 = decode_ppre((word >> 11) & 0x7);
                let src_hse = word & (1 << 16) != 0;
                let mul_idx = ((word >> 18) & 0xF) as usize;
                let mul = *L1_PLLMUL.get(mul_idx).unwrap_or(&3);
                let div = ((word >> 22) & 0x3) + 1;
                self.pll_l0 = (src_hse, mul, div);
                self.push(|clock| {
                    clock.hpre = hpre;
                    clock.ppre1 = ppre1;
                    clock.ppre2 = ppre2;
                });
                self.push_sysclk();
            }
            (RccFamily::L0, L0_CSR_OFFSET) => {
                let old = view.get(L0_CSR_OFFSET);
                if old & (1 << 0) == 0 && word & (1 << 0) != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
                if word & CSR_G4_RMVF != 0 {
                    return word & !(CSR_RESET_FLAGS | CSR_G4_RMVF);
                }
            }
            (RccFamily::L1, L1_CSR_OFFSET) => {
                let old = view.get(L1_CSR_OFFSET);
                if old & (1 << 0) == 0 && word & (1 << 0) != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
                if word & CSR_RMVF != 0 {
                    return word & !(CSR_RESET_FLAGS | CSR_RMVF);
                }
            }
            (RccFamily::U5 | RccFamily::Wba, U5_CFGR1_OFFSET) => {
                self.sw = word & 0x3;
                self.push_sysclk();
            }
            (RccFamily::U5 | RccFamily::Wba, U5_CFGR2_OFFSET) => {
                let hpre = decode_hpre(word & 0xF);
                let ppre1 = decode_ppre((word >> 4) & 0x7);
                let ppre2 = decode_ppre((word >> 8) & 0x7);
                self.push(|clock| {
                    clock.hpre = hpre;
                    clock.ppre1 = ppre1;
                    clock.ppre2 = ppre2;
                });
            }
            (RccFamily::U5, U5_PLL1CFGR_OFFSET) => {
                let pllsrc = word & 0x3;
                let pllm = ((word >> 8) & 0xF) + 1;
                self.pll_u5.0 = pllsrc;
                self.pll_u5.1 = pllm;
                self.push_sysclk();
            }
            (RccFamily::Wba, U5_PLL1CFGR_OFFSET) => {
                // RM0493 §12.8.8: PLL1M[10:8] is 3-bit on STM32WBA5xxx.
                let pllsrc = word & 0x3;
                let pllm = ((word >> 8) & 0x7) + 1;
                self.pll_u5.0 = pllsrc;
                self.pll_u5.1 = pllm;
                self.push_sysclk();
            }
            (RccFamily::U5 | RccFamily::Wba, U5_PLL1DIVR_OFFSET) => {
                let plln = (word & 0x1FF) + 1;
                let pllr = ((word >> 24) & 0x7F) + 1;
                self.pll_u5.2 = plln;
                self.pll_u5.3 = pllr;
                self.push_sysclk();
            }
            (RccFamily::U5 | RccFamily::Wba, U5_BDCR_OFFSET) => {
                let old = view.get(U5_BDCR_OFFSET);
                if old & (1 << 26) == 0 && word & (1 << 26) != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
            }
            (RccFamily::U5 | RccFamily::Wba, U5_CSR_OFFSET) => {
                if word & CSR_G4_RMVF != 0 {
                    return word & !(CSR_RESET_FLAGS | CSR_G4_RMVF);
                }
            }
            (RccFamily::H5, U5_CFGR1_OFFSET) => {
                self.sw = word & 0x7;
                self.push_sysclk();
            }
            (RccFamily::H5, U5_CFGR2_OFFSET) => {
                let hpre = decode_hpre(word & 0xF);
                let ppre1 = decode_ppre((word >> 4) & 0x7);
                let ppre2 = decode_ppre((word >> 8) & 0x7);
                self.push(|clock| {
                    clock.hpre = hpre;
                    clock.ppre1 = ppre1;
                    clock.ppre2 = ppre2;
                });
            }
            (RccFamily::H5, U5_PLL1CFGR_OFFSET) => {
                let pllsrc = word & 0x3;
                let divm = (word >> 8) & 0x3F;
                self.pll_h5.0 = pllsrc;
                self.pll_h5.1 = divm;
                self.push_sysclk();
            }
            (RccFamily::H5, U5_PLL1DIVR_OFFSET) => {
                let plln = (word & 0x1FF) + 1;
                let pllp = ((word >> 9) & 0x7F) + 1;
                self.pll_h5.2 = plln;
                self.pll_h5.3 = pllp;
                self.push_sysclk();
            }
            (RccFamily::H5, U5_BDCR_OFFSET) => {
                let old = view.get(U5_BDCR_OFFSET);
                if old & (1 << 26) == 0 && word & (1 << 26) != 0 {
                    self.lsi_startup = LSI_STARTUP_TICKS;
                }
            }
            (RccFamily::H5, U5_CSR_OFFSET) if word & CSR_G4_RMVF != 0 => {
                return word & !(CSR_RESET_FLAGS | CSR_G4_RMVF);
            }
            _ => {}
        }
        word
    }
}

impl RccBehavior {
    /// The `CFGR` offset for this family (also keyed in `on_read`).
    const fn cfgr_offset(&self) -> u32 {
        match self.family {
            RccFamily::F1 => CFGR_F1_OFFSET,
            RccFamily::F4 | RccFamily::G4 | RccFamily::L4 => CFGR_F4_OFFSET,
            RccFamily::H7 => CFGR_H7_OFFSET,
            RccFamily::G0 | RccFamily::C0 => CFGR_G0_OFFSET,
            RccFamily::L0 => L0_CFGR_OFFSET,
            RccFamily::L1 => L1_CFGR_OFFSET,
            RccFamily::U5 | RccFamily::H5 | RccFamily::Wba => U5_CFGR1_OFFSET,
            RccFamily::Mp1 => 0x48,
        }
    }
}

/// The `RCC` register file, table-driven from the SVD.
#[derive(Debug)]
pub struct Rcc {
    inner: RegisterFile<RccBehavior>,
}

impl Rcc {
    /// A new `RCC` at the STM32F1 base address.
    ///
    /// # Panics
    /// Panics if the generated device tables do not contain the `RCC`
    /// peripheral (a build-time invariant enforced by conformance tests).
    #[must_use]
    pub fn new() -> Self {
        Self::for_device::<stm32f103::Stm32f103>()
    }

    /// A new `RCC` on another chip's device tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain the `RCC` peripheral.
    #[must_use]
    pub fn for_device<D: Device>() -> Self {
        let def = D::peripheral("RCC").expect("generated tables contain RCC");
        // H7 RCC lives at 0x58024400 with HSIRDY at bit2; F1/F4/etc at
        // 0x4002xxxx use bit1. Derive the synthesized bit from the base so
        // we don't OR both shims on every read.
        let h7 = def.base == 0x5802_4400;
        let hsi_rdy = if h7 { HSIRDY_H7 } else { HSIRDY_F1 };
        // `CFGR` layout follows the family: H7 by base, F4 by its `PLLCFGR`
        // window, G4/L4 by `AHB2ENR` (F4 positions, 16 MHz `HSI`), G0 by
        // `PLLSYSCFGR` (own layout, 16 MHz `HSI`), the rest (F0/F1/F3) by
        // the F1 layout at 8 MHz.
        let has = |name: &str| def.registers.iter().any(|r| r.name == name);
        let family = if h7 {
            RccFamily::H7
        } else if def.base == 0x5000_0000 && has("OCENSETR") {
            RccFamily::Mp1
        } else if has("RCC_PLL1CFGR") && has("RCC_CFGR1") && has("RCC_CSICFGR") {
            RccFamily::H5
        } else if has("RCC_PLL1CFGR") && has("RCC_CFGR1") && has("RCC_BDCR1") {
            RccFamily::Wba
        } else if has("RCC_PLL1CFGR") && has("RCC_CFGR1") {
            RccFamily::U5
        } else if has("IOPENR")
            && def
                .registers
                .iter()
                .any(|r| r.name == "CFGR" && r.offset == L0_CFGR_OFFSET)
        {
            RccFamily::L0
        } else if has("ICSCR")
            && !has("IOPENR")
            && !has("PLLCFGR")
            && def
                .registers
                .iter()
                .any(|r| r.name == "CSR" && r.offset == L1_CSR_OFFSET)
        {
            RccFamily::L1
        } else if has("IOPENR") && has("CSR1") && has("CSR2") {
            RccFamily::C0
        } else if has("IOPENR") {
            RccFamily::G0
        } else if has("PLLSAI1CFGR") || has("EXTCFGR") {
            RccFamily::L4
        } else if has("CRRCR") || has("CCIPR2") {
            RccFamily::G4
        } else if has("PLLSYSCFGR") {
            RccFamily::G0
        } else if has("PLLCFGR") || has("AHB2ENR") {
            RccFamily::F4
        } else {
            RccFamily::F1
        };
        let has_cr2_f0 = family == RccFamily::F1 && has("CR2");
        let has_hsi48_f0 = has_cr2_f0
            && def
                .registers
                .iter()
                .any(|r| r.name == "CR2" && r.fields.iter().any(|f| f.name == "HSI48ON"));
        Self {
            inner: RegisterFile::new(
                def,
                RccBehavior {
                    hsi_rdy,
                    h7,
                    family,
                    has_cfgr2: family == RccFamily::F1
                        && def
                            .registers
                            .iter()
                            .any(|r| r.name == "CFGR2" && r.offset == 0x2C),
                    has_cr2_f0,
                    has_hsi48_f0,
                    is_wl_wb: has("EXTCFGR"),
                    hsidiv_h5: if family == RccFamily::H5 {
                        def.registers
                            .iter()
                            .find(|r| r.offset == CR_OFFSET)
                            .map_or(0, |r| (r.reset >> 3) & 0x3)
                    } else {
                        0
                    },
                    hsidiv_g0: if family == RccFamily::C0 { 2 } else { 0 },
                    msi_range_l0: 5,
                    pll_l0: (false, 3, 2),
                    hse_hz: if h7 {
                        HSE_H7_HZ
                    } else if family == RccFamily::Mp1 {
                        24_000_000
                    } else if family == RccFamily::Wba || has("EXTCFGR") {
                        HSE_WBA_HZ
                    } else {
                        HSE_HZ
                    },
                    ..RccBehavior::default()
                },
            ),
        }
    }

    /// Set the board's `HSE` crystal rate in Hz (host/test hook: firmware
    /// cannot program a crystal rate, HALs assume the board crystal).
    /// Recomputes `SYSCLK` and the H7 PLL outputs immediately.
    pub fn set_hse_hz(&mut self, hz: u32) {
        let behavior = self.inner.behavior_mut();
        behavior.hse_hz = hz.max(1);
        behavior.push_sysclk();
        let hse = behavior.hse_hz;
        behavior.push(|clock| clock.hse_hz = hse);
    }

    /// Share prescaler state with the bus: `CFGR`/`D1CFGR`/`D2CFGR`/PLL writes
    /// update `clock`, which the bus reads to scale timer ticks. Boards call
    /// this once and hand the same handle to `SystemMemory::set_clock`.
    #[must_use]
    pub fn with_clock(mut self, clock: Arc<Mutex<ClockState>>) -> Self {
        let behavior = self.inner.behavior();
        let (h7, family, hsidiv_h5, hse_hz) = (
            behavior.h7,
            behavior.family,
            behavior.hsidiv_h5,
            behavior.hse_hz,
        );
        self.inner.behavior_mut().clock = Some(clock.clone());
        // The SVD reset words are divider-neutral (/1 everywhere, `SW` =
        // `HSI`), matching a fresh handle; stamp the family in case the
        // handle is reused.
        let hsi_hz = match family {
            RccFamily::F1 => HSI_F1_HZ,
            RccFamily::F4 | RccFamily::G0 | RccFamily::G4 | RccFamily::Wba => HSI_F4_HZ,
            RccFamily::L0 | RccFamily::L1 => MSI_L0_DEFAULT_HZ,
            RccFamily::L4 | RccFamily::U5 => MSI_L4_DEFAULT_HZ,
            RccFamily::H7 | RccFamily::Mp1 => HSI_H7_HZ,
            RccFamily::H5 => HSI_H7_HZ >> hsidiv_h5.min(3),
            RccFamily::C0 => HSI_C0_HZ >> 2,
        };

        let mut clock = clock.lock().unwrap_or_else(|e| e.into_inner());
        clock.h7 = h7;
        clock.hsi_hz = hsi_hz;
        clock.hse_hz = hse_hz;
        clock.sysclk_hz = hsi_hz;
        self
    }
}

impl Default for Rcc {
    fn default() -> Self {
        Self::new()
    }
}

impl Peripheral for Rcc {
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
        // SVD reset words are divider-neutral; keep the shared handle in
        // lockstep so a rebooted board reboots its clocks too.
        if let Some(clock) = &self.inner.behavior().clock {
            clock
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .reset_dividers();
        }
    }

    fn tick(&mut self, delta: u64) {
        self.inner.tick(delta);
    }

    fn name(&self) -> &'static str {
        "rcc"
    }
}

impl InterruptSource for Rcc {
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
    use super::{Rcc, HSION, HSIRDY_F1 as HSIRDY, PLLON, PLLRDY};
    use crate::device::Peripheral;
    use crate::error::BusError;

    const BASE: u32 = 0x4002_1000;
    const CR: u32 = 0x00;
    const APB2ENR: u32 = 0x18;
    const APB1ENR: u32 = 0x1C;

    #[allow(clippy::cast_possible_truncation)]
    fn write_word(r: &mut Rcc, addr: u32, val: u32) {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            r.write(addr.wrapping_add(i as u32), *b).unwrap();
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn read_word(r: &mut Rcc, addr: u32) -> u32 {
        let mut bytes = [0u8; 4];
        for (i, b) in bytes.iter_mut().enumerate() {
            *b = r.read(addr.wrapping_add(i as u32)).unwrap();
        }
        u32::from_le_bytes(bytes)
    }

    #[test]
    fn hsi_is_always_on_and_ready() {
        let mut r = Rcc::new();
        assert_eq!(
            read_word(&mut r, BASE + CR) & (HSION | HSIRDY),
            HSION | HSIRDY
        );
    }

    #[test]
    fn pll_locks_after_modeled_delay() {
        let mut r = Rcc::new();
        write_word(&mut r, BASE + CR, PLLON);
        assert_eq!(
            read_word(&mut r, BASE + CR) & PLLRDY,
            0,
            "not ready immediately"
        );
        r.tick(127);
        assert_eq!(read_word(&mut r, BASE + CR) & PLLRDY, 0);
        r.tick(1);
        assert_eq!(read_word(&mut r, BASE + CR) & PLLRDY, PLLRDY);
    }

    #[test]
    fn hse_reports_ready_after_startup_ticks() {
        const HSEON: u32 = 1 << 16;
        const HSERDY: u32 = 1 << 17;
        let mut r = Rcc::new();
        write_word(&mut r, BASE + CR, HSEON);
        assert_eq!(read_word(&mut r, BASE + CR) & HSERDY, 0);
        r.tick(511);
        assert_eq!(read_word(&mut r, BASE + CR) & HSERDY, 0);
        r.tick(1);
        assert_eq!(read_word(&mut r, BASE + CR) & HSERDY, HSERDY);
        // Disabling drops readiness at once; HSI never waits.
        write_word(&mut r, BASE + CR, 0);
        assert_eq!(read_word(&mut r, BASE + CR) & HSERDY, 0);
        assert_ne!(read_word(&mut r, BASE + CR) & HSION, 0);
    }

    /// LSI ready follows LSION after the modeled delay (Zephyr's fixed
    /// clock init spins on `LSIRDY`).
    #[test]
    fn lsi_reports_ready_after_startup_ticks() {
        const CSR: u32 = 0x24;
        const LSION: u32 = 1 << 0;
        const LSIRDY: u32 = 1 << 1;
        let mut r = Rcc::new();
        assert_eq!(read_word(&mut r, BASE + CSR) & LSIRDY, 0);
        write_word(&mut r, BASE + CSR, LSION);
        assert_eq!(read_word(&mut r, BASE + CSR) & LSIRDY, 0);
        r.tick(511);
        assert_eq!(read_word(&mut r, BASE + CSR) & LSIRDY, 0);
        r.tick(1);
        assert_eq!(read_word(&mut r, BASE + CSR) & LSIRDY, LSIRDY);
        write_word(&mut r, BASE + CSR, 0);
        assert_eq!(read_word(&mut r, BASE + CSR) & LSIRDY, 0);
    }

    #[test]
    fn enable_bits_roundtrip() {
        let mut r = Rcc::new();
        write_word(&mut r, BASE + APB2ENR, 0x0000_4014);
        write_word(&mut r, BASE + APB1ENR, 0x0000_0001);
        assert_eq!(read_word(&mut r, BASE + APB2ENR), 0x0000_4014);
        assert_eq!(read_word(&mut r, BASE + APB1ENR), 0x0000_0001);
    }

    #[test]
    fn reset_restores_svd_values() {
        let mut r = Rcc::new();
        write_word(&mut r, BASE + CR, PLLON);
        write_word(&mut r, BASE + APB2ENR, 0xFFFF_FFFF);
        r.reset();
        // SVD CR reset is 0x83 (HSION|HSIRDY_F1| bit7); H7 would synthesize
        // HSIRDY_H7 (0x84) instead, so F1 reads 0x83.
        assert_eq!(read_word(&mut r, BASE + CR) & 0xFF, 0x83);
        assert_eq!(read_word(&mut r, BASE + APB2ENR), 0);
    }

    #[test]
    fn addresses_outside_the_window_are_reserved() {
        let mut r = Rcc::new();
        assert!(matches!(r.read(BASE + 0x28), Err(BusError::Reserved)));
        assert!(matches!(r.write(BASE - 4, 0), Err(BusError::Reserved)));
    }

    #[test]
    fn cfgr_prescalers_decode_into_shared_clock() {
        use super::ClockState;
        let clock = ClockState::shared();
        let mut r = Rcc::new().with_clock(clock.clone());
        // HPRE=/2, PPRE1=/4, PPRE2=/2: (8<<4)|(5<<8)|(4<<11).
        write_word(&mut r, BASE + super::CFGR_F1_OFFSET, 0x2580);
        {
            let clock = clock.lock().unwrap();
            assert_eq!(
                (clock.hpre, clock.d1cpre, clock.ppre1, clock.ppre2),
                (2, 1, 4, 2)
            );
            // Timer ratios relative to core: APB1 2/4, APB2 2/2 (×2 rule).
            assert_eq!(clock.tim_factor(1), (2, 4));
            assert_eq!(clock.tim_factor(2), (2, 2));
        }
        // PPRE1=/1: no ×2 rule, full rate.
        write_word(&mut r, BASE + super::CFGR_F1_OFFSET, 0x80);
        assert_eq!(clock.lock().unwrap().tim_factor(1), (1, 1));
    }

    #[test]
    fn reset_restores_divider_neutral_clocks() {
        use super::ClockState;
        let clock = ClockState::shared();
        let mut r = Rcc::new().with_clock(clock.clone());
        write_word(&mut r, BASE + super::CFGR_F1_OFFSET, 0xFFFF_FFFF);
        assert_ne!(clock.lock().unwrap().ppre1, 1);
        r.reset();
        // NOTE: bind one guard — two `lock()`s in one expression deadlocks
        // a non-reentrant `Mutex`.
        {
            let clock = clock.lock().unwrap();
            assert_eq!((clock.hpre, clock.ppre1), (1, 1));
        }
    }

    #[test]
    fn h7_decodes_d1cfgr_d2cfgr_not_cfgr() {
        use super::ClockState;
        use crate::device::svd::stm32h743::Stm32h743;
        let clock = ClockState::shared();
        let mut r = Rcc::for_device::<Stm32h743>().with_clock(clock.clone());
        // CFGR@0x04 writes must not touch prescalers on H7.
        write_word(&mut r, 0x5802_4400 + super::CFGR_F1_OFFSET, 0xFFFF_FFFF);
        {
            let clock = clock.lock().unwrap();
            assert_eq!((clock.hpre, clock.ppre1), (1, 1));
        }
        // D1CFGR@0x18: HPRE=/2 (nibble 8), D1CPRE=/4 (nibble 9).
        // D2CFGR@0x1C: D2PPRE1=/2, D2PPRE2=/4.
        write_word(&mut r, 0x5802_4400 + super::D1CFGR_OFFSET, 0x908);
        write_word(&mut r, 0x5802_4400 + super::D2CFGR_OFFSET, 0x540);
        let clock = clock.lock().unwrap();
        assert_eq!(
            (clock.hpre, clock.d1cpre, clock.ppre1, clock.ppre2),
            (2, 4, 2, 4)
        );
        // H7 APB1 timer ratio: (d1cpre*2)/(hpre*ppre1) = 8/4.
        assert_eq!(clock.tim_factor(1), (8, 4));
    }

    #[test]
    fn f1_pll_programs_72mhz() {
        use super::ClockState;
        let clock = ClockState::shared();
        let mut r = Rcc::new().with_clock(clock.clone());
        // HSE on, PLL x9 (PLLMUL=7), SW=PLL.
        write_word(&mut r, BASE + CR, PLLON);
        r.tick(128);
        assert_eq!(read_word(&mut r, BASE + CR) & PLLRDY, PLLRDY);
        write_word(&mut r, BASE + 0x04, 0x001D_0002);
        let c = clock.lock().unwrap();
        assert_eq!(c.sysclk_hz, 72_000_000);
        assert_eq!(c.cpu_hz(), 72_000_000);
        assert_eq!(
            (c.hclk_hz(), c.pclk1_hz(), c.pclk2_hz()),
            (72_000_000, 72_000_000, 72_000_000)
        );
    }

    #[test]
    fn f4_pll_programs_168mhz_and_pllcfgr_does_not_touch_dividers() {
        use super::ClockState;
        use crate::device::svd::stm32f407::Stm32f407;
        let clock = ClockState::shared();
        let mut r = Rcc::for_device::<Stm32f407>().with_clock(clock.clone());
        const F4: u32 = 0x4002_3800;
        // SW=PLL, PPRE1=/2 via the real F4 CFGR@0x08.
        write_word(&mut r, F4 + 0x08, 0x0000_1002);
        // PLLCFGR@0x04: PLLM=8, PLLN=336, PLLP=/2, PLLSRC=HSE.
        write_word(&mut r, F4 + 0x04, 8 | (336 << 6) | (1 << 22));
        let c = clock.lock().unwrap();
        // The PLLCFGR low bits must not decode as HPRE/PPRE (old offset bug).
        assert_eq!((c.hpre, c.ppre1, c.ppre2), (1, 2, 1));
        assert_eq!(c.sysclk_hz, 168_000_000);
        assert_eq!(c.pclk1_hz(), 84_000_000);
        // Timer kernel on divided APB1 runs at 2x PCLK1 = SYSCLK here.
        assert_eq!(c.tim_factor(1), (2, 2));
    }

    #[test]
    fn h7_timpre_selects_x4_and_sws_follows_sw() {
        use super::ClockState;
        use crate::device::svd::stm32h743::Stm32h743;
        const H7: u32 = 0x5802_4400;
        let clock = ClockState::shared();
        let mut r = Rcc::for_device::<Stm32h743>().with_clock(clock.clone());
        // D2PPRE1=/8, D1 dividers /1: TIMPRE=0 -> 2/8, TIMPRE=1 -> 4/8.
        write_word(&mut r, H7 + super::D2CFGR_OFFSET, 0x60);
        write_word(&mut r, H7 + super::CFGR_H7_OFFSET, 0);
        assert_eq!(clock.lock().unwrap().tim_factor(1), (2, 8));
        write_word(&mut r, H7 + super::CFGR_H7_OFFSET, 1 << 15);
        assert_eq!(clock.lock().unwrap().tim_factor(1), (4, 8));
        // SW=PLL1 reports back through SWS.
        write_word(&mut r, H7 + super::CFGR_H7_OFFSET, (1 << 15) | 3);
        assert_eq!(read_word(&mut r, H7 + super::CFGR_H7_OFFSET) & 0x38, 0x18);
    }

    #[test]
    fn h7_pll1_p_programs_sysclk() {
        use super::ClockState;
        use crate::device::svd::stm32h743::Stm32h743;
        const H7: u32 = 0x5802_4400;
        let clock = ClockState::shared();
        let mut r = Rcc::for_device::<Stm32h743>().with_clock(clock.clone());
        // HSE 25 MHz / DIVM1=25 = 1 MHz ref, x DIVN1=240 (reg 239), / DIVP1=1 (reg 0).
        write_word(&mut r, H7 + super::PLLCKSELR_OFFSET, 2 | (25 << 4));
        write_word(&mut r, H7 + super::PLL1DIVR_OFFSET, 239);
        write_word(&mut r, H7 + super::CFGR_H7_OFFSET, 3);
        assert_eq!(clock.lock().unwrap().sysclk_hz, 240_000_000);
    }

    #[test]
    fn g0_pll_r_programs_sysclk() {
        use super::ClockState;
        use crate::device::svd::stm32g081::Stm32g081;
        const G0: u32 = 0x4002_1000;
        let clock = ClockState::shared();
        let mut r = Rcc::for_device::<Stm32g081>().with_clock(clock.clone());
        assert_eq!(clock.lock().unwrap().sysclk_hz, super::HSI_F4_HZ);
        // HSI 16 MHz / M=1 x N=16 / R=2 = 128 MHz. SW=PLL.
        write_word(&mut r, G0 + 0x0C, 1 | (16 << 8) | (1 << 29));
        write_word(&mut r, G0 + 0x08, 2);
        let c = clock.lock().unwrap();
        assert_eq!(c.sysclk_hz, 128_000_000);
        assert_eq!(
            (c.cpu_hz(), c.pclk1_hz(), c.pclk2_hz()),
            (128_000_000, 128_000_000, 128_000_000)
        );
    }

    #[test]
    fn reset_returns_to_hsi() {
        use super::ClockState;
        let clock = ClockState::shared();
        let mut r = Rcc::new().with_clock(clock.clone());
        write_word(&mut r, BASE + 0x04, 0x001D_0002);
        assert_eq!(clock.lock().unwrap().sysclk_hz, 72_000_000);
        r.reset();
        assert_eq!(clock.lock().unwrap().sysclk_hz, super::HSI_F1_HZ);
    }

    /// N1-b: a 12 MHz board crystal programmed through the F4 PLL lands on
    /// exact frequencies: 12/6 × 168/2 = 168 MHz SYSCLK, PCLK1 /4 = 42 MHz.
    #[test]
    fn custom_hse_programs_f4_pll_exactly() {
        use super::ClockState;
        use crate::device::svd::stm32f407::Stm32f407;
        let base = Rcc::for_device::<Stm32f407>().ranges()[0].base;
        let clock = ClockState::shared();
        let mut r = Rcc::for_device::<Stm32f407>().with_clock(clock.clone());
        assert_eq!(clock.lock().unwrap().hse_hz, super::HSE_HZ);
        r.set_hse_hz(12_000_000);
        assert_eq!(clock.lock().unwrap().hse_hz, 12_000_000);
        // PLLCFGR: PLLM=6, PLLN=168, PLLP=/2 (bits 00), PLLSRC=HSE.
        write_word(&mut r, base + 0x04, 6 | (168 << 6) | (1 << 22));
        // CFGR: SW=PLL, PPRE1=/4.
        write_word(&mut r, base + 0x08, 2 | (5 << 10));
        let c = clock.lock().unwrap();
        assert_eq!(c.sysclk_hz, 168_000_000);
        assert_eq!(c.cpu_hz(), 168_000_000);
        assert_eq!(c.pclk1_hz(), 42_000_000);
    }

    /// N1-b: H7 PLL2 P/Q/R outputs compute from DIVM2/DIVN2/DIVx while
    /// PLL2 is on, and read zero while off.
    #[test]
    fn h7_pll2_outputs_compute_when_enabled() {
        use super::ClockState;
        use crate::device::svd::stm32h743::Stm32h743;
        let base = Rcc::for_device::<Stm32h743>().ranges()[0].base;
        let clock = ClockState::shared();
        let mut r = Rcc::for_device::<Stm32h743>().with_clock(clock.clone());
        // HSE 25 MHz default; DIVM2=5, DIVN2=96 (95), DIVP2=2 (1), DIVQ2=4 (3), DIVR2=8 (7).
        write_word(&mut r, base + 0x28, 2 | (5 << 12));
        write_word(&mut r, base + 0x38, 95 | (1 << 9) | (3 << 16) | (7 << 24));
        {
            let c = clock.lock().unwrap();
            assert_eq!((c.pll2_p_hz, c.pll2_q_hz, c.pll2_r_hz), (0, 0, 0));
        }
        write_word(&mut r, base, 1 << 26); // PLL2ON
                                           // Outputs wait for the lock, then land without another write.
        assert_eq!(
            clock.lock().unwrap().pll2_p_hz,
            0,
            "no output while locking"
        );
        r.tick(128);
        {
            // VCO = 25/5 × 96 = 480 MHz; P = /2, Q = /4, R = /8.
            let c = clock.lock().unwrap();
            assert_eq!(
                (c.pll2_p_hz, c.pll2_q_hz, c.pll2_r_hz),
                (240_000_000, 120_000_000, 60_000_000)
            );
        }
        write_word(&mut r, base, 0); // PLL2 off
        {
            let c = clock.lock().unwrap();
            assert_eq!((c.pll2_p_hz, c.pll2_q_hz, c.pll2_r_hz), (0, 0, 0));
        }
    }

    /// N1-d: same seed gives identical frequency sequences (deterministic
    /// reruns), every step stays within ±ppm, and reseeding restarts.
    #[test]
    fn jitter_deterministic_bounded_and_restartable() {
        use super::ClockState;
        const NOMINAL: i64 = 168_000_000;
        const PPM: i64 = 1000;
        let push = |c: &mut ClockState| {
            c.sysclk_hz = c.apply_jitter(NOMINAL as u32);
        };
        let mut a = ClockState::new();
        let mut b = ClockState::new();
        a.set_jitter(0x1234, PPM as u32);
        b.set_jitter(0x1234, PPM as u32);
        push(&mut a);
        let first = a.sysclk_hz;
        push(&mut b);
        assert_eq!(b.sysclk_hz, first, "same seed, same first step");
        for _ in 0..8 {
            push(&mut a);
            push(&mut b);
            assert_eq!(a.sysclk_hz, b.sysclk_hz, "lockstep sequences");
            let hz = a.sysclk_hz as i64;
            assert!(
                (hz - NOMINAL).abs() <= NOMINAL * PPM / 1_000_000 + 1,
                "within ±{PPM}ppm: {hz}"
            );
        }
        a.set_jitter(0x1234, PPM as u32);
        push(&mut a);
        assert_eq!(a.sysclk_hz, first, "reseeding restarts");
        // Disabled jitter is exact.
        let mut c = ClockState::new();
        push(&mut c);
        assert_eq!(c.sysclk_hz, NOMINAL as u32);
    }

    /// RM0433 §8.7.11: on STM32H7, `PLLSRC=3` sends no clock to PLLs and
    /// `DIVM=0` disables the prescaler (0 Hz rather than /1).
    #[test]
    fn h7_pllsrc_none_and_divm_zero_produce_zero_hz() {
        use super::ClockState;
        use crate::device::svd::stm32h743::Stm32h743;
        const H7: u32 = 0x5802_4400;
        let clock = ClockState::shared();
        let mut r = Rcc::for_device::<Stm32h743>().with_clock(clock.clone());
        // PLLSRC = 3 (no clock), DIVM1 = 4, switch SYSCLK to PLL1 (SW=3).
        write_word(&mut r, H7 + super::PLLCKSELR_OFFSET, 3 | (4 << 4));
        write_word(&mut r, H7 + super::CFGR_H7_OFFSET, 3);
        assert_eq!(
            clock.lock().unwrap().sysclk_hz,
            0,
            "PLLSRC=3 must yield 0 Hz"
        );
        // PLLSRC = 0 (HSI), DIVM1 = 0 (prescaler disabled).
        write_word(&mut r, H7 + super::PLLCKSELR_OFFSET, 0);
        assert_eq!(
            clock.lock().unwrap().sysclk_hz,
            0,
            "DIVM1=0 must yield 0 Hz"
        );
    }
}
