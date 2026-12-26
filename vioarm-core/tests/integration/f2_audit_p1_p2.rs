//! Regression tests for STM32F2 P1 and P2 audit fixes (RM0033):
//! - 4 KB Backup SRAM (`0x4002_4000..0x4002_5000`), no F4 CCM RAM (`0x1000_0000`)
//! - Variant Flash/RAM sizes (`stm32f205re`, `stm32f217ig`)
//! - `ADC1..3` analog bus + IRQ 18, `DCMI` (F207/F217 only) + `FSMC` mounts
//! - `RTC` v2 `CR.ALRAE@8` gate and `PWR` F2 `VOS`/`OD` synthesis guard.

use vioarm_core::board::{stm32f205, stm32f205re, stm32f207, stm32f217ig};
use vioarm_core::error::BusError;
use vioarm_core::mem::bus::{Bus, PeripheralBus};

fn r32(m: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = m.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

fn w32(m: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        m.write(addr + i as u32, *b).unwrap();
    }
}

#[test]
fn f2_bkpsram_no_ccm_and_variant_sizes() {
    let mut f207 = stm32f207();
    // 4 KB BKPSRAM at 0x4002_4000..0x4002_5000.
    w32(&mut f207, 0x4002_4000, 0x1122_3344);
    w32(&mut f207, 0x4002_4FFC, 0xCAFE_BABE);
    assert_eq!(r32(&mut f207, 0x4002_4000), 0x1122_3344);
    assert_eq!(r32(&mut f207, 0x4002_4FFC), 0xCAFE_BABE);
    assert!(matches!(f207.read(0x4002_5000), Err(BusError::Reserved)));
    // F2 has no F4 CCM RAM at 0x1000_0000.
    assert!(matches!(f207.read(0x1000_0000), Err(BusError::Reserved)));

    // stm32f205re: 512 KB Flash, 128 KB RAM (previously stuck at 128 KB / 64 KB).
    let mut f205re = stm32f205re();
    assert!(f205re.read(0x0807_FFFC).is_ok());
    assert!(matches!(f205re.read(0x0808_0000), Err(BusError::Reserved)));
    w32(&mut f205re, 0x2001_FFFC, 0xA5A5_5A5A);
    assert_eq!(r32(&mut f205re, 0x2001_FFFC), 0xA5A5_5A5A);
    assert!(matches!(f205re.read(0x2002_0000), Err(BusError::Reserved)));

    // stm32f217ig: 1 MB Flash, 128 KB RAM (previously stuck at 512 KB Flash).
    let mut f217ig = stm32f217ig();
    assert!(f217ig.read(0x080F_FFFC).is_ok());
    assert!(matches!(f217ig.read(0x0810_0000), Err(BusError::Reserved)));
}

#[test]
fn f2_adc1_irq18_dcmi_and_fsmc_mounts() {
    let mut mem = stm32f207();
    assert!(mem.devices().iter().any(|d| d.name() == "dcmi"));
    assert!(mem.devices().iter().any(|d| d.name() == "fsmc"));

    // ADC1 @ 0x4001_2000 raises IRQ 18 (exception 34) on EOC with EOCIE@5.
    w32(&mut mem, 0xE000_E100, 1 << 18);
    const ADC1: u32 = 0x4001_2000;
    w32(&mut mem, ADC1 + 0x04, 1 << 5); // CR1.EOCIE
    w32(&mut mem, ADC1 + 0x08, (1 << 30) | 1); // CR2.SWSTART | ADON
    mem.tick_by(64);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 18),
        "ADC1 must raise IRQ 18"
    );

    // stm32f205 properly skips DCMI while mounting FSMC.
    let mut f205 = stm32f205();
    assert!(!f205.devices().iter().any(|d| d.name() == "dcmi"));
    assert!(matches!(f205.read(0x5005_0000), Err(BusError::Reserved)));
    assert!(f205.devices().iter().any(|d| d.name() == "fsmc"));
}

#[test]
fn f2_rtc_v2_alrae_gate_and_pwr_f2_vos_od_guard() {
    let mut mem = stm32f207();

    // RTC @ 0x4000_2800: Alarm A must raise IRQ 41 (RTC_Alarm, exception 57).
    const RTC: u32 = 0x4000_2800;
    w32(&mut mem, 0xE000_E104, 1 << (41 - 32));
    w32(&mut mem, RTC + 0x24, 0xCA);
    w32(&mut mem, RTC + 0x24, 0x53);
    w32(&mut mem, RTC + 0x0C, 1 << 7); // ISR.INIT
    w32(&mut mem, RTC + 0x0C, 0); // exit INIT
    w32(&mut mem, RTC + 0x1C, 0x02); // ALRMAR = :02, MSK1 = 0
    w32(&mut mem, RTC + 0x08, (1 << 8) | (1 << 12)); // ALRAE | ALRAIE
    for _ in 0..3 {
        mem.tick_by(1);
    }
    assert_ne!(r32(&mut mem, RTC + 0x0C) & (1 << 8), 0, "ALRAF sets");
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 41),
        "RTC Alarm A must fire IRQ 41"
    );

    // PWR @ 0x4000_7000: F2 has no VOS/ODEN, so writing CR[17:14] must NOT synthesize
    // CSR.VOSRDY@14 / ODRDY@16 / ODSWRDY@17, while CSR.BRE@9 still synthesizes BRR@3.
    const PWR: u32 = 0x4000_7000;
    w32(&mut mem, PWR + 0x00, (0x3 << 14) | (1 << 16) | (1 << 17));
    let csr = r32(&mut mem, PWR + 0x04);
    assert_eq!(csr & ((1 << 14) | (1 << 16) | (1 << 17)), 0);
    w32(&mut mem, PWR + 0x04, 1 << 9); // CSR.BRE@9
    assert_ne!(r32(&mut mem, PWR + 0x04) & (1 << 3), 0, "CSR.BRR@3");
}
