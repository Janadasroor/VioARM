//! Regression tests for STM32H5 P0a audit fixes:
//! - NVIC & SystemMemory widening to >= 160 IRQs (224 lines: exceptions 16..=239)
//! - `RccFamily::H5` (`CR` ready bits, 3-bit `CFGR1.SW/SWS`, 6-bit `DIVM1`, `PLL1P`, `BDCR.LSIRDY`)
//! - `FlashH5` (`NSKEYR@0x04`, `NSCR@0x28` `LOCK@0`/`SER@2`/`STRT@5`/`SNB[12:6]`, `NSCCR@0x30` W1C)
//! - `Pwr` H5 (`VOSCR@0x10` -> `VOSSR@0x14` `VOSRDY@3`/`ACTVOSRDY@13`/`ACTVOS[15:14]`, `WUSCR@0x40`)
//! - H5 memory maps (640/272/32 KB RAM, TZ aliases, 4 KB BKPSRAM, `stm32h533` GTZC fix)
//! - `DBGMCU_IDCODE` (`0x484`/`0x478`/`0x474`), `WWDG_CFR.WDGTB[13:11]`, and `stm32h563` `RTC` IRQ 2.

use vioarm_core::board::{stm32h503, stm32h533, stm32h562, stm32h563};
use vioarm_core::device::stm32::rcc::{ClockState, Rcc};
use vioarm_core::device::svd::stm32h563::Stm32h563;
use vioarm_core::device::Peripheral;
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
fn h5_nvic_supports_irqs_above_96_and_128() {
    let mut mem = stm32h563();
    // Enable IRQ 130 (LPTIM6, word 4 bit 2) and IRQ 133 (word 4 bit 5).
    const ISER4: u32 = 0xE000_E100 + 4 * 4;
    const ISPR4: u32 = 0xE000_E200 + 4 * 4;
    const ITNS4: u32 = 0xE000_E380 + 4 * 4;
    const IPR_BASE: u32 = 0xE000_E400;

    w32(&mut mem, ISER4, (1 << 2) | (1 << 5));
    assert_eq!(r32(&mut mem, ISER4), (1 << 2) | (1 << 5));

    // Set priorities: IRQ 133 higher priority (0x40) than IRQ 130 (0x80).
    mem.write(IPR_BASE + 130, 0x80).unwrap();
    mem.write(IPR_BASE + 133, 0x40).unwrap();
    assert_eq!(mem.read(IPR_BASE + 130).unwrap(), 0x80);
    assert_eq!(mem.read(IPR_BASE + 133).unwrap(), 0x40);

    // ITNS4 resets all-set (Non-secure); clearing bit 2 claims IRQ 130 for Secure.
    assert_eq!(r32(&mut mem, ITNS4), 0xFFFF_FFFF);
    w32(&mut mem, ITNS4, !(1 << 2));
    assert_eq!(r32(&mut mem, ITNS4), !(1 << 2));

    // Software-pend both IRQs and verify priority arbitration + active tracking above 128.
    w32(&mut mem, ISPR4, (1 << 2) | (1 << 5));
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 133));
    mem.acknowledge_exception(16 + 133);
    assert_eq!(mem.next_exception(false, false, 0, 0), Some(16 + 130));
    mem.acknowledge_exception(16 + 130);
    assert_eq!(mem.next_exception(false, false, 0, 0), None);
    mem.note_exception_return(16 + 133);
    mem.note_exception_return(16 + 130);
}

#[test]
fn h5_rcc_ready_bits_sws_and_pll1p_math() {
    let mut mem = stm32h563();
    const RCC: u32 = 0x4402_0C00;
    const CR: u32 = RCC;
    const CFGR1: u32 = RCC + 0x1C;
    const PLL1CFGR: u32 = RCC + 0x28;
    const PLL1DIVR: u32 = RCC + 0x34;
    const BDCR: u32 = RCC + 0xF0;

    // Reset: HSI 64 MHz on & ready (bit 1), HSIDIVF (bit 5) set.
    let cr0 = r32(&mut mem, CR);
    assert_ne!(cr0 & (1 << 1), 0, "HSIRDY@1 must be set");
    assert_ne!(cr0 & (1 << 5), 0, "HSIDIVF@5 must be set");

    // Enable CSI@8 and HSI48@12 -> CSIRDY@9 and HSI48RDY@13 must immediately assert.
    w32(&mut mem, CR, cr0 | (1 << 8) | (1 << 12));
    let cr1 = r32(&mut mem, CR);
    assert_ne!(cr1 & (1 << 9), 0, "CSIRDY@9 must follow CSION@8");
    assert_ne!(cr1 & (1 << 13), 0, "HSI48RDY@13 must follow HSI48ON@12");

    // Configure PLL1: src=HSI (1), DIVM1=4 (bits [13:8]), PLL1N=25 (encoded 24), PLL1P=2 (encoded 1).
    // Expected SYSCLK = (64 MHz / 4) * 25 / 2 = 200 MHz.
    w32(&mut mem, PLL1CFGR, 1 | (4 << 8));
    w32(&mut mem, PLL1DIVR, 24 | (1 << 9));
    w32(&mut mem, CR, cr1 | (1 << 24)); // PLL1ON
    mem.tick_by(256);
    assert_ne!(r32(&mut mem, CR) & (1 << 25), 0, "PLL1RDY@25 must lock");

    // Switch SYSCLK to PLL1_P (SW=3) -> SWS[5:3] must mirror 3.
    w32(&mut mem, CFGR1, 3);
    assert_eq!((r32(&mut mem, CFGR1) >> 3) & 0x7, 3);
    // Verify exact 200 MHz PLL1_P SYSCLK via shared ClockState handle.
    let clock = ClockState::shared();
    let mut rcc = Rcc::for_device::<Stm32h563>().with_clock(clock.clone());
    assert_eq!(clock.lock().unwrap().sysclk_hz, 64_000_000);
    for (off, val) in [(0x28u32, 1u32 | (4 << 8)), (0x34, 24 | (1 << 9)), (0x1C, 3)] {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            rcc.write(RCC + off + i as u32, *b).unwrap();
        }
    }
    assert_eq!(clock.lock().unwrap().sysclk_hz, 200_000_000);

    // BDCR: LSEON@0 -> LSERDY@1, LSION@26 -> LSIRDY@27 after startup ticks.
    w32(&mut mem, BDCR, 1 | (1 << 26));
    mem.tick_by(600);
    let bdcr = r32(&mut mem, BDCR);
    assert_ne!(bdcr & (1 << 1), 0, "LSERDY@1");
    assert_ne!(bdcr & (1 << 27), 0, "LSIRDY@27");
}

#[test]
fn h5_flash_unlock_8kb_sector_erase_program_and_nsccr_w1c() {
    let mut mem = stm32h563();
    const FLASH: u32 = 0x4002_2000;
    const NSKEYR: u32 = FLASH + 0x04;
    const NSSR: u32 = FLASH + 0x20;
    const NSCR: u32 = FLASH + 0x28;
    const NSCCR: u32 = FLASH + 0x30;
    const SECTOR1: u32 = 0x0800_2000;

    // Starts locked at bit 0 (NOT bit 31).
    assert_eq!(r32(&mut mem, NSCR) & 1, 1);
    assert_eq!(r32(&mut mem, NSCR) & (1 << 31), 0);

    // Unlock via NSKEYR@0x04.
    w32(&mut mem, NSKEYR, 0x4567_0123);
    w32(&mut mem, NSKEYR, 0xCDEF_89AB);
    assert_eq!(r32(&mut mem, NSCR) & 1, 0, "FLASH_NSCR.LOCK@0 must clear");

    // Program a word into sector 1 (PG@1).
    w32(&mut mem, NSCR, 1 << 1);
    w32(&mut mem, SECTOR1, 0xDEAD_BEEF);
    assert_eq!(r32(&mut mem, SECTOR1), 0xDEAD_BEEF);

    // Erase sector 1 (8 KB): SER@2 | SNB=1 (<<6) | STRT@5.
    w32(&mut mem, NSCR, (1 << 2) | (1 << 6) | (1 << 5));
    assert_eq!(r32(&mut mem, NSCR) & (1 << 5), 0, "STRT@5 must self-clear");
    assert_eq!(r32(&mut mem, SECTOR1), 0x0000_0000, "sector 1 erased");
    assert_ne!(r32(&mut mem, NSSR) & (1 << 16), 0, "NSSR.EOP@16 must set");

    // Clear EOP via NSCCR@0x30 W1C.
    w32(&mut mem, NSCCR, 1 << 16);
    assert_eq!(r32(&mut mem, NSSR) & (1 << 16), 0, "NSCCR clears EOP@16");

    // Relock via LOCK@0.
    w32(&mut mem, NSCR, 1);
    assert_eq!(r32(&mut mem, NSCR) & 1, 1);
}

#[test]
fn h5_pwr_voscr_vossr_and_wuscr_w1c() {
    for mut mem in [stm32h563(), stm32h503()] {
        const PWR: u32 = 0x4402_0800;
        const VOSCR: u32 = PWR + 0x10;
        const VOSSR: u32 = PWR + 0x14;
        const WUSCR: u32 = PWR + 0x40;
        const WUSR: u32 = PWR + 0x44;

        // Request VOS0 (VOS[5:4] = 0b11).
        w32(&mut mem, VOSCR, 0x3 << 4);
        let vossr = r32(&mut mem, VOSSR);
        assert_ne!(vossr & (1 << 3), 0, "VOSSR.VOSRDY@3");
        assert_ne!(vossr & (1 << 13), 0, "VOSSR.ACTVOSRDY@13");
        assert_eq!((vossr >> 14) & 0x3, 0x3, "VOSSR.ACTVOS[15:14]");

        // WUSCR@0x40 W1C clears WUSR@0x44.
        w32(&mut mem, WUSCR, 0xFF);
        assert_eq!(r32(&mut mem, WUSR) & 0xFF, 0);
    }
}

#[test]
fn h5_memory_maps_h533_gtzc_dbgmcu_wwdg_and_rtc_irq2() {
    // STM32H563 / H562: 640 KB SRAM, TZ aliases, 4 KB BKPSRAM, no U5 SRAM4, IDCODE 0x484, RTC IRQ 2.
    for mut mem in [stm32h563(), stm32h562()] {
        w32(&mut mem, 0x2009_FFFC, 0x1234_5678);
        assert_eq!(r32(&mut mem, 0x2009_FFFC), 0x1234_5678);
        assert!(matches!(mem.read(0x200A_0000), Err(BusError::Reserved)));
        // Secure Flash & SRAM aliases present; U5 SRAM4 (0x2800_0000) absent.
        assert!(mem.read(0x0C00_0000).is_ok());
        assert!(mem.read(0x3009_FFFC).is_ok());
        assert!(matches!(mem.read(0x2800_0000), Err(BusError::Reserved)));
        // 4 KB BKPSRAM at 0x4003_6400..0x4003_7400.
        w32(&mut mem, 0x4003_73FC, 0xCAFE_BABE);
        assert_eq!(r32(&mut mem, 0x4003_73FC), 0xCAFE_BABE);
        // DBGMCU_IDCODE DEV_ID = 0x484.
        assert_eq!(r32(&mut mem, 0x4402_4000) & 0xFFF, 0x484);
        // RTC IRQ 2 override (exception 18): arm Alarm A and verify NVIC IRQ 2 fires.
        w32(&mut mem, 0xE000_E100, 1 << 2);
        const RTC: u32 = 0x4400_7800;
        w32(&mut mem, RTC + 0x24, 0xCA);
        w32(&mut mem, RTC + 0x24, 0x53);
        w32(&mut mem, RTC + 0x0C, 1 << 7); // ICSR.INIT
        w32(&mut mem, RTC + 0x0C, 0); // exit INIT -> calendar running
        w32(&mut mem, RTC + 0x40, 0x03); // ALRMAR SU=3, MSK1=0
        w32(&mut mem, RTC + 0x18, (1 << 8) | (1 << 12)); // ALRAE | ALRAIE
        for _ in 0..3 {
            mem.tick_by(1);
        }
        assert_eq!(
            mem.next_exception(false, false, 0, 0),
            Some(18),
            "stm32h563/h562 RTC Alarm A must raise IRQ 2 (exception 18)"
        );
    }

    // STM32H533: 272 KB SRAM, TZ aliases, 4 KB BKPSRAM unshadowed, GTZC1_TZSC@0x4003_2400 / TZIC@0x4003_2800, IDCODE 0x478.
    {
        let mut mem = stm32h533();
        w32(&mut mem, 0x2004_3FFC, 0xA5A5_5A5A);
        assert_eq!(r32(&mut mem, 0x2004_3FFC), 0xA5A5_5A5A);
        assert!(matches!(mem.read(0x2004_4000), Err(BusError::Reserved)));
        assert!(mem.read(0x3004_3FFC).is_ok());
        // BKPSRAM at 0x4003_6400 must round-trip (not shadowed by bogus SVD GTZC1_TZSC).
        w32(&mut mem, 0x4003_6400, 0x55AA_33CC);
        assert_eq!(r32(&mut mem, 0x4003_6400), 0x55AA_33CC);
        // RM0481 GTZC1_TZSC@0x4003_2400 and GTZC1_TZIC@0x4003_2800 mounted.
        assert!(mem.read(0x4003_2400).is_ok());
        assert!(mem.read(0x4003_2800).is_ok());
        assert_eq!(r32(&mut mem, 0x4402_4000) & 0xFFF, 0x478);
    }

    // STM32H503: 32 KB SRAM, NO TrustZone aliases, 4 KB BKPSRAM, IDCODE 0x474.
    {
        let mut mem = stm32h503();
        w32(&mut mem, 0x2000_7FFC, 0x0BAD_F00D);
        assert_eq!(r32(&mut mem, 0x2000_7FFC), 0x0BAD_F00D);
        assert!(matches!(mem.read(0x2000_8000), Err(BusError::Reserved)));
        assert!(matches!(mem.read(0x0C00_0000), Err(BusError::Reserved)));
        assert!(matches!(mem.read(0x3000_0000), Err(BusError::Reserved)));
        w32(&mut mem, 0x4003_6400, 0x1122_3344);
        assert_eq!(r32(&mut mem, 0x4003_6400), 0x1122_3344);
        assert_eq!(r32(&mut mem, 0x4402_4000) & 0xFFF, 0x474);
    }

    // WWDG_CFR.WDGTB[13:11] 3-bit prescaler (/128 at WDGTB=7) on STM32H563.
    {
        let mut mem = stm32h563();
        const WWDG: u32 = 0x4000_2C00;
        // WDGTB=7 (bits 13:11), W=0x7F.
        w32(&mut mem, WWDG + 0x04, (7 << 11) | 0x7F);
        // Enable WWDG with T=0x41 (2 steps to underflow: 0x41 -> 0x40 -> 0x3F).
        w32(&mut mem, WWDG, (1 << 7) | 0x41);
        // At 2-bit fallback (/1), 5000 ticks would already underflow; at /128 (4096*128 = 524288 ticks/step),
        // counter must still be 0x41 after 50_000 ticks.
        mem.tick_by(50_000);
        assert_eq!(r32(&mut mem, WWDG) & 0x7F, 0x41);
        assert!(!mem.reset_requested());
    }
}
