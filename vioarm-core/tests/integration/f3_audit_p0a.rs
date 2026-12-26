//! Regression tests for STM32F3 P0a audit fixes (RM0316).

use vioarm_core::board::stm32f303xe;
use vioarm_core::device::stm32::exti::Exti;
use vioarm_core::device::stm32::rtc::Rtc;
use vioarm_core::device::svd::stm32f303xe::Stm32f303xe;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::bus::Bus;

fn wr32(mem: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        mem.write(addr + i as u32, *b).unwrap();
    }
}

fn rd32(mem: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = mem.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

#[test]
fn f3_ccm_sram_16kb_and_dbgmcu_idcode_0x446() {
    let mut mem = stm32f303xe();
    // 16 KiB CCM SRAM at 0x1000_0000..0x1000_3FFF (RM0316 §2.2).
    wr32(&mut mem, 0x1000_0000, 0xDEAD_BEEF);
    wr32(&mut mem, 0x1000_3FFC, 0xCAFE_BABE);
    assert_eq!(rd32(&mut mem, 0x1000_0000), 0xDEAD_BEEF);
    assert_eq!(rd32(&mut mem, 0x1000_3FFC), 0xCAFE_BABE);

    // DBGMCU mounted at 0xE004_2000 with DEV_ID = 0x446 (RM0316 §34.6.1).
    let idcode = rd32(&mut mem, 0xE004_2000);
    assert_eq!(idcode & 0xFFF, 0x446, "DBGMCU_IDCODE.DEV_ID == 0x446");
}

#[test]
fn f3_rcc_cfgr2_prediv_divides_hse_into_pll() {
    let mut mem = stm32f303xe();
    const RCC: u32 = 0x4002_1000;
    const CR: u32 = RCC + 0x00;
    const CFGR: u32 = RCC + 0x04;
    const CFGR2: u32 = RCC + 0x2C;

    // Enable HSE (default 8 MHz) and wait for HSERDY.
    wr32(&mut mem, CR, 1 << 16);
    mem.tick_devices(1024);
    assert_ne!(rd32(&mut mem, CR) & (1 << 17), 0, "HSERDY set");

    // Set CFGR2.PREDIV = 3 (/4 -> 8 MHz / 4 = 2 MHz), PLLSRC = HSE (bit 16),
    // PLLMUL = 7 (x9 -> 18 MHz), SW = PLL (2).
    wr32(&mut mem, CFGR2, 3);
    wr32(&mut mem, CFGR, (1 << 16) | (7 << 18) | 2);
    assert_eq!(
        mem.cpu_hz(),
        18_000_000,
        "CFGR2.PREDIV=/4 with PLLMUL=x9 produces 18 MHz SYSCLK"
    );

    // Switch PREDIV = 0 (/1) -> 8 MHz * 9 = 72 MHz.
    wr32(&mut mem, CFGR2, 0);
    assert_eq!(
        mem.cpu_hz(),
        72_000_000,
        "CFGR2.PREDIV=/1 with PLLMUL=x9 produces 72 MHz SYSCLK"
    );
}

#[test]
fn f3_exti_line2_tsc_and_bank2_rm0316_offsets() {
    let exti = Exti::for_device::<Stm32f303xe>();
    assert_eq!(
        exti.exception_for_line(2),
        Some(16 + 8),
        "EXTI line 2 resolves EXTI2_TSC (IRQ 8)"
    );

    let mut mem = stm32f303xe();
    const EXTI: u32 = 0x4001_0400;
    const IMR2: u32 = EXTI + 0x20;
    const SWIER2: u32 = EXTI + 0x30;
    const PR2: u32 = EXTI + 0x34;

    wr32(&mut mem, IMR2, 0x0F);
    assert_eq!(
        rd32(&mut mem, IMR2) & 0x0F,
        0x0F,
        "EXTI IMR2@0x20 roundtrips"
    );

    // SWIER2@0x30 latches PR2@0x34; W1C on PR2@0x34 clears it.
    wr32(&mut mem, SWIER2, 1 << 1);
    assert_ne!(
        rd32(&mut mem, PR2) & (1 << 1),
        0,
        "SWIER2@0x30 latches PR2@0x34"
    );
    wr32(&mut mem, PR2, 1 << 1);
    assert_eq!(rd32(&mut mem, PR2) & (1 << 1), 0, "PR2@0x34 W1C clears");
}

#[test]
fn f3_rtc_alarm_resolves_irq41_case_insensitive() {
    let rtc = Rtc::new_for::<Stm32f303xe>();
    assert_eq!(
        rtc.exception_number(),
        Some(16 + 41),
        "RTC Alarm resolves RTCAlarm (IRQ 41, exception 57)"
    );
}

#[test]
fn f3_flash_optkeyr_unlocks_optwre_and_pgerr_w1c() {
    let mut mem = stm32f303xe();
    const FLASH: u32 = 0x4002_2000;
    const KEYR: u32 = FLASH + 0x04;
    const OPTKEYR: u32 = FLASH + 0x08;
    const SR: u32 = FLASH + 0x0C;
    const CR: u32 = FLASH + 0x10;

    // Unlock main Flash CR first.
    wr32(&mut mem, KEYR, 0x4567_0123);
    wr32(&mut mem, KEYR, 0xCDEF_89AB);
    assert_eq!(rd32(&mut mem, CR) & (1 << 7), 0, "CR.LOCK cleared");
    assert_eq!(rd32(&mut mem, CR) & (1 << 9), 0, "CR.OPTWRE starts 0");

    // Unlock option bytes via OPTKEYR@0x08 -> CR.OPTWRE@9 sets.
    wr32(&mut mem, OPTKEYR, 0x4567_0123);
    wr32(&mut mem, OPTKEYR, 0xCDEF_89AB);
    assert_ne!(rd32(&mut mem, CR) & (1 << 9), 0, "OPTKEYR sets CR.OPTWRE@9");

    // Writing CR with OPTWRE=0 re-locks option bytes.
    wr32(&mut mem, CR, 0);
    assert_eq!(rd32(&mut mem, CR) & (1 << 9), 0, "CR write clears OPTWRE");

    // SR.PGERR@2 W1C write does not fault and stays clear.
    wr32(&mut mem, SR, 1 << 2);
    assert_eq!(rd32(&mut mem, SR) & (1 << 2), 0);
}
