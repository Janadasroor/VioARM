//! Regression tests for STM32F0 P0a audit fixes (RM0091).

use vioarm_core::board::{stm32f031, stm32f072, stm32f072rb, stm32f091};
use vioarm_core::device::stm32::exti::Exti;
use vioarm_core::device::svd::stm32f030::Stm32f030;
use vioarm_core::device::svd::stm32f072::Stm32f072;
use vioarm_core::device::{InterruptSource, Peripheral};
use vioarm_core::mem::bus::{Bus, PeripheralBus};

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
fn f0_rcc_cr2_hsi14_hsi48_sw3_and_2bit_pllsrc_prediv() {
    const RCC: u32 = 0x4002_1000;
    const RCC_CR: u32 = RCC + 0x00;
    const RCC_CFGR: u32 = RCC + 0x04;
    const RCC_CFGR2: u32 = RCC + 0x2C;
    const RCC_CR2: u32 = RCC + 0x34;

    let mut mem = stm32f072();

    // 1. CR2.HSI14ON@0 -> HSI14RDY@1, CR2.HSI48ON@16 -> HSI48RDY@17.
    wr32(&mut mem, RCC_CR2, (1 << 0) | (1 << 16));
    let cr2 = rd32(&mut mem, RCC_CR2);
    assert_ne!(
        cr2 & (1 << 1),
        0,
        "HSI14RDY@1 must assert when HSI14ON@0 is set"
    );
    assert_ne!(
        cr2 & (1 << 17),
        0,
        "HSI48RDY@17 must assert when HSI48ON@16 is set"
    );

    // 2. CFGR.SW = 3 selects 48 MHz HSI48 on F072.
    wr32(&mut mem, RCC_CFGR, 3);
    assert_eq!(
        (rd32(&mut mem, RCC_CFGR) >> 2) & 0x3,
        3,
        "SWS must report HSI48 (3)"
    );
    assert_eq!(mem.cpu_hz(), 48_000_000);

    // 3. 2-bit CFGR.PLLSRC[16:15] + CFGR2.PREDIV:
    //    PREDIV = 1 (/2), PLLSRC = 0b01 (HSI/PREDIV = 4 MHz), PLLMUL = 10 (x12) -> 48 MHz.
    wr32(&mut mem, RCC_CFGR, (10 << 18) | (1 << 17) | (1 << 15) | 2); // SW=PLL, PLLXTPRE=PREDIV[0]=1 (/2)
    wr32(&mut mem, RCC_CFGR2, 1); // /2
    let cr = rd32(&mut mem, RCC_CR);
    wr32(&mut mem, RCC_CR, cr | (1 << 24)); // PLLON
    assert_eq!(mem.cpu_hz(), 48_000_000);

    //    PREDIV = 3 (/4), PLLSRC = 0b11 (HSI48/PREDIV = 12 MHz), PLLMUL = 2 (x4) -> 48 MHz.
    wr32(&mut mem, RCC_CFGR2, 3); // /4
    wr32(&mut mem, RCC_CFGR, (2 << 18) | (3 << 15) | 2);
    assert_eq!(mem.cpu_hz(), 48_000_000);

    // 4. F031 has HSI14 but no HSI48: HSI14RDY asserts, HSI48RDY stays 0.
    let mut f031 = stm32f031();
    wr32(&mut f031, RCC_CR2, (1 << 0) | (1 << 16));
    let cr2_031 = rd32(&mut f031, RCC_CR2);
    assert_ne!(cr2_031 & (1 << 1), 0, "F031 HSI14RDY@1 must assert");
    assert_eq!(cr2_031 & (1 << 17), 0, "F031 has no HSI48");
}

#[test]
fn f0_exti_shared_cortex_m0_irqs_and_f030_override() {
    const EXTI: u32 = 0x4001_0400;
    const IMR: u32 = EXTI + 0x00;
    const SWIER: u32 = EXTI + 0x10;
    const PR: u32 = EXTI + 0x14;

    let mut exti = Exti::for_device::<Stm32f072>();
    assert_eq!(exti.lines(), 0x0F, "F0 EXTI exposes 4 shared IRQ lines");
    assert_eq!(exti.exception_number(), Some(16 + 5), "EXTI0_1 = IRQ 5");
    assert_eq!(exti.exception_for_line(0), Some(16 + 5), "EXTI0_1 = IRQ 5");
    assert_eq!(exti.exception_for_line(1), Some(16 + 6), "EXTI2_3 = IRQ 6");
    assert_eq!(exti.exception_for_line(2), Some(16 + 7), "EXTI4_15 = IRQ 7");
    assert_eq!(exti.exception_for_line(3), Some(16 + 1), "PVD = IRQ 1");

    // Unmask lines 1, 3, 12, 16 and software-trigger each group.
    let mask: u32 = (1 << 1) | (1 << 3) | (1 << 12) | (1 << 16);
    for (i, b) in mask.to_le_bytes().iter().enumerate() {
        exti.write(IMR + i as u32, *b).unwrap();
    }
    for (bit, expected_line) in [(1u32, 0u32), (3, 1), (12, 2), (16, 3)] {
        let trig = 1u32 << bit;
        for (i, b) in trig.to_le_bytes().iter().enumerate() {
            exti.write(SWIER + i as u32, *b).unwrap();
        }
        assert_eq!(
            exti.pending(),
            1 << expected_line,
            "EXTI line {bit} must assert shared IRQ line {expected_line}"
        );
        // Clear via PR W1C.
        for (i, b) in trig.to_le_bytes().iter().enumerate() {
            exti.write(PR + i as u32, *b).unwrap();
        }
        assert_eq!(exti.pending(), 0);
    }

    // F030 with scrambled SVD still maps shared F0 EXTI IRQs via with_f0_irqs().
    let f030_exti = Exti::for_device::<Stm32f030>().with_f0_irqs();
    assert_eq!(f030_exti.lines(), 0x0F);
    assert_eq!(f030_exti.exception_for_line(0), Some(16 + 5));
    assert_eq!(f030_exti.exception_for_line(1), Some(16 + 6));
    assert_eq!(f030_exti.exception_for_line(2), Some(16 + 7));
}

#[test]
fn f0_flash_2kb_pages_on_f072_f091_and_f0_full_board_rtc_dbgmcu() {
    const FLASH_BASE: u32 = 0x4002_2000;
    const FLASH_KEYR: u32 = FLASH_BASE + 0x04;
    const FLASH_CR: u32 = FLASH_BASE + 0x10;
    const FLASH_AR: u32 = FLASH_BASE + 0x14;
    const PAGE0: u32 = 0x0800_4000;
    const PAGE0_SECOND_KB: u32 = 0x0800_4400;
    const PAGE1: u32 = 0x0800_4800;

    for mut mem in [stm32f072(), stm32f091()] {
        // Unlock flash and program a word in both halves of page 0 and in page 1.
        wr32(&mut mem, FLASH_KEYR, 0x4567_0123);
        wr32(&mut mem, FLASH_KEYR, 0xCDEF_89AB);
        wr32(&mut mem, FLASH_CR, 1 << 0); // PG
        wr32(&mut mem, PAGE0, 0x1122_3344);
        wr32(&mut mem, PAGE0_SECOND_KB, 0x5566_7788);
        wr32(&mut mem, PAGE1, 0x99AA_BBCC);
        assert_eq!(rd32(&mut mem, PAGE0_SECOND_KB), 0x5566_7788);

        // Erase page 0 (2 KiB: 0x0800_4000..0x0800_4800).
        wr32(&mut mem, FLASH_CR, 1 << 1); // PER
        wr32(&mut mem, FLASH_AR, PAGE0);
        wr32(&mut mem, FLASH_CR, (1 << 1) | (1 << 6)); // PER | STRT
        mem.tick_by(4);

        assert_eq!(
            rd32(&mut mem, PAGE0),
            0x0000_0000,
            "first KiB of 2 KiB page must be erased"
        );
        assert_eq!(
            rd32(&mut mem, PAGE0_SECOND_KB),
            0x0000_0000,
            "second KiB of 2 KiB page must also be erased on F072/F091"
        );
        assert_eq!(
            rd32(&mut mem, PAGE1),
            0x99AA_BBCC,
            "adjacent 2 KiB page must remain intact"
        );
    }

    // f0_full_board (used by stm32f072rb) mounts DBGMCU(0x1000_0448) and behavioral RTC.
    let mut mem = stm32f072rb();
    assert_eq!(
        rd32(&mut mem, 0x4001_5800),
        0x1000_0448,
        "f0_full_board DBGMCU_IDCODE must report F072 (0x448)"
    );
    const RTC_ISR: u32 = 0x4000_280C;
    const RTC_WPR: u32 = 0x4000_2824;
    wr32(&mut mem, RTC_WPR, 0xCA);
    wr32(&mut mem, RTC_WPR, 0x53);
    wr32(&mut mem, RTC_ISR, 1 << 7); // INIT
    assert_ne!(
        rd32(&mut mem, RTC_ISR) & (1 << 6),
        0,
        "f0_full_board RTC must enter INIT mode and assert INITF@6"
    );
}
