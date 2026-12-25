//! Regression proofs for STM32F1 (`stm32f103`) P0a audit fixes (RM0008):
//! RCC BDCR@0x20 LSEON/LSERDY & CSR@0x24 RMVF@24; EXTI multi-line IRQ routing
//! (EXTI0..4, EXTI9_5, EXTI15_10); FLASH WRPR unlock-gated write & ACR.PRFTBS;
//! PWR CR.CWUF/CSBF self-clear; and RTC RSF re-sync, RTOFF in CNF, lines()=0b11.

use vioarm_core::board::{stm32f103, BoardMemory};
use vioarm_core::device::stm32::exti::Exti;
use vioarm_core::device::stm32::rtc::Rtc;
use vioarm_core::device::svd::stm32f103::Stm32f103;
use vioarm_core::device::{InterruptSource, Peripheral};
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn f1_rcc_bdcr_lserdy_and_csr_rmvf() {
    let mut mem = stm32f103();
    const RCC_BDCR: u32 = 0x4002_1020;
    const RCC_CSR: u32 = 0x4002_1024;

    // BDCR@0x20: LSEON@0 -> LSERDY@1.
    wr32(&mut mem, RCC_BDCR, 1 << 0);
    assert_ne!(rd32(&mut mem, RCC_BDCR) & (1 << 1), 0, "BDCR.LSERDY@1 set");

    // CSR@0x24: reset flags (bits 31:26) clear on RMVF@24 and RMVF self-clears.
    assert_ne!(
        rd32(&mut mem, RCC_CSR) & 0xFC00_0000,
        0,
        "CSR starts with reset flags set"
    );
    wr32(&mut mem, RCC_CSR, 1 << 24);
    assert_eq!(
        rd32(&mut mem, RCC_CSR) & 0xFF00_0000,
        0,
        "RMVF@24 clears reset flags and self-clears"
    );
}

#[test]
fn f1_exti_multiline_irqs_exti1_exti9_5_exti15_10() {
    let mut exti = Exti::for_device::<Stm32f103>();
    let base = exti.ranges()[0].base;
    let wr = |d: &mut Exti, off: u32, v: u32| {
        for (i, b) in v.to_le_bytes().iter().enumerate() {
            d.write(base + off + i as u32, *b).unwrap();
        }
    };

    assert_eq!(exti.lines(), 0x7F);
    assert_eq!(exti.exception_for_line(0), Some(16 + 6)); // EXTI0
    assert_eq!(exti.exception_for_line(1), Some(16 + 7)); // EXTI1
    assert_eq!(exti.exception_for_line(4), Some(16 + 10)); // EXTI4
    assert_eq!(exti.exception_for_line(5), Some(16 + 23)); // EXTI9_5
    assert_eq!(exti.exception_for_line(6), Some(16 + 40)); // EXTI15_10

    // Unmask lines 1, 7 (EXTI9_5), and 13 (EXTI15_10) and trigger via SWIER@0x10.
    wr(&mut exti, 0x00, (1 << 1) | (1 << 7) | (1 << 13));
    wr(&mut exti, 0x10, (1 << 1) | (1 << 7) | (1 << 13));
    assert_eq!(exti.pending(), (1 << 1) | (1 << 5) | (1 << 6));
}

#[test]
fn f1_flash_wrpr_unlocked_write_and_acr_prftbs() {
    let mut mem = stm32f103();
    const FLASH_ACR: u32 = 0x4002_2000;
    const FLASH_KEYR: u32 = 0x4002_2004;
    const FLASH_WRPR: u32 = 0x4002_2020;

    // ACR.PRFTBS@5 mirrors PRFTBE@4.
    wr32(&mut mem, FLASH_ACR, 0x00);
    assert_eq!(
        rd32(&mut mem, FLASH_ACR) & (1 << 5),
        0,
        "PRFTBS=0 when PRFTBE=0"
    );
    wr32(&mut mem, FLASH_ACR, 1 << 4);
    assert_ne!(
        rd32(&mut mem, FLASH_ACR) & (1 << 5),
        0,
        "PRFTBS=1 when PRFTBE=1"
    );

    // WRPR@0x20 ignores writes while locked, accepts writes once unlocked.
    wr32(&mut mem, FLASH_WRPR, 0xFFFF_FFFE);
    assert_eq!(rd32(&mut mem, FLASH_WRPR), 0xFFFF_FFFF, "WRPR locked");
    wr32(&mut mem, FLASH_KEYR, 0x4567_0123);
    wr32(&mut mem, FLASH_KEYR, 0xCDEF_89AB);
    wr32(&mut mem, FLASH_WRPR, 0xFFFF_FFFE);
    assert_eq!(
        rd32(&mut mem, FLASH_WRPR),
        0xFFFF_FFFE,
        "WRPR updated when unlocked"
    );
}

#[test]
fn f1_pwr_cwuf_and_csbf_self_clear() {
    let mut mem = stm32f103();
    const PWR_CR: u32 = 0x4000_7000;

    // Writing CWUF@2 | CSBF@3 | DBP@8 keeps DBP@8 while self-clearing bits 2 and 3.
    wr32(&mut mem, PWR_CR, (1 << 8) | (1 << 3) | (1 << 2));
    let cr = rd32(&mut mem, PWR_CR);
    assert_ne!(cr & (1 << 8), 0, "DBP@8 preserved");
    assert_eq!(cr & ((1 << 2) | (1 << 3)), 0, "CWUF/CSBF self-clear");
}

#[test]
fn f1_rtc_rtoff_in_cnf_rsf_resync_and_lines_mask() {
    let mut rtc = Rtc::new_for::<Stm32f103>();
    let base = rtc.ranges()[0].base;
    let wr = |d: &mut Rtc, off: u32, v: u32| {
        for (i, b) in v.to_le_bytes().iter().enumerate() {
            d.write(base + off + i as u32, *b).unwrap();
        }
    };
    let rd = |d: &mut Rtc, off: u32| -> u32 {
        let mut buf = [0u8; 4];
        for (i, b) in buf.iter_mut().enumerate() {
            *b = d.read(base + off + i as u32).unwrap();
        }
        u32::from_le_bytes(buf)
    };

    // lines() must cover both line 0 (RTC) and line 1 (RTCAlarm).
    assert_eq!(rtc.lines(), 0b11);

    // Entering CNF=1 keeps RTOFF@5 set (RM0008 §18.4.2).
    wr(&mut rtc, 0x04, 0x20 | 0x10);
    assert_ne!(rd(&mut rtc, 0x04) & 0x20, 0, "RTOFF stays 1 during CNF=1");

    // Exit CNF=0, clear RSF@3 by writing 0, then tick -> RSF re-sets (RM0008 §18.3.4).
    wr(&mut rtc, 0x04, 0x20);
    wr(&mut rtc, 0x04, 0x20 & !0x08);
    assert_eq!(rd(&mut rtc, 0x04) & 0x08, 0, "RSF cleared by software");
    rtc.tick(1);
    assert_ne!(rd(&mut rtc, 0x04) & 0x08, 0, "RSF re-sets after sync tick");
}
