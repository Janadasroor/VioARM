//! STM32L5 (`stm32l552` / `stm32l562`) P0a audit regression tests (RM0438).

use vioarm_core::board::{stm32l552, stm32l562};
use vioarm_core::device::stm32::rcc::{ClockState, Rcc};
use vioarm_core::device::svd::stm32l562::Stm32l562;
use vioarm_core::device::Peripheral;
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
fn l5_rcc_mounted_4bit_pllm_and_crrcr_hsi48() {
    const RCC: u32 = 0x4002_1000;
    const CR: u32 = RCC + 0x00;
    const CFGR: u32 = RCC + 0x08;
    const PLLCFGR: u32 = RCC + 0x0C;
    const BDCR: u32 = RCC + 0x90;
    const CSR: u32 = RCC + 0x94;
    const CRRCR: u32 = RCC + 0x98;

    let mut mem = stm32l562();

    // HSI16ON (bit 8) -> HSIRDY (bit 10)
    let cr = r32(&mut mem, CR);
    w32(&mut mem, CR, cr | (1 << 8));
    assert_ne!(r32(&mut mem, CR) & (1 << 10), 0, "HSIRDY should set");

    // CRRCR.HSI48ON (bit 0) -> HSI48RDY (bit 1)
    w32(&mut mem, CRRCR, 1);
    assert_ne!(r32(&mut mem, CRRCR) & (1 << 1), 0, "HSI48RDY should set");

    // BDCR.LSEON (bit 0) -> LSERDY (bit 1)
    w32(&mut mem, BDCR, 1);
    assert_ne!(r32(&mut mem, BDCR) & (1 << 1), 0, "LSERDY should set");

    // CSR.LSION (bit 0) -> LSIRDY (bit 1) after startup ticks
    w32(&mut mem, CSR, 1);
    mem.tick_by(600);
    assert_ne!(r32(&mut mem, CSR) & (1 << 1), 0, "LSIRDY should set");

    // 4-bit PLLM[7:4]: HSI16 (src=2), PLLM=9 (/10), PLLN=50, PLLR=0 (/2), PLLREN=1
    // Expected SYSCLK = 16_000_000 / 10 * 50 / 2 = 40_000_000 Hz (would be 200 MHz if 3-bit).
    let pllcfgr = 2 | (9 << 4) | (50 << 8) | (1 << 24);
    w32(&mut mem, PLLCFGR, pllcfgr);
    let cr = r32(&mut mem, CR);
    w32(&mut mem, CR, cr | (1 << 24)); // PLLON
    mem.tick_by(256);
    assert_ne!(r32(&mut mem, CR) & (1 << 25), 0, "PLLRDY should set");

    // Switch SYSCLK to PLL (SW = 3) -> SWS[3:2] = 3
    w32(&mut mem, CFGR, 3);
    assert_eq!(
        (r32(&mut mem, CFGR) >> 2) & 0x3,
        3,
        "SWS should reflect PLL"
    );

    // Verify exact 40 MHz SYSCLK via shared ClockState handle.
    let clock = ClockState::shared();
    let mut rcc = Rcc::for_device::<Stm32l562>().with_clock(clock.clone());
    for (off, val) in [(0x0Cu32, pllcfgr), (0x08, 3)] {
        for (i, b) in val.to_le_bytes().iter().enumerate() {
            rcc.write(RCC + off + i as u32, *b).unwrap();
        }
    }
    assert_eq!(clock.lock().unwrap().sysclk_hz, 40_000_000);
}

#[test]
fn l5_pwr_icache_dbgmcu_and_secure_aliases() {
    const PWR: u32 = 0x4000_7000;
    const PWR_CR1: u32 = PWR + 0x00;
    const PWR_SR2: u32 = PWR + 0x14;
    const ICACHE: u32 = 0x4003_0400;
    const ICACHE_CR: u32 = ICACHE + 0x00;
    const ICACHE_SR: u32 = ICACHE + 0x04;
    const ICACHE_FCR: u32 = ICACHE + 0x0C;
    const DBGMCU_IDCODE: u32 = 0xE004_4000;

    let mut mem = stm32l552();

    // PWR: CR1.LPR@14 -> SR2.REGLPF@9, SR2.VOSF@10 reads clear.
    w32(&mut mem, PWR_CR1, 1 << 14);
    let sr2 = r32(&mut mem, PWR_SR2);
    assert_ne!(sr2 & (1 << 9), 0, "PWR SR2.REGLPF should mirror CR1.LPR");
    assert_eq!(sr2 & (1 << 10), 0, "PWR SR2.VOSF should read clear");

    // ICache (SVD name "ICache"): SR.BUSYF@0 clears; CR.CACHEINV@1 latches SR.BSYENDF@1.
    assert_eq!(
        r32(&mut mem, ICACHE_SR) & 1,
        0,
        "ICACHE SR.BUSYF must not stick at 1"
    );
    w32(&mut mem, ICACHE_CR, 1 << 1);
    assert_ne!(
        r32(&mut mem, ICACHE_SR) & (1 << 1),
        0,
        "ICACHE SR.BSYENDF should latch on CACHEINV"
    );
    w32(&mut mem, ICACHE_FCR, 1 << 1);
    assert_eq!(
        r32(&mut mem, ICACHE_SR) & (1 << 1),
        0,
        "ICACHE FCR should W1C BSYENDF"
    );

    // DBGMCU_IDCODE DEV_ID = 0x472
    assert_eq!(
        r32(&mut mem, DBGMCU_IDCODE) & 0xFFF,
        0x472,
        "STM32L5 DBGMCU DEV_ID must be 0x472"
    );

    // Secure Flash (0x0C00_0000) and Secure SRAM (0x3000_0000) aliases must be mapped.
    let _ = r32(&mut mem, 0x0C00_0000);
    let _ = r32(&mut mem, 0x0C07_FFFC);
    w32(&mut mem, 0x3000_0000, 0xCAFE_BABE);
    assert_eq!(r32(&mut mem, 0x3000_0000), 0xCAFE_BABE);
    w32(&mut mem, 0x3003_FFFC, 0x1234_5678);
    assert_eq!(r32(&mut mem, 0x3003_FFFC), 0x1234_5678);
}

#[test]
fn l5_flash_2kb_page_erase_and_7bit_nspnb() {
    const FLASH: u32 = 0x4002_2000;
    const NSKEYR: u32 = FLASH + 0x08;
    const NSSR: u32 = FLASH + 0x20;
    const NSCR: u32 = FLASH + 0x28;
    const P0: u32 = 0x0800_0000;
    const P1: u32 = 0x0800_0800; // +2 KB
    const P2: u32 = 0x0800_1000; // +4 KB

    let mut mem = stm32l562();

    // Unlock FLASH via NSKEYR.
    w32(&mut mem, NSKEYR, 0x4567_0123);
    w32(&mut mem, NSKEYR, 0xCDEF_89AB);
    assert_eq!(r32(&mut mem, NSCR) & (1 << 31), 0, "NSLOCK should clear");

    // Program distinct words into pages 0, 1, and 2 (NSPG@0).
    w32(&mut mem, NSCR, 1 << 0);
    w32(&mut mem, P0, 0x1111_2222);
    w32(&mut mem, P1, 0x3333_4444);
    w32(&mut mem, P2, 0x5555_6666);
    assert_eq!(r32(&mut mem, P0), 0x1111_2222);
    assert_eq!(r32(&mut mem, P1), 0x3333_4444);
    assert_eq!(r32(&mut mem, P2), 0x5555_6666);

    // Erase page 1 with bit 7 set in NSPNB (0x81) to verify 7-bit NSPNB[9:3] masking -> page 1.
    // NSCR: NSPER@1, NSPNB[9:3] = 0x81 (bit 10 set, masked to 0x01), NSSTRT@16.
    w32(&mut mem, NSCR, (1 << 1) | (0x81 << 3) | (1 << 16));

    assert_ne!(r32(&mut mem, NSSR) & 1, 0, "NSSR.EOP should set");
    assert_eq!(r32(&mut mem, P0), 0x1111_2222, "page 0 must be untouched");
    assert_eq!(r32(&mut mem, P1), 0x0000_0000, "page 1 (2 KB) must erase");
    assert_eq!(
        r32(&mut mem, P2),
        0x5555_6666,
        "page 2 (2 KB offset) must be untouched"
    );
}

#[test]
fn l5_exti_bank2_swier2_rpr2_w1c_and_tamp_irq4() {
    const EXTI: u32 = 0x4002_F400;
    const EXTI_RTSR2: u32 = EXTI + 0x20;
    const EXTI_SWIER2: u32 = EXTI + 0x28;
    const EXTI_RPR2: u32 = EXTI + 0x2C;
    const TAMP: u32 = 0x4000_3400;
    const TAMP_CR1: u32 = TAMP + 0x00;
    const TAMP_IER: u32 = TAMP + 0x2C;
    const NVIC_ISER0: u32 = 0xE000_E100;

    let mut mem = stm32l562();

    // EXTI Bank 2: RTSR2 + SWIER2 -> RPR2, then W1C clears RPR2.
    w32(&mut mem, EXTI_RTSR2, 1 << 3);
    w32(&mut mem, EXTI_SWIER2, 1 << 3);
    assert_ne!(
        r32(&mut mem, EXTI_RPR2) & (1 << 3),
        0,
        "EXTI RPR2 bit 3 should latch on SWIER2"
    );
    w32(&mut mem, EXTI_RPR2, 1 << 3);
    assert_eq!(
        r32(&mut mem, EXTI_RPR2) & (1 << 3),
        0,
        "EXTI RPR2 should W1C"
    );

    // TAMP: enable NVIC IRQ 4, TAMP1 (CR1@0) + TAMP1IE (IER@0), drive tamper pin 0 -> exception 20.
    w32(&mut mem, NVIC_ISER0, 1 << 4);
    w32(&mut mem, TAMP_CR1, 1);
    w32(&mut mem, TAMP_IER, 1);
    assert!(mem.drive_device("tamp", &[0x01]));
    mem.tick_by(1);
    assert_eq!(
        mem.next_exception(false, false, 0, 0),
        Some(16 + 4),
        "TAMP should pend NVIC IRQ 4"
    );
}
