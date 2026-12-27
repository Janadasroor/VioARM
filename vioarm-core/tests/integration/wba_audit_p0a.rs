//! Regression tests for the STM32WBA P0a audit fixes (RM0493 / STM32CubeWBA):
//! 1. `RccFamily::Wba`: 16 MHz HSI16 reset default, 32 MHz HSE default, 3-bit `PLL1M[10:8]`,
//!    no phantom U5 ready bits (`MSISRDY`/`MSIKRDY`/`HSI48RDY`/`PLL2RDY`/`PLL3RDY`), `BDCR1`.
//! 2. Memory map: 1 MB Flash + Secure alias (`0x0C00_0000`), 128 KB SRAM + Secure alias
//!    (`0x3000_0000`), no U5 SRAM4 (`0x2800_0000`).
//! 3. `FlashL4::for_wba`: mounts on `FLASH_NSCR1@0x28`, single-bank 8 KB pages, 7-bit `PNB[9:3]`.
//! 4. `Pwr` WBA mode: 1-bit `VOS@16 -> ACTVOS@16`, `VOSRDY@15`/`ACTVOSRDY@15`, no U5-only bits.
//! 5. `DBGMCU_IDCODER`: reports `DEV_ID = 0x492` (`0x0000_6492`).
//! 6. `LPTIM1`/`LPTIM2`: full v2 register window `0x00..0x34` without `BusError::Reserved`.

use vioarm_core::board;
use vioarm_core::device::stm32::rcc::{ClockState, Rcc};
use vioarm_core::device::svd::stm32wba55::Stm32wba55;
use vioarm_core::device::Peripheral;
use vioarm_core::mem::bus::Bus;

fn rd32(mem: &mut impl Bus, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = mem
            .read(addr + i as u32)
            .unwrap_or_else(|e| panic!("read({:#010x}) failed: {e:?}", addr + i as u32));
    }
    u32::from_le_bytes(b)
}

fn wr32(mem: &mut impl Bus, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        mem.write(addr + i as u32, *b)
            .unwrap_or_else(|e| panic!("write({:#010x}, {val:#x}) failed: {e:?}", addr + i as u32));
    }
}

fn p_rd32(p: &mut impl Peripheral, addr: u32) -> u32 {
    let mut b = [0u8; 4];
    for (i, slot) in b.iter_mut().enumerate() {
        *slot = p.read(addr + i as u32).unwrap();
    }
    u32::from_le_bytes(b)
}

fn p_wr32(p: &mut impl Peripheral, addr: u32, val: u32) {
    for (i, b) in val.to_le_bytes().iter().enumerate() {
        p.write(addr + i as u32, *b).unwrap();
    }
}

#[test]
fn wba_rcc_defaults_to_hsi16_hse32_no_u5_phantom_bits_and_3bit_pllm() {
    let clock = ClockState::shared();
    let mut rcc = Rcc::for_device::<Stm32wba55>().with_clock(clock.clone());
    let base = 0x4602_0C00u32;

    // Reset clock is 16 MHz HSI16 (not U5 4 MHz MSI) and HSE is 32 MHz.
    {
        let c = clock.lock().unwrap();
        assert_eq!(c.sysclk_hz, 16_000_000, "WBA reset SYSCLK must be HSI16");
        assert_eq!(c.hse_hz, 32_000_000, "WBA default HSE must be 32 MHz");
    }

    // Write U5-only ON bits (MSISON@0, MSIKON@4, HSI48ON@12, SHSION@14)
    // alongside HSION@8 + HSEON@16: only HSIRDY@10 and HSERDY@17 may be synthesized.
    let cr_val = (1 << 0) | (1 << 4) | (1 << 8) | (1 << 12) | (1 << 14) | (1 << 16);
    p_wr32(&mut rcc, base, cr_val);
    rcc.tick(512);
    let cr = p_rd32(&mut rcc, base);
    assert_ne!(cr & (1 << 10), 0, "HSIRDY@10 must be set");
    assert_ne!(cr & (1 << 17), 0, "HSERDY@17 must be set");
    assert_eq!(
        cr & ((1 << 2) | (1 << 5) | (1 << 13) | (1 << 15) | (1 << 27) | (1 << 29)),
        0,
        "WBA RCC_CR must not synthesize U5-only ready bits: {cr:#010x}"
    );

    // Switch SYSCLK to HSE (SW=2) -> 32 MHz.
    p_wr32(&mut rcc, base + 0x1C, 2);
    assert_eq!((p_rd32(&mut rcc, base + 0x1C) >> 2) & 0x3, 2, "SWS=HSE");
    assert_eq!(clock.lock().unwrap().sysclk_hz, 32_000_000);

    // PLL1: HSE (32 MHz), PLL1M field has bit 11 set (0x9 = 0b1001); 3-bit mask => M = (1)+1 = 2
    // (if 4-bit masked, M would be 10). N = 12 (reg=11), R = 2 (reg=1) => 32/2 * 12 / 2 = 96 MHz.
    p_wr32(&mut rcc, base + 0x28, 3 | (0x9 << 8));
    p_wr32(&mut rcc, base + 0x34, 11 | (1 << 24));
    p_wr32(&mut rcc, base + 0x1C, 3);
    assert_eq!(
        clock.lock().unwrap().sysclk_hz,
        96_000_000,
        "3-bit PLL1M[10:8] must yield 96 MHz"
    );

    // BDCR1@0xF0: LSEON@0 -> LSERDY@1, LSESYSEN@7 -> LSESYSRDY@11, LSI2ON@29 -> LSI2RDY@30.
    p_wr32(&mut rcc, base + 0xF0, (1 << 0) | (1 << 7) | (1 << 29));
    let bdcr1 = p_rd32(&mut rcc, base + 0xF0);
    assert_ne!(bdcr1 & (1 << 1), 0, "LSERDY@1");
    assert_ne!(bdcr1 & (1 << 11), 0, "LSESYSRDY@11");
    assert_ne!(bdcr1 & (1 << 30), 0, "LSI2RDY@30");
}

#[test]
fn wba_memory_map_has_secure_sram_alias_and_no_u5_sram4() {
    let mut mem = board::stm32wba55();
    // Secure SRAM alias at 0x3000_0000 must be writable/readable.
    wr32(&mut mem, 0x3000_0010, 0xDEAD_BEEF);
    assert_eq!(rd32(&mut mem, 0x3000_0010), 0xDEAD_BEEF);
    // Secure Flash alias at 0x0C00_0000 must be readable.
    assert!(mem.read(0x0C00_0000).is_ok());
    // U5-only SRAM4 at 0x2800_0000 must NOT be mapped on WBA.
    assert!(
        mem.read(0x2800_0000).is_err(),
        "WBA must not map U5 SRAM4 at 0x2800_0000"
    );
}

#[test]
fn wba_flash_mounts_on_nscr1_with_8kb_single_bank_pages() {
    let mut mem = board::stm32wba55();
    let flash = 0x4002_2000u32;

    // Unlock via FLASH_NSKEYR@0x08.
    wr32(&mut mem, flash + 0x08, 0x4567_0123);
    wr32(&mut mem, flash + 0x08, 0xCDEF_89AB);
    assert_eq!(
        rd32(&mut mem, flash + 0x28) & (1 << 31),
        0,
        "FLASH_NSCR1.LOCK must clear after unlock"
    );

    // Program words into page 0 (0x0800_0000), page 1 (+8 KB), and page 2 (+16 KB).
    let p0 = 0x0800_0000u32;
    let p1 = 0x0800_2000u32;
    let p2 = 0x0800_4000u32;
    wr32(&mut mem, flash + 0x28, 1 << 0); // PG
    wr32(&mut mem, p0, 0x1111_2222);
    wr32(&mut mem, p1, 0x1234_5678);
    wr32(&mut mem, p2, 0x5555_6666);
    assert_eq!(rd32(&mut mem, p1), 0x1234_5678);

    // Erase page 1 with bit 7 set in PNB (0x81 << 3) to verify 7-bit PNB[9:3] masking.
    wr32(&mut mem, flash + 0x28, (1 << 1) | (0x81 << 3) | (1 << 16));
    assert_eq!(rd32(&mut mem, p0), 0x1111_2222, "page 0 untouched");
    assert_eq!(
        rd32(&mut mem, p1),
        0x0000_0000,
        "page 1 at +8 KB must be erased"
    );
    assert_eq!(rd32(&mut mem, p2), 0x5555_6666, "page 2 (+16 KB) untouched");
    assert_ne!(
        rd32(&mut mem, flash + 0x20) & 1,
        0,
        "FLASH_NSSR.EOP@0 must be set after erase"
    );
}

#[test]
fn wba_pwr_1bit_vos_and_no_u5_bits_and_dbgmcu_idcoder() {
    let mut mem = board::stm32wba55();
    let pwr = 0x4602_0800u32;

    // Write VOS=1 (@16) and U5-only BOOSTEN (@18): VOSRDY@15 must be set, BOOSTRDY@14 clear.
    wr32(&mut mem, pwr + 0x0C, (1 << 16) | (1 << 18));
    let vosr = rd32(&mut mem, pwr + 0x0C);
    assert_ne!(vosr & (1 << 15), 0, "VOSRDY@15 must be set");
    assert_eq!(vosr & (1 << 14), 0, "WBA PWR_VOSR must not set BOOSTRDY@14");

    // SVMSR@0x3C mirrors 1-bit ACTVOS@16 and ACTVOSRDY@15, with no U5 VDD*RDY bits [27:24].
    let svmsr = rd32(&mut mem, pwr + 0x3C);
    assert_ne!(svmsr & (1 << 15), 0, "ACTVOSRDY@15");
    assert_ne!(svmsr & (1 << 16), 0, "ACTVOS@16");
    assert_eq!(
        svmsr & (0xF << 24),
        0,
        "WBA PWR_SVMSR must not set U5 VDD*RDY bits"
    );

    // DBGMCU_IDCODER@0xE004_4000 must report DEV_ID = 0x492.
    let idcode = rd32(&mut mem, 0xE004_4000);
    assert_eq!(idcode & 0xFFF, 0x492, "STM32WBA55 DEV_ID must be 0x492");
}

#[test]
fn wba_lptim1_and_lptim2_expose_full_v2_register_window() {
    let mut mem = board::stm32wba55();
    for base in [0x4600_4400u32, 0x4000_9400u32] {
        // CFGR@0x0C, CR@0x10, CCR1@0x14, ARR@0x18, CNT@0x1C, CFGR2@0x24, RCR@0x28, CCMR1@0x2C, CCR2@0x34
        wr32(&mut mem, base + 0x0C, 0x0000_0000);
        wr32(&mut mem, base + 0x10, 0x0000_0001); // ENABLE
        wr32(&mut mem, base + 0x18, 100); // ARR
        wr32(&mut mem, base + 0x14, 50); // CCR1
        wr32(&mut mem, base + 0x28, 3); // RCR
        wr32(&mut mem, base + 0x34, 75); // CCR2
        assert_eq!(rd32(&mut mem, base + 0x18), 100);
        assert_eq!(rd32(&mut mem, base + 0x28), 3);
        assert_eq!(rd32(&mut mem, base + 0x34), 75);
        // Writing DIER@0x08 sets ISR.DIEROK@24 on LPTIM v2.
        wr32(&mut mem, base + 0x08, 1 << 1);
        assert_ne!(
            rd32(&mut mem, base) & (1 << 24),
            0,
            "LPTIM v2 ISR.DIEROK@24 must be supported on WBA"
        );
    }
}
