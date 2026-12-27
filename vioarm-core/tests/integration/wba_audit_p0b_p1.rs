//! Regression tests for the STM32WBA P0b/P1 audit fixes (RM0493 / STM32CubeWBA):
//! 1. `AES` & `SAES` mounted on WBA with v3/v4 `IER@0x300` / `ISR@0x304` / `ICR@0x308`.
//! 2. `PKA` mounted at `0x420C_2000` with backed operand RAM (`+0x400..+0x18D8`) and `PROCENDF`.
//! 3. `TIM3` is 16-bit while `TIM2` stays 32-bit.
//! 4. `HSEM` lock contention, `HASH_CSR0@0xF8` probe, `RNG_NSCR@0x0C` access, and `SAI1` on WBA55.

use vioarm_core::board;
use vioarm_core::device::stm32::hash::Hash;
use vioarm_core::device::svd::stm32wba55::Stm32wba55;
use vioarm_core::device::Peripheral;
use vioarm_core::mem::bus::{Bus, PeripheralBus};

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

#[test]
fn wba_aes_and_saes_mounted_with_v3_v4_ier_isr_icr() {
    let mut mem = board::stm32wba55();
    // FIPS-197 Appendix B AES-128 ECB test vector on both AES and SAES.
    for base in [0x420C_0000u32, 0x420C_0C00u32] {
        // Key: 2b7e1516 28aed2a6 abf71588 09cf4f3c (KEYR0..KEYR3).
        wr32(&mut mem, base + 0x10, 0x2b7e_1516);
        wr32(&mut mem, base + 0x14, 0x28ae_d2a6);
        wr32(&mut mem, base + 0x18, 0xabf7_1588);
        wr32(&mut mem, base + 0x1C, 0x09cf_4f3c);
        // Enable v3/v4 CCFIE@0 in IER@0x300 and enable AES in CR@0x00.
        wr32(&mut mem, base + 0x300, 1 << 0);
        wr32(&mut mem, base + 0x00, 1 << 0);
        // Plaintext: 3243f6a8 885a308d 313198a2 e0370734.
        wr32(&mut mem, base + 0x08, 0x3243_f6a8);
        wr32(&mut mem, base + 0x08, 0x885a_308d);
        wr32(&mut mem, base + 0x08, 0x3131_98a2);
        wr32(&mut mem, base + 0x08, 0xe037_0734);

        // Both SR.CCF@0 and ISR.CCF@0 must be set.
        assert_ne!(rd32(&mut mem, base + 0x04) & 1, 0, "SR.CCF@0");
        assert_ne!(rd32(&mut mem, base + 0x304) & 1, 0, "ISR.CCF@0");
        // Ciphertext: 3925841d 02dc09fb dc118597 196a0b32.
        assert_eq!(rd32(&mut mem, base + 0x0C), 0x3925_841d);
        assert_eq!(rd32(&mut mem, base + 0x0C), 0x02dc_09fb);
        assert_eq!(rd32(&mut mem, base + 0x0C), 0xdc11_8597);
        assert_eq!(rd32(&mut mem, base + 0x0C), 0x196a_0b32);

        // Clear CCF via v3/v4 ICR@0x308 W1C.
        wr32(&mut mem, base + 0x308, 1 << 0);
        assert_eq!(rd32(&mut mem, base + 0x04) & 1, 0, "SR.CCF cleared via ICR");
        assert_eq!(
            rd32(&mut mem, base + 0x304) & 1,
            0,
            "ISR.CCF cleared via ICR"
        );
    }
}

#[test]
fn wba_pka_ram_window_and_procendf_handshake() {
    let mut mem = board::stm32wba55();
    let pka = 0x420C_2000u32;

    // Enable PKA -> INITOK@0 in SR@0x04.
    wr32(&mut mem, pka, 1 << 0);
    assert_ne!(rd32(&mut mem, pka + 0x04) & 1, 0, "PKA_SR.INITOK@0");

    // Stage operands in PKA RAM (+0x400 and near end +0x18D0) without BusError::Reserved.
    wr32(&mut mem, pka + 0x0400, 0xCAFE_BABE);
    wr32(&mut mem, pka + 0x18D0, 0x0BAD_F00D);
    assert_eq!(rd32(&mut mem, pka + 0x0400), 0xCAFE_BABE);
    assert_eq!(rd32(&mut mem, pka + 0x18D0), 0x0BAD_F00D);

    // Start operation (CR.EN | CR.START) -> PROCENDF@17 in SR@0x04, START self-clears.
    wr32(&mut mem, pka, (1 << 0) | (1 << 1));
    assert_eq!(
        rd32(&mut mem, pka) & (1 << 1),
        0,
        "PKA_CR.START self-clears"
    );
    assert_ne!(
        rd32(&mut mem, pka + 0x04) & (1 << 17),
        0,
        "PKA_SR.PROCENDF@17 must set"
    );

    // Clear PROCENDF via CLRFR@0x08 W1C.
    wr32(&mut mem, pka + 0x08, 1 << 17);
    assert_eq!(
        rd32(&mut mem, pka + 0x04) & (1 << 17),
        0,
        "PKA_SR.PROCENDF cleared via CLRFR"
    );
}

#[test]
fn wba_tim3_is_16bit_while_tim2_is_32bit() {
    let mut mem = board::stm32wba55();
    let tim2 = 0x4000_0000u32;
    let tim3 = 0x4000_0400u32;

    // TIM2 is 32-bit: ARR=0x0002_0000, CNT=0x0001_0000, tick 1 -> 0x0001_0001.
    wr32(&mut mem, tim2 + 0x2C, 0x0002_0000);
    wr32(&mut mem, tim2 + 0x24, 0x0001_0000);
    mem.write(tim2, 1).unwrap();
    mem.write(tim2 + 1, 0).unwrap();
    mem.tick_by(1);
    assert_eq!(
        rd32(&mut mem, tim2 + 0x24),
        0x0001_0001,
        "TIM2 must be 32-bit"
    );

    // TIM3 is 16-bit: CNT masks to 16 bits and wraps at 0xFFFF.
    wr32(&mut mem, tim3 + 0x2C, 0x0002_0000);
    wr32(&mut mem, tim3 + 0x24, 0x0001_FFFF);
    assert_eq!(
        rd32(&mut mem, tim3 + 0x24),
        0x0000_FFFF,
        "TIM3 CNT must mask to 16 bits"
    );
}

#[test]
fn wba_hsem_hash_csr0_rng_nscr_and_sai1() {
    let mut mem = board::stm32wba55();

    // HSEM@0x420C_1C00: 2-step lock contention ignores second proc while locked.
    let hsem = 0x420C_1C00u32;
    wr32(&mut mem, hsem, (1 << 31) | 0x01);
    wr32(&mut mem, hsem, (1 << 31) | 0x02);
    assert_eq!(
        rd32(&mut mem, hsem),
        (1 << 31) | 0x01,
        "HSEM R0 must reject contention while locked"
    );

    // HASH_CSR0@0xF8 is accessible on WBA55 and Hash probes cleanly.
    let mut hash = Hash::new_for_opt::<Stm32wba55>().expect("WBA55 HASH probes");
    let hbase = hash.ranges()[0].base;
    assert!(hash.read(hbase + 0xF8).is_ok(), "HASH_CSR0@0xF8 readable");

    // RNG_NSCR@0x0C is readable/writable without BusError::Reserved.
    let rng = 0x420C_0800u32;
    wr32(&mut mem, rng + 0x0C, 0x0002_AAAA);
    assert_eq!(rd32(&mut mem, rng + 0x0C), 0x0002_AAAA);

    // SAI1@0x4001_5400 is mounted on WBA55 and absent on WBA52.
    wr32(&mut mem, 0x4001_5404, 1 << 16); // SAI1 ACR1.SAIEN
    assert_ne!(
        rd32(&mut mem, 0x4001_5404) & (1 << 16),
        0,
        "WBA55 SAI1 mounted"
    );

    let mut wba52 = board::stm32wba52();
    assert!(
        wba52.read(0x4001_5404).is_err(),
        "WBA52 must not mount SAI1"
    );
}
