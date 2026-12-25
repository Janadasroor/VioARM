//! Regression proofs for STM32H743 P0a audit fixes (RM0433):
//! PWR H7 (D3CR.VOSRDY, CSR1.ACTVOSRDY/ACTVOS, CR2.BRRDY, CR3.USB33RDY),
//! RCC H7 (LSERDY, LSIRDY, HSI48RDY, D1CKRDY/D2CKRDY, RSR.RMVF),
//! EXTI 3-bank (SWIER1..3, CPUIMR1..3, CPUPR1..3 W1C),
//! H743 memory map (512 KB AXI, SRAM3, SRAM4, Backup SRAM),
//! and H743 SVD IRQ vector fixes (USART1..3, UART4, TIM4/5/8, LPTIM4, OTG2_HS, CAN_CCU).

use vioarm_core::board::{stm32h743, BoardMemory};
use vioarm_core::device::svd::stm32h743::Stm32h743;
use vioarm_core::device::svd::Device;
use vioarm_core::mem::Bus;

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn h7_pwr_vosrdy_actvosrdy_brrdy_and_usb33rdy() {
    let mut mem = stm32h743();
    const PWR_CSR1: u32 = 0x5802_4804;
    const PWR_CR2: u32 = 0x5802_4808;
    const PWR_CR3: u32 = 0x5802_480C;
    const PWR_CPUCR: u32 = 0x5802_4810;
    const PWR_D3CR: u32 = 0x5802_4818;

    // VOS1 (3 << 14) in D3CR -> VOSRDY (bit 13) set and mirrored to CSR1.ACTVOS + ACTVOSRDY.
    wr32(&mut mem, PWR_D3CR, 3 << 14);
    assert_ne!(rd32(&mut mem, PWR_D3CR) & (1 << 13), 0, "D3CR.VOSRDY set");
    let csr1 = rd32(&mut mem, PWR_CSR1);
    assert_ne!(csr1 & (1 << 13), 0, "CSR1.ACTVOSRDY set");
    assert_eq!(csr1 & (0x3 << 14), 3 << 14, "CSR1.ACTVOS mirrors D3CR.VOS");

    // CR2.BREN (bit 0) -> BRRDY (bit 16).
    wr32(&mut mem, PWR_CR2, 1);
    assert_ne!(rd32(&mut mem, PWR_CR2) & (1 << 16), 0, "CR2.BRRDY set");

    // CR3.USB33DEN (bit 24) -> USB33RDY (bit 26).
    wr32(&mut mem, PWR_CR3, (1 << 24) | (1 << 1));
    assert_ne!(rd32(&mut mem, PWR_CR3) & (1 << 26), 0, "CR3.USB33RDY set");

    // CPUCR.CSSF (bit 9) self-clears.
    wr32(&mut mem, PWR_CPUCR, 1 << 9);
    assert_eq!(
        rd32(&mut mem, PWR_CPUCR) & (1 << 9),
        0,
        "CPUCR.CSSF self-clears"
    );
}

#[test]
fn h7_rcc_lserdy_lsirdy_hsi48rdy_domain_ready_and_rsr_rmvf() {
    let mut mem = stm32h743();
    const RCC_CR: u32 = 0x5802_4400;
    const RCC_BDCR: u32 = 0x5802_4470;
    const RCC_CSR: u32 = 0x5802_4474;
    const RCC_RSR: u32 = 0x5802_44D0;

    // Enable HSI48 (bit 12) -> HSI48RDY (bit 13) + D1CKRDY (14) + D2CKRDY (15).
    let cr0 = rd32(&mut mem, RCC_CR);
    wr32(&mut mem, RCC_CR, cr0 | (1 << 12));
    let cr = rd32(&mut mem, RCC_CR);
    assert_ne!(cr & (1 << 13), 0, "CR.HSI48RDY set");
    assert_ne!(cr & (1 << 14), 0, "CR.D1CKRDY set");
    assert_ne!(cr & (1 << 15), 0, "CR.D2CKRDY set");

    // LSEON (bit 0) -> LSERDY (bit 1) in BDCR@0x70.
    wr32(&mut mem, RCC_BDCR, 1);
    assert_ne!(rd32(&mut mem, RCC_BDCR) & (1 << 1), 0, "BDCR.LSERDY set");

    // LSION (bit 0) -> LSIRDY (bit 1) after startup ticks in CSR@0x74.
    wr32(&mut mem, RCC_CSR, 1);
    mem.tick_devices(512);
    assert_ne!(rd32(&mut mem, RCC_CSR) & (1 << 1), 0, "CSR.LSIRDY set");

    // RSR@0xD0 RMVF (bit 16) clears reset cause flags (bits 17..31).
    wr32(&mut mem, RCC_RSR, 1 << 16);
    assert_eq!(
        rd32(&mut mem, RCC_RSR) & 0xFFFF_0000,
        0,
        "RSR.RMVF clears reset flags"
    );
}

#[test]
fn h7_exti_3bank_swier_and_cpupr_w1c() {
    let mut mem = stm32h743();
    const EXTI_SWIER1: u32 = 0x5800_0008;
    const EXTI_SWIER2: u32 = 0x5800_0028;
    const EXTI_SWIER3: u32 = 0x5800_0048;
    const EXTI_CPUIMR1: u32 = 0x5800_0080;
    const EXTI_CPUPR1: u32 = 0x5800_0088;
    const EXTI_CPUPR2: u32 = 0x5800_0098;
    const EXTI_CPUIMR3: u32 = 0x5800_00A0;
    const EXTI_CPUPR3: u32 = 0x5800_00A8;

    // Bank 1: SWIER1 sets CPUPR1, W1C clears it.
    wr32(&mut mem, EXTI_CPUIMR1, 1);
    wr32(&mut mem, EXTI_SWIER1, 1);
    assert_eq!(rd32(&mut mem, EXTI_CPUPR1) & 1, 1, "CPUPR1 bit 0 latched");
    wr32(&mut mem, EXTI_CPUPR1, 1);
    assert_eq!(
        rd32(&mut mem, EXTI_CPUPR1) & 1,
        0,
        "CPUPR1 W1C clears bit 0"
    );

    // Bank 2 & Bank 3 (previously ReadOnly in Keil SVD): SWIER2/3 latch and W1C clears.
    wr32(&mut mem, EXTI_SWIER2, 1 << 4);
    assert_eq!(
        rd32(&mut mem, EXTI_CPUPR2) & (1 << 4),
        1 << 4,
        "CPUPR2 bit 4 latched"
    );
    wr32(&mut mem, EXTI_CPUPR2, 1 << 4);
    assert_eq!(
        rd32(&mut mem, EXTI_CPUPR2) & (1 << 4),
        0,
        "CPUPR2 W1C clears bit 4"
    );

    wr32(&mut mem, EXTI_CPUIMR3, 1 << 2);
    assert_eq!(
        rd32(&mut mem, EXTI_CPUIMR3) & (1 << 2),
        1 << 2,
        "CPUIMR3 writable"
    );
    wr32(&mut mem, EXTI_SWIER3, 1 << 2);
    assert_eq!(
        rd32(&mut mem, EXTI_CPUPR3) & (1 << 2),
        1 << 2,
        "CPUPR3 bit 2 latched"
    );
    wr32(&mut mem, EXTI_CPUPR3, 1 << 2);
    assert_eq!(
        rd32(&mut mem, EXTI_CPUPR3) & (1 << 2),
        0,
        "CPUPR3 W1C clears bit 2"
    );
}

#[test]
fn h7_memory_map_includes_512k_axi_sram3_sram4_and_bkpsram() {
    let mut mem = stm32h743();
    for (addr, val, label) in [
        (0x2407_FFFCu32, 0xA5A5_1111u32, "AXI SRAM upper 128 KB"),
        (0x3004_0000, 0xB6B6_2222, "SRAM3 start"),
        (0x3004_7FFC, 0xB6B6_3333, "SRAM3 end"),
        (0x3800_0000, 0xC7C7_4444, "SRAM4 start"),
        (0x3800_FFFC, 0xC7C7_5555, "SRAM4 end"),
        (0x3880_0000, 0xD8D8_6666, "Backup SRAM start"),
        (0x3880_0FFC, 0xD8D8_7777, "Backup SRAM end"),
    ] {
        wr32(&mut mem, addr, val);
        assert_eq!(rd32(&mut mem, addr), val, "{label} at {addr:#x}");
    }
}

#[test]
fn h7_svd_irq_vectors_match_rm0433() {
    let has_irq = |periph: &str, num: u8| {
        Stm32h743::peripheral(periph)
            .expect(periph)
            .irqs
            .iter()
            .any(|i| i.number == num)
    };
    assert!(has_irq("USART1", 37), "USART1 -> IRQ 37");
    assert!(has_irq("USART2", 38), "USART2 -> IRQ 38");
    assert!(has_irq("USART3", 39), "USART3 -> IRQ 39");
    assert!(has_irq("UART4", 52), "UART4 -> IRQ 52");
    assert!(has_irq("TIM4", 30), "TIM4 -> IRQ 30");
    assert!(has_irq("TIM5", 50), "TIM5 -> IRQ 50");
    assert!(has_irq("TIM8", 44), "TIM8 -> TIM8_UP IRQ 44");
    assert!(has_irq("LPTIM4", 140), "LPTIM4 -> IRQ 140");
    assert!(has_irq("OTG2_HS_GLOBAL", 101), "OTG2_HS -> OTG_FS IRQ 101");
    assert!(has_irq("CAN_CCU", 63), "CAN_CCU -> FDCAN_CAL IRQ 63");
}
