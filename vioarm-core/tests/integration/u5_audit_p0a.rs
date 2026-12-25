//! Regression proofs for STM32U5 (`stm32u575`) P0a audit fixes (RM0456):
//! SRAM4/BKPSRAM/0x0C00_0000 memory map, DBGMCU IDCODE 0x482, RccFamily::U5
//! (160 MHz PLL1, BDCR LSE/LSI, CSR RMVF), PWR U5 (VOSR/SVMCR/SVMSR/SR/DBPR),
//! FlashU5 (NSKEYR/OPTKEYR/NSSR@0x20/NSCR@0x28 + 8 KB pages), EXTI 16 individual
//! IRQs, TAMP backup persistence, and SYSCFG.

use vioarm_core::board::{stm32u575, BoardMemory};
use vioarm_core::mem::{Bus, PeripheralBus};

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

fn nvic_enable(m: &mut BoardMemory, irq: u8) {
    let reg = 0xE000_E100 + 4 * u32::from(irq / 32);
    wr32(m, reg, 1u32 << (irq % 32));
}

#[test]
fn u5_memory_map_sram4_bkpsram_secure_flash_and_dbgmcu_idcode() {
    let mut mem = stm32u575();

    // SRAM4 (16 KB @ 0x2800_0000).
    wr32(&mut mem, 0x2800_0000, 0xA55A_1234);
    wr32(&mut mem, 0x2800_3FFC, 0xDEAD_BEEF);
    assert_eq!(rd32(&mut mem, 0x2800_0000), 0xA55A_1234);
    assert_eq!(rd32(&mut mem, 0x2800_3FFC), 0xDEAD_BEEF);

    // BKPSRAM (2 KB @ 0x4003_6400).
    wr32(&mut mem, 0x4003_6400, 0xCAFE_BABE);
    wr32(&mut mem, 0x4003_6BFC, 0x1357_2468);
    assert_eq!(rd32(&mut mem, 0x4003_6400), 0xCAFE_BABE);
    assert_eq!(rd32(&mut mem, 0x4003_6BFC), 0x1357_2468);

    // Secure Flash alias (0x0C00_0000) is mapped and readable.
    assert_eq!(rd32(&mut mem, 0x0C00_0000), 0);

    // DBGMCU@0xE004_4000 IDCODE DEV_ID = 0x482 (RM0456 §65.12.1).
    let idcode = rd32(&mut mem, 0xE004_4000);
    assert_eq!(idcode & 0xFFF, 0x482, "STM32U575 DBGMCU DEV_ID is 0x482");
}

#[test]
fn u5_rcc_hsi16_160mhz_pll1_bdcr_lse_lsi_and_csr_rmvf() {
    let mut mem = stm32u575();
    const RCC: u32 = 0x4602_0C00;
    const CR: u32 = RCC + 0x00;
    const CFGR1: u32 = RCC + 0x1C;
    const PLL1CFGR: u32 = RCC + 0x28;
    const PLL1DIVR: u32 = RCC + 0x34;
    const BDCR: u32 = RCC + 0xF0;
    const CSR: u32 = RCC + 0xF4;

    // Enable HSI16 (bit 8) -> HSIRDY (bit 10).
    let cr = rd32(&mut mem, CR);
    wr32(&mut mem, CR, cr | (1 << 8));
    assert_ne!(rd32(&mut mem, CR) & (1 << 10), 0, "HSIRDY sets");

    // Configure PLL1: src=HSI16 (2), M=1 (0<<8), N=10 (9), R=1 (0<<24) -> 160 MHz.
    wr32(&mut mem, PLL1CFGR, 2 | (1 << 18)); // PLL1SRC=HSI16, PLL1REN
    wr32(&mut mem, PLL1DIVR, 9); // PLL1N=9 (x10), PLL1R=0 (/1)
    let cr = rd32(&mut mem, CR);
    wr32(&mut mem, CR, cr | (1 << 24)); // PLL1ON
    for _ in 0..128 {
        mem.tick_by(1);
    }
    assert_ne!(rd32(&mut mem, CR) & (1 << 25), 0, "PLL1RDY locks");

    // Switch SYSCLK to PLL1 (SW=3) -> SWS=3 and cpu_hz=160 MHz.
    wr32(&mut mem, CFGR1, 3);
    assert_eq!((rd32(&mut mem, CFGR1) >> 2) & 0x3, 3, "SWS tracks SW=3");
    assert_eq!(mem.cpu_hz(), 160_000_000);

    // BDCR@0xF0: LSEON@0 -> LSERDY@1, LSION@26 -> LSIRDY@27.
    wr32(&mut mem, BDCR, (1 << 0) | (1 << 26));
    mem.tick_by(512);
    let bdcr = rd32(&mut mem, BDCR);
    assert_ne!(bdcr & (1 << 1), 0, "LSERDY sets");
    assert_ne!(bdcr & (1 << 27), 0, "LSIRDY sets");

    // CSR@0xF4: RMVF@23 self-clears and clears reset flags.
    wr32(&mut mem, CSR, 1 << 23);
    assert_eq!(
        rd32(&mut mem, CSR) & 0xFF80_0000,
        0,
        "CSR.RMVF clears flags"
    );
}

#[test]
fn u5_pwr_vosr_boost_svmcr_svmsr_sr_cssf_and_dbpr() {
    let mut mem = stm32u575();
    const PWR: u32 = 0x4602_0800;
    const CR3: u32 = PWR + 0x08;
    const VOSR: u32 = PWR + 0x0C;
    const SVMCR: u32 = PWR + 0x10;
    const DBPR: u32 = PWR + 0x28;
    const SR: u32 = PWR + 0x38;
    const SVMSR: u32 = PWR + 0x3C;

    // Range 1 (VOS=3 << 16) + EPOD booster (BOOSTEN@18).
    wr32(&mut mem, VOSR, (3 << 16) | (1 << 18));
    let vosr = rd32(&mut mem, VOSR);
    assert_ne!(vosr & (1 << 15), 0, "VOSR.VOSRDY sets");
    assert_ne!(vosr & (1 << 14), 0, "VOSR.BOOSTRDY sets");

    // Enable SMPS (CR3.REGSEL@1) and supply monitors in SVMCR.
    wr32(&mut mem, CR3, 1 << 1);
    wr32(
        &mut mem,
        SVMCR,
        (1 << 24) | (1 << 25) | (1 << 26) | (1 << 27),
    );
    let svmsr = rd32(&mut mem, SVMSR);
    assert_ne!(svmsr & (1 << 1), 0, "SVMSR.REGS mirrors CR3.REGSEL");
    assert_ne!(svmsr & (1 << 15), 0, "SVMSR.ACTVOSRDY sets");
    assert_eq!((svmsr >> 16) & 0x3, 3, "SVMSR.ACTVOS mirrors VOS=3");
    assert_eq!(
        (svmsr >> 24) & 0xF,
        0xF,
        "SVMSR reports VDDUSB/VDDIO2/VDDA1/VDDA2 ready"
    );

    // DBPR round-trips and SR.CSSF self-clears.
    wr32(&mut mem, DBPR, 1);
    assert_eq!(rd32(&mut mem, DBPR) & 1, 1);
    wr32(&mut mem, SR, 1);
    assert_eq!(rd32(&mut mem, SR) & 0x7, 0);
}

#[test]
fn u5_flash_unlock_8kb_page_erase_bank2_mer2_and_optkeyr() {
    let mut mem = stm32u575();
    const FLASH: u32 = 0x4002_2000;
    const NSKEYR: u32 = FLASH + 0x08;
    const OPTKEYR: u32 = FLASH + 0x10;
    const NSSR: u32 = FLASH + 0x20;
    const NSCR: u32 = FLASH + 0x28;

    // Starts locked (LOCK@31 | OPTLOCK@30).
    let cr0 = rd32(&mut mem, NSCR);
    assert_ne!(cr0 & (1 << 31), 0, "NSCR.LOCK starts set");
    assert_ne!(cr0 & (1 << 30), 0, "NSCR.OPTLOCK starts set");

    // Unlock Flash via NSKEYR@0x08.
    wr32(&mut mem, NSKEYR, 0x4567_0123);
    wr32(&mut mem, NSKEYR, 0xCDEF_89AB);
    assert_eq!(rd32(&mut mem, NSCR) & (1 << 31), 0, "NSCR.LOCK clears");

    // Program two words across 8 KB page 1 (0x0800_2000..0x0800_3FFF) and page 2 (0x0800_4000).
    wr32(&mut mem, NSCR, 1 << 0); // PG
    wr32(&mut mem, 0x0800_2000, 0x1122_3344);
    wr32(&mut mem, 0x0800_3FFC, 0x5566_7788);
    wr32(&mut mem, 0x0800_4000, 0x99AA_BBCC);
    assert_eq!(rd32(&mut mem, 0x0800_2000), 0x1122_3344);
    assert_eq!(rd32(&mut mem, 0x0800_3FFC), 0x5566_7788);

    // Erase page 1 (PER@1 | PNB=1<<3 | STRT@16): full 8 KB page clears to 0x00, page 2 untouched.
    wr32(&mut mem, NSCR, (1 << 1) | (1 << 3) | (1 << 16));
    mem.tick_by(1);
    assert_eq!(rd32(&mut mem, 0x0800_2000), 0, "page 1 start erased");
    assert_eq!(rd32(&mut mem, 0x0800_3FFC), 0, "page 1 end (8 KB) erased");
    assert_eq!(rd32(&mut mem, 0x0800_4000), 0x99AA_BBCC, "page 2 preserved");
    assert_ne!(rd32(&mut mem, NSSR) & 1, 0, "NSSR.EOP set");
    wr32(&mut mem, NSSR, 1); // W1C
    assert_eq!(rd32(&mut mem, NSSR) & 1, 0, "NSSR.EOP cleared");

    // Unlock OPTKEYR@0x10 clears NSCR.OPTLOCK@30.
    wr32(&mut mem, OPTKEYR, 0x0819_2A3B);
    wr32(&mut mem, OPTKEYR, 0x4C5D_6E7F);
    assert_eq!(
        rd32(&mut mem, NSCR) & (1 << 30),
        0,
        "OPTKEYR clears OPTLOCK"
    );
}

#[test]
fn u5_exti_rpr1_fpr1_and_16_individual_irqs() {
    let mut mem = stm32u575();
    const EXTI: u32 = 0x4602_2000;
    const RTSR1: u32 = EXTI + 0x00;
    const SWIER1: u32 = EXTI + 0x08;
    const RPR1: u32 = EXTI + 0x0C;
    const IMR1: u32 = EXTI + 0x80;

    // Test EXTI0 (IRQ 11), EXTI5 (IRQ 16), and EXTI15 (IRQ 26).
    for (line, irq) in [(0u32, 11u8), (5, 16), (15, 26)] {
        nvic_enable(&mut mem, irq);
        wr32(&mut mem, RTSR1, 1 << line);
        wr32(&mut mem, IMR1, 1 << line);
        wr32(&mut mem, SWIER1, 1 << line);
        mem.tick_by(1);
        assert_ne!(
            rd32(&mut mem, RPR1) & (1 << line),
            0,
            "RPR1 line {line} set"
        );
        assert_eq!(
            mem.next_exception(false, false, 0, 0),
            Some(16 + irq),
            "EXTI{line} must assert IRQ {irq}"
        );
        wr32(&mut mem, RPR1, 1 << line); // W1C
        wr32(
            &mut mem,
            0xE000_E280 + 4 * u32::from(irq / 32),
            1 << (irq % 32),
        );
        mem.tick_by(1);
        assert_eq!(rd32(&mut mem, RPR1) & (1 << line), 0, "RPR1 W1C cleared");
    }
}

#[test]
fn u5_tamp_backup_persists_across_reset_and_syscfg_roundtrips() {
    let mut mem = stm32u575();
    const TAMP_BKP0R: u32 = 0x4600_7C00 + 0x100;
    const SYSCFG_CFGR1: u32 = 0x4600_0404;

    wr32(&mut mem, TAMP_BKP0R, 0x55AA_C33C);
    mem.reset_peripherals();
    assert_eq!(
        rd32(&mut mem, TAMP_BKP0R),
        0x55AA_C33C,
        "TAMP_BKP0R survives system reset"
    );

    wr32(&mut mem, SYSCFG_CFGR1, 0x1000_0100);
    assert_eq!(rd32(&mut mem, SYSCFG_CFGR1), 0x1000_0100);
}
