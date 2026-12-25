//! Regression proofs for STM32L4 (`stm32l476`) P0a audit fixes (RM0351):
//! RccFamily::L4 (MSI/HSI16/80 MHz PLL/BDCR@0x90/CSR@0x94 RMVF@23);
//! SRAM2 0x1000_0000 <-> 0x2001_8000 alias & DBGMCU@0xE004_2000;
//! RTC Alarm IRQ 41 & WPR-free ISR rc_w0; EXTI Bank 2 SWIER2/PR2;
//! PWR CR2 PVD & SR2.REGLPF; and FlashL4 MER1/MER2 & OPTKEYR/OPTLOCK.

use vioarm_core::board::{stm32l476, BoardMemory};
use vioarm_core::device::stm32::rtc::Rtc;
use vioarm_core::device::svd::stm32l476::Stm32l476;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::{Bus, PeripheralBus};

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn l4_rcc_msi_hsi16_80mhz_pll_bdcr_and_csr_rmvf() {
    let mut mem = stm32l476();
    const RCC_CR: u32 = 0x4002_1000;
    const RCC_CFGR: u32 = 0x4002_1008;
    const RCC_PLLCFGR: u32 = 0x4002_100C;
    const RCC_BDCR: u32 = 0x4002_1090;
    const RCC_CSR: u32 = 0x4002_1094;

    // Reset state: MSI at 4 MHz (range 6), MSIRDY@1=1, HSIRDY@10=0.
    assert_eq!(mem.cpu_hz(), 4_000_000, "L4 resets to 4 MHz MSI");
    let cr0 = rd32(&mut mem, RCC_CR);
    assert_ne!(cr0 & (1 << 1), 0, "MSIRDY@1 set at reset");
    assert_eq!(cr0 & (1 << 10), 0, "HSIRDY@10 clear when HSION@8=0");

    // Enable HSI16 (HSION@8) -> HSIRDY@10 sets.
    wr32(&mut mem, RCC_CR, cr0 | (1 << 8));
    assert_ne!(
        rd32(&mut mem, RCC_CR) & (1 << 10),
        0,
        "HSIRDY@10 follows HSION@8"
    );

    // Switch MSI to range 8 (16 MHz) via MSIRGSEL@3.
    wr32(&mut mem, RCC_CR, (1 << 8) | (8 << 4) | (1 << 3) | (1 << 0));
    assert_eq!(mem.cpu_hz(), 16_000_000, "MSI range 8 = 16 MHz");

    // Configure 80 MHz PLL from HSI16: PLLSRC=2 (HSI16), PLLM=0 (/1), PLLN=10, PLLR=0 (/2), PLLREN@24.
    wr32(
        &mut mem,
        RCC_PLLCFGR,
        (1 << 24) | (0 << 25) | (10 << 8) | (0 << 4) | 2,
    );
    let cr_now = rd32(&mut mem, RCC_CR);
    wr32(&mut mem, RCC_CR, cr_now | (1 << 24)); // PLLON
    mem.tick_by(10_000);
    assert_ne!(rd32(&mut mem, RCC_CR) & (1 << 25), 0, "PLLRDY@25 sets");

    // Select PLL as SYSCLK (SW=3) -> SWS=3 and SYSCLK = 80 MHz.
    wr32(&mut mem, RCC_CFGR, 3);
    assert_eq!((rd32(&mut mem, RCC_CFGR) >> 2) & 3, 3, "SWS mirrors SW=3");
    assert_eq!(mem.cpu_hz(), 80_000_000, "L4 PLL = 80 MHz");

    // BDCR@0x90: LSEON@0 -> LSERDY@1.
    wr32(&mut mem, RCC_BDCR, 1 << 0);
    assert_ne!(
        rd32(&mut mem, RCC_BDCR) & (1 << 1),
        0,
        "BDCR@0x90 LSERDY follows LSEON"
    );

    // CSR@0x94: LSION@0 -> LSIRDY@1, RMVF@23 self-clears.
    wr32(&mut mem, RCC_CSR, 1 << 0);
    mem.tick_by(10_000);
    assert_ne!(
        rd32(&mut mem, RCC_CSR) & (1 << 1),
        0,
        "CSR@0x94 LSIRDY follows LSION"
    );
    wr32(&mut mem, RCC_CSR, (1 << 23) | (1 << 0));
    let csr = rd32(&mut mem, RCC_CSR);
    assert_eq!(csr & (1 << 23), 0, "CSR.RMVF@23 self-clears");
    assert_eq!(csr & 0xFF00_0000, 0, "CSR reset flags cleared by RMVF@23");
}

#[test]
fn l4_sram2_alias_and_dbgmcu_idcode() {
    let mut mem = stm32l476();
    const SRAM2: u32 = 0x1000_0000;
    const SRAM2_ALIAS: u32 = 0x2001_8000;
    const DBGMCU_IDCODE: u32 = 0xE004_2000;

    // SRAM2 at 0x1000_0000 aliases with 0x2001_8000 (RM0351 §2.2.2).
    wr32(&mut mem, SRAM2, 0xDEAD_BEEF);
    assert_eq!(
        rd32(&mut mem, SRAM2_ALIAS),
        0xDEAD_BEEF,
        "write at 0x1000_0000 visible at 0x2001_8000"
    );
    wr32(&mut mem, SRAM2_ALIAS + 0x10, 0xCAFE_BABE);
    assert_eq!(
        rd32(&mut mem, SRAM2 + 0x10),
        0xCAFE_BABE,
        "write at 0x2001_8010 visible at 0x1000_0010"
    );

    // DBGMCU mounted with STM32L47x/48x DEV_ID = 0x415.
    assert_eq!(
        rd32(&mut mem, DBGMCU_IDCODE) & 0xFFF,
        0x415,
        "DBGMCU_IDCODE.DEV_ID == 0x415"
    );
}

#[test]
fn l4_rtc_alarm_irq41_and_isr_w0c_without_wpr() {
    let rtc = Rtc::new_for::<Stm32l476>();
    assert_eq!(
        rtc.exception_for_line(0),
        Some(16 + 41),
        "L4 RTC Alarm must route to RTC_ALARM (IRQ 41), not TAMP_STAMP (IRQ 2)"
    );

    let mut mem = stm32l476();
    const RTC_ISR: u32 = 0x4000_280C;
    const RTC_WPR: u32 = 0x4000_2824;

    // Enter & exit INIT mode so RSF@5 is set, then lock WPR.
    wr32(&mut mem, RTC_WPR, 0xCA);
    wr32(&mut mem, RTC_WPR, 0x53);
    wr32(&mut mem, RTC_ISR, 1 << 7); // INIT=1
    wr32(&mut mem, RTC_ISR, 0); // exit INIT -> sets RSF@5
    assert_ne!(rd32(&mut mem, RTC_ISR) & (1 << 5), 0, "RSF set after init");
    wr32(&mut mem, RTC_WPR, 0xFF); // lock WPR

    // RM0351 §38.6.4: clearing RSF (rc_w0) must work while WPR is locked.
    wr32(&mut mem, RTC_ISR, !(1 << 5));
    assert_eq!(
        rd32(&mut mem, RTC_ISR) & (1 << 5),
        0,
        "ISR.RSF rc_w0 clear succeeds while WPR locked"
    );
}

#[test]
fn l4_exti_bank2_swier2_and_pr2_w1c() {
    let mut mem = stm32l476();
    const EXTI_SWIER2: u32 = 0x4001_0430;
    const EXTI_PR2: u32 = 0x4001_0434;

    wr32(&mut mem, EXTI_SWIER2, 1 << 3);
    assert_ne!(
        rd32(&mut mem, EXTI_PR2) & (1 << 3),
        0,
        "SWIER2 sets PR2 pending bit"
    );
    wr32(&mut mem, EXTI_PR2, 1 << 3);
    assert_eq!(
        rd32(&mut mem, EXTI_PR2) & (1 << 3),
        0,
        "PR2 is write-1-to-clear"
    );
}

#[test]
fn l4_pwr_cr2_pvd_and_sr2_reglpf() {
    let mut mem = stm32l476();
    const PWR_CR1: u32 = 0x4000_7000;
    const PWR_CR2: u32 = 0x4000_7004;
    const PWR_SR2: u32 = 0x4000_7014;

    // SR2.REGLPF@9 mirrors CR1.LPR@14.
    wr32(&mut mem, PWR_CR1, 1 << 14);
    assert_ne!(
        rd32(&mut mem, PWR_SR2) & (1 << 9),
        0,
        "SR2.REGLPF follows CR1.LPR"
    );
    wr32(&mut mem, PWR_CR1, 0);
    assert_eq!(rd32(&mut mem, PWR_SR2) & (1 << 9), 0);

    // PVD in CR2@0x04: PVDE@0=1, PLS[3:1]=2 (2.4 V threshold); drop rail to 2300 mV.
    mem.vdd_handle().lock().unwrap().set_millivolts(2300);
    wr32(&mut mem, PWR_CR2, (2 << 1) | 1);
    assert_ne!(
        rd32(&mut mem, PWR_SR2) & (1 << 11),
        0,
        "SR2.PVDO@11 trips when VDD < CR2.PLS threshold"
    );
}

#[test]
fn l4_flash_mer2_bank2_and_optkeyr_optlock() {
    let mut mem = stm32l476();
    const FLASH_KEYR: u32 = 0x4002_2008;
    const FLASH_OPTKEYR: u32 = 0x4002_200C;
    const FLASH_CR: u32 = 0x4002_2014;

    // OPTLOCK@30 starts set at reset.
    assert_ne!(
        rd32(&mut mem, FLASH_CR) & (1 << 30),
        0,
        "FLASH_CR.OPTLOCK@30 set at reset"
    );

    // Unlock main Flash + Option bytes.
    wr32(&mut mem, FLASH_KEYR, 0x4567_0123);
    wr32(&mut mem, FLASH_KEYR, 0xCDEF_89AB);
    wr32(&mut mem, FLASH_OPTKEYR, 0x0819_2A3B);
    wr32(&mut mem, FLASH_OPTKEYR, 0x4C5D_6E7F);
    assert_eq!(
        rd32(&mut mem, FLASH_CR) & (1 << 30),
        0,
        "OPTLOCK clears after OPTKEYR sequence"
    );

    // OPTSTRT@17 self-clears.
    wr32(&mut mem, FLASH_CR, 1 << 17);
    assert_eq!(
        rd32(&mut mem, FLASH_CR) & (1 << 17),
        0,
        "OPTSTRT@17 self-clears"
    );

    // Program Bank 1 (0x0800_0000) and Bank 2 (0x0808_0000), then MER2@15 with BKER=0.
    wr32(&mut mem, FLASH_CR, 1 << 0); // PG=1
    wr32(&mut mem, 0x0800_0000, 0x1122_3344);
    wr32(&mut mem, 0x0808_0000, 0x5566_7788);
    assert_eq!(rd32(&mut mem, 0x0800_0000), 0x1122_3344);
    assert_eq!(rd32(&mut mem, 0x0808_0000), 0x5566_7788);

    // MER2@15 | STRT@16 with BKER@11=0 must erase Bank 2 ONLY.
    wr32(&mut mem, FLASH_CR, (1 << 15) | (1 << 16));
    mem.tick_by(1);
    assert_eq!(
        rd32(&mut mem, 0x0800_0000),
        0x1122_3344,
        "MER2 must leave Bank 1 untouched"
    );
    assert_eq!(
        rd32(&mut mem, 0x0808_0000),
        0x0000_0000,
        "MER2 must erase Bank 2 even when BKER=0"
    );
}
