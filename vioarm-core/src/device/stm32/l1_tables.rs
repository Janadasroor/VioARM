//! Static RM0038 / `stm32l152xe.h` peripheral register tables for STM32L1
//! (Cortex-M3): silicon-accurate base addresses, register offsets, reset
//! values, and Cortex-M3 NVIC IRQ vectors (`0..56`) without modifying the
//! SVD-generated crates.

use crate::device::svd::{Access, Device, FieldDef, IrqDef, PeripheralDef, RegisterDef};

const fn rw(name: &'static str, offset: u32, reset: u32) -> RegisterDef {
    RegisterDef {
        name,
        offset,
        width: 32,
        access: Access::ReadWrite,
        reset,
        fields: &[],
    }
}

const fn ro(name: &'static str, offset: u32, reset: u32) -> RegisterDef {
    RegisterDef {
        name,
        offset,
        width: 32,
        access: Access::ReadOnly,
        reset,
        fields: &[],
    }
}

const fn wo(name: &'static str, offset: u32) -> RegisterDef {
    RegisterDef {
        name,
        offset,
        width: 32,
        access: Access::WriteOnly,
        reset: 0,
        fields: &[],
    }
}

const fn f(name: &'static str, offset: u8, width: u8, access: Access) -> FieldDef {
    FieldDef {
        name,
        offset,
        width,
        access,
    }
}

const fn gpio_regs(moder_reset: u32, ospeedr_reset: u32, pupdr_reset: u32) -> [RegisterDef; 11] {
    [
        rw("MODER", 0x00, moder_reset),
        rw("OTYPER", 0x04, 0),
        rw("OSPEEDR", 0x08, ospeedr_reset),
        rw("PUPDR", 0x0C, pupdr_reset),
        ro("IDR", 0x10, 0),
        rw("ODR", 0x14, 0),
        wo("BSRR", 0x18),
        rw("LCKR", 0x1C, 0),
        rw("AFRL", 0x20, 0),
        rw("AFRH", 0x24, 0),
        wo("BRR", 0x28),
    ]
}

// RM0038 §7.4: GPIOA/B reset values reflect JTAG/SWD alternate-function pins.
const GPIOA_REGS: &[RegisterDef] = &gpio_regs(0xA800_0000, 0x0000_0000, 0x6400_0000);
const GPIOB_REGS: &[RegisterDef] = &gpio_regs(0x0000_0280, 0x0000_00C0, 0x0000_0100);
const GPIOC_REGS: &[RegisterDef] = &gpio_regs(0, 0, 0);
const GPIOD_REGS: &[RegisterDef] = &gpio_regs(0, 0, 0);
const GPIOE_REGS: &[RegisterDef] = &gpio_regs(0, 0, 0);
const GPIOH_REGS: &[RegisterDef] = &gpio_regs(0, 0, 0);
const GPIOF_REGS: &[RegisterDef] = &gpio_regs(0, 0, 0);
const GPIOG_REGS: &[RegisterDef] = &gpio_regs(0, 0, 0);

// RM0038 §6.3: STM32L1 RCC (CR@0x00, ICSCR@0x04, CFGR@0x08, CIR@0x0C, ... CSR@0x34).
const RCC_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0x0000_0300),
    rw("ICSCR", 0x04, 0x0000_B000),
    rw("CFGR", 0x08, 0),
    rw("CIR", 0x0C, 0),
    rw("AHBRSTR", 0x10, 0),
    rw("APB2RSTR", 0x14, 0),
    rw("APB1RSTR", 0x18, 0),
    rw("AHBENR", 0x1C, 0x0000_8000),
    rw("APB2ENR", 0x20, 0),
    rw("APB1ENR", 0x24, 0),
    rw("AHBLPENR", 0x28, 0x0101_903F),
    rw("APB2LPENR", 0x2C, 0),
    rw("APB1LPENR", 0x30, 0),
    rw("CSR", 0x34, 0x0C00_0000),
];

const PWR_CR_FIELDS: &[FieldDef] = &[
    f("LPSDSR", 0, 1, Access::ReadWrite),
    f("PDDS", 1, 1, Access::ReadWrite),
    f("CWUF", 2, 1, Access::WriteOnly),
    f("CSBF", 3, 1, Access::WriteOnly),
    f("PVDE", 4, 1, Access::ReadWrite),
    f("PLS", 5, 3, Access::ReadWrite),
    f("DBP", 8, 1, Access::ReadWrite),
    f("ULP", 9, 1, Access::ReadWrite),
    f("FWU", 10, 1, Access::ReadWrite),
    f("VOS", 11, 2, Access::ReadWrite),
    f("LPRUN", 14, 1, Access::ReadWrite),
];

const PWR_CSR_FIELDS: &[FieldDef] = &[
    f("WUF", 0, 1, Access::ReadOnly),
    f("SBF", 1, 1, Access::ReadOnly),
    f("PVDO", 2, 1, Access::ReadOnly),
    f("VREFINTRDYF", 3, 1, Access::ReadOnly),
    f("VOSF", 4, 1, Access::ReadOnly),
    f("REGLPF", 5, 1, Access::ReadOnly),
    f("EWUP1", 8, 1, Access::ReadWrite),
    f("EWUP2", 9, 1, Access::ReadWrite),
    f("EWUP3", 10, 1, Access::ReadWrite),
];

const PWR_REGS: &[RegisterDef] = &[
    RegisterDef {
        name: "CR",
        offset: 0x00,
        width: 32,
        access: Access::ReadWrite,
        reset: 0x0000_1000,
        fields: PWR_CR_FIELDS,
    },
    RegisterDef {
        name: "CSR",
        offset: 0x04,
        width: 32,
        access: Access::ReadWrite,
        reset: 0x0000_0008,
        fields: PWR_CSR_FIELDS,
    },
];

// RM0038 §3.7: STM32L1 Flash/EEPROM NVM controller (256-byte pages, PDKEYR@0x08).
const FLASH_REGS: &[RegisterDef] = &[
    rw("ACR", 0x00, 0),
    rw("PECR", 0x04, 0x0000_0007),
    wo("PDKEYR", 0x08),
    wo("PEKEYR", 0x0C),
    wo("PRGKEYR", 0x10),
    wo("OPTKEYR", 0x14),
    rw("SR", 0x18, 0x0000_000C),
    ro("OBR", 0x1C, 0x00F8_0000),
    ro("WRPR1", 0x20, 0),
    ro("WRPR2", 0x80, 0),
    ro("WRPR3", 0x84, 0),
    ro("WRPR4", 0x88, 0),
];

const SYSCFG_REGS: &[RegisterDef] = &[
    rw("MEMRMP", 0x00, 0),
    rw("PMC", 0x04, 0),
    rw("EXTICR1", 0x08, 0),
    rw("EXTICR2", 0x0C, 0),
    rw("EXTICR3", 0x10, 0),
    rw("EXTICR4", 0x14, 0),
];

const EXTI_REGS: &[RegisterDef] = &[
    rw("IMR", 0x00, 0),
    rw("EMR", 0x04, 0),
    rw("RTSR", 0x08, 0),
    rw("FTSR", 0x0C, 0),
    rw("SWIER", 0x10, 0),
    rw("PR", 0x14, 0),
];

const DBGMCU_REGS: &[RegisterDef] = &[
    ro("IDCODE", 0x00, 0x1038_6437),
    rw("CR", 0x04, 0),
    rw("APB1_FZ", 0x08, 0),
    rw("APB2_FZ", 0x0C, 0),
];

// RM0038 §22.6: RTC v2 with 32 backup registers BKP0R..BKP31R (0x50..0xCC).
const RTC_REGS: &[RegisterDef] = &[
    rw("TR", 0x00, 0),
    rw("DR", 0x04, 0x0000_2101),
    rw("CR", 0x08, 0),
    rw("ISR", 0x0C, 0x0000_0007),
    rw("PRER", 0x10, 0x007F_00FF),
    rw("WUTR", 0x14, 0x0000_FFFF),
    rw("CALIBR", 0x18, 0),
    rw("ALRMAR", 0x1C, 0),
    rw("ALRMBR", 0x20, 0),
    wo("WPR", 0x24),
    ro("SSR", 0x28, 0),
    wo("SHIFTR", 0x2C),
    ro("TSTR", 0x30, 0),
    ro("TSDR", 0x34, 0),
    ro("TSSSR", 0x38, 0),
    rw("CALR", 0x3C, 0),
    rw("TAFCR", 0x40, 0),
    rw("ALRMASSR", 0x44, 0),
    rw("ALRMBSSR", 0x48, 0),
    rw("BKP0R", 0x50, 0),
    rw("BKP1R", 0x54, 0),
    rw("BKP2R", 0x58, 0),
    rw("BKP3R", 0x5C, 0),
    rw("BKP4R", 0x60, 0),
    rw("BKP5R", 0x64, 0),
    rw("BKP6R", 0x68, 0),
    rw("BKP7R", 0x6C, 0),
    rw("BKP8R", 0x70, 0),
    rw("BKP9R", 0x74, 0),
    rw("BKP10R", 0x78, 0),
    rw("BKP11R", 0x7C, 0),
    rw("BKP12R", 0x80, 0),
    rw("BKP13R", 0x84, 0),
    rw("BKP14R", 0x88, 0),
    rw("BKP15R", 0x8C, 0),
    rw("BKP16R", 0x90, 0),
    rw("BKP17R", 0x94, 0),
    rw("BKP18R", 0x98, 0),
    rw("BKP19R", 0x9C, 0),
    rw("BKP20R", 0xA0, 0),
    rw("BKP21R", 0xA4, 0),
    rw("BKP22R", 0xA8, 0),
    rw("BKP23R", 0xAC, 0),
    rw("BKP24R", 0xB0, 0),
    rw("BKP25R", 0xB4, 0),
    rw("BKP26R", 0xB8, 0),
    rw("BKP27R", 0xBC, 0),
    rw("BKP28R", 0xC0, 0),
    rw("BKP29R", 0xC4, 0),
    rw("BKP30R", 0xC8, 0),
    rw("BKP31R", 0xCC, 0),
];

// RM0038 §20.4: STM32L1 IWDG has no WINR register.
const IWDG_REGS: &[RegisterDef] = &[
    wo("KR", 0x00),
    rw("PR", 0x04, 0),
    rw("RLR", 0x08, 0x0FFF),
    ro("SR", 0x0C, 0),
];

const WWDG_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0x7F),
    rw("CFR", 0x04, 0x7F),
    rw("SR", 0x08, 0),
];

const CRC_REGS: &[RegisterDef] = &[
    rw("DR", 0x00, 0xFFFF_FFFF),
    rw("IDR", 0x04, 0),
    rw("CR", 0x08, 0),
];

const DMA1_REGS: &[RegisterDef] = &[
    ro("ISR", 0x00, 0),
    wo("IFCR", 0x04),
    rw("CCR1", 0x08, 0),
    rw("CNDTR1", 0x0C, 0),
    rw("CPAR1", 0x10, 0),
    rw("CMAR1", 0x14, 0),
    rw("CCR2", 0x1C, 0),
    rw("CNDTR2", 0x20, 0),
    rw("CPAR2", 0x24, 0),
    rw("CMAR2", 0x28, 0),
    rw("CCR3", 0x30, 0),
    rw("CNDTR3", 0x34, 0),
    rw("CPAR3", 0x38, 0),
    rw("CMAR3", 0x3C, 0),
    rw("CCR4", 0x44, 0),
    rw("CNDTR4", 0x48, 0),
    rw("CPAR4", 0x4C, 0),
    rw("CMAR4", 0x50, 0),
    rw("CCR5", 0x58, 0),
    rw("CNDTR5", 0x5C, 0),
    rw("CPAR5", 0x60, 0),
    rw("CMAR5", 0x64, 0),
    rw("CCR6", 0x6C, 0),
    rw("CNDTR6", 0x70, 0),
    rw("CPAR6", 0x74, 0),
    rw("CMAR6", 0x78, 0),
    rw("CCR7", 0x80, 0),
    rw("CNDTR7", 0x84, 0),
    rw("CPAR7", 0x88, 0),
    rw("CMAR7", 0x8C, 0),
];

const DMA2_REGS: &[RegisterDef] = &[
    ro("ISR", 0x00, 0),
    wo("IFCR", 0x04),
    rw("CCR1", 0x08, 0),
    rw("CNDTR1", 0x0C, 0),
    rw("CPAR1", 0x10, 0),
    rw("CMAR1", 0x14, 0),
    rw("CCR2", 0x1C, 0),
    rw("CNDTR2", 0x20, 0),
    rw("CPAR2", 0x24, 0),
    rw("CMAR2", 0x28, 0),
    rw("CCR3", 0x30, 0),
    rw("CNDTR3", 0x34, 0),
    rw("CPAR3", 0x38, 0),
    rw("CMAR3", 0x3C, 0),
    rw("CCR4", 0x44, 0),
    rw("CNDTR4", 0x48, 0),
    rw("CPAR4", 0x4C, 0),
    rw("CMAR4", 0x50, 0),
    rw("CCR5", 0x58, 0),
    rw("CNDTR5", 0x5C, 0),
    rw("CPAR5", 0x60, 0),
    rw("CMAR5", 0x64, 0),
];

// RM0038 §27.6: legacy STM32F1/L1 USART/UART register map.
const USART_REGS: &[RegisterDef] = &[
    rw("SR", 0x00, 0x00C0),
    rw("DR", 0x04, 0),
    rw("BRR", 0x08, 0),
    rw("CR1", 0x0C, 0),
    rw("CR2", 0x10, 0),
    rw("CR3", 0x14, 0),
    rw("GTPR", 0x18, 0),
];

// RM0038 §26.5: SPI v1 (CR1.DFF@11, CR2 reset 0x0000).
const SPI_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("SR", 0x08, 0x0002),
    rw("DR", 0x0C, 0),
    rw("CRCPR", 0x10, 0x0007),
    ro("RXCRCR", 0x14, 0),
    ro("TXCRCR", 0x18, 0),
    rw("I2SCFGR", 0x1C, 0),
    rw("I2SPR", 0x20, 0x0002),
];

// RM0038 §25.6: legacy I2C v1 register map.
const I2C_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("OAR1", 0x08, 0),
    rw("OAR2", 0x0C, 0),
    rw("DR", 0x10, 0),
    rw("SR1", 0x14, 0),
    ro("SR2", 0x18, 0),
    rw("CCR", 0x1C, 0),
    rw("TRISE", 0x20, 0x0002),
];

// RM0038 §23.5: USB_FS device controller (1 KB PMA at 0x4000_6000).
const USB_REGS: &[RegisterDef] = &[
    rw("EP0R", 0x00, 0),
    rw("EP1R", 0x04, 0),
    rw("EP2R", 0x08, 0),
    rw("EP3R", 0x0C, 0),
    rw("EP4R", 0x10, 0),
    rw("EP5R", 0x14, 0),
    rw("EP6R", 0x18, 0),
    rw("EP7R", 0x1C, 0),
    rw("CNTR", 0x40, 0x0003),
    rw("ISTR", 0x44, 0),
    ro("FNR", 0x48, 0),
    rw("DADDR", 0x4C, 0),
    rw("BTABLE", 0x50, 0),
];

const TIM_GP4_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("SMCR", 0x08, 0),
    rw("DIER", 0x0C, 0),
    rw("SR", 0x10, 0),
    wo("EGR", 0x14),
    rw("CCMR1", 0x18, 0),
    rw("CCMR2", 0x1C, 0),
    rw("CCER", 0x20, 0),
    rw("CNT", 0x24, 0),
    rw("PSC", 0x28, 0),
    rw("ARR", 0x2C, 0),
    rw("CCR1", 0x34, 0),
    rw("CCR2", 0x38, 0),
    rw("CCR3", 0x3C, 0),
    rw("CCR4", 0x40, 0),
    rw("DCR", 0x48, 0),
    rw("DMAR", 0x4C, 0),
    rw("OR", 0x50, 0),
];

const TIM_BASIC_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("DIER", 0x0C, 0),
    rw("SR", 0x10, 0),
    wo("EGR", 0x14),
    rw("CNT", 0x24, 0),
    rw("PSC", 0x28, 0),
    rw("ARR", 0x2C, 0xFFFF),
];

const TIM_GP2_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("SMCR", 0x08, 0),
    rw("DIER", 0x0C, 0),
    rw("SR", 0x10, 0),
    wo("EGR", 0x14),
    rw("CCMR1", 0x18, 0),
    rw("CCER", 0x20, 0),
    rw("CNT", 0x24, 0),
    rw("PSC", 0x28, 0),
    rw("ARR", 0x2C, 0),
    rw("CCR1", 0x34, 0),
    rw("CCR2", 0x38, 0),
    rw("OR", 0x50, 0),
];

const TIM_GP1_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("DIER", 0x0C, 0),
    rw("SR", 0x10, 0),
    wo("EGR", 0x14),
    rw("CCMR1", 0x18, 0),
    rw("CCER", 0x20, 0),
    rw("CNT", 0x24, 0),
    rw("PSC", 0x28, 0),
    rw("ARR", 0x2C, 0),
    rw("CCR1", 0x34, 0),
    rw("OR", 0x50, 0),
];

// RM0038 §11.12: STM32L1 ADC1 (SR.ADONS@6, SQR1..5@0x30..0x40, JSQR@0x44, JDR1..4@0x48..0x54, DR@0x58).
const ADC_SR_FIELDS: &[FieldDef] = &[
    f("AWD", 0, 1, Access::ReadWrite),
    f("EOC", 1, 1, Access::ReadWrite),
    f("JEOC", 2, 1, Access::ReadWrite),
    f("JSTRT", 3, 1, Access::ReadWrite),
    f("STRT", 4, 1, Access::ReadWrite),
    f("OVR", 5, 1, Access::ReadWrite),
    f("ADONS", 6, 1, Access::ReadOnly),
    f("RCNR", 8, 1, Access::ReadOnly),
    f("JCNR", 9, 1, Access::ReadOnly),
];

const ADC_CR2_FIELDS: &[FieldDef] = &[
    f("ADON", 0, 1, Access::ReadWrite),
    f("CONT", 1, 1, Access::ReadWrite),
    f("DMA", 8, 1, Access::ReadWrite),
    f("DDS", 9, 1, Access::ReadWrite),
    f("EOCS", 10, 1, Access::ReadWrite),
    f("ALIGN", 11, 1, Access::ReadWrite),
    f("JEXTEN", 20, 2, Access::ReadWrite),
    f("JSWSTART", 22, 1, Access::ReadWrite),
    f("EXTEN", 28, 2, Access::ReadWrite),
    f("SWSTART", 30, 1, Access::ReadWrite),
];

const ADC_REGS: &[RegisterDef] = &[
    RegisterDef {
        name: "SR",
        offset: 0x00,
        width: 32,
        access: Access::ReadWrite,
        reset: 0,
        fields: ADC_SR_FIELDS,
    },
    rw("CR1", 0x04, 0),
    RegisterDef {
        name: "CR2",
        offset: 0x08,
        width: 32,
        access: Access::ReadWrite,
        reset: 0,
        fields: ADC_CR2_FIELDS,
    },
    rw("SMPR1", 0x0C, 0),
    rw("SMPR2", 0x10, 0),
    rw("SMPR3", 0x14, 0),
    rw("JOFR1", 0x18, 0),
    rw("JOFR2", 0x1C, 0),
    rw("JOFR3", 0x20, 0),
    rw("JOFR4", 0x24, 0),
    rw("HTR", 0x28, 0x0FFF),
    rw("LTR", 0x2C, 0),
    rw("SQR1", 0x30, 0),
    rw("SQR2", 0x34, 0),
    rw("SQR3", 0x38, 0),
    rw("SQR4", 0x3C, 0),
    rw("SQR5", 0x40, 0),
    rw("JSQR", 0x44, 0),
    ro("JDR1", 0x48, 0),
    ro("JDR2", 0x4C, 0),
    ro("JDR3", 0x50, 0),
    ro("JDR4", 0x54, 0),
    ro("DR", 0x58, 0),
    rw("SMPR0", 0x5C, 0),
];

const ADC_COMMON_REGS: &[RegisterDef] = &[ro("CSR", 0x00, 0), rw("CCR", 0x04, 0)];

const DAC_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    wo("SWTRIGR", 0x04),
    rw("DHR12R1", 0x08, 0),
    rw("DHR12L1", 0x0C, 0),
    rw("DHR8R1", 0x10, 0),
    rw("DHR12R2", 0x14, 0),
    rw("DHR12L2", 0x18, 0),
    rw("DHR8R2", 0x1C, 0),
    rw("DHR12RD", 0x20, 0),
    rw("DHR12LD", 0x24, 0),
    rw("DHR8RD", 0x28, 0),
    ro("DOR1", 0x2C, 0),
    ro("DOR2", 0x30, 0),
    rw("SR", 0x34, 0),
];

// RM0038 §14.6: COMP->CSR@0x00 (CMP1EN@4, CMP1OUT@7, CMP2OUT@13, INSEL[20:18]).
const COMP_CSR_FIELDS: &[FieldDef] = &[
    f("CMP1EN", 4, 1, Access::ReadWrite),
    f("CMP1OUT", 7, 1, Access::ReadOnly),
    f("CMP2OUT", 13, 1, Access::ReadOnly),
    f("INSEL", 18, 3, Access::ReadWrite),
];

const COMP_REGS: &[RegisterDef] = &[RegisterDef {
    name: "CSR",
    offset: 0x00,
    width: 32,
    access: Access::ReadWrite,
    reset: 0,
    fields: COMP_CSR_FIELDS,
}];

// RM0038 §15.7: LCD controller (16 RAM words at 0x14..=0x50).
const LCD_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    rw("FCR", 0x04, 0),
    rw("SR", 0x08, 0x0000_0020),
    wo("CLR", 0x0C),
    rw("RAM_COM0L", 0x14, 0),
    rw("RAM_COM0H", 0x18, 0),
    rw("RAM_COM1L", 0x1C, 0),
    rw("RAM_COM1H", 0x20, 0),
    rw("RAM_COM2L", 0x24, 0),
    rw("RAM_COM2H", 0x28, 0),
    rw("RAM_COM3L", 0x2C, 0),
    rw("RAM_COM3H", 0x30, 0),
    rw("RAM_COM4L", 0x34, 0),
    rw("RAM_COM4H", 0x38, 0),
    rw("RAM_COM5L", 0x3C, 0),
    rw("RAM_COM5H", 0x40, 0),
    rw("RAM_COM6L", 0x44, 0),
    rw("RAM_COM6H", 0x48, 0),
    rw("RAM_COM7L", 0x4C, 0),
    rw("RAM_COM7H", 0x50, 0),
];

// RM0038 §28.7: AES-128 hardware accelerator (STM32L162 only).
const AES_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    ro("SR", 0x04, 0),
    wo("DINR", 0x08),
    ro("DOUTR", 0x0C, 0),
    rw("KEYR0", 0x10, 0),
    rw("KEYR1", 0x14, 0),
    rw("KEYR2", 0x18, 0),
    rw("KEYR3", 0x1C, 0),
    rw("IVR0", 0x20, 0),
    rw("IVR1", 0x24, 0),
    rw("IVR2", 0x28, 0),
    rw("IVR3", 0x2C, 0),
];

/// Complete STM32L1 peripheral table (`RM0038` / `stm32l152xe.h`).
pub const PERIPHERALS: &[PeripheralDef] = &[
    // AHB GPIO ports: note GPIOH at 0x4002_1400 precedes GPIOF (0x1800) and GPIOG (0x1C00).
    PeripheralDef {
        name: "GPIOA",
        base: 0x4002_0000,
        window: 0x400,
        registers: GPIOA_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOB",
        base: 0x4002_0400,
        window: 0x400,
        registers: GPIOB_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOC",
        base: 0x4002_0800,
        window: 0x400,
        registers: GPIOC_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOD",
        base: 0x4002_0C00,
        window: 0x400,
        registers: GPIOD_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOE",
        base: 0x4002_1000,
        window: 0x400,
        registers: GPIOE_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOH",
        base: 0x4002_1400,
        window: 0x400,
        registers: GPIOH_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOF",
        base: 0x4002_1800,
        window: 0x400,
        registers: GPIOF_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOG",
        base: 0x4002_1C00,
        window: 0x400,
        registers: GPIOG_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "CRC",
        base: 0x4002_3000,
        window: 0x400,
        registers: CRC_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "RCC",
        base: 0x4002_3800,
        window: 0x400,
        registers: RCC_REGS,
        irqs: &[IrqDef {
            name: "RCC",
            number: 5,
        }],
    },
    PeripheralDef {
        name: "FLASH",
        base: 0x4002_3C00,
        window: 0x400,
        registers: FLASH_REGS,
        irqs: &[IrqDef {
            name: "FLASH",
            number: 4,
        }],
    },
    PeripheralDef {
        name: "PWR",
        base: 0x4000_7000,
        window: 0x400,
        registers: PWR_REGS,
        irqs: &[IrqDef {
            name: "PVD",
            number: 1,
        }],
    },
    PeripheralDef {
        name: "SYSCFG",
        base: 0x4001_0000,
        window: 0x400,
        registers: SYSCFG_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "EXTI",
        base: 0x4001_0400,
        window: 0x400,
        registers: EXTI_REGS,
        irqs: &[
            IrqDef {
                name: "PVD",
                number: 1,
            },
            IrqDef {
                name: "EXTI0",
                number: 6,
            },
            IrqDef {
                name: "EXTI1",
                number: 7,
            },
            IrqDef {
                name: "EXTI2",
                number: 8,
            },
            IrqDef {
                name: "EXTI3",
                number: 9,
            },
            IrqDef {
                name: "EXTI4",
                number: 10,
            },
            IrqDef {
                name: "EXTI9_5",
                number: 23,
            },
            IrqDef {
                name: "EXTI15_10",
                number: 40,
            },
        ],
    },
    PeripheralDef {
        name: "DBGMCU",
        base: 0xE004_2000,
        window: 0x400,
        registers: DBGMCU_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "RTC",
        base: 0x4000_2800,
        window: 0x400,
        registers: RTC_REGS,
        irqs: &[
            IrqDef {
                name: "RTC_Alarm",
                number: 41,
            },
            IrqDef {
                name: "TAMPER_STAMP",
                number: 2,
            },
            IrqDef {
                name: "RTC_WKUP",
                number: 3,
            },
        ],
    },
    PeripheralDef {
        name: "WWDG",
        base: 0x4000_2C00,
        window: 0x400,
        registers: WWDG_REGS,
        irqs: &[IrqDef {
            name: "WWDG",
            number: 0,
        }],
    },
    PeripheralDef {
        name: "IWDG",
        base: 0x4000_3000,
        window: 0x400,
        registers: IWDG_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "DMA1",
        base: 0x4002_6000,
        window: 0x400,
        registers: DMA1_REGS,
        irqs: &[
            IrqDef {
                name: "DMA1_Channel1",
                number: 11,
            },
            IrqDef {
                name: "DMA1_Channel2",
                number: 12,
            },
            IrqDef {
                name: "DMA1_Channel3",
                number: 13,
            },
            IrqDef {
                name: "DMA1_Channel4",
                number: 14,
            },
            IrqDef {
                name: "DMA1_Channel5",
                number: 15,
            },
            IrqDef {
                name: "DMA1_Channel6",
                number: 16,
            },
            IrqDef {
                name: "DMA1_Channel7",
                number: 17,
            },
        ],
    },
    PeripheralDef {
        name: "DMA2",
        base: 0x4002_6400,
        window: 0x400,
        registers: DMA2_REGS,
        irqs: &[
            IrqDef {
                name: "DMA2_Channel1",
                number: 50,
            },
            IrqDef {
                name: "DMA2_Channel2",
                number: 51,
            },
            IrqDef {
                name: "DMA2_Channel3",
                number: 52,
            },
            IrqDef {
                name: "DMA2_Channel4",
                number: 53,
            },
            IrqDef {
                name: "DMA2_Channel5",
                number: 54,
            },
        ],
    },
    PeripheralDef {
        name: "USART1",
        base: 0x4001_3800,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            name: "USART1",
            number: 37,
        }],
    },
    PeripheralDef {
        name: "USART2",
        base: 0x4000_4400,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            name: "USART2",
            number: 38,
        }],
    },
    PeripheralDef {
        name: "USART3",
        base: 0x4000_4800,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            name: "USART3",
            number: 39,
        }],
    },
    PeripheralDef {
        name: "UART4",
        base: 0x4000_4C00,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            name: "UART4",
            number: 48,
        }],
    },
    PeripheralDef {
        name: "UART5",
        base: 0x4000_5000,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            name: "UART5",
            number: 49,
        }],
    },
    PeripheralDef {
        name: "SPI1",
        base: 0x4001_3000,
        window: 0x400,
        registers: SPI_REGS,
        irqs: &[IrqDef {
            name: "SPI1",
            number: 35,
        }],
    },
    PeripheralDef {
        name: "SPI2",
        base: 0x4000_3800,
        window: 0x400,
        registers: SPI_REGS,
        irqs: &[IrqDef {
            name: "SPI2",
            number: 36,
        }],
    },
    PeripheralDef {
        name: "SPI3",
        base: 0x4000_3C00,
        window: 0x400,
        registers: SPI_REGS,
        irqs: &[IrqDef {
            name: "SPI3",
            number: 47,
        }],
    },
    PeripheralDef {
        name: "I2C1",
        base: 0x4000_5400,
        window: 0x400,
        registers: I2C_REGS,
        irqs: &[
            IrqDef {
                name: "I2C1_EV",
                number: 31,
            },
            IrqDef {
                name: "I2C1_ER",
                number: 32,
            },
        ],
    },
    PeripheralDef {
        name: "I2C2",
        base: 0x4000_5800,
        window: 0x400,
        registers: I2C_REGS,
        irqs: &[
            IrqDef {
                name: "I2C2_EV",
                number: 33,
            },
            IrqDef {
                name: "I2C2_ER",
                number: 34,
            },
        ],
    },
    PeripheralDef {
        name: "USB",
        base: 0x4000_5C00,
        window: 0x400,
        registers: USB_REGS,
        irqs: &[
            IrqDef {
                name: "USB_HP",
                number: 19,
            },
            IrqDef {
                name: "USB_LP",
                number: 20,
            },
            IrqDef {
                name: "USB_FS_WKUP",
                number: 42,
            },
        ],
    },
    PeripheralDef {
        name: "TIM2",
        base: 0x4000_0000,
        window: 0x400,
        registers: TIM_GP4_REGS,
        irqs: &[IrqDef {
            name: "TIM2",
            number: 28,
        }],
    },
    PeripheralDef {
        name: "TIM3",
        base: 0x4000_0400,
        window: 0x400,
        registers: TIM_GP4_REGS,
        irqs: &[IrqDef {
            name: "TIM3",
            number: 29,
        }],
    },
    PeripheralDef {
        name: "TIM4",
        base: 0x4000_0800,
        window: 0x400,
        registers: TIM_GP4_REGS,
        irqs: &[IrqDef {
            name: "TIM4",
            number: 30,
        }],
    },
    PeripheralDef {
        name: "TIM5",
        base: 0x4000_0C00,
        window: 0x400,
        registers: TIM_GP4_REGS,
        irqs: &[IrqDef {
            name: "TIM5",
            number: 46,
        }],
    },
    PeripheralDef {
        name: "TIM6",
        base: 0x4000_1000,
        window: 0x400,
        registers: TIM_BASIC_REGS,
        irqs: &[IrqDef {
            name: "TIM6",
            number: 43,
        }],
    },
    PeripheralDef {
        name: "TIM7",
        base: 0x4000_1400,
        window: 0x400,
        registers: TIM_BASIC_REGS,
        irqs: &[IrqDef {
            name: "TIM7",
            number: 44,
        }],
    },
    PeripheralDef {
        name: "TIM9",
        base: 0x4001_0800,
        window: 0x400,
        registers: TIM_GP2_REGS,
        irqs: &[IrqDef {
            name: "TIM9",
            number: 25,
        }],
    },
    PeripheralDef {
        name: "TIM10",
        base: 0x4001_0C00,
        window: 0x400,
        registers: TIM_GP1_REGS,
        irqs: &[IrqDef {
            name: "TIM10",
            number: 26,
        }],
    },
    PeripheralDef {
        name: "TIM11",
        base: 0x4001_1000,
        window: 0x400,
        registers: TIM_GP1_REGS,
        irqs: &[IrqDef {
            name: "TIM11",
            number: 27,
        }],
    },
    PeripheralDef {
        name: "ADC1",
        base: 0x4001_2400,
        window: 0x300,
        registers: ADC_REGS,
        irqs: &[IrqDef {
            name: "ADC1",
            number: 18,
        }],
    },
    PeripheralDef {
        name: "ADC_Common",
        base: 0x4001_2700,
        window: 0x100,
        registers: ADC_COMMON_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "DAC",
        base: 0x4000_7400,
        window: 0x400,
        registers: DAC_REGS,
        irqs: &[IrqDef {
            name: "DAC",
            number: 21,
        }],
    },
    PeripheralDef {
        name: "COMP",
        base: 0x4000_7C00,
        window: 0x400,
        registers: COMP_REGS,
        irqs: &[
            IrqDef {
                name: "COMP",
                number: 22,
            },
            IrqDef {
                name: "COMP_ACQ",
                number: 56,
            },
        ],
    },
    PeripheralDef {
        name: "LCD",
        base: 0x4000_2400,
        window: 0x400,
        registers: LCD_REGS,
        irqs: &[IrqDef {
            name: "LCD",
            number: 24,
        }],
    },
    PeripheralDef {
        name: "AES",
        base: 0x5006_0000,
        window: 0x400,
        registers: AES_REGS,
        irqs: &[IrqDef {
            name: "AES",
            number: 55,
        }],
    },
];

/// STM32L1 (`RM0038` / `stm32l152xe.h`) device table marker.
pub struct Stm32l1;

impl Device for Stm32l1 {
    fn peripheral(name: &str) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.name == name)
    }
    fn by_base(base: u32) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.base == base)
    }
}
