//! Static RM0490 / `stm32c031xx.h` / `stm32c011xx.h` peripheral register
//! tables for STM32C0 (Cortex-M0+): silicon-accurate base addresses, register
//! offsets, reset values, and Cortex-M0+ NVIC IRQ vectors (`0..31`) without
//! modifying the SVD-generated crates.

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

const fn gpio_regs(moder_reset: u32, pupdr_reset: u32) -> [RegisterDef; 11] {
    [
        rw("MODER", 0x00, moder_reset),
        rw("OTYPER", 0x04, 0),
        rw("OSPEEDR", 0x08, 0),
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

const GPIOA_REGS: &[RegisterDef] = &gpio_regs(0xEBFF_FFFF, 0x2400_0000);
const GPIOB_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0);
const GPIOC_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0);
const GPIOD_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0);
const GPIOF_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0);

// RM0490 §5.4: HSI48 (48 MHz), HSIDIV[13:11] reset 0b010 (/4 -> 12 MHz), NO PLL.
const RCC_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0x0000_1540), // HSION@8 | HSIRDY@10 | HSIDIV=0b010@13:11 | HSIKERDIV=0b010@7:5
    rw("ICSCR", 0x04, 0x0000_4000),
    rw("CFGR", 0x08, 0),
    rw("CIER", 0x18, 0),
    ro("CIFR", 0x1C, 0),
    wo("CICR", 0x20),
    rw("IOPRSTR", 0x24, 0),
    rw("AHBRSTR", 0x28, 0),
    rw("APBRSTR1", 0x2C, 0),
    rw("APBRSTR2", 0x30, 0),
    rw("IOPENR", 0x34, 0),
    rw("AHBENR", 0x38, 0x0000_0100),
    rw("APBENR1", 0x3C, 0),
    rw("APBENR2", 0x40, 0),
    rw("IOPSMENR", 0x44, 0x0000_002F),
    rw("AHBSMENR", 0x48, 0x0000_1301),
    rw("APBSMENR1", 0x4C, 0x1822_0C02),
    rw("APBSMENR2", 0x50, 0x0016_D801),
    rw("CCIPR", 0x54, 0),
    rw("CSR1", 0x5C, 0),
    rw("CSR2", 0x60, 0x0C00_0000),
];

const PWR_SR2_FIELDS: &[FieldDef] = &[f("FLASH_RDY", 7, 1, Access::ReadOnly)];

const PWR_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR3", 0x08, 0x0000_8000),
    rw("CR4", 0x0C, 0),
    ro("SR1", 0x10, 0),
    RegisterDef {
        name: "SR2",
        offset: 0x14,
        width: 32,
        access: Access::ReadOnly,
        reset: 0x0000_0080,
        fields: PWR_SR2_FIELDS,
    },
    wo("SCR", 0x18),
    rw("PUCRA", 0x20, 0),
    rw("PDCRA", 0x24, 0),
    rw("PUCRB", 0x28, 0),
    rw("PDCRB", 0x2C, 0),
    rw("PUCRC", 0x30, 0),
    rw("PDCRC", 0x34, 0),
    rw("PUCRD", 0x38, 0),
    rw("PDCRD", 0x3C, 0),
    rw("PUCRF", 0x48, 0),
    rw("PDCRF", 0x4C, 0),
    rw("BKP0R", 0x70, 0),
    rw("BKP1R", 0x74, 0),
    rw("BKP2R", 0x78, 0),
    rw("BKP3R", 0x7C, 0),
];

const FLASH_REGS: &[RegisterDef] = &[
    rw("ACR", 0x00, 0x0000_0600),
    wo("KEYR", 0x08),
    wo("OPTKEYR", 0x0C),
    rw("SR", 0x10, 0),
    rw("CR", 0x14, 0xC000_0000),
    rw("OPTR", 0x20, 0xDFFF_FEAA),
    rw("PCROP1ASR", 0x24, 0xFFFF_FFFF),
    rw("PCROP1AER", 0x28, 0),
    rw("WRP1AR", 0x2C, 0x0000_00FF),
    rw("WRP1BR", 0x30, 0x0000_00FF),
    rw("PCROP1BSR", 0x34, 0xFFFF_FFFF),
    rw("PCROP1BER", 0x38, 0),
    rw("SECR", 0x80, 0),
];

const SYSCFG_REGS: &[RegisterDef] = &[
    rw("CFGR1", 0x00, 0),
    rw("CFGR2", 0x18, 0),
    rw("CFGR3", 0x3C, 0),
    ro("ITLINE0", 0x80, 0),
    ro("ITLINE1", 0x84, 0),
    ro("ITLINE2", 0x88, 0),
    ro("ITLINE3", 0x8C, 0),
    ro("ITLINE4", 0x90, 0),
    ro("ITLINE5", 0x94, 0),
    ro("ITLINE6", 0x98, 0),
    ro("ITLINE7", 0x9C, 0),
    ro("ITLINE9", 0xA4, 0),
    ro("ITLINE10", 0xA8, 0),
    ro("ITLINE11", 0xAC, 0),
    ro("ITLINE12", 0xB0, 0),
    ro("ITLINE13", 0xB4, 0),
    ro("ITLINE14", 0xB8, 0),
    ro("ITLINE16", 0xC0, 0),
    ro("ITLINE19", 0xCC, 0),
    ro("ITLINE21", 0xD4, 0),
    ro("ITLINE22", 0xD8, 0),
    ro("ITLINE23", 0xDC, 0),
    ro("ITLINE25", 0xE4, 0),
    ro("ITLINE27", 0xEC, 0),
    ro("ITLINE28", 0xF0, 0),
];

// RM0490 §13: G0/C0 EXTI at 0x4002_1800 with RPR1/FPR1 W1C and shared M0+ IRQs 5/6/7.
const EXTI_REGS: &[RegisterDef] = &[
    rw("RTSR1", 0x00, 0),
    rw("FTSR1", 0x04, 0),
    rw("SWIER1", 0x08, 0),
    rw("RPR1", 0x0C, 0),
    rw("FPR1", 0x10, 0),
    rw("EXTICR1", 0x60, 0),
    rw("EXTICR2", 0x64, 0),
    rw("EXTICR3", 0x68, 0),
    rw("EXTICR4", 0x6C, 0),
    rw("IMR1", 0x80, 0xFFF8_0000),
    rw("EMR1", 0x84, 0),
];

const DBGMCU_REGS: &[RegisterDef] = &[
    ro("IDCODE", 0x00, 0x1001_6453),
    rw("CR", 0x04, 0),
    rw("APBFZ1", 0x08, 0),
    rw("APBFZ2", 0x0C, 0),
];

// RM0490 §22: RTC v3 (ICSR@0x0C, CR@0x18, SR@0x50, MISR@0x54, SCR@0x5C).
const RTC_REGS: &[RegisterDef] = &[
    rw("TR", 0x00, 0),
    rw("DR", 0x04, 0x0000_2101),
    ro("SSR", 0x08, 0),
    rw("ICSR", 0x0C, 0x0000_0007),
    rw("PRER", 0x10, 0x007F_00FF),
    rw("CR", 0x18, 0),
    wo("WPR", 0x24),
    rw("CALR", 0x28, 0),
    wo("SHIFTR", 0x2C),
    ro("TSTR", 0x30, 0),
    ro("TSDR", 0x34, 0),
    ro("TSSSR", 0x38, 0),
    rw("ALRMAR", 0x40, 0),
    rw("ALRMASSR", 0x44, 0),
    ro("SR", 0x50, 0),
    ro("MISR", 0x54, 0),
    wo("SCR", 0x5C),
];

const IWDG_REGS: &[RegisterDef] = &[
    wo("KR", 0x00),
    rw("PR", 0x04, 0),
    rw("RLR", 0x08, 0x0FFF),
    ro("SR", 0x0C, 0),
    rw("WINR", 0x10, 0x0FFF),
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
    rw("INIT", 0x10, 0xFFFF_FFFF),
    rw("POL", 0x14, 0x04C1_1DB7),
];

// RM0490 Ch. 11: 3-channel DMA1 on STM32C011/C031 (IRQs 9 and 10; DMAMUX1 is IRQ 11).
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
];

// RM0490 Ch. 12: 3-channel DMAMUX1 + 4 request generators (IRQ 11).
const DMAMUX1_REGS: &[RegisterDef] = &[
    rw("C0CR", 0x00, 0),
    rw("C1CR", 0x04, 0),
    rw("C2CR", 0x08, 0),
    ro("CSR", 0x80, 0),
    wo("CFR", 0x84),
    rw("RG0CR", 0x100, 0),
    rw("RG1CR", 0x104, 0),
    rw("RG2CR", 0x108, 0),
    rw("RG3CR", 0x10C, 0),
    ro("RGSR", 0x140, 0),
    wo("RGCFR", 0x144),
];

const USART1_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("CR3", 0x08, 0),
    rw("BRR", 0x0C, 0),
    rw("GTPR", 0x10, 0),
    rw("RTOR", 0x14, 0),
    wo("RQR", 0x18),
    ro("ISR", 0x1C, 0x0000_00C0),
    wo("ICR", 0x20),
    ro("RDR", 0x24, 0),
    rw("TDR", 0x28, 0),
    rw("PRESC", 0x2C, 0),
];

const USART2_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("CR3", 0x08, 0),
    rw("BRR", 0x0C, 0),
    rw("GTPR", 0x10, 0),
    rw("RTOR", 0x14, 0),
    wo("RQR", 0x18),
    ro("ISR", 0x1C, 0x0000_00C0),
    wo("ICR", 0x20),
    ro("RDR", 0x24, 0),
    rw("TDR", 0x28, 0),
];

// SPI v2 (RM0490 Ch. 27): CR2.DS[11:8] + FRXTH@12 MUST be present so spi.rs selects v2 mode.
const SPI_CR2_FIELDS: &[FieldDef] = &[
    f("RXDMAEN", 0, 1, Access::ReadWrite),
    f("TXDMAEN", 1, 1, Access::ReadWrite),
    f("SSOE", 2, 1, Access::ReadWrite),
    f("NSSP", 3, 1, Access::ReadWrite),
    f("FRF", 4, 1, Access::ReadWrite),
    f("ERRIE", 5, 1, Access::ReadWrite),
    f("RXNEIE", 6, 1, Access::ReadWrite),
    f("TXEIE", 7, 1, Access::ReadWrite),
    f("DS", 8, 4, Access::ReadWrite),
    f("FRXTH", 12, 1, Access::ReadWrite),
    f("LDMA_RX", 13, 1, Access::ReadWrite),
    f("LDMA_TX", 14, 1, Access::ReadWrite),
];

const SPI1_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    RegisterDef {
        name: "CR2",
        offset: 0x04,
        width: 32,
        access: Access::ReadWrite,
        reset: 0x0000_0700,
        fields: SPI_CR2_FIELDS,
    },
    rw("SR", 0x08, 0x0000_0002),
    rw("DR", 0x0C, 0),
    rw("CRCPR", 0x10, 0x0000_0007),
    ro("RXCRCR", 0x14, 0),
    ro("TXCRCR", 0x18, 0),
    rw("I2SCFGR", 0x1C, 0),
    rw("I2SPR", 0x20, 0x0000_0002),
];

const I2C1_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("OAR1", 0x08, 0),
    rw("OAR2", 0x0C, 0),
    rw("TIMINGR", 0x10, 0),
    rw("TIMEOUTR", 0x14, 0),
    rw("ISR", 0x18, 0x0000_0001),
    wo("ICR", 0x1C),
    ro("PECR", 0x20, 0),
    ro("RXDR", 0x24, 0),
    rw("TXDR", 0x28, 0),
];

// RM0490 §16.12: G0/C0 ADC1 with ADRDY, EOC, OVR, EOCAL, CCRDY, CHSELR, DR@0x40, CALFACT@0xB4, CCR@0x308.
const ADC_ISR_FIELDS: &[FieldDef] = &[
    f("ADRDY", 0, 1, Access::ReadWrite),
    f("EOSMP", 1, 1, Access::ReadWrite),
    f("EOC", 2, 1, Access::ReadWrite),
    f("EOS", 3, 1, Access::ReadWrite),
    f("OVR", 4, 1, Access::ReadWrite),
    f("AWD1", 7, 1, Access::ReadWrite),
    f("AWD2", 8, 1, Access::ReadWrite),
    f("AWD3", 9, 1, Access::ReadWrite),
    f("EOCAL", 11, 1, Access::ReadWrite),
    f("CCRDY", 13, 1, Access::ReadWrite),
];

const ADC_IER_FIELDS: &[FieldDef] = &[
    f("ADRDYIE", 0, 1, Access::ReadWrite),
    f("EOSMPIE", 1, 1, Access::ReadWrite),
    f("EOCIE", 2, 1, Access::ReadWrite),
    f("EOSIE", 3, 1, Access::ReadWrite),
    f("OVRIE", 4, 1, Access::ReadWrite),
    f("AWD1IE", 7, 1, Access::ReadWrite),
    f("AWD2IE", 8, 1, Access::ReadWrite),
    f("AWD3IE", 9, 1, Access::ReadWrite),
    f("EOCALIE", 11, 1, Access::ReadWrite),
    f("CCRDYIE", 13, 1, Access::ReadWrite),
];

const ADC_CR_FIELDS: &[FieldDef] = &[
    f("ADEN", 0, 1, Access::ReadWrite),
    f("ADDIS", 1, 1, Access::ReadWrite),
    f("ADSTART", 2, 1, Access::ReadWrite),
    f("ADSTP", 4, 1, Access::ReadWrite),
    f("ADVREGEN", 28, 1, Access::ReadWrite),
    f("ADCAL", 31, 1, Access::ReadWrite),
];

const ADC_CFGR1_FIELDS: &[FieldDef] = &[
    f("DMAEN", 0, 1, Access::ReadWrite),
    f("DMACFG", 1, 1, Access::ReadWrite),
    f("SCANDIR", 2, 1, Access::ReadWrite),
    f("ALIGN", 5, 1, Access::ReadWrite),
    f("CONT", 13, 1, Access::ReadWrite),
];

const ADC1_REGS: &[RegisterDef] = &[
    RegisterDef {
        name: "ISR",
        offset: 0x00,
        width: 32,
        access: Access::ReadWrite,
        reset: 0,
        fields: ADC_ISR_FIELDS,
    },
    RegisterDef {
        name: "IER",
        offset: 0x04,
        width: 32,
        access: Access::ReadWrite,
        reset: 0,
        fields: ADC_IER_FIELDS,
    },
    RegisterDef {
        name: "CR",
        offset: 0x08,
        width: 32,
        access: Access::ReadWrite,
        reset: 0,
        fields: ADC_CR_FIELDS,
    },
    RegisterDef {
        name: "CFGR1",
        offset: 0x0C,
        width: 32,
        access: Access::ReadWrite,
        reset: 0,
        fields: ADC_CFGR1_FIELDS,
    },
    rw("CFGR2", 0x10, 0),
    rw("SMPR", 0x14, 0),
    rw("AWD1TR", 0x20, 0x0FFF_0000),
    rw("AWD2TR", 0x24, 0x0FFF_0000),
    rw("CHSELR", 0x28, 0),
    rw("AWD3TR", 0x2C, 0x0FFF_0000),
    ro("DR", 0x40, 0),
    rw("AWD2CR", 0xA0, 0),
    rw("AWD3CR", 0xA4, 0),
    rw("CALFACT", 0xB4, 0),
    rw("CCR", 0x308, 0),
];

const TIM1_REGS: &[RegisterDef] = &[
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
    rw("ARR", 0x2C, 0x0000_FFFF),
    rw("RCR", 0x30, 0),
    rw("CCR1", 0x34, 0),
    rw("CCR2", 0x38, 0),
    rw("CCR3", 0x3C, 0),
    rw("CCR4", 0x40, 0),
    rw("BDTR", 0x44, 0),
    rw("DCR", 0x48, 0),
    rw("DMAR", 0x4C, 0),
    rw("CCMR3", 0x54, 0),
    rw("CCR5", 0x58, 0),
    rw("CCR6", 0x5C, 0),
    rw("AF1", 0x60, 0x0000_0001),
    rw("AF2", 0x64, 0x0000_0001),
    rw("TISEL", 0x68, 0),
];

const TIM3_REGS: &[RegisterDef] = &[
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
    rw("ARR", 0x2C, 0x0000_FFFF),
    rw("CCR1", 0x34, 0),
    rw("CCR2", 0x38, 0),
    rw("CCR3", 0x3C, 0),
    rw("CCR4", 0x40, 0),
    rw("DCR", 0x48, 0),
    rw("DMAR", 0x4C, 0),
    rw("TISEL", 0x68, 0),
];

const TIM14_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("DIER", 0x0C, 0),
    rw("SR", 0x10, 0),
    wo("EGR", 0x14),
    rw("CCMR1", 0x18, 0),
    rw("CCER", 0x20, 0),
    rw("CNT", 0x24, 0),
    rw("PSC", 0x28, 0),
    rw("ARR", 0x2C, 0x0000_FFFF),
    rw("CCR1", 0x34, 0),
    rw("TISEL", 0x68, 0),
];

const TIM16_17_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("DIER", 0x0C, 0),
    rw("SR", 0x10, 0),
    wo("EGR", 0x14),
    rw("CCMR1", 0x18, 0),
    rw("CCER", 0x20, 0),
    rw("CNT", 0x24, 0),
    rw("PSC", 0x28, 0),
    rw("ARR", 0x2C, 0x0000_FFFF),
    rw("RCR", 0x30, 0),
    rw("CCR1", 0x34, 0),
    rw("BDTR", 0x44, 0),
    rw("DCR", 0x48, 0),
    rw("DMAR", 0x4C, 0),
    rw("AF1", 0x60, 0x0000_0001),
    rw("TISEL", 0x68, 0),
];

/// RM0490 / `stm32c031xx.h` peripheral definitions.
pub const PERIPHERALS: &[PeripheralDef] = &[
    PeripheralDef {
        name: "GPIOA",
        base: 0x5000_0000,
        window: 0x400,
        registers: GPIOA_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOB",
        base: 0x5000_0400,
        window: 0x400,
        registers: GPIOB_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOC",
        base: 0x5000_0800,
        window: 0x400,
        registers: GPIOC_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOD",
        base: 0x5000_0C00,
        window: 0x400,
        registers: GPIOD_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOF",
        base: 0x5000_1400,
        window: 0x400,
        registers: GPIOF_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "RCC",
        base: 0x4002_1000,
        window: 0x400,
        registers: RCC_REGS,
        irqs: &[IrqDef {
            name: "RCC",
            number: 4,
        }],
    },
    PeripheralDef {
        name: "PWR",
        base: 0x4000_7000,
        window: 0x400,
        registers: PWR_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "FLASH",
        base: 0x4002_2000,
        window: 0x400,
        registers: FLASH_REGS,
        irqs: &[IrqDef {
            name: "FLASH",
            number: 3,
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
        base: 0x4002_1800,
        window: 0x400,
        registers: EXTI_REGS,
        irqs: &[
            IrqDef {
                name: "EXTI0_1",
                number: 5,
            },
            IrqDef {
                name: "EXTI2_3",
                number: 6,
            },
            IrqDef {
                name: "EXTI4_15",
                number: 7,
            },
        ],
    },
    PeripheralDef {
        name: "DBGMCU",
        base: 0x4001_5800,
        window: 0x400,
        registers: DBGMCU_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "RTC",
        base: 0x4000_2800,
        window: 0x400,
        registers: RTC_REGS,
        irqs: &[IrqDef {
            name: "RTC",
            number: 2,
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
        name: "CRC",
        base: 0x4002_3000,
        window: 0x400,
        registers: CRC_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "DMA1",
        base: 0x4002_0000,
        window: 0x400,
        registers: DMA1_REGS,
        irqs: &[
            IrqDef {
                name: "DMA1_Channel1",
                number: 9,
            },
            IrqDef {
                name: "DMA1_Channel2_3",
                number: 10,
            },
        ],
    },
    PeripheralDef {
        name: "DMAMUX1",
        base: 0x4002_0800,
        window: 0x400,
        registers: DMAMUX1_REGS,
        irqs: &[IrqDef {
            name: "DMAMUX1",
            number: 11,
        }],
    },
    PeripheralDef {
        name: "USART1",
        base: 0x4001_3800,
        window: 0x400,
        registers: USART1_REGS,
        irqs: &[IrqDef {
            name: "USART1",
            number: 27,
        }],
    },
    PeripheralDef {
        name: "USART2",
        base: 0x4000_4400,
        window: 0x400,
        registers: USART2_REGS,
        irqs: &[IrqDef {
            name: "USART2",
            number: 28,
        }],
    },
    PeripheralDef {
        name: "SPI1",
        base: 0x4001_3000,
        window: 0x400,
        registers: SPI1_REGS,
        irqs: &[IrqDef {
            name: "SPI1",
            number: 25,
        }],
    },
    PeripheralDef {
        name: "I2C1",
        base: 0x4000_5400,
        window: 0x400,
        registers: I2C1_REGS,
        irqs: &[IrqDef {
            name: "I2C1",
            number: 23,
        }],
    },
    PeripheralDef {
        name: "ADC1",
        base: 0x4001_2400,
        window: 0x400,
        registers: ADC1_REGS,
        irqs: &[IrqDef {
            name: "ADC1",
            number: 12,
        }],
    },
    PeripheralDef {
        name: "TIM1",
        base: 0x4001_2C00,
        window: 0x400,
        registers: TIM1_REGS,
        irqs: &[
            IrqDef {
                name: "TIM1_BRK_UP_TRG_COM",
                number: 13,
            },
            IrqDef {
                name: "TIM1_CC",
                number: 14,
            },
        ],
    },
    PeripheralDef {
        name: "TIM3",
        base: 0x4000_0400,
        window: 0x400,
        registers: TIM3_REGS,
        irqs: &[IrqDef {
            name: "TIM3",
            number: 16,
        }],
    },
    PeripheralDef {
        name: "TIM14",
        base: 0x4000_2000,
        window: 0x400,
        registers: TIM14_REGS,
        irqs: &[IrqDef {
            name: "TIM14",
            number: 19,
        }],
    },
    PeripheralDef {
        name: "TIM16",
        base: 0x4001_4400,
        window: 0x400,
        registers: TIM16_17_REGS,
        irqs: &[IrqDef {
            name: "TIM16",
            number: 21,
        }],
    },
    PeripheralDef {
        name: "TIM17",
        base: 0x4001_4800,
        window: 0x400,
        registers: TIM16_17_REGS,
        irqs: &[IrqDef {
            name: "TIM17",
            number: 22,
        }],
    },
];

/// STM32C0 (`RM0490` / `stm32c031xx.h`) device table marker.
pub struct Stm32c0;

impl Device for Stm32c0 {
    fn peripheral(name: &str) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.name == name)
    }
    fn by_base(base: u32) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.base == base)
    }
}
