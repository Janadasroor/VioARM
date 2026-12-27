//! Static RM0367 / `stm32l073xx.h` peripheral register tables for STM32L0
//! (Cortex-M0+): silicon-accurate base addresses, register offsets, reset
//! values, and Cortex-M0+ NVIC IRQ vectors (`0..31`) without modifying the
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
const GPIOE_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0);
const GPIOH_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0);

const RCC_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0x0000_0300),
    rw("ICSCR", 0x04, 0x0000_B000),
    rw("CRRCR", 0x08, 0),
    rw("CFGR", 0x0C, 0),
    rw("CIER", 0x10, 0),
    ro("CIFR", 0x14, 0),
    wo("CICR", 0x18),
    rw("IOPRSTR", 0x1C, 0),
    rw("AHBRSTR", 0x20, 0),
    rw("APB2RSTR", 0x24, 0),
    rw("APB1RSTR", 0x28, 0),
    rw("IOPENR", 0x2C, 0),
    rw("AHBENR", 0x30, 0x0000_0100),
    rw("APB2ENR", 0x34, 0),
    rw("APB1ENR", 0x38, 0),
    rw("IOPSMENR", 0x3C, 0x0000_008F),
    rw("AHBSMENR", 0x40, 0x0111_1301),
    rw("APB2SMENR", 0x44, 0x0040_5225),
    rw("APB1SMENR", 0x48, 0xB8E6_4A11),
    rw("CCIPR", 0x4C, 0),
    rw("CSR", 0x50, 0x0C00_0000),
];

const PWR_CR_FIELDS: &[FieldDef] = &[
    f("LPSDSR", 0, 1, Access::ReadWrite),
    f("PDDS", 1, 1, Access::ReadWrite),
    f("CWUF", 2, 1, Access::WriteOnly),
    f("CSBF", 3, 1, Access::WriteOnly),
    f("PVDE", 4, 1, Access::ReadWrite),
    f("PLS", 5, 3, Access::ReadWrite),
    f("DBP", 8, 1, Access::ReadWrite),
    f("VOS", 11, 2, Access::ReadWrite),
];

const PWR_CSR_FIELDS: &[FieldDef] = &[
    f("WUF", 0, 1, Access::ReadOnly),
    f("SBF", 1, 1, Access::ReadOnly),
    f("PVDO", 2, 1, Access::ReadOnly),
    f("VREFINTRDYF", 3, 1, Access::ReadOnly),
    f("VOSF", 4, 1, Access::ReadOnly),
    f("REGLPF", 5, 1, Access::ReadOnly),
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

const FLASH_REGS: &[RegisterDef] = &[
    rw("ACR", 0x00, 0),
    rw("PECR", 0x04, 0x0000_0007),
    wo("PDKEYR", 0x08),
    wo("PEKEYR", 0x0C),
    wo("PRGKEYR", 0x10),
    wo("OPTKEYR", 0x14),
    rw("SR", 0x18, 0x0000_000C),
    ro("OPTR", 0x1C, 0x8070_00AA),
    ro("WRPROT1", 0x20, 0),
    ro("WRPROT2", 0x80, 0),
];

const SYSCFG_REGS: &[RegisterDef] = &[
    rw("CFGR1", 0x00, 0),
    rw("CFGR2", 0x04, 0),
    rw("EXTICR1", 0x08, 0),
    rw("EXTICR2", 0x0C, 0),
    rw("EXTICR3", 0x10, 0),
    rw("EXTICR4", 0x14, 0),
    rw("COMP1_CSR", 0x18, 0),
    rw("COMP2_CSR", 0x1C, 0),
    rw("CFGR3", 0x20, 0x4000_0000),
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
    ro("IDCODE", 0x00, 0x1000_6447),
    rw("CR", 0x04, 0),
    rw("APB1_FZ", 0x08, 0),
    rw("APB2_FZ", 0x0C, 0),
];

const RTC_REGS: &[RegisterDef] = &[
    rw("TR", 0x00, 0),
    rw("DR", 0x04, 0x0000_2101),
    rw("CR", 0x08, 0),
    rw("ISR", 0x0C, 0x0000_0007),
    rw("PRER", 0x10, 0x007F_00FF),
    rw("WUTR", 0x14, 0x0000_FFFF),
    rw("ALRMAR", 0x1C, 0),
    rw("ALRMBR", 0x20, 0),
    wo("WPR", 0x24),
    ro("SSR", 0x28, 0),
    wo("SHIFTR", 0x2C),
    ro("TSTR", 0x30, 0),
    ro("TSDR", 0x34, 0),
    ro("TSSSR", 0x38, 0),
    rw("CALR", 0x3C, 0),
    rw("TAMPCR", 0x40, 0),
    rw("ALRMASSR", 0x44, 0),
    rw("ALRMBSSR", 0x48, 0),
    rw("OR", 0x4C, 0),
    rw("BKP0R", 0x50, 0),
    rw("BKP1R", 0x54, 0),
    rw("BKP2R", 0x58, 0),
    rw("BKP3R", 0x5C, 0),
    rw("BKP4R", 0x60, 0),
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

const FIREWALL_REGS: &[RegisterDef] = &[
    rw("CSSA", 0x00, 0),
    rw("CSL", 0x04, 0),
    rw("NVDSSA", 0x08, 0),
    rw("NVDSL", 0x0C, 0),
    rw("VDSSA", 0x10, 0),
    rw("VDSL", 0x14, 0),
    rw("CR", 0x20, 0),
];

const CRC_REGS: &[RegisterDef] = &[
    rw("DR", 0x00, 0xFFFF_FFFF),
    rw("IDR", 0x04, 0),
    rw("CR", 0x08, 0),
    rw("INIT", 0x10, 0xFFFF_FFFF),
    rw("POL", 0x14, 0x04C1_1DB7),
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
    rw("CSELR", 0xA8, 0),
];

const USART_REGS: &[RegisterDef] = &[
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

const LPUART_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("CR3", 0x08, 0),
    rw("BRR", 0x0C, 0),
    wo("RQR", 0x18),
    ro("ISR", 0x1C, 0x0000_00C0),
    wo("ICR", 0x20),
    ro("RDR", 0x24, 0),
    rw("TDR", 0x28, 0),
];

// SPI v1 (RM0367 §30): CR1.DFF@11, NO CR2.DS/FRXTH FIFO.
const SPI_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("SR", 0x08, 0x0000_0002),
    rw("DR", 0x0C, 0),
    rw("CRCPR", 0x10, 0x0000_0007),
    ro("RXCRCR", 0x14, 0),
    ro("TXCRCR", 0x18, 0),
    rw("I2SCFGR", 0x1C, 0),
    rw("I2SPR", 0x20, 0x0000_0002),
];

// New-gen I2C (RM0367 §27): TIMINGR + single combined IRQ.
const I2C_REGS: &[RegisterDef] = &[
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

const USB_REGS: &[RegisterDef] = &[
    rw("EP0R", 0x00, 0),
    rw("EP1R", 0x04, 0),
    rw("EP2R", 0x08, 0),
    rw("EP3R", 0x0C, 0),
    rw("EP4R", 0x10, 0),
    rw("EP5R", 0x14, 0),
    rw("EP6R", 0x18, 0),
    rw("EP7R", 0x1C, 0),
    rw("CNTR", 0x40, 0x0000_0003),
    rw("ISTR", 0x44, 0),
    ro("FNR", 0x48, 0),
    rw("DADDR", 0x4C, 0),
    rw("BTABLE", 0x50, 0),
    rw("LPMCSR", 0x54, 0),
    rw("BCDR", 0x58, 0),
];

const CRS_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0x0000_2000),
    rw("CFGR", 0x04, 0x2022_BB7F),
    ro("ISR", 0x08, 0),
    rw("ICR", 0x0C, 0),
];

const ADC_ISR_FIELDS: &[FieldDef] = &[
    f("ADRDY", 0, 1, Access::ReadWrite),
    f("EOSMP", 1, 1, Access::ReadWrite),
    f("EOC", 2, 1, Access::ReadWrite),
    f("EOS", 3, 1, Access::ReadWrite),
    f("OVR", 4, 1, Access::ReadWrite),
    f("AWD", 7, 1, Access::ReadWrite),
    f("EOCAL", 11, 1, Access::ReadWrite),
];

const ADC_IER_FIELDS: &[FieldDef] = &[
    f("ADRDYIE", 0, 1, Access::ReadWrite),
    f("EOSMPIE", 1, 1, Access::ReadWrite),
    f("EOCIE", 2, 1, Access::ReadWrite),
    f("EOSIE", 3, 1, Access::ReadWrite),
    f("OVRIE", 4, 1, Access::ReadWrite),
    f("AWDIE", 7, 1, Access::ReadWrite),
    f("EOCALIE", 11, 1, Access::ReadWrite),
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
    f("ALIGN", 5, 1, Access::ReadWrite),
    f("CONT", 13, 1, Access::ReadWrite),
];

// RM0367 §13.12: single 12-bit F0/L0 ADC with CHSELR@0x28, DR@0x40, CALFACT@0xB4, CCR@0x308.
const ADC_REGS: &[RegisterDef] = &[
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
    rw("TR", 0x20, 0x0FFF_0000),
    rw("CHSELR", 0x28, 0),
    ro("DR", 0x40, 0),
    rw("CALFACT", 0xB4, 0),
    rw("CCR", 0x308, 0),
];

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
    rw("ARR", 0x2C, 0x0000_FFFF),
    rw("CCR1", 0x34, 0),
    rw("CCR2", 0x38, 0),
    rw("CCR3", 0x3C, 0),
    rw("CCR4", 0x40, 0),
    rw("DCR", 0x48, 0),
    rw("DMAR", 0x4C, 0),
    rw("OR", 0x50, 0),
];

const TIM_GP2_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("SMCR", 0x08, 0),
    rw("DIER", 0x0C, 0),
    rw("SR", 0x10, 0),
    wo("EGR", 0x14),
    rw("CCMR1", 0x18, 0),
    rw("CCER", 0x20, 0),
    rw("CNT", 0x24, 0),
    rw("PSC", 0x28, 0),
    rw("ARR", 0x2C, 0x0000_FFFF),
    rw("CCR1", 0x34, 0),
    rw("CCR2", 0x38, 0),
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
    rw("ARR", 0x2C, 0x0000_FFFF),
];

const LPTIM_REGS: &[RegisterDef] = &[
    ro("ISR", 0x00, 0),
    wo("ICR", 0x04),
    rw("IER", 0x08, 0),
    rw("CFGR", 0x0C, 0),
    rw("CR", 0x10, 0),
    rw("CMP", 0x14, 0),
    rw("ARR", 0x18, 1),
    ro("CNT", 0x1C, 0),
    rw("OR", 0x20, 0),
];

const RNG_REGS: &[RegisterDef] = &[rw("CR", 0x00, 0), rw("SR", 0x04, 0), ro("DR", 0x08, 0)];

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

const TSC_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    rw("IER", 0x04, 0),
    rw("ICR", 0x08, 0),
    rw("ISR", 0x0C, 0),
    rw("IOHCR", 0x10, 0xFFFF_FFFF),
    rw("IOASCR", 0x18, 0),
    rw("IOSCR", 0x20, 0),
    rw("IOCCR", 0x28, 0),
    rw("IOGCSR", 0x30, 0),
    ro("IOG1CR", 0x34, 0),
    ro("IOG2CR", 0x38, 0),
    ro("IOG3CR", 0x3C, 0),
    ro("IOG4CR", 0x40, 0),
    ro("IOG5CR", 0x44, 0),
    ro("IOG6CR", 0x48, 0),
    ro("IOG7CR", 0x4C, 0),
    ro("IOG8CR", 0x50, 0),
];

const LCD_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    rw("FCR", 0x04, 0),
    rw("SR", 0x08, 0x0000_0020),
    wo("CLR", 0x0C),
    rw("RAM_COM0", 0x14, 0),
    rw("RAM_COM0_H", 0x18, 0),
    rw("RAM_COM1", 0x1C, 0),
    rw("RAM_COM1_H", 0x20, 0),
    rw("RAM_COM2", 0x24, 0),
    rw("RAM_COM2_H", 0x28, 0),
    rw("RAM_COM3", 0x2C, 0),
    rw("RAM_COM3_H", 0x30, 0),
    rw("RAM_COM4", 0x34, 0),
    rw("RAM_COM4_H", 0x38, 0),
    rw("RAM_COM5", 0x3C, 0),
    rw("RAM_COM5_H", 0x40, 0),
    rw("RAM_COM6", 0x44, 0),
    rw("RAM_COM6_H", 0x48, 0),
    rw("RAM_COM7", 0x4C, 0),
    rw("RAM_COM7_H", 0x50, 0),
];

/// RM0367 / `stm32l073xx.h` peripheral definitions.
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
        name: "GPIOE",
        base: 0x5000_1000,
        window: 0x400,
        registers: GPIOE_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOH",
        base: 0x5000_1C00,
        window: 0x400,
        registers: GPIOH_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "RCC",
        base: 0x4002_1000,
        window: 0x400,
        registers: RCC_REGS,
        irqs: &[IrqDef {
            name: "RCC_CRS",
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
        base: 0x4001_0400,
        window: 0x400,
        registers: EXTI_REGS,
        irqs: &[
            IrqDef {
                name: "PVD",
                number: 1,
            },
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
        name: "FIREWALL",
        base: 0x4001_1C00,
        window: 0x400,
        registers: FIREWALL_REGS,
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
            IrqDef {
                name: "DMA1_Channel4_5_6_7",
                number: 11,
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
            number: 27,
        }],
    },
    PeripheralDef {
        name: "USART2",
        base: 0x4000_4400,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            name: "USART2",
            number: 28,
        }],
    },
    PeripheralDef {
        name: "USART4",
        base: 0x4000_4C00,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            name: "USART4_5",
            number: 14,
        }],
    },
    PeripheralDef {
        name: "USART5",
        base: 0x4000_5000,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            name: "USART4_5",
            number: 14,
        }],
    },
    PeripheralDef {
        name: "LPUART1",
        base: 0x4000_4800,
        window: 0x400,
        registers: LPUART_REGS,
        irqs: &[IrqDef {
            name: "AES_RNG_LPUART1",
            number: 29,
        }],
    },
    PeripheralDef {
        name: "SPI1",
        base: 0x4001_3000,
        window: 0x400,
        registers: SPI_REGS,
        irqs: &[IrqDef {
            name: "SPI1",
            number: 25,
        }],
    },
    PeripheralDef {
        name: "SPI2",
        base: 0x4000_3800,
        window: 0x400,
        registers: SPI_REGS,
        irqs: &[IrqDef {
            name: "SPI2",
            number: 26,
        }],
    },
    PeripheralDef {
        name: "I2C1",
        base: 0x4000_5400,
        window: 0x400,
        registers: I2C_REGS,
        irqs: &[IrqDef {
            name: "I2C1",
            number: 23,
        }],
    },
    PeripheralDef {
        name: "I2C2",
        base: 0x4000_5800,
        window: 0x400,
        registers: I2C_REGS,
        irqs: &[IrqDef {
            name: "I2C2",
            number: 24,
        }],
    },
    PeripheralDef {
        name: "I2C3",
        base: 0x4000_7800,
        window: 0x400,
        registers: I2C_REGS,
        irqs: &[IrqDef {
            name: "I2C3",
            number: 21,
        }],
    },
    PeripheralDef {
        name: "USB",
        base: 0x4000_5C00,
        window: 0x400,
        registers: USB_REGS,
        irqs: &[IrqDef {
            name: "USB",
            number: 31,
        }],
    },
    PeripheralDef {
        name: "CRS",
        base: 0x4000_6C00,
        window: 0x400,
        registers: CRS_REGS,
        irqs: &[IrqDef {
            name: "RCC_CRS",
            number: 4,
        }],
    },
    PeripheralDef {
        name: "ADC1",
        base: 0x4001_2400,
        window: 0x400,
        registers: ADC_REGS,
        irqs: &[IrqDef {
            name: "ADC1_COMP",
            number: 12,
        }],
    },
    PeripheralDef {
        name: "DAC",
        base: 0x4000_7400,
        window: 0x400,
        registers: DAC_REGS,
        irqs: &[IrqDef {
            name: "TIM6_DAC",
            number: 17,
        }],
    },
    PeripheralDef {
        name: "TIM2",
        base: 0x4000_0000,
        window: 0x400,
        registers: TIM_GP4_REGS,
        irqs: &[IrqDef {
            name: "TIM2",
            number: 15,
        }],
    },
    PeripheralDef {
        name: "TIM3",
        base: 0x4000_0400,
        window: 0x400,
        registers: TIM_GP4_REGS,
        irqs: &[IrqDef {
            name: "TIM3",
            number: 16,
        }],
    },
    PeripheralDef {
        name: "TIM6",
        base: 0x4000_1000,
        window: 0x400,
        registers: TIM_BASIC_REGS,
        irqs: &[IrqDef {
            name: "TIM6_DAC",
            number: 17,
        }],
    },
    PeripheralDef {
        name: "TIM7",
        base: 0x4000_1400,
        window: 0x400,
        registers: TIM_BASIC_REGS,
        irqs: &[IrqDef {
            name: "TIM7",
            number: 18,
        }],
    },
    PeripheralDef {
        name: "TIM21",
        base: 0x4001_0800,
        window: 0x400,
        registers: TIM_GP2_REGS,
        irqs: &[IrqDef {
            name: "TIM21",
            number: 20,
        }],
    },
    PeripheralDef {
        name: "TIM22",
        base: 0x4001_1400,
        window: 0x400,
        registers: TIM_GP2_REGS,
        irqs: &[IrqDef {
            name: "TIM22",
            number: 22,
        }],
    },
    PeripheralDef {
        name: "LPTIM1",
        base: 0x4000_7C00,
        window: 0x400,
        registers: LPTIM_REGS,
        irqs: &[IrqDef {
            name: "LPTIM1",
            number: 13,
        }],
    },
    PeripheralDef {
        name: "RNG",
        base: 0x4002_5000,
        window: 0x400,
        registers: RNG_REGS,
        irqs: &[IrqDef {
            name: "AES_RNG_LPUART1",
            number: 29,
        }],
    },
    PeripheralDef {
        name: "AES",
        base: 0x4002_6000,
        window: 0x400,
        registers: AES_REGS,
        irqs: &[IrqDef {
            name: "AES_RNG_LPUART1",
            number: 29,
        }],
    },
    PeripheralDef {
        name: "TSC",
        base: 0x4002_4000,
        window: 0x400,
        registers: TSC_REGS,
        irqs: &[IrqDef {
            name: "TSC",
            number: 8,
        }],
    },
    PeripheralDef {
        name: "LCD",
        base: 0x4000_2400,
        window: 0x400,
        registers: LCD_REGS,
        irqs: &[IrqDef {
            name: "LCD",
            number: 30,
        }],
    },
];

/// STM32L0 (`RM0367` / `stm32l073xx.h`) device table marker.
pub struct Stm32l0;

impl Device for Stm32l0 {
    fn peripheral(name: &str) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.name == name)
    }
    fn by_base(base: u32) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.base == base)
    }
}
