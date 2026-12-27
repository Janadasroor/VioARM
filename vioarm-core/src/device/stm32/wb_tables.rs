//! Static RM0434 / `stm32wb55xx.h` peripheral register tables for STM32WB55
//! (Cortex-M4): silicon-accurate base addresses, register offsets, reset
//! values, and Cortex-M4 NVIC IRQ vectors (`0..62`) without modifying the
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

#[allow(dead_code)]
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

// RM0434 §9.4: STM32WB55 implements GPIOA..E and GPIOH (no GPIOF/G).
const GPIOA_REGS: &[RegisterDef] = &gpio_regs(0xABFF_FFFF, 0x0C00_0000, 0x6400_0000);
const GPIOB_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FEBF, 0x0000_00C0, 0x0000_0100);
const GPIOC_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0x0000_00C0, 0x0000_0100);
const GPIOD_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0x0000_00C0, 0x0000_0100);
const GPIOE_REGS: &[RegisterDef] = &gpio_regs(0x0000_03FF, 0x0000_00C0, 0x0000_0000);
const GPIOH_REGS: &[RegisterDef] = &gpio_regs(0x0000_00CF, 0x0000_0000, 0x0000_0000);

// RM0434 §8.4: STM32WB55 RCC at 0x5800_0000 (PLLSAI1 + CRRCR HSI48 + SMPSCR + EXTCFGR).
const RCC_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0x0000_0061),
    rw("ICSCR", 0x04, 0x4000_0000),
    rw("CFGR", 0x08, 0x0007_0000),
    rw("PLLCFGR", 0x0C, 0x2204_0100),
    rw("PLLSAI1CFGR", 0x10, 0x2204_0100),
    rw("CIER", 0x18, 0),
    ro("CIFR", 0x1C, 0),
    wo("CICR", 0x20),
    rw("SMPSCR", 0x24, 0x0000_0301),
    rw("AHB1RSTR", 0x28, 0),
    rw("AHB2RSTR", 0x2C, 0),
    rw("AHB3RSTR", 0x30, 0),
    rw("APB1RSTR1", 0x38, 0),
    rw("APB1RSTR2", 0x3C, 0),
    rw("APB2RSTR", 0x40, 0),
    rw("APB3RSTR", 0x44, 0),
    rw("AHB1ENR", 0x48, 0x0000_0100),
    rw("AHB2ENR", 0x4C, 0),
    rw("AHB3ENR", 0x50, 0x0208_0000),
    rw("APB1ENR1", 0x58, 0x0000_0400),
    rw("APB1ENR2", 0x5C, 0),
    rw("APB2ENR", 0x60, 0),
    rw("AHB1SMENR", 0x68, 0x0001_1207),
    rw("AHB2SMENR", 0x6C, 0x0005_209F),
    rw("AHB3SMENR", 0x70, 0x0307_0100),
    rw("APB1SMENR1", 0x78, 0x85A0_4E01),
    rw("APB1SMENR2", 0x7C, 0x0000_0021),
    rw("APB2SMENR", 0x80, 0x0026_5800),
    rw("CCIPR", 0x88, 0),
    rw("BDCR", 0x90, 0),
    rw("CSR", 0x94, 0x0C00_0000),
    rw("CRRCR", 0x98, 0),
    rw("HSECR", 0x9C, 0x0000_0030),
    rw("EXTCFGR", 0x108, 0x0003_0000),
    rw("C2AHB1ENR", 0x148, 0),
    rw("C2AHB2ENR", 0x14C, 0),
    rw("C2AHB3ENR", 0x150, 0x0208_0000),
    rw("C2APB1ENR1", 0x158, 0x0000_0400),
    rw("C2APB1ENR2", 0x15C, 0),
    rw("C2APB2ENR", 0x160, 0),
    rw("C2APB3ENR", 0x164, 0),
    rw("C2AHB1SMENR", 0x168, 0x0001_1207),
    rw("C2AHB2SMENR", 0x16C, 0x0005_209F),
    rw("C2AHB3SMENR", 0x170, 0x0307_0100),
    rw("C2APB1SMENR1", 0x178, 0x85A0_4E01),
    rw("C2APB1SMENR2", 0x17C, 0x0000_0021),
    rw("C2APB2SMENR", 0x180, 0x0026_5800),
    rw("C2APB3SMENR", 0x184, 0x0000_0003),
];

// RM0434 §6.4: STM32WB55 PWR at 0x5800_0400 (CR5 SMPS + dual-core C2CR/EXTSCR).
const PWR_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0x0000_0200),
    rw("CR2", 0x04, 0),
    rw("CR3", 0x08, 0x0000_8000),
    rw("CR4", 0x0C, 0),
    ro("SR1", 0x10, 0),
    ro("SR2", 0x14, 0x0000_0002),
    wo("SCR", 0x18),
    rw("CR5", 0x1C, 0x0000_4270),
    rw("PUCRA", 0x20, 0),
    rw("PDCRA", 0x24, 0),
    rw("PUCRB", 0x28, 0),
    rw("PDCRB", 0x2C, 0),
    rw("PUCRC", 0x30, 0),
    rw("PDCRC", 0x34, 0),
    rw("PUCRD", 0x38, 0),
    rw("PDCRD", 0x3C, 0),
    rw("PUCRE", 0x40, 0),
    rw("PDCRE", 0x44, 0),
    rw("PUCRH", 0x58, 0),
    rw("PDCRH", 0x5C, 0),
    rw("C2CR1", 0x80, 0),
    rw("C2CR3", 0x84, 0x0000_8000),
    rw("EXTSCR", 0x88, 0),
];

// RM0434 §3.7: STM32WB55 FLASH at 0x5800_4000 (single-bank, 4 KB pages, 8-bit PNB[10:3]).
const FLASH_REGS: &[RegisterDef] = &[
    rw("ACR", 0x00, 0x0000_0600),
    wo("KEYR", 0x08),
    wo("OPTKEYR", 0x0C),
    rw("SR", 0x10, 0),
    rw("CR", 0x14, 0xC000_0000),
    rw("ECCR", 0x18, 0),
    rw("OPTR", 0x20, 0x1070_8000),
    rw("PCROP1ASR", 0x24, 0xFFFF_FE00),
    rw("PCROP1AER", 0x28, 0x7FFF_FE00),
    rw("WRP1AR", 0x2C, 0xFF00_FF00),
    rw("WRP1BR", 0x30, 0xFF00_FF00),
    rw("PCROP1BSR", 0x34, 0xFFFF_FE00),
    rw("PCROP1BER", 0x38, 0xFFFF_FE00),
    rw("IPCCBR", 0x3C, 0xFFFF_C000),
    rw("C2ACR", 0x5C, 0x0000_0600),
    rw("C2SR", 0x60, 0),
    rw("C2CR", 0x64, 0),
    rw("SFR", 0x80, 0xFFFF_EE00),
    rw("SRRVR", 0x84, 0x0100_0000),
];

// RM0434 §10.2: STM32WB55 SYSCFG (+ VREFBUF at +0x30/+0x34) at 0x4001_0000.
const SYSCFG_REGS: &[RegisterDef] = &[
    rw("MEMRMP", 0x00, 0),
    rw("CFGR1", 0x04, 0x7C00_0001),
    rw("EXTICR1", 0x08, 0),
    rw("EXTICR2", 0x0C, 0),
    rw("EXTICR3", 0x10, 0),
    rw("EXTICR4", 0x14, 0),
    rw("SCSR", 0x18, 0),
    rw("CFGR2", 0x1C, 0),
    rw("SWPR1", 0x20, 0),
    wo("SKR", 0x24),
    rw("SWPR2", 0x28, 0),
    rw("VREFBUF_CSR", 0x30, 0x0000_0002),
    rw("VREFBUF_CCR", 0x34, 0),
    rw("IMR1", 0x100, 0),
    rw("IMR2", 0x104, 0),
    rw("C2IMR1", 0x108, 0),
    rw("C2IMR2", 0x10C, 0),
    rw("SIPCR", 0x110, 0),
];

// RM0434 §15.5: STM32WB55 EXTI at 0x5800_0800 (WL/WB layout: RTSR1@0x00, PR1@0x0C, IMR1@0x80).
const EXTI_REGS: &[RegisterDef] = &[
    rw("RTSR1", 0x00, 0),
    rw("FTSR1", 0x04, 0),
    rw("SWIER1", 0x08, 0),
    rw("PR1", 0x0C, 0),
    rw("RTSR2", 0x20, 0),
    rw("FTSR2", 0x24, 0),
    rw("SWIER2", 0x28, 0),
    rw("PR2", 0x2C, 0),
    rw("IMR1", 0x80, 0x7FC0_0000),
    rw("EMR1", 0x84, 0),
    rw("IMR2", 0x90, 0x0001_FCFD),
    rw("EMR2", 0x94, 0),
    rw("C2IMR1", 0xC0, 0x7FC0_0000),
    rw("C2EMR1", 0xC4, 0),
    rw("C2IMR2", 0xD0, 0x0001_FCFD),
    rw("C2EMR2", 0xD4, 0),
];

// RM0434 §40.15: STM32WB55 DBGMCU at 0xE004_2000 (DEV_ID = 0x495).
const DBGMCU_REGS: &[RegisterDef] = &[
    ro("IDCODE", 0x00, 0x1000_6495),
    rw("CR", 0x04, 0),
    rw("APB1FZR1", 0x3C, 0),
    rw("C2APB1FZR1", 0x40, 0),
    rw("APB1FZR2", 0x44, 0),
    rw("C2APB1FZR2", 0x48, 0),
    rw("APB2FZR", 0x4C, 0),
    rw("C2APB2FZR", 0x50, 0),
];

// RM0434 §35.6: STM32WB55 RTC v2 (L4-style: CR@0x08, ISR@0x0C, ALRMAR@0x1C, BKP0R..19R@0x50..9C).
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
];

const WWDG_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0x0000_007F),
    rw("CFR", 0x04, 0x0000_007F),
    rw("SR", 0x08, 0),
];

const IWDG_REGS: &[RegisterDef] = &[
    wo("KR", 0x00),
    rw("PR", 0x04, 0),
    rw("RLR", 0x08, 0x0000_0FFF),
    ro("SR", 0x0C, 0),
    rw("WINR", 0x10, 0x0000_0FFF),
];

const CRC_REGS: &[RegisterDef] = &[
    rw("DR", 0x00, 0xFFFF_FFFF),
    rw("IDR", 0x04, 0),
    rw("CR", 0x08, 0),
    rw("INIT", 0x10, 0xFFFF_FFFF),
    rw("POL", 0x14, 0x04C1_1DB7),
];

// RM0434 §12.4: STM32WB55 HSEM at 0x5800_1400 (32 semaphores R0..R31 + RLR0..RLR31).
const HSEM_REGS: &[RegisterDef] = &[
    rw("R0", 0x00, 0),
    rw("R1", 0x04, 0),
    rw("R2", 0x08, 0),
    rw("R3", 0x0C, 0),
    rw("R4", 0x10, 0),
    rw("R5", 0x14, 0),
    rw("R6", 0x18, 0),
    rw("R7", 0x1C, 0),
    rw("R8", 0x20, 0),
    rw("R9", 0x24, 0),
    rw("R10", 0x28, 0),
    rw("R11", 0x2C, 0),
    rw("R12", 0x30, 0),
    rw("R13", 0x34, 0),
    rw("R14", 0x38, 0),
    rw("R15", 0x3C, 0),
    rw("R16", 0x40, 0),
    rw("R17", 0x44, 0),
    rw("R18", 0x48, 0),
    rw("R19", 0x4C, 0),
    rw("R20", 0x50, 0),
    rw("R21", 0x54, 0),
    rw("R22", 0x58, 0),
    rw("R23", 0x5C, 0),
    rw("R24", 0x60, 0),
    rw("R25", 0x64, 0),
    rw("R26", 0x68, 0),
    rw("R27", 0x6C, 0),
    rw("R28", 0x70, 0),
    rw("R29", 0x74, 0),
    rw("R30", 0x78, 0),
    rw("R31", 0x7C, 0),
    ro("RLR0", 0x80, 0),
    ro("RLR1", 0x84, 0),
    ro("RLR2", 0x88, 0),
    ro("RLR3", 0x8C, 0),
    ro("RLR4", 0x90, 0),
    ro("RLR5", 0x94, 0),
    ro("RLR6", 0x98, 0),
    ro("RLR7", 0x9C, 0),
    ro("RLR8", 0xA0, 0),
    ro("RLR9", 0xA4, 0),
    ro("RLR10", 0xA8, 0),
    ro("RLR11", 0xAC, 0),
    ro("RLR12", 0xB0, 0),
    ro("RLR13", 0xB4, 0),
    ro("RLR14", 0xB8, 0),
    ro("RLR15", 0xBC, 0),
    ro("RLR16", 0xC0, 0),
    ro("RLR17", 0xC4, 0),
    ro("RLR18", 0xC8, 0),
    ro("RLR19", 0xCC, 0),
    ro("RLR20", 0xD0, 0),
    ro("RLR21", 0xD4, 0),
    ro("RLR22", 0xD8, 0),
    ro("RLR23", 0xDC, 0),
    ro("RLR24", 0xE0, 0),
    ro("RLR25", 0xE4, 0),
    ro("RLR26", 0xE8, 0),
    ro("RLR27", 0xEC, 0),
    ro("RLR28", 0xF0, 0),
    ro("RLR29", 0xF4, 0),
    ro("RLR30", 0xF8, 0),
    ro("RLR31", 0xFC, 0),
    rw("C1IER", 0x100, 0),
    wo("C1ICR", 0x104),
    ro("C1ISR", 0x108, 0),
    ro("C1MISR", 0x10C, 0),
    rw("C2IER", 0x110, 0),
    wo("C2ICR", 0x114),
    ro("C2ISR", 0x118, 0),
    ro("C2MISR", 0x11C, 0),
    wo("CR", 0x140),
    rw("KEYR", 0x144, 0),
];

// RM0434 §13.5: STM32WB55 IPCC at 0x5800_0C00 (IRQs 44/45).
const IPCC_REGS: &[RegisterDef] = &[
    rw("C1CR", 0x00, 0),
    rw("C1MR", 0x04, 0xFFFF_FFFF),
    wo("C1SCR", 0x08),
    ro("C1TOC2SR", 0x0C, 0),
    rw("C2CR", 0x10, 0),
    rw("C2MR", 0x14, 0xFFFF_FFFF),
    wo("C2SCR", 0x18),
    ro("C2TOC1SR", 0x1C, 0),
];

// RM0434 §11.5: DMA1/DMA2 (7 channels each).
const DMA_REGS: &[RegisterDef] = &[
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

// RM0434 §11.6: DMAMUX1 (14 channels: 0..6 -> DMA1 ch1..7, 7..13 -> DMA2 ch1..7).
const DMAMUX1_REGS: &[RegisterDef] = &[
    rw("C0CR", 0x00, 0),
    rw("C1CR", 0x04, 0),
    rw("C2CR", 0x08, 0),
    rw("C3CR", 0x0C, 0),
    rw("C4CR", 0x10, 0),
    rw("C5CR", 0x14, 0),
    rw("C6CR", 0x18, 0),
    rw("C7CR", 0x1C, 0),
    rw("C8CR", 0x20, 0),
    rw("C9CR", 0x24, 0),
    rw("C10CR", 0x28, 0),
    rw("C11CR", 0x2C, 0),
    rw("C12CR", 0x30, 0),
    rw("C13CR", 0x34, 0),
    ro("CSR", 0x80, 0),
    wo("CFR", 0x84),
    rw("RG0CR", 0x100, 0),
    rw("RG1CR", 0x104, 0),
    rw("RG2CR", 0x108, 0),
    rw("RG3CR", 0x10C, 0),
    ro("RGSR", 0x140, 0),
    wo("RGCFR", 0x144),
];

// RM0434 §31.8 / §32.7: New-gen v3 USART1 and LPUART1 (with PRESC@0x2C).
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
    rw("PRESC", 0x2C, 0),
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
    rw("PRESC", 0x2C, 0),
];

// RM0434 §33.7: SPI1/2 (v2 with 8/16-bit FIFO).
const SPI_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0x0000_0700),
    rw("SR", 0x08, 0x0000_0002),
    rw("DR", 0x0C, 0),
    rw("CRCPR", 0x10, 0x0000_0007),
    ro("RXCRCR", 0x14, 0),
    ro("TXCRCR", 0x18, 0),
];

// RM0434 §30.7: New-gen v2 I2C1/3.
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

// RM0434 §37.6: USB FS device at 0x4000_6800 (1 KB PMA at 0x4000_6C00).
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

// RM0434 §14.5: QUADSPI at 0xA000_1000.
const QUADSPI_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    rw("DCR", 0x04, 0),
    ro("SR", 0x08, 0),
    wo("FCR", 0x0C),
    rw("DLR", 0x10, 0),
    rw("CCR", 0x14, 0),
    rw("AR", 0x18, 0),
    rw("ABR", 0x1C, 0),
    rw("DR", 0x20, 0),
    rw("PSMKR", 0x24, 0),
    rw("PSMAR", 0x28, 0),
    rw("PIR", 0x2C, 0),
    rw("LPTR", 0x30, 0),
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
    rw("OR1", 0x50, 0),
    rw("CCMR3", 0x54, 0),
    rw("CCR5", 0x58, 0),
    rw("CCR6", 0x5C, 0),
    rw("AF1", 0x60, 1),
    rw("AF2", 0x64, 1),
];

const TIM2_REGS: &[RegisterDef] = &[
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
    rw("ARR", 0x2C, 0xFFFF_FFFF),
    rw("CCR1", 0x34, 0),
    rw("CCR2", 0x38, 0),
    rw("CCR3", 0x3C, 0),
    rw("CCR4", 0x40, 0),
    rw("DCR", 0x48, 0),
    rw("DMAR", 0x4C, 0),
    rw("OR", 0x50, 0),
];

const TIM16_REGS: &[RegisterDef] = &[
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
    rw("OR1", 0x50, 0),
    rw("AF1", 0x60, 1),
];

const LPTIM_REGS: &[RegisterDef] = &[
    ro("ISR", 0x00, 0),
    wo("ICR", 0x04),
    rw("IER", 0x08, 0),
    rw("CFGR", 0x0C, 0),
    rw("CR", 0x10, 0),
    rw("CMP", 0x14, 0),
    rw("ARR", 0x18, 0x0000_0001),
    ro("CNT", 0x1C, 0),
    rw("OR", 0x20, 0),
];

const SAI1_REGS: &[RegisterDef] = &[
    rw("GCR", 0x00, 0),
    rw("ACR1", 0x04, 0x0000_0040),
    rw("ACR2", 0x08, 0),
    rw("AFRCR", 0x0C, 0x0000_0007),
    rw("ASLOTR", 0x10, 0),
    rw("AIM", 0x14, 0),
    ro("ASR", 0x18, 0x0000_0008),
    wo("ACLRFR", 0x1C),
    rw("ADR", 0x20, 0),
    rw("BCR1", 0x24, 0x0000_0040),
    rw("BCR2", 0x28, 0),
    rw("BFRCR", 0x2C, 0x0000_0007),
    rw("BSLOTR", 0x30, 0),
    rw("BIM", 0x34, 0),
    ro("BSR", 0x38, 0x0000_0008),
    wo("BCLRFR", 0x3C),
    rw("BDR", 0x40, 0),
    rw("PDMCR", 0x44, 0),
    rw("PDMDLY", 0x48, 0),
];

// RM0434 §17.6: L4-style v3 ADC1 at 0x5004_0000 + ADC1_COMMON CCR@0x308.
const ADC1_ISR_FIELDS: &[FieldDef] = &[
    f("ADRDY", 0, 1, Access::ReadWrite),
    f("EOSMP", 1, 1, Access::ReadWrite),
    f("EOC", 2, 1, Access::ReadWrite),
    f("EOS", 3, 1, Access::ReadWrite),
    f("OVR", 4, 1, Access::ReadWrite),
    f("JEOC", 5, 1, Access::ReadWrite),
    f("JEOS", 6, 1, Access::ReadWrite),
    f("AWD1", 7, 1, Access::ReadWrite),
];
const ADC1_CR_FIELDS: &[FieldDef] = &[
    f("ADEN", 0, 1, Access::ReadWrite),
    f("ADDIS", 1, 1, Access::ReadWrite),
    f("ADSTART", 2, 1, Access::ReadWrite),
    f("JADSTART", 3, 1, Access::ReadWrite),
    f("ADSTP", 4, 1, Access::ReadWrite),
    f("JADSTP", 5, 1, Access::ReadWrite),
    f("ADVREGEN", 28, 1, Access::ReadWrite),
    f("DEEPPWD", 29, 1, Access::ReadWrite),
    f("ADCAL", 31, 1, Access::ReadWrite),
];
const ADC1_CFGR_FIELDS: &[FieldDef] = &[
    f("DMAEN", 0, 1, Access::ReadWrite),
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
        fields: ADC1_ISR_FIELDS,
    },
    rw("IER", 0x04, 0),
    RegisterDef {
        name: "CR",
        offset: 0x08,
        width: 32,
        access: Access::ReadWrite,
        reset: 0x2000_0000,
        fields: ADC1_CR_FIELDS,
    },
    RegisterDef {
        name: "CFGR",
        offset: 0x0C,
        width: 32,
        access: Access::ReadWrite,
        reset: 0x8000_0000,
        fields: ADC1_CFGR_FIELDS,
    },
    rw("CFGR2", 0x10, 0),
    rw("SMPR1", 0x14, 0),
    rw("SMPR2", 0x18, 0),
    rw("TR1", 0x20, 0x0FFF_0000),
    rw("TR2", 0x24, 0x0FFF_0000),
    rw("TR3", 0x28, 0x0FFF_0000),
    rw("SQR1", 0x30, 0),
    rw("SQR2", 0x34, 0),
    rw("SQR3", 0x38, 0),
    rw("SQR4", 0x3C, 0),
    ro("DR", 0x40, 0),
    rw("JSQR", 0x4C, 0),
    rw("OFR1", 0x60, 0),
    rw("OFR2", 0x64, 0),
    rw("OFR3", 0x68, 0),
    rw("OFR4", 0x6C, 0),
    ro("JDR1", 0x80, 0),
    ro("JDR2", 0x84, 0),
    ro("JDR3", 0x88, 0),
    ro("JDR4", 0x8C, 0),
    rw("AWD2CR", 0xA0, 0),
    rw("AWD3CR", 0xA4, 0),
    rw("DIFSEL", 0xB0, 0),
    rw("CALFACT", 0xB4, 0),
    rw("CCR", 0x308, 0),
];

const COMP_REGS: &[RegisterDef] = &[rw("COMP1_CSR", 0x00, 0), rw("COMP2_CSR", 0x04, 0)];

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
    rw("KEYR4", 0x30, 0),
    rw("KEYR5", 0x34, 0),
    rw("KEYR6", 0x38, 0),
    rw("KEYR7", 0x3C, 0),
    rw("SUSP0R", 0x40, 0),
    rw("SUSP1R", 0x44, 0),
    rw("SUSP2R", 0x48, 0),
    rw("SUSP3R", 0x4C, 0),
    rw("SUSP4R", 0x50, 0),
    rw("SUSP5R", 0x54, 0),
    rw("SUSP6R", 0x58, 0),
    rw("SUSP7R", 0x5C, 0),
];

const PERIPHERALS: &[PeripheralDef] = &[
    PeripheralDef {
        name: "GPIOA",
        base: 0x4800_0000,
        window: 0x400,
        registers: GPIOA_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOB",
        base: 0x4800_0400,
        window: 0x400,
        registers: GPIOB_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOC",
        base: 0x4800_0800,
        window: 0x400,
        registers: GPIOC_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOD",
        base: 0x4800_0C00,
        window: 0x400,
        registers: GPIOD_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOE",
        base: 0x4800_1000,
        window: 0x400,
        registers: GPIOE_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOH",
        base: 0x4800_1C00,
        window: 0x400,
        registers: GPIOH_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "RCC",
        base: 0x5800_0000,
        window: 0x400,
        registers: RCC_REGS,
        irqs: &[IrqDef {
            number: 5,
            name: "RCC",
        }],
    },
    PeripheralDef {
        name: "PWR",
        base: 0x5800_0400,
        window: 0x400,
        registers: PWR_REGS,
        irqs: &[
            IrqDef {
                number: 1,
                name: "PVD_PVM",
            },
            IrqDef {
                number: 21,
                name: "C2SEV_PWR_C2H",
            },
            IrqDef {
                number: 43,
                name: "PWR_SOTF_BLEACT_802ACT_RFPHASE",
            },
        ],
    },
    PeripheralDef {
        name: "FLASH",
        base: 0x5800_4000,
        window: 0x400,
        registers: FLASH_REGS,
        irqs: &[IrqDef {
            number: 4,
            name: "FLASH",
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
        base: 0x5800_0800,
        window: 0x400,
        registers: EXTI_REGS,
        irqs: &[
            IrqDef {
                number: 6,
                name: "EXTI0",
            },
            IrqDef {
                number: 7,
                name: "EXTI1",
            },
            IrqDef {
                number: 8,
                name: "EXTI2",
            },
            IrqDef {
                number: 9,
                name: "EXTI3",
            },
            IrqDef {
                number: 10,
                name: "EXTI4",
            },
            IrqDef {
                number: 23,
                name: "EXTI9_5",
            },
            IrqDef {
                number: 40,
                name: "EXTI15_10",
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
                number: 2,
                name: "TAMP_STAMP_LSECSS",
            },
            IrqDef {
                number: 3,
                name: "RTC_WKUP",
            },
            IrqDef {
                number: 41,
                name: "RTC_Alarm",
            },
        ],
    },
    PeripheralDef {
        name: "WWDG",
        base: 0x4000_2C00,
        window: 0x400,
        registers: WWDG_REGS,
        irqs: &[IrqDef {
            number: 0,
            name: "WWDG",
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
        name: "CRC",
        base: 0x4002_3000,
        window: 0x400,
        registers: CRC_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "HSEM",
        base: 0x5800_1400,
        window: 0x400,
        registers: HSEM_REGS,
        irqs: &[IrqDef {
            number: 46,
            name: "HSEM",
        }],
    },
    PeripheralDef {
        name: "IPCC",
        base: 0x5800_0C00,
        window: 0x400,
        registers: IPCC_REGS,
        irqs: &[
            IrqDef {
                number: 44,
                name: "IPCC_C1_RX",
            },
            IrqDef {
                number: 45,
                name: "IPCC_C1_TX",
            },
        ],
    },
    PeripheralDef {
        name: "DMA1",
        base: 0x4002_0000,
        window: 0x400,
        registers: DMA_REGS,
        irqs: &[
            IrqDef {
                number: 11,
                name: "DMA1_Channel1",
            },
            IrqDef {
                number: 12,
                name: "DMA1_Channel2",
            },
            IrqDef {
                number: 13,
                name: "DMA1_Channel3",
            },
            IrqDef {
                number: 14,
                name: "DMA1_Channel4",
            },
            IrqDef {
                number: 15,
                name: "DMA1_Channel5",
            },
            IrqDef {
                number: 16,
                name: "DMA1_Channel6",
            },
            IrqDef {
                number: 17,
                name: "DMA1_Channel7",
            },
        ],
    },
    PeripheralDef {
        name: "DMA2",
        base: 0x4002_0400,
        window: 0x400,
        registers: DMA_REGS,
        irqs: &[
            IrqDef {
                number: 55,
                name: "DMA2_Channel1",
            },
            IrqDef {
                number: 56,
                name: "DMA2_Channel2",
            },
            IrqDef {
                number: 57,
                name: "DMA2_Channel3",
            },
            IrqDef {
                number: 58,
                name: "DMA2_Channel4",
            },
            IrqDef {
                number: 59,
                name: "DMA2_Channel5",
            },
            IrqDef {
                number: 60,
                name: "DMA2_Channel6",
            },
            IrqDef {
                number: 61,
                name: "DMA2_Channel7",
            },
        ],
    },
    PeripheralDef {
        name: "DMAMUX1",
        base: 0x4002_0800,
        window: 0x400,
        registers: DMAMUX1_REGS,
        irqs: &[IrqDef {
            number: 62,
            name: "DMAMUX1_OVR",
        }],
    },
    PeripheralDef {
        name: "USART1",
        base: 0x4001_3800,
        window: 0x400,
        registers: USART_REGS,
        irqs: &[IrqDef {
            number: 36,
            name: "USART1",
        }],
    },
    PeripheralDef {
        name: "LPUART1",
        base: 0x4000_8000,
        window: 0x400,
        registers: LPUART_REGS,
        irqs: &[IrqDef {
            number: 37,
            name: "LPUART1",
        }],
    },
    PeripheralDef {
        name: "SPI1",
        base: 0x4001_3000,
        window: 0x400,
        registers: SPI_REGS,
        irqs: &[IrqDef {
            number: 34,
            name: "SPI1",
        }],
    },
    PeripheralDef {
        name: "SPI2",
        base: 0x4000_3800,
        window: 0x400,
        registers: SPI_REGS,
        irqs: &[IrqDef {
            number: 35,
            name: "SPI2",
        }],
    },
    PeripheralDef {
        name: "I2C1",
        base: 0x4000_5400,
        window: 0x400,
        registers: I2C_REGS,
        irqs: &[
            IrqDef {
                number: 30,
                name: "I2C1_EV",
            },
            IrqDef {
                number: 31,
                name: "I2C1_ER",
            },
        ],
    },
    PeripheralDef {
        name: "I2C3",
        base: 0x4000_5C00,
        window: 0x400,
        registers: I2C_REGS,
        irqs: &[
            IrqDef {
                number: 32,
                name: "I2C3_EV",
            },
            IrqDef {
                number: 33,
                name: "I2C3_ER",
            },
        ],
    },
    PeripheralDef {
        name: "USB",
        base: 0x4000_6800,
        window: 0x400,
        registers: USB_REGS,
        irqs: &[
            IrqDef {
                number: 20,
                name: "USB_LP",
            },
            IrqDef {
                number: 19,
                name: "USB_HP",
            },
        ],
    },
    PeripheralDef {
        name: "CRS",
        base: 0x4000_6000,
        window: 0x400,
        registers: CRS_REGS,
        irqs: &[IrqDef {
            number: 42,
            name: "CRS",
        }],
    },
    PeripheralDef {
        name: "QUADSPI",
        base: 0xA000_1000,
        window: 0x400,
        registers: QUADSPI_REGS,
        irqs: &[IrqDef {
            number: 50,
            name: "QUADSPI",
        }],
    },
    PeripheralDef {
        name: "TIM1",
        base: 0x4001_2C00,
        window: 0x400,
        registers: TIM1_REGS,
        irqs: &[
            IrqDef {
                number: 24,
                name: "TIM1_BRK",
            },
            IrqDef {
                number: 25,
                name: "TIM1_UP_TIM16",
            },
            IrqDef {
                number: 26,
                name: "TIM1_TRG_COM_TIM17",
            },
            IrqDef {
                number: 27,
                name: "TIM1_CC",
            },
        ],
    },
    PeripheralDef {
        name: "TIM2",
        base: 0x4000_0000,
        window: 0x400,
        registers: TIM2_REGS,
        irqs: &[IrqDef {
            number: 28,
            name: "TIM2",
        }],
    },
    PeripheralDef {
        name: "TIM16",
        base: 0x4001_4400,
        window: 0x400,
        registers: TIM16_REGS,
        irqs: &[IrqDef {
            number: 25,
            name: "TIM1_UP_TIM16",
        }],
    },
    PeripheralDef {
        name: "TIM17",
        base: 0x4001_4800,
        window: 0x400,
        registers: TIM16_REGS,
        irqs: &[IrqDef {
            number: 26,
            name: "TIM1_TRG_COM_TIM17",
        }],
    },
    PeripheralDef {
        name: "LPTIM1",
        base: 0x4000_7C00,
        window: 0x400,
        registers: LPTIM_REGS,
        irqs: &[IrqDef {
            number: 47,
            name: "LPTIM1",
        }],
    },
    PeripheralDef {
        name: "LPTIM2",
        base: 0x4000_9400,
        window: 0x400,
        registers: LPTIM_REGS,
        irqs: &[IrqDef {
            number: 48,
            name: "LPTIM2",
        }],
    },
    PeripheralDef {
        name: "SAI1",
        base: 0x4001_5400,
        window: 0x400,
        registers: SAI1_REGS,
        irqs: &[IrqDef {
            number: 38,
            name: "SAI1",
        }],
    },
    PeripheralDef {
        name: "ADC1",
        base: 0x5004_0000,
        window: 0x400,
        registers: ADC1_REGS,
        irqs: &[IrqDef {
            number: 18,
            name: "ADC1",
        }],
    },
    PeripheralDef {
        name: "COMP",
        base: 0x4001_0200,
        window: 0x200,
        registers: COMP_REGS,
        irqs: &[IrqDef {
            number: 22,
            name: "COMP",
        }],
    },
    PeripheralDef {
        name: "TSC",
        base: 0x4002_4000,
        window: 0x400,
        registers: TSC_REGS,
        irqs: &[IrqDef {
            number: 39,
            name: "TSC",
        }],
    },
    PeripheralDef {
        name: "LCD",
        base: 0x4000_2400,
        window: 0x400,
        registers: LCD_REGS,
        irqs: &[IrqDef {
            number: 49,
            name: "LCD",
        }],
    },
    PeripheralDef {
        name: "RNG",
        base: 0x5800_1000,
        window: 0x400,
        registers: RNG_REGS,
        irqs: &[IrqDef {
            number: 53,
            name: "RNG",
        }],
    },
    PeripheralDef {
        name: "AES1",
        base: 0x5006_0000,
        window: 0x400,
        registers: AES_REGS,
        irqs: &[IrqDef {
            number: 51,
            name: "AES1",
        }],
    },
    PeripheralDef {
        name: "AES2",
        base: 0x5800_1800,
        window: 0x400,
        registers: AES_REGS,
        irqs: &[IrqDef {
            number: 52,
            name: "AES2",
        }],
    },
];

/// Static RM0434 / `stm32wb55xx.h` Cortex-M4 device tables for STM32WB55.
pub struct Stm32wb;

impl Device for Stm32wb {
    fn peripheral(name: &str) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.name == name)
    }

    fn by_base(base: u32) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.base == base)
    }
}
