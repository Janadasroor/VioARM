//! Static RM0436 / `stm32mp157cxx_cm4.h` peripheral register tables for
//! STM32MP157 (Cortex-M4 coprocessor): silicon-accurate base addresses,
//! register offsets, reset values, and Cortex-M4 NVIC IRQ vectors (`0..149`)
//! without modifying the SVD-generated crates.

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

const fn gpio_regs(moder_reset: u32, ospeedr_reset: u32, pupdr_reset: u32) -> [RegisterDef; 15] {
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
        rw("SECCFGR", 0x30, 0),
        ro("VERR", 0x3F4, 0x0000_0040),
        ro("IPIDR", 0x3F8, 0x000F_0002),
        ro("SIDR", 0x3FC, 0xA3C5_DD01),
    ]
}

// RM0436 §13.4: GPIOA..GPIOK on AHB4 (0x5000_2000..0x5000_C000) + GPIOZ on AHB5 (0x5400_4000).
const GPIOA_REGS: &[RegisterDef] = &gpio_regs(0xABFF_FFFF, 0x0C00_0000, 0x6400_0000);
const GPIOB_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FEBF, 0x0000_00C0, 0x0000_0100);
const GPIO_DEFAULT_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0x0000_0000, 0x0000_0000);
const GPIOZ_REGS: &[RegisterDef] = &gpio_regs(0xFFFF_FFFF, 0x0000_0000, 0x0000_0000);

// RM0436 §10.7: STM32MP157 RCC at 0x5000_0000 (SET/CLR oscillator & peripheral clock gates).
const RCC_REGS: &[RegisterDef] = &[
    rw("TZCR", 0x00, 0x0000_0003),
    rw("OCENSETR", 0x0C, 0x0000_0001), // HSION=1 at reset
    rw("OCENCLRR", 0x10, 0x0000_0001),
    rw("HSICFGR", 0x18, 0x0000_0000),
    rw("CSICFGR", 0x1C, 0x0000_0000),
    rw("MPCKSELR", 0x20, 0x8000_0000),
    rw("ASSCKSELR", 0x24, 0x8000_0000),
    rw("RCK12SELR", 0x28, 0x8000_0000),
    rw("MPCKDIVR", 0x2C, 0x8000_0001),
    rw("AXIDIVR", 0x30, 0x8000_0000),
    rw("APB4DIVR", 0x3C, 0x8000_0000),
    rw("APB5DIVR", 0x40, 0x8000_0000),
    rw("RTCDIVR", 0x44, 0x0000_0000),
    rw("MSSCKSELR", 0x48, 0x8000_0000), // MCUSSRC=0 (HSI 64 MHz), MCUSSRCRDY=1
    rw("PLL1CR", 0x80, 0x0000_0000),
    rw("PLL1CFGR1", 0x84, 0x0001_0031),
    rw("PLL1CFGR2", 0x88, 0x0001_0100),
    rw("PLL1FRACR", 0x8C, 0x0000_0000),
    rw("PLL1CSGR", 0x90, 0x0000_0000),
    rw("PLL2CR", 0x94, 0x0000_0000),
    rw("PLL2CFGR1", 0x98, 0x0001_0063),
    rw("PLL2CFGR2", 0x9C, 0x0001_0101),
    rw("PLL2FRACR", 0xA0, 0x0000_0000),
    rw("PLL2CSGR", 0xA4, 0x0000_0000),
    rw("BDCR", 0x140, 0x0000_0020),
    rw("RDLSICR", 0x144, 0x0000_0000),
    rw("APB4RSTSETR", 0x180, 0),
    rw("APB4RSTCLRR", 0x184, 0),
    rw("APB5RSTSETR", 0x188, 0),
    rw("APB5RSTCLRR", 0x18C, 0),
    rw("AHB5RSTSETR", 0x190, 0),
    rw("AHB5RSTCLRR", 0x194, 0),
    rw("AHB6RSTSETR", 0x198, 0),
    rw("AHB6RSTCLRR", 0x19C, 0),
    rw("MP_APB4ENSETR", 0x200, 0),
    rw("MP_APB4ENCLRR", 0x204, 0),
    rw("MP_APB5ENSETR", 0x208, 0),
    rw("MP_APB5ENCLRR", 0x20C, 0),
    rw("MP_AHB5ENSETR", 0x210, 0),
    rw("MP_AHB5ENCLRR", 0x214, 0),
    rw("MP_AHB6ENSETR", 0x218, 0),
    rw("MP_AHB6ENCLRR", 0x21C, 0),
    ro("OCRDYR", 0x808, 0x0000_0005), // HSIRDY=1, HSIDIVRDY=1
    rw("MCUDIVR", 0x830, 0x8000_0000),
    rw("APB1DIVR", 0x834, 0x8000_0000),
    rw("APB2DIVR", 0x838, 0x8000_0000),
    rw("APB3DIVR", 0x83C, 0x8000_0000),
    rw("PLL3CR", 0x880, 0x0000_0000),
    rw("PLL3CFGR1", 0x884, 0x0001_0031),
    rw("PLL3CFGR2", 0x888, 0x0001_0101),
    rw("PLL3FRACR", 0x88C, 0x0000_0000),
    rw("PLL3CSGR", 0x890, 0x0000_0000),
    rw("PLL4CR", 0x894, 0x0000_0000),
    rw("PLL4CFGR1", 0x898, 0x0001_0031),
    rw("PLL4CFGR2", 0x89C, 0x0000_0000),
    rw("PLL4FRACR", 0x8A0, 0x0000_0000),
    rw("PLL4CSGR", 0x8A4, 0x0000_0000),
    rw("MC_APB1ENSETR", 0xA80, 0),
    rw("MC_APB1ENCLRR", 0xA84, 0),
    rw("MC_APB2ENSETR", 0xA88, 0),
    rw("MC_APB2ENCLRR", 0xA8C, 0),
    rw("MC_APB3ENSETR", 0xA90, 0),
    rw("MC_APB3ENCLRR", 0xA94, 0),
    rw("MC_AHB2ENSETR", 0xA98, 0),
    rw("MC_AHB2ENCLRR", 0xA9C, 0),
    rw("MC_AHB3ENSETR", 0xAA0, 0),
    rw("MC_AHB3ENCLRR", 0xAA4, 0),
    rw("MC_AHB4ENSETR", 0xAA8, 0),
    rw("MC_AHB4ENCLRR", 0xAAC, 0),
    rw("MC_AXIMENSETR", 0xAB0, 0),
    rw("MC_AXIMENCLRR", 0xAB4, 0),
    rw("MC_MLAHBENSETR", 0xAB8, 0),
    rw("MC_MLAHBENCLRR", 0xABC, 0),
    rw("MC_APB4ENSETR", 0xAC0, 0),
    rw("MC_APB4ENCLRR", 0xAC4, 0),
    rw("MC_APB5ENSETR", 0xAC8, 0),
    rw("MC_APB5ENCLRR", 0xACC, 0),
    rw("MC_AHB5ENSETR", 0xAD0, 0),
    rw("MC_AHB5ENCLRR", 0xAD4, 0),
    rw("MC_AHB6ENSETR", 0xAD8, 0),
    rw("MC_AHB6ENCLRR", 0xADC, 0),
    rw("MC_RSTSCLRR", 0xC00, 0x0000_0015),
    rw("MC_CIER", 0xC14, 0),
    rw("MC_CIFR", 0xC18, 0),
];

const RCC_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "RCC",
        number: 5,
    },
    IrqDef {
        name: "RCC_WAKEUP",
        number: 145,
    },
];

// RM0436 §10.8: STM32MP157 PWR at 0x5000_1000.
const PWR_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0x0000_0000),
    ro("CSR1", 0x04, 0x0000_0000),
    rw("CR2", 0x08, 0x0000_0000),
    rw("CR3", 0x0C, 0x0000_0002), // LDOEN=1
    rw("MPUCR", 0x10, 0x0000_0000),
    rw("MCUCR", 0x14, 0x0000_0000),
    rw("WKUPCR", 0x20, 0x0000_0000),
    ro("WKUPFR", 0x24, 0x0000_0000),
    rw("MPUWKUPENR", 0x28, 0x0000_0000),
    rw("MCUWKUPENR", 0x2C, 0x0000_0000),
    ro("VERR", 0x3F4, 0x0000_0020),
    ro("IPIDR", 0x3F8, 0x000B_0001),
    ro("SIDR", 0x3FC, 0xA3C5_DD01),
];

const PWR_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "PVD_AVD",
        number: 1,
    },
    IrqDef {
        name: "WAKEUP_PIN",
        number: 149,
    },
];

// RM0436 §11.3: STM32MP157 SYSCFG at 0x5002_0000 (SET/CLR pairs; EXTICR lives in EXTI).
const SYSCFG_REGS: &[RegisterDef] = &[
    ro("BOOTR", 0x00, 0x0000_0000),
    rw("PMCSETR", 0x04, 0x0000_0000),
    rw("IOCTRLSETR", 0x18, 0x0000_0000),
    rw("ICNR", 0x1C, 0x0000_0000),
    rw("CMPCR", 0x20, 0x0087_0000),
    rw("CMPENSETR", 0x24, 0x0000_0000),
    rw("CMPENCLRR", 0x28, 0x0000_0000),
    rw("CBR", 0x2C, 0x0000_0000),
    rw("PMCCLRR", 0x44, 0x0000_0000),
    rw("IOCTRLCLRR", 0x58, 0x0000_0000),
    ro("VERR", 0x3F4, 0x0000_0020),
    ro("IPIDR", 0x3F8, 0x0003_0001),
    ro("SIDR", 0x3FC, 0xA3C5_DD01),
];

// RM0436 §22.5: STM32MP157 EXTI (AIEC) at 0x5000_D000.
// 3-bank split RPR/FPR, EXTICR1..4@0x60..0x6C, C1IMR@0x80, C2IMR@0xC0 (Cortex-M4).
const EXTI_REGS: &[RegisterDef] = &[
    rw("RTSR1", 0x00, 0),
    rw("FTSR1", 0x04, 0),
    rw("SWIER1", 0x08, 0),
    rw("RPR1", 0x0C, 0),
    rw("FPR1", 0x10, 0),
    rw("TZENR1", 0x14, 0),
    rw("RTSR2", 0x20, 0),
    rw("FTSR2", 0x24, 0),
    rw("SWIER2", 0x28, 0),
    rw("RPR2", 0x2C, 0),
    rw("FPR2", 0x30, 0),
    rw("TZENR2", 0x34, 0),
    rw("RTSR3", 0x40, 0),
    rw("FTSR3", 0x44, 0),
    rw("SWIER3", 0x48, 0),
    rw("RPR3", 0x4C, 0),
    rw("FPR3", 0x50, 0),
    rw("TZENR3", 0x54, 0),
    rw("EXTICR1", 0x60, 0),
    rw("EXTICR2", 0x64, 0),
    rw("EXTICR3", 0x68, 0),
    rw("EXTICR4", 0x6C, 0),
    rw("C1IMR1", 0x80, 0xFFFE_0000),
    rw("C1EMR1", 0x84, 0),
    rw("C1IMR2", 0x90, 0xFFFF_FFFF),
    rw("C1EMR2", 0x94, 0),
    rw("C1IMR3", 0xA0, 0x0000_07FF),
    rw("C1EMR3", 0xA4, 0),
    rw("C2IMR1", 0xC0, 0x0000_0000),
    rw("C2EMR1", 0xC4, 0),
    rw("C2IMR2", 0xD0, 0x0000_0000),
    rw("C2EMR2", 0xD4, 0),
    rw("C2IMR3", 0xE0, 0x0000_0000),
    rw("C2EMR3", 0xE4, 0),
];

// stm32mp157cxx_cm4.h: per-line EXTI0..15 CM4 NVIC IRQs (NOT grouped EXTI9_5/EXTI15_10).
const EXTI_IRQS: &[IrqDef] = &[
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
        name: "EXTI5",
        number: 23,
    },
    IrqDef {
        name: "EXTI6",
        number: 64,
    },
    IrqDef {
        name: "EXTI7",
        number: 65,
    },
    IrqDef {
        name: "EXTI8",
        number: 66,
    },
    IrqDef {
        name: "EXTI9",
        number: 67,
    },
    IrqDef {
        name: "EXTI10",
        number: 40,
    },
    IrqDef {
        name: "EXTI11",
        number: 42,
    },
    IrqDef {
        name: "EXTI12",
        number: 76,
    },
    IrqDef {
        name: "EXTI13",
        number: 77,
    },
    IrqDef {
        name: "EXTI14",
        number: 121,
    },
    IrqDef {
        name: "EXTI15",
        number: 127,
    },
];

// RM0436 §60.5: STM32MP157 DBGMCU at 0x5008_1000 (DEV_ID = 0x500).
const DBGMCU_REGS: &[RegisterDef] = &[
    ro("IDCODE", 0x00, 0x2000_0500),
    rw("CR", 0x04, 0),
    rw("APB4FZ1", 0x2C, 0),
    rw("APB4FZ2", 0x30, 0),
    rw("APB1FZ1", 0x34, 0),
    rw("APB1FZ2", 0x38, 0),
    rw("APB2FZ1", 0x3C, 0),
    rw("APB2FZ2", 0x40, 0),
    rw("APB3FZ1", 0x44, 0),
    rw("APB3FZ2", 0x48, 0),
    rw("APB5FZ1", 0x4C, 0),
    rw("APB5FZ2", 0x50, 0),
];

// RM0436 §47.6: STM32MP157 RTC (v3) at 0x5C00_4000.
const RTC_REGS: &[RegisterDef] = &[
    rw("TR", 0x00, 0),
    rw("DR", 0x04, 0x0000_2101),
    ro("SSR", 0x08, 0),
    rw("ICSR", 0x0C, 0x0000_0007),
    rw("PRER", 0x10, 0x007F_00FF),
    rw("WUTR", 0x14, 0x0000_FFFF),
    rw("CR", 0x18, 0),
    rw("SMCR", 0x20, 0x0000_E00F),
    wo("WPR", 0x24),
    rw("CALR", 0x28, 0),
    wo("SHIFTR", 0x2C),
    ro("TSTR", 0x30, 0),
    ro("TSDR", 0x34, 0),
    ro("TSSSR", 0x38, 0),
    rw("ALRMAR", 0x40, 0),
    rw("ALRMASSR", 0x44, 0),
    rw("ALRMBR", 0x48, 0),
    rw("ALRMBSSR", 0x4C, 0),
    ro("SR", 0x50, 0),
    ro("MISR", 0x54, 0),
    ro("SMISR", 0x58, 0),
    wo("SCR", 0x5C),
    rw("CFGR", 0x60, 0),
];

const RTC_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "RTC_WKUP_ALARM",
        number: 3,
    },
    IrqDef {
        name: "RTC_TIMESTAMP",
        number: 41,
    },
];

// RM0436 §48.5: STM32MP157 TAMP at 0x5C00_A000 (32 backup registers BKP0R..BKP31R).
const TAMP_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0xFFFF_0000),
    rw("CR2", 0x04, 0),
    rw("FLTCR", 0x0C, 0),
    rw("ATCR1", 0x10, 0x0007_0000),
    wo("ATSEEDR", 0x14),
    ro("ATOR", 0x18, 0),
    rw("SMCR", 0x20, 0x8000_0000),
    rw("IER", 0x2C, 0),
    ro("SR", 0x30, 0),
    ro("MISR", 0x34, 0),
    ro("SMISR", 0x38, 0),
    wo("SCR", 0x3C),
    ro("COUNTR", 0x40, 0),
    rw("CFGR", 0x50, 0),
    rw("BKP0R", 0x100, 0),
    rw("BKP1R", 0x104, 0),
    rw("BKP2R", 0x108, 0),
    rw("BKP3R", 0x10C, 0),
    rw("BKP4R", 0x110, 0),
    rw("BKP5R", 0x114, 0),
    rw("BKP6R", 0x118, 0),
    rw("BKP7R", 0x11C, 0),
    rw("BKP8R", 0x120, 0),
    rw("BKP9R", 0x124, 0),
    rw("BKP10R", 0x128, 0),
    rw("BKP11R", 0x12C, 0),
    rw("BKP12R", 0x130, 0),
    rw("BKP13R", 0x134, 0),
    rw("BKP14R", 0x138, 0),
    rw("BKP15R", 0x13C, 0),
    rw("BKP16R", 0x140, 0),
    rw("BKP17R", 0x144, 0),
    rw("BKP18R", 0x148, 0),
    rw("BKP19R", 0x14C, 0),
    rw("BKP20R", 0x150, 0),
    rw("BKP21R", 0x154, 0),
    rw("BKP22R", 0x158, 0),
    rw("BKP23R", 0x15C, 0),
    rw("BKP24R", 0x160, 0),
    rw("BKP25R", 0x164, 0),
    rw("BKP26R", 0x168, 0),
    rw("BKP27R", 0x16C, 0),
    rw("BKP28R", 0x170, 0),
    rw("BKP29R", 0x174, 0),
    rw("BKP30R", 0x178, 0),
    rw("BKP31R", 0x17C, 0),
];

const TAMP_IRQS: &[IrqDef] = &[IrqDef {
    name: "TAMP",
    number: 2,
}];

// RM0436 §16.4: HSEM at 0x4C00_0000 (32 semaphores R0..R31, RLR0..RLR31, C1/C2 IRQs).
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
    rw("C1ICR", 0x104, 0),
    ro("C1ISR", 0x108, 0),
    ro("C1MISR", 0x10C, 0),
    rw("C2IER", 0x110, 0),
    rw("C2ICR", 0x114, 0),
    ro("C2ISR", 0x118, 0),
    ro("C2MISR", 0x11C, 0),
    wo("CR", 0x140),
    rw("KEYR", 0x144, 0),
];

const HSEM_IRQS: &[IrqDef] = &[IrqDef {
    name: "HSEM_IT2",
    number: 125,
}];

// RM0436 §17.4: IPCC at 0x4C00_1000 (C1=A7, C2=M4; 6 bidirectional channels).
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

const IPCC_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "IPCC_RX0",
        number: 100,
    },
    IrqDef {
        name: "IPCC_TX0",
        number: 101,
    },
    IrqDef {
        name: "IPCC_RX1",
        number: 103,
    },
    IrqDef {
        name: "IPCC_TX1",
        number: 104,
    },
];

// RM0436 §46.4: WWDG1 at 0x4000_A000 (NOT 0x4000_3000, which is TIM5!).
const WWDG_CFR_FIELDS: &[FieldDef] = &[f("WDGTB", 11, 3, Access::ReadWrite)];

const WWDG_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0x0000_007F),
    RegisterDef {
        name: "CFR",
        offset: 0x04,
        width: 32,
        access: Access::ReadWrite,
        reset: 0x0000_007F,
        fields: WWDG_CFR_FIELDS,
    },
    rw("SR", 0x08, 0),
];

const WWDG_IRQS: &[IrqDef] = &[IrqDef {
    name: "WWDG1",
    number: 0,
}];

// RM0436 §45.4: IWDG1@0x5C00_3000 (APB5) and IWDG2@0x5A00_2000 (APB4).
const IWDG_REGS: &[RegisterDef] = &[
    wo("KR", 0x00),
    rw("PR", 0x04, 0),
    rw("RLR", 0x08, 0x0000_0FFF),
    ro("SR", 0x0C, 0),
    rw("WINR", 0x10, 0x0000_0FFF),
    rw("EWCR", 0x14, 0),
];

const PERIPHERALS: &[PeripheralDef] = &[
    PeripheralDef {
        name: "RCC",
        base: 0x5000_0000,
        window: 0x1000,
        registers: RCC_REGS,
        irqs: RCC_IRQS,
    },
    PeripheralDef {
        name: "PWR",
        base: 0x5000_1000,
        window: 0x0400,
        registers: PWR_REGS,
        irqs: PWR_IRQS,
    },
    PeripheralDef {
        name: "GPIOA",
        base: 0x5000_2000,
        window: 0x0400,
        registers: GPIOA_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOB",
        base: 0x5000_3000,
        window: 0x0400,
        registers: GPIOB_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOC",
        base: 0x5000_4000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOD",
        base: 0x5000_5000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOE",
        base: 0x5000_6000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOF",
        base: 0x5000_7000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOG",
        base: 0x5000_8000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOH",
        base: 0x5000_9000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOI",
        base: 0x5000_A000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOJ",
        base: 0x5000_B000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOK",
        base: 0x5000_C000,
        window: 0x0400,
        registers: GPIO_DEFAULT_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "GPIOZ",
        base: 0x5400_4000,
        window: 0x0400,
        registers: GPIOZ_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "EXTI",
        base: 0x5000_D000,
        window: 0x0400,
        registers: EXTI_REGS,
        irqs: EXTI_IRQS,
    },
    PeripheralDef {
        name: "SYSCFG",
        base: 0x5002_0000,
        window: 0x0400,
        registers: SYSCFG_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "DBGMCU",
        base: 0x5008_1000,
        window: 0x0400,
        registers: DBGMCU_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "RTC",
        base: 0x5C00_4000,
        window: 0x0400,
        registers: RTC_REGS,
        irqs: RTC_IRQS,
    },
    PeripheralDef {
        name: "TAMP",
        base: 0x5C00_A000,
        window: 0x0400,
        registers: TAMP_REGS,
        irqs: TAMP_IRQS,
    },
    PeripheralDef {
        name: "HSEM",
        base: 0x4C00_0000,
        window: 0x0400,
        registers: HSEM_REGS,
        irqs: HSEM_IRQS,
    },
    PeripheralDef {
        name: "IPCC",
        base: 0x4C00_1000,
        window: 0x0400,
        registers: IPCC_REGS,
        irqs: IPCC_IRQS,
    },
    PeripheralDef {
        name: "WWDG1",
        base: 0x4000_A000,
        window: 0x0400,
        registers: WWDG_REGS,
        irqs: WWDG_IRQS,
    },
    PeripheralDef {
        name: "IWDG1",
        base: 0x5C00_3000,
        window: 0x0400,
        registers: IWDG_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "IWDG2",
        base: 0x5A00_2000,
        window: 0x0400,
        registers: IWDG_REGS,
        irqs: &[],
    },
];

/// Static STM32MP157 Cortex-M4 device table (RM0436 / `stm32mp157cxx_cm4.h`).
#[derive(Copy, Clone, Debug)]
pub struct Stm32mp157;

impl Device for Stm32mp157 {
    fn peripheral(name: &str) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.name == name)
    }

    fn by_base(base: u32) -> Option<&'static PeripheralDef> {
        PERIPHERALS.iter().find(|p| p.base == base)
    }
}
