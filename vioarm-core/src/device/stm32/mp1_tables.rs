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

// ============================================================================
// P0b/P1 Peripherals (RM0436 / stm32mp157cxx_cm4.h)
// ============================================================================

// DMA1@0x4800_0000 & DMA2@0x4800_1000 (8 streams each, F4/H7 stream layout).
const DMA_REGS: &[RegisterDef] = &[
    ro("LISR", 0x00, 0),
    ro("HISR", 0x04, 0),
    wo("LIFCR", 0x08),
    wo("HIFCR", 0x0C),
    rw("S0CR", 0x10, 0),
    rw("S0NDTR", 0x14, 0),
    rw("S0PAR", 0x18, 0),
    rw("S0M0AR", 0x1C, 0),
    rw("S0M1AR", 0x20, 0),
    rw("S0FCR", 0x24, 0x21),
    rw("S1CR", 0x28, 0),
    rw("S1NDTR", 0x2C, 0),
    rw("S1PAR", 0x30, 0),
    rw("S1M0AR", 0x34, 0),
    rw("S1M1AR", 0x38, 0),
    rw("S1FCR", 0x3C, 0x21),
    rw("S2CR", 0x40, 0),
    rw("S2NDTR", 0x44, 0),
    rw("S2PAR", 0x48, 0),
    rw("S2M0AR", 0x4C, 0),
    rw("S2M1AR", 0x50, 0),
    rw("S2FCR", 0x54, 0x21),
    rw("S3CR", 0x58, 0),
    rw("S3NDTR", 0x5C, 0),
    rw("S3PAR", 0x60, 0),
    rw("S3M0AR", 0x64, 0),
    rw("S3M1AR", 0x68, 0),
    rw("S3FCR", 0x6C, 0x21),
    rw("S4CR", 0x70, 0),
    rw("S4NDTR", 0x74, 0),
    rw("S4PAR", 0x78, 0),
    rw("S4M0AR", 0x7C, 0),
    rw("S4M1AR", 0x80, 0),
    rw("S4FCR", 0x84, 0x21),
    rw("S5CR", 0x88, 0),
    rw("S5NDTR", 0x8C, 0),
    rw("S5PAR", 0x90, 0),
    rw("S5M0AR", 0x94, 0),
    rw("S5M1AR", 0x98, 0),
    rw("S5FCR", 0x9C, 0x21),
    rw("S6CR", 0xA0, 0),
    rw("S6NDTR", 0xA4, 0),
    rw("S6PAR", 0xA8, 0),
    rw("S6M0AR", 0xAC, 0),
    rw("S6M1AR", 0xB0, 0),
    rw("S6FCR", 0xB4, 0x21),
    rw("S7CR", 0xB8, 0),
    rw("S7NDTR", 0xBC, 0),
    rw("S7PAR", 0xC0, 0),
    rw("S7M0AR", 0xC4, 0),
    rw("S7M1AR", 0xC8, 0),
    rw("S7FCR", 0xCC, 0x21),
];

const DMA1_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "DMA1_STR0",
        number: 11,
    },
    IrqDef {
        name: "DMA1_STR1",
        number: 12,
    },
    IrqDef {
        name: "DMA1_STR2",
        number: 13,
    },
    IrqDef {
        name: "DMA1_STR3",
        number: 14,
    },
    IrqDef {
        name: "DMA1_STR4",
        number: 15,
    },
    IrqDef {
        name: "DMA1_STR5",
        number: 16,
    },
    IrqDef {
        name: "DMA1_STR6",
        number: 17,
    },
    IrqDef {
        name: "DMA1_STR7",
        number: 47,
    },
];

const DMA2_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "DMA2_STR0",
        number: 56,
    },
    IrqDef {
        name: "DMA2_STR1",
        number: 57,
    },
    IrqDef {
        name: "DMA2_STR2",
        number: 58,
    },
    IrqDef {
        name: "DMA2_STR3",
        number: 59,
    },
    IrqDef {
        name: "DMA2_STR4",
        number: 60,
    },
    IrqDef {
        name: "DMA2_STR5",
        number: 68,
    },
    IrqDef {
        name: "DMA2_STR6",
        number: 69,
    },
    IrqDef {
        name: "DMA2_STR7",
        number: 70,
    },
];

// DMAMUX1@0x4800_2000 (16 channels: 0..7 -> DMA1, 8..15 -> DMA2; 8 generators; IRQ 102).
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
    rw("C14CR", 0x38, 0),
    rw("C15CR", 0x3C, 0),
    ro("CSR", 0x80, 0),
    wo("CFR", 0x84),
    rw("RG0CR", 0x100, 0),
    rw("RG1CR", 0x104, 0),
    rw("RG2CR", 0x108, 0),
    rw("RG3CR", 0x10C, 0),
    rw("RG4CR", 0x110, 0),
    rw("RG5CR", 0x114, 0),
    rw("RG6CR", 0x118, 0),
    rw("RG7CR", 0x11C, 0),
    ro("RGSR", 0x140, 0),
    wo("RGCFR", 0x144),
];

const DMAMUX1_IRQS: &[IrqDef] = &[IrqDef {
    name: "DMAMUX1_OVR",
    number: 102,
}];

// MDMA@0x5800_0000 (IRQ 122).
const MDMA_REGS: &[RegisterDef] = &[
    ro("GISR0", 0x00, 0),
    ro("C0ISR", 0x40, 0),
    wo("C0IFCR", 0x44),
    ro("C0ESR", 0x48, 0),
    rw("C0CR", 0x4C, 0),
    rw("C0TCR", 0x50, 0),
    rw("C0BNDTR", 0x54, 0),
    rw("C0SAR", 0x58, 0),
    rw("C0DAR", 0x5C, 0),
    rw("C0BRUR", 0x60, 0),
    rw("C0LAR", 0x64, 0),
    rw("C0TBR", 0x68, 0),
    rw("C0MAR", 0x70, 0),
    rw("C0MDR", 0x74, 0),
];
const MDMA_IRQS: &[IrqDef] = &[IrqDef {
    name: "MDMA",
    number: 122,
}];

// New-gen USART/UART (USART1-3, UART4-5, USART6, UART7-8).
const USART_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("CR3", 0x08, 0),
    rw("BRR", 0x0C, 0),
    rw("GTPR", 0x10, 0),
    rw("RTOR", 0x14, 0),
    wo("RQR", 0x18),
    ro("ISR", 0x1C, 0x0200_00C0),
    wo("ICR", 0x20),
    ro("RDR", 0x24, 0),
    rw("TDR", 0x28, 0),
    rw("PRESC", 0x2C, 0),
];
const USART1_IRQS: &[IrqDef] = &[IrqDef {
    name: "USART1",
    number: 37,
}];
const USART2_IRQS: &[IrqDef] = &[IrqDef {
    name: "USART2",
    number: 38,
}];
const USART3_IRQS: &[IrqDef] = &[IrqDef {
    name: "USART3",
    number: 39,
}];
const UART4_IRQS: &[IrqDef] = &[IrqDef {
    name: "UART4",
    number: 52,
}];
const UART5_IRQS: &[IrqDef] = &[IrqDef {
    name: "UART5",
    number: 53,
}];
const USART6_IRQS: &[IrqDef] = &[IrqDef {
    name: "USART6",
    number: 71,
}];
const UART7_IRQS: &[IrqDef] = &[IrqDef {
    name: "UART7",
    number: 82,
}];
const UART8_IRQS: &[IrqDef] = &[IrqDef {
    name: "UART8",
    number: 83,
}];

// SPI v3 (H7-style: CR1/CR2/CFG1/CFG2/IER/SR/IFCR/TXDR/RXDR) for SPI1..6.
const SPI_V3_REGS: &[RegisterDef] = &[
    rw("CR1", 0x00, 0),
    rw("CR2", 0x04, 0),
    rw("CFG1", 0x08, 0x0007_0007),
    rw("CFG2", 0x0C, 0),
    rw("IER", 0x10, 0),
    ro("SR", 0x14, 0x0000_1002),
    wo("IFCR", 0x18),
    wo("TXDR", 0x20),
    ro("RXDR", 0x30, 0),
    rw("CRCPOLY", 0x40, 0x0000_0107),
    ro("TXCRC", 0x44, 0),
    ro("RXCRC", 0x48, 0),
    rw("UDRDR", 0x4C, 0),
    rw("I2SCFGR", 0x50, 0),
];
const SPI1_IRQS: &[IrqDef] = &[IrqDef {
    name: "SPI1",
    number: 35,
}];
const SPI2_IRQS: &[IrqDef] = &[IrqDef {
    name: "SPI2",
    number: 36,
}];
const SPI3_IRQS: &[IrqDef] = &[IrqDef {
    name: "SPI3",
    number: 51,
}];
const SPI4_IRQS: &[IrqDef] = &[IrqDef {
    name: "SPI4",
    number: 84,
}];
const SPI5_IRQS: &[IrqDef] = &[IrqDef {
    name: "SPI5",
    number: 85,
}];
const SPI6_IRQS: &[IrqDef] = &[IrqDef {
    name: "SPI6",
    number: 86,
}];

// New-gen I2C1..I2C6.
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
const I2C1_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "I2C1_EV",
        number: 31,
    },
    IrqDef {
        name: "I2C1_ER",
        number: 32,
    },
];
const I2C2_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "I2C2_EV",
        number: 33,
    },
    IrqDef {
        name: "I2C2_ER",
        number: 34,
    },
];
const I2C3_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "I2C3_EV",
        number: 72,
    },
    IrqDef {
        name: "I2C3_ER",
        number: 73,
    },
];
const I2C4_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "I2C4_EV",
        number: 95,
    },
    IrqDef {
        name: "I2C4_ER",
        number: 96,
    },
];
const I2C5_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "I2C5_EV",
        number: 107,
    },
    IrqDef {
        name: "I2C5_ER",
        number: 108,
    },
];
const I2C6_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "I2C6_EV",
        number: 135,
    },
    IrqDef {
        name: "I2C6_ER",
        number: 136,
    },
];

// FDCAN1@0x4400_E000, FDCAN2@0x4400_F000, FDCAN_CCU@0x4401_0000 (M_CAN H7 layout).
const FDCAN_REGS: &[RegisterDef] = &[
    ro("CREL", 0x00, 0x3214_1218),
    ro("ENDN", 0x04, 0x8765_4321),
    rw("DBTP", 0x0C, 0x0000_0A33),
    rw("TEST", 0x10, 0),
    rw("RWD", 0x14, 0),
    rw("CCCR", 0x18, 0x0000_0001),
    rw("NBTP", 0x1C, 0x0600_0A03),
    rw("TSCC", 0x20, 0),
    rw("TSCV", 0x24, 0),
    rw("TOCC", 0x28, 0xFFFF_0000),
    rw("TOCV", 0x2C, 0x0000_FFFF),
    ro("ECR", 0x40, 0),
    ro("PSR", 0x44, 0x0000_0707),
    rw("TDCR", 0x48, 0),
    rw("IR", 0x50, 0),
    rw("IE", 0x54, 0),
    rw("ILS", 0x58, 0),
    rw("ILE", 0x5C, 0),
    rw("GFC", 0x80, 0),
    rw("SIDFC", 0x84, 0),
    rw("XIDFC", 0x88, 0),
    rw("XIDAM", 0x90, 0x1FFF_FFFF),
    ro("HPMS", 0x94, 0),
    rw("NDAT1", 0x98, 0),
    rw("NDAT2", 0x9C, 0),
    rw("RXF0C", 0xA0, 0),
    ro("RXF0S", 0xA4, 0),
    rw("RXF0A", 0xA8, 0),
    rw("RXBC", 0xAC, 0),
    rw("RXF1C", 0xB0, 0),
    ro("RXF1S", 0xB4, 0),
    rw("RXF1A", 0xB8, 0),
    rw("RXESC", 0xBC, 0),
    rw("TXBC", 0xC0, 0),
    ro("TXFQS", 0xC4, 0),
    rw("TXESC", 0xC8, 0),
    ro("TXBRP", 0xCC, 0),
    rw("TXBAR", 0xD0, 0),
    rw("TXBCR", 0xD4, 0),
    ro("TXBTO", 0xD8, 0),
    ro("TXBCF", 0xDC, 0),
    rw("TXBTIE", 0xE0, 0),
    rw("TXBCIE", 0xE4, 0),
    rw("TXEFC", 0xF0, 0),
    ro("TXEFS", 0xF4, 0),
    rw("TXEFA", 0xF8, 0),
];
const FDCAN1_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "FDCAN1_IT0",
        number: 19,
    },
    IrqDef {
        name: "FDCAN1_IT1",
        number: 21,
    },
];
const FDCAN2_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "FDCAN2_IT0",
        number: 20,
    },
    IrqDef {
        name: "FDCAN2_IT1",
        number: 22,
    },
];

const FDCAN_CCU_REGS: &[RegisterDef] = &[
    ro("CREL", 0x00, 0x1114_1218),
    rw("CCFG", 0x04, 0x0000_0004),
    ro("CSTAT", 0x08, 0x0203_FFFF),
    rw("CWD", 0x0C, 0),
    rw("IR", 0x10, 0),
    rw("IE", 0x14, 0),
];
const FDCAN_CCU_IRQS: &[IrqDef] = &[IrqDef {
    name: "FDCAN_CAL",
    number: 63,
}];

// Timers TIM1..8, 12..17.
const TIM_REGS: &[RegisterDef] = &[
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
    rw("ARR", 0x2C, 0xFFFF),
    rw("RCR", 0x30, 0),
    rw("CCR1", 0x34, 0),
    rw("CCR2", 0x38, 0),
    rw("CCR3", 0x3C, 0),
    rw("CCR4", 0x40, 0),
    rw("BDTR", 0x44, 0),
    rw("DCR", 0x48, 0),
    rw("DMAR", 0x4C, 0),
];
const TIM1_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "TIM1_BRK",
        number: 24,
    },
    IrqDef {
        name: "TIM1_UP",
        number: 25,
    },
    IrqDef {
        name: "TIM1_TRG_COM",
        number: 26,
    },
    IrqDef {
        name: "TIM1_CC",
        number: 27,
    },
];
const TIM2_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM2",
    number: 28,
}];
const TIM3_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM3",
    number: 29,
}];
const TIM4_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM4",
    number: 30,
}];
const TIM5_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM5",
    number: 50,
}];
const TIM6_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM6",
    number: 54,
}];
const TIM7_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM7",
    number: 55,
}];
const TIM8_IRQS: &[IrqDef] = &[
    IrqDef {
        name: "TIM8_BRK",
        number: 43,
    },
    IrqDef {
        name: "TIM8_UP",
        number: 44,
    },
    IrqDef {
        name: "TIM8_TRG_COM",
        number: 45,
    },
    IrqDef {
        name: "TIM8_CC",
        number: 46,
    },
];
const TIM12_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM12",
    number: 119,
}];
const TIM13_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM13",
    number: 130,
}];
const TIM14_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM14",
    number: 131,
}];
const TIM15_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM15",
    number: 116,
}];
const TIM16_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM16",
    number: 117,
}];
const TIM17_IRQS: &[IrqDef] = &[IrqDef {
    name: "TIM17",
    number: 118,
}];

// LPTIM1..LPTIM5.
const LPTIM_REGS: &[RegisterDef] = &[
    ro("ISR", 0x00, 0),
    wo("ICR", 0x04),
    rw("IER", 0x08, 0),
    rw("CFGR", 0x0C, 0),
    rw("CR", 0x10, 0),
    rw("CMP", 0x14, 0),
    rw("ARR", 0x18, 1),
    ro("CNT", 0x1C, 0),
    rw("CFGR2", 0x24, 0),
];
const LPTIM1_IRQS: &[IrqDef] = &[IrqDef {
    name: "LPTIM1",
    number: 93,
}];
const LPTIM2_IRQS: &[IrqDef] = &[IrqDef {
    name: "LPTIM2",
    number: 138,
}];
const LPTIM3_IRQS: &[IrqDef] = &[IrqDef {
    name: "LPTIM3",
    number: 139,
}];
const LPTIM4_IRQS: &[IrqDef] = &[IrqDef {
    name: "LPTIM4",
    number: 140,
}];
const LPTIM5_IRQS: &[IrqDef] = &[IrqDef {
    name: "LPTIM5",
    number: 141,
}];

// ADC1@0x4800_3000 (IRQ 18), ADC2@0x4800_3100 (IRQ 90), ADC12_COMMON@0x4800_3300 (H7-style v3).
const ADC_V3_REGS: &[RegisterDef] = &[
    rw("ISR", 0x00, 0),
    rw("IER", 0x04, 0),
    rw("CR", 0x08, 0x2000_0000),
    rw("CFGR", 0x0C, 0x8000_0000),
    rw("CFGR2", 0x10, 0),
    rw("SMPR1", 0x14, 0),
    rw("SMPR2", 0x18, 0),
    rw("PCSEL", 0x1C, 0),
    rw("LTR1", 0x20, 0),
    rw("HTR1", 0x24, 0x03FF_FFFF),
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
    rw("DIFSEL", 0xC0, 0),
    rw("CALFACT", 0xC4, 0),
    rw("CALFACT2", 0xC8, 0),
];
const ADC1_IRQS: &[IrqDef] = &[IrqDef {
    name: "ADC1",
    number: 18,
}];
const ADC2_IRQS: &[IrqDef] = &[IrqDef {
    name: "ADC2",
    number: 90,
}];
const ADC_COMMON_CCR_FIELDS: &[FieldDef] = &[f("DUAL", 0, 5, Access::ReadWrite)];
const ADC_COMMON_REGS: &[RegisterDef] = &[
    ro("CSR", 0x00, 0),
    RegisterDef {
        name: "CCR",
        offset: 0x08,
        width: 32,
        access: Access::ReadWrite,
        reset: 0,
        fields: ADC_COMMON_CCR_FIELDS,
    },
    ro("CDR", 0x0C, 0),
    ro("CDR2", 0x10, 0),
];

// DAC1@0x4001_7000 (IRQ 132).
const DAC_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    wo("SWTRGR", 0x04),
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
    rw("CCR", 0x38, 0x0000_0000),
    rw("MCR", 0x3C, 0),
    rw("SHSR1", 0x40, 0),
    rw("SHSR2", 0x44, 0),
    rw("SHHR", 0x48, 0x0001_0001),
    rw("SHRR", 0x4C, 0x0001_0001),
];
const DAC_IRQS: &[IrqDef] = &[IrqDef {
    name: "DAC",
    number: 132,
}];

// RNG1@0x5400_3000 (IRQ 133) & RNG2@0x4C00_3000 (IRQ 134).
const RNG_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    rw("SR", 0x04, 0),
    ro("DR", 0x08, 0),
    ro("VERR", 0x3F4, 0x0000_0021),
    ro("IPIDR", 0x3F8, 0x0017_0041),
    ro("SIDR", 0x3FC, 0xA3C5_DD01),
];
const RNG1_IRQS: &[IrqDef] = &[IrqDef {
    name: "RNG1",
    number: 133,
}];
const RNG2_IRQS: &[IrqDef] = &[IrqDef {
    name: "RNG2",
    number: 134,
}];

// CRYP1@0x5400_1000 (IRQ 79) & CRYP2@0x4C00_5000 (IRQ 105).
const CRYP_REGS: &[RegisterDef] = &[
    rw("CR", 0x00, 0),
    ro("SR", 0x04, 0x0000_0003),
    rw("DIN", 0x08, 0),
    ro("DOUT", 0x0C, 0),
    rw("DMACR", 0x10, 0),
    rw("IMSCR", 0x14, 0),
    ro("RISR", 0x18, 0x0000_0001),
    ro("MISR", 0x1C, 0),
    wo("K0LR", 0x20),
    wo("K0RR", 0x24),
    wo("K1LR", 0x28),
    wo("K1RR", 0x2C),
    wo("K2LR", 0x30),
    wo("K2RR", 0x34),
    wo("K3LR", 0x38),
    wo("K3RR", 0x3C),
    rw("IV0LR", 0x40, 0),
    rw("IV0RR", 0x44, 0),
    rw("IV1LR", 0x48, 0),
    rw("IV1RR", 0x4C, 0),
    rw("CSGCMCCM0R", 0x50, 0),
    rw("CSGCMCCM1R", 0x54, 0),
    rw("CSGCMCCM2R", 0x58, 0),
    rw("CSGCMCCM3R", 0x5C, 0),
    rw("CSGCMCCM4R", 0x60, 0),
    rw("CSGCMCCM5R", 0x64, 0),
    rw("CSGCMCCM6R", 0x68, 0),
    rw("CSGCMCCM7R", 0x6C, 0),
    rw("CSGCM0R", 0x70, 0),
    rw("CSGCM1R", 0x74, 0),
    rw("CSGCM2R", 0x78, 0),
    rw("CSGCM3R", 0x7C, 0),
    rw("CSGCM4R", 0x80, 0),
    rw("CSGCM5R", 0x84, 0),
    rw("CSGCM6R", 0x88, 0),
    rw("CSGCM7R", 0x8C, 0),
];
const CRYP1_IRQS: &[IrqDef] = &[IrqDef {
    name: "CRYP1",
    number: 79,
}];
const CRYP2_IRQS: &[IrqDef] = &[IrqDef {
    name: "CRYP2",
    number: 105,
}];

// HASH1@0x5400_2000 (IRQ 80) & HASH2@0x4C00_2000 (IRQ 106).
const HASH_CR_FIELDS: &[FieldDef] = &[
    f("ALGO0", 7, 1, Access::ReadWrite),
    f("ALGO1", 18, 1, Access::ReadWrite),
];
const HASH_REGS: &[RegisterDef] = &[
    RegisterDef {
        name: "CR",
        offset: 0x00,
        width: 32,
        access: Access::ReadWrite,
        reset: 0,
        fields: HASH_CR_FIELDS,
    },
    wo("DIN", 0x04),
    rw("STR", 0x08, 0),
    ro("HRA0", 0x0C, 0),
    ro("HRA1", 0x10, 0),
    ro("HRA2", 0x14, 0),
    ro("HRA3", 0x18, 0),
    ro("HRA4", 0x1C, 0),
    rw("IMR", 0x20, 0),
    rw("SR", 0x24, 0x0000_0001),
    ro("HR0", 0x310, 0),
    ro("HR1", 0x314, 0),
    ro("HR2", 0x318, 0),
    ro("HR3", 0x31C, 0),
    ro("HR4", 0x320, 0),
    ro("HR5", 0x324, 0),
    ro("HR6", 0x328, 0),
    ro("HR7", 0x32C, 0),
];
const HASH1_IRQS: &[IrqDef] = &[IrqDef {
    name: "HASH1",
    number: 80,
}];
const HASH2_IRQS: &[IrqDef] = &[IrqDef {
    name: "HASH2",
    number: 106,
}];

// CRC1@0x5800_9000 & CRC2@0x4C00_4000.
const CRC_REGS: &[RegisterDef] = &[
    rw("DR", 0x00, 0xFFFF_FFFF),
    rw("IDR", 0x04, 0),
    rw("CR", 0x08, 0),
    rw("INIT", 0x10, 0xFFFF_FFFF),
    rw("POL", 0x14, 0x04C1_1DB7),
];

// SAI1..SAI4.
const SAI_REGS: &[RegisterDef] = &[
    rw("GCR", 0x00, 0),
    rw("ACR1", 0x04, 0x40),
    rw("ACR2", 0x08, 0),
    rw("AFRCR", 0x0C, 0x07),
    rw("ASLOTR", 0x10, 0),
    rw("AIM", 0x14, 0),
    ro("ASR", 0x18, 0x08),
    wo("ACLRFR", 0x1C),
    rw("ADR", 0x20, 0),
    rw("BCR1", 0x24, 0x40),
    rw("BCR2", 0x28, 0),
    rw("BFRCR", 0x2C, 0x07),
    rw("BSLOTR", 0x30, 0),
    rw("BIM", 0x34, 0),
    ro("BSR", 0x38, 0x08),
    wo("BCLRFR", 0x3C),
    rw("BDR", 0x40, 0),
];
const SAI1_IRQS: &[IrqDef] = &[IrqDef {
    name: "SAI1",
    number: 87,
}];
const SAI2_IRQS: &[IrqDef] = &[IrqDef {
    name: "SAI2",
    number: 91,
}];
const SAI3_IRQS: &[IrqDef] = &[IrqDef {
    name: "SAI3",
    number: 114,
}];
const SAI4_IRQS: &[IrqDef] = &[IrqDef {
    name: "SAI4",
    number: 146,
}];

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
    PeripheralDef {
        name: "DMA1",
        base: 0x4800_0000,
        window: 0x0400,
        registers: DMA_REGS,
        irqs: DMA1_IRQS,
    },
    PeripheralDef {
        name: "DMA2",
        base: 0x4800_1000,
        window: 0x0400,
        registers: DMA_REGS,
        irqs: DMA2_IRQS,
    },
    PeripheralDef {
        name: "DMAMUX1",
        base: 0x4800_2000,
        window: 0x0400,
        registers: DMAMUX1_REGS,
        irqs: DMAMUX1_IRQS,
    },
    PeripheralDef {
        name: "MDMA",
        base: 0x5800_0000,
        window: 0x1000,
        registers: MDMA_REGS,
        irqs: MDMA_IRQS,
    },
    PeripheralDef {
        name: "USART1",
        base: 0x5C00_0000,
        window: 0x0400,
        registers: USART_REGS,
        irqs: USART1_IRQS,
    },
    PeripheralDef {
        name: "USART2",
        base: 0x4000_E000,
        window: 0x0400,
        registers: USART_REGS,
        irqs: USART2_IRQS,
    },
    PeripheralDef {
        name: "USART3",
        base: 0x4000_F000,
        window: 0x0400,
        registers: USART_REGS,
        irqs: USART3_IRQS,
    },
    PeripheralDef {
        name: "UART4",
        base: 0x4001_0000,
        window: 0x0400,
        registers: USART_REGS,
        irqs: UART4_IRQS,
    },
    PeripheralDef {
        name: "UART5",
        base: 0x4001_1000,
        window: 0x0400,
        registers: USART_REGS,
        irqs: UART5_IRQS,
    },
    PeripheralDef {
        name: "USART6",
        base: 0x4400_3000,
        window: 0x0400,
        registers: USART_REGS,
        irqs: USART6_IRQS,
    },
    PeripheralDef {
        name: "UART7",
        base: 0x4001_8000,
        window: 0x0400,
        registers: USART_REGS,
        irqs: UART7_IRQS,
    },
    PeripheralDef {
        name: "UART8",
        base: 0x4001_9000,
        window: 0x0400,
        registers: USART_REGS,
        irqs: UART8_IRQS,
    },
    PeripheralDef {
        name: "SPI1",
        base: 0x4400_4000,
        window: 0x0400,
        registers: SPI_V3_REGS,
        irqs: SPI1_IRQS,
    },
    PeripheralDef {
        name: "SPI2",
        base: 0x4000_B000,
        window: 0x0400,
        registers: SPI_V3_REGS,
        irqs: SPI2_IRQS,
    },
    PeripheralDef {
        name: "SPI3",
        base: 0x4000_C000,
        window: 0x0400,
        registers: SPI_V3_REGS,
        irqs: SPI3_IRQS,
    },
    PeripheralDef {
        name: "SPI4",
        base: 0x4400_5000,
        window: 0x0400,
        registers: SPI_V3_REGS,
        irqs: SPI4_IRQS,
    },
    PeripheralDef {
        name: "SPI5",
        base: 0x4400_9000,
        window: 0x0400,
        registers: SPI_V3_REGS,
        irqs: SPI5_IRQS,
    },
    PeripheralDef {
        name: "SPI6",
        base: 0x5C00_1000,
        window: 0x0400,
        registers: SPI_V3_REGS,
        irqs: SPI6_IRQS,
    },
    PeripheralDef {
        name: "I2C1",
        base: 0x4001_2000,
        window: 0x0400,
        registers: I2C_REGS,
        irqs: I2C1_IRQS,
    },
    PeripheralDef {
        name: "I2C2",
        base: 0x4001_3000,
        window: 0x0400,
        registers: I2C_REGS,
        irqs: I2C2_IRQS,
    },
    PeripheralDef {
        name: "I2C3",
        base: 0x4001_4000,
        window: 0x0400,
        registers: I2C_REGS,
        irqs: I2C3_IRQS,
    },
    PeripheralDef {
        name: "I2C4",
        base: 0x5C00_2000,
        window: 0x0400,
        registers: I2C_REGS,
        irqs: I2C4_IRQS,
    },
    PeripheralDef {
        name: "I2C5",
        base: 0x4001_5000,
        window: 0x0400,
        registers: I2C_REGS,
        irqs: I2C5_IRQS,
    },
    PeripheralDef {
        name: "I2C6",
        base: 0x5C00_9000,
        window: 0x0400,
        registers: I2C_REGS,
        irqs: I2C6_IRQS,
    },
    PeripheralDef {
        name: "FDCAN1",
        base: 0x4400_E000,
        window: 0x0400,
        registers: FDCAN_REGS,
        irqs: FDCAN1_IRQS,
    },
    PeripheralDef {
        name: "FDCAN2",
        base: 0x4400_F000,
        window: 0x0400,
        registers: FDCAN_REGS,
        irqs: FDCAN2_IRQS,
    },
    PeripheralDef {
        name: "FDCAN_CCU",
        base: 0x4401_0000,
        window: 0x0400,
        registers: FDCAN_CCU_REGS,
        irqs: FDCAN_CCU_IRQS,
    },
    PeripheralDef {
        name: "TIM1",
        base: 0x4400_0000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM1_IRQS,
    },
    PeripheralDef {
        name: "TIM2",
        base: 0x4000_0000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM2_IRQS,
    },
    PeripheralDef {
        name: "TIM3",
        base: 0x4000_1000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM3_IRQS,
    },
    PeripheralDef {
        name: "TIM4",
        base: 0x4000_2000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM4_IRQS,
    },
    PeripheralDef {
        name: "TIM5",
        base: 0x4000_3000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM5_IRQS,
    },
    PeripheralDef {
        name: "TIM6",
        base: 0x4000_4000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM6_IRQS,
    },
    PeripheralDef {
        name: "TIM7",
        base: 0x4000_5000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM7_IRQS,
    },
    PeripheralDef {
        name: "TIM8",
        base: 0x4400_1000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM8_IRQS,
    },
    PeripheralDef {
        name: "TIM12",
        base: 0x4000_6000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM12_IRQS,
    },
    PeripheralDef {
        name: "TIM13",
        base: 0x4000_7000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM13_IRQS,
    },
    PeripheralDef {
        name: "TIM14",
        base: 0x4000_8000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM14_IRQS,
    },
    PeripheralDef {
        name: "TIM15",
        base: 0x4400_6000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM15_IRQS,
    },
    PeripheralDef {
        name: "TIM16",
        base: 0x4400_7000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM16_IRQS,
    },
    PeripheralDef {
        name: "TIM17",
        base: 0x4400_8000,
        window: 0x0400,
        registers: TIM_REGS,
        irqs: TIM17_IRQS,
    },
    PeripheralDef {
        name: "LPTIM1",
        base: 0x4000_9000,
        window: 0x0400,
        registers: LPTIM_REGS,
        irqs: LPTIM1_IRQS,
    },
    PeripheralDef {
        name: "LPTIM2",
        base: 0x5002_1000,
        window: 0x0400,
        registers: LPTIM_REGS,
        irqs: LPTIM2_IRQS,
    },
    PeripheralDef {
        name: "LPTIM3",
        base: 0x5002_2000,
        window: 0x0400,
        registers: LPTIM_REGS,
        irqs: LPTIM3_IRQS,
    },
    PeripheralDef {
        name: "LPTIM4",
        base: 0x5002_3000,
        window: 0x0400,
        registers: LPTIM_REGS,
        irqs: LPTIM4_IRQS,
    },
    PeripheralDef {
        name: "LPTIM5",
        base: 0x5002_4000,
        window: 0x0400,
        registers: LPTIM_REGS,
        irqs: LPTIM5_IRQS,
    },
    PeripheralDef {
        name: "ADC1",
        base: 0x4800_3000,
        window: 0x0100,
        registers: ADC_V3_REGS,
        irqs: ADC1_IRQS,
    },
    PeripheralDef {
        name: "ADC2",
        base: 0x4800_3100,
        window: 0x0100,
        registers: ADC_V3_REGS,
        irqs: ADC2_IRQS,
    },
    PeripheralDef {
        name: "ADC12_Common",
        base: 0x4800_3300,
        window: 0x0100,
        registers: ADC_COMMON_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "DAC1",
        base: 0x4001_7000,
        window: 0x0400,
        registers: DAC_REGS,
        irqs: DAC_IRQS,
    },
    PeripheralDef {
        name: "RNG1",
        base: 0x5400_3000,
        window: 0x0400,
        registers: RNG_REGS,
        irqs: RNG1_IRQS,
    },
    PeripheralDef {
        name: "RNG2",
        base: 0x4C00_3000,
        window: 0x0400,
        registers: RNG_REGS,
        irqs: RNG2_IRQS,
    },
    PeripheralDef {
        name: "CRYP1",
        base: 0x5400_1000,
        window: 0x0400,
        registers: CRYP_REGS,
        irqs: CRYP1_IRQS,
    },
    PeripheralDef {
        name: "CRYP2",
        base: 0x4C00_5000,
        window: 0x0400,
        registers: CRYP_REGS,
        irqs: CRYP2_IRQS,
    },
    PeripheralDef {
        name: "HASH1",
        base: 0x5400_2000,
        window: 0x0400,
        registers: HASH_REGS,
        irqs: HASH1_IRQS,
    },
    PeripheralDef {
        name: "HASH2",
        base: 0x4C00_2000,
        window: 0x0400,
        registers: HASH_REGS,
        irqs: HASH2_IRQS,
    },
    PeripheralDef {
        name: "CRC1",
        base: 0x5800_9000,
        window: 0x0400,
        registers: CRC_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "CRC2",
        base: 0x4C00_4000,
        window: 0x0400,
        registers: CRC_REGS,
        irqs: &[],
    },
    PeripheralDef {
        name: "SAI1",
        base: 0x4400_A000,
        window: 0x0400,
        registers: SAI_REGS,
        irqs: SAI1_IRQS,
    },
    PeripheralDef {
        name: "SAI2",
        base: 0x4400_B000,
        window: 0x0400,
        registers: SAI_REGS,
        irqs: SAI2_IRQS,
    },
    PeripheralDef {
        name: "SAI3",
        base: 0x4400_C000,
        window: 0x0400,
        registers: SAI_REGS,
        irqs: SAI3_IRQS,
    },
    PeripheralDef {
        name: "SAI4",
        base: 0x5002_7000,
        window: 0x0400,
        registers: SAI_REGS,
        irqs: SAI4_IRQS,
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
