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
