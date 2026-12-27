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
