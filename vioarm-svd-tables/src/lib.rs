//! Generated CMSIS-SVD register tables and pure descriptor types for VioARM.
//!
//! Kept in a separate crate from `vioarm-core` so edits to CPU, board, or
//! peripheral behavior code do not recompile 3.8M lines of static SVD tables.

pub mod nrf52840;
pub mod per_dname;
pub mod ra4m1;
pub mod rp2040;
pub mod rp2350;
pub mod stm32f030;
pub mod stm32f031;
pub mod stm32f042;
pub mod stm32f072;
pub mod stm32f091;
pub mod stm32f0x0;
pub mod stm32f0x1;
pub mod stm32f0x2;
pub mod stm32f0x8;
pub mod stm32f0xx;
pub mod stm32f100;
pub mod stm32f101;
pub mod stm32f102;
pub mod stm32f103;
pub mod stm32f105;
pub mod stm32f107;
pub mod stm32f207;
pub mod stm32f217;
pub mod stm32f303xe;
pub mod stm32f407;
pub mod stm32f722;
pub mod stm32f730;
pub mod stm32f746;
pub mod stm32f767;
pub mod stm32g031;
pub mod stm32g050;
pub mod stm32g061;
pub mod stm32g081;
pub mod stm32g0c1;
pub mod stm32g474xx;
pub mod stm32h503;
pub mod stm32h533;
pub mod stm32h563;
pub mod stm32h743;
pub mod stm32l476;
pub mod stm32l562;
pub mod stm32u535;
pub mod stm32u575;
pub mod stm32u5g9;
pub mod stm32wba55;
pub mod tm4c123gh6pm;
pub mod tm4c123gh6pz;
pub mod tm4c123gh6zrb;
pub mod tm4c1294ncpdt;
pub mod tm4c129xnczad;

/// The register access vocabulary used by the supported SVD files.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// Readable and writable.
    ReadWrite,
    /// Readable only.
    ReadOnly,
    /// Writable only.
    WriteOnly,
}

/// A single bit field within a register.
#[derive(Clone, Copy, Debug)]
pub struct FieldDef {
    /// Field name.
    pub name: &'static str,
    /// Bit offset within the register.
    pub offset: u8,
    /// Bit width.
    pub width: u8,
    /// Access vocabulary.
    pub access: Access,
}

/// A single register within a peripheral.
#[derive(Clone, Copy, Debug)]
pub struct RegisterDef {
    /// Register name.
    pub name: &'static str,
    /// Byte offset within the peripheral.
    pub offset: u32,
    /// Register width in bits.
    pub width: u8,
    /// Access vocabulary.
    pub access: Access,
    /// Reset value.
    pub reset: u32,
    /// Bit fields.
    pub fields: &'static [FieldDef],
}

/// An interrupt line a peripheral can raise.
#[derive(Clone, Copy, Debug)]
pub struct IrqDef {
    /// Interrupt number.
    pub number: u8,
    /// Interrupt name.
    pub name: &'static str,
}

/// One memory-mapped peripheral, exactly as the SVD describes it.
#[derive(Clone, Copy, Debug)]
pub struct PeripheralDef {
    /// Peripheral name.
    pub name: &'static str,
    /// Base address.
    pub base: u32,
    /// Window size in bytes.
    pub window: u32,
    /// Interrupt lines.
    pub irqs: &'static [IrqDef],
    /// Registers.
    pub registers: &'static [RegisterDef],
}

/// A generated device table: one chip's peripheral map.
///
/// Each generated table defines a chip type — [`stm32f103::Stm32f103`],
/// [`stm32f107::Stm32f107`], [`stm32f407::Stm32f407`] — that implements this
/// so a [`Behavior`] can be mounted against any chip's tables unchanged.
pub trait Device {
    /// Find the generated descriptor for a peripheral by SVD name.
    fn peripheral(name: &str) -> Option<&'static PeripheralDef>;

    /// Find the generated descriptor for a peripheral by base address.
    fn by_base(base: u32) -> Option<&'static PeripheralDef>;
}
