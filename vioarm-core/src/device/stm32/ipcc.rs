//! STM32 Inter-Processor Communication Controller (`IPCC`, RM0453 §12 / RM0434 §13).
//!
//! Six bidirectional status-flag channels between CPU1 (Cortex-M4) and CPU2 (Cortex-M0+):
//! - `C1SCR@0x08`: bits `[5:0]` (`CHnC`) clear `C2TOC1SR` (CPU2->CPU1 RX);
//!   bits `[21:16]` (`CHnS`) set `C1TOC2SR` (CPU1->CPU2 TX).
//! - `C2SCR@0x18`: bits `[5:0]` (`CHnC`) clear `C1TOC2SR`;
//!   bits `[21:16]` (`CHnS`) set `C2TOC1SR`.
//! - `C1MR@0x04` (reset `0xFFFF_FFFF`): bits `[5:0]` mask RX occupied (`CHnOM`),
//!   bits `[21:16]` mask TX free (`CHnFM`).
//! - `C1CR@0x00`: bit 0 (`RXOIE`) enables `IPCC_C1_RX`, bit 16 (`TXFIE`) enables `IPCC_C1_TX`.

use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const C1CR: u32 = 0x00;
const C1MR: u32 = 0x04;
const C1SCR: u32 = 0x08;
const C1TOC2SR: u32 = 0x0C;
const C2CR: u32 = 0x10;
const C2MR: u32 = 0x14;
const C2SCR: u32 = 0x18;
const C2TOC1SR: u32 = 0x1C;
const CH_MASK: u32 = 0x3F;

#[derive(Clone, Debug, Default)]
struct IpccBehavior;

impl Behavior for IpccBehavior {
    fn needs_tick() -> bool {
        false
    }

    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let bits = u32::from(val) << shift;
        match offset {
            C1SCR => {
                let clr_rx = bits & CH_MASK;
                let set_tx = (bits >> 16) & CH_MASK;
                if clr_rx != 0 {
                    view.set(C2TOC1SR, view.get(C2TOC1SR) & !clr_rx);
                }
                if set_tx != 0 {
                    view.set(C1TOC2SR, view.get(C1TOC2SR) | set_tx);
                }
                0
            }
            C2SCR => {
                let clr_tx = bits & CH_MASK;
                let set_rx = (bits >> 16) & CH_MASK;
                if clr_tx != 0 {
                    view.set(C1TOC2SR, view.get(C1TOC2SR) & !clr_tx);
                }
                if set_rx != 0 {
                    view.set(C2TOC1SR, view.get(C2TOC1SR) | set_rx);
                }
                0
            }
            _ => view.merged(offset, val, shift),
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let c1cr = view.get(C1CR);
        let c1mr = view.get(C1MR);
        let mut mask = 0u32;
        if c1cr & (1 << 0) != 0 && (view.get(C2TOC1SR) & !c1mr & CH_MASK) != 0 {
            mask |= 1 << 0; // IPCC_C1_RX / IPCC_RX0
        }
        if c1cr & (1 << 16) != 0 && (!view.get(C1TOC2SR) & !(c1mr >> 16) & CH_MASK) != 0 {
            mask |= 1 << 1; // IPCC_C1_TX / IPCC_TX0
        }
        let c2cr = view.try_get(C2CR).unwrap_or(0);
        let c2mr = view.try_get(C2MR).unwrap_or(0xFFFF_FFFF);
        if c2cr & (1 << 0) != 0 && (view.get(C1TOC2SR) & !c2mr & CH_MASK) != 0 {
            mask |= 1 << 2; // IPCC_RX1 (Cortex-M4 on MP157)
        }
        if c2cr & (1 << 16) != 0 && (!view.get(C2TOC1SR) & !(c2mr >> 16) & CH_MASK) != 0 {
            mask |= 1 << 3; // IPCC_TX1 (Cortex-M4 on MP157)
        }
        mask
    }
}

/// STM32 dual-core Inter-Processor Communication Controller (`IPCC`).
#[derive(Debug)]
pub struct Ipcc {
    inner: RegisterFile<IpccBehavior>,
}

impl Ipcc {
    /// A new `IPCC` on the given device's register tables.
    #[must_use]
    pub fn new_for<D: Device>() -> Self {
        let def = D::peripheral("IPCC").expect("generated tables contain IPCC");
        Self {
            inner: RegisterFile::new(def, IpccBehavior),
        }
    }
}

impl Peripheral for Ipcc {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }
    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        self.inner.read(addr)
    }
    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        self.inner.write(addr, val)
    }
    fn reset(&mut self) {
        self.inner.reset();
    }
    fn tick(&mut self, delta: u64) {
        self.inner.tick(delta);
    }
    fn name(&self) -> &'static str {
        "ipcc"
    }
}

impl InterruptSource for Ipcc {
    fn exception_number(&self) -> Option<u8> {
        self.exception_for_line(0)
    }
    fn lines(&self) -> u32 {
        0b1111
    }
    fn exception_for_line(&self, line: u32) -> Option<u8> {
        match line {
            0 => self
                .inner
                .irq_exception("IPCC_C1_RX")
                .or_else(|| self.inner.irq_exception("IPCC_RX0")),
            1 => self
                .inner
                .irq_exception("IPCC_C1_TX")
                .or_else(|| self.inner.irq_exception("IPCC_TX0")),
            2 => self.inner.irq_exception("IPCC_RX1"),
            3 => self.inner.irq_exception("IPCC_TX1"),
            _ => None,
        }
    }
    fn pending(&self) -> u32 {
        self.inner.pending()
    }
    fn acknowledge(&mut self, lines: u32) {
        self.inner.acknowledge(lines);
    }
}
