//! USB FS device (`USB@0x40005C00` on F3) — minimal latch with CTR handling.
//! F3 USB FS has `CNTR@0x40` `ISTR@0x44` `FNR@0x48` `DADDR@0x4C` `BTABLE@0x50`.
//! For firmware probe we just latch writes and synthesize `ISTR.CTR` on packet.

use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const CNTR: u32 = 0x40;
const ISTR: u32 = 0x44;

#[derive(Clone, Debug, Default)]
struct UsbFsBehavior;

impl Behavior for UsbFsBehavior {
    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let prev = view.get(offset);
        let word = view.merged(offset, val, shift);
        // RM0008 §23.5.2: EP0R..EP7R (0x00..=0x1C) have toggle-on-1 bits
        // (STAT_TX[5:4], DTOG_TX[6], STAT_RX[13:12], DTOG_RX[14]) and rc_w0 bits
        // (CTR_TX[7], CTR_RX[15]); SETUP[11] is read-only.
        if offset <= 0x1C && offset % 4 == 0 {
            const TOGGLE_MASK: u32 = (0x3 << 4) | (1 << 6) | (0x3 << 12) | (1 << 14);
            const RCW0_MASK: u32 = (1 << 7) | (1 << 15);
            const RO_MASK: u32 = 1 << 11;
            const RW_MASK: u32 = !(TOGGLE_MASK | RCW0_MASK | RO_MASK);
            let lane_bits = 0xFFu32 << shift;
            let written = u32::from(val) << shift;
            let keep_other = prev & !lane_bits;
            let rw = written & RW_MASK & lane_bits;
            let ro = prev & RO_MASK & lane_bits;
            let rcw0 = (prev & written) & RCW0_MASK & lane_bits;
            let tog = (prev ^ written) & TOGGLE_MASK & lane_bits;
            return keep_other | rw | ro | rcw0 | tog;
        }
        if offset == ISTR {
            let lane_mask = !(0xFFu32 << shift) | (u32::from(val) << shift);
            let cleared = prev & lane_mask;
            view.set(ISTR, cleared);
            return cleared;
        }
        if offset == CNTR && shift == 0 {
            if word & 1 != 0 {
                // FRES=1 holds USB in reset and clears ISTR flags.
                view.set(ISTR, 0);
            } else if prev & 1 != 0 {
                // FRES 1->0 release latches ISTR.RESET (bit 10).
                view.set(ISTR, view.get(ISTR) | (1 << 10));
            }
        }
        word
    }
    fn tick(&mut self, view: &mut Registers<&mut [u32]>, _d: u64) {
        // If DADDR.EF (bit7) set, latch CTR after 1 tick for enumeration
        let daddr = view.get(0x4C);
        if daddr & (1 << 7) != 0 {
            let istr = view.get(ISTR);
            if istr & (1 << 15) == 0 {
                view.set(ISTR, istr | (1 << 15));
            }
        }
    }
    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let istr = view.get(ISTR);
        let cntr = view.get(CNTR);
        // Upper byte of ISTR/CNTR holds matching interrupt flags & enables (ESOF..CTR).
        u32::from((istr & cntr & 0xFF00) != 0)
    }
    fn reset(&mut self) {}
}

/// USB full-speed device.
#[derive(Debug)]
pub struct UsbFs {
    inner: RegisterFile<UsbFsBehavior>,
    /// Override exception number for F103 SVD where `USB` only lists IRQ 42
    /// (`USB_FS_WKUP`) instead of IRQ 20 (`USB_LP_CAN1_RX0`).
    irq_override: Option<u8>,
}
impl UsbFs {
    /// A new `UsbFs` on another chip's device tables.
    #[must_use]
    pub fn new_for<D: Device>() -> Self {
        let def = D::peripheral("USB")
            .or_else(|| D::peripheral("USB_FS"))
            .or_else(|| D::peripheral("USB_FS_device"))
            .expect("USB");
        // F103 (`[42]`) and F303xE (`[42, 74, 75]`) both list USB_WKUP=42 first;
        // default USB_LP_CAN_RX0 before SYSCFG_CFGR1.USB_IT_RMP is IRQ 20.
        let irq_override = if def.irqs.first().is_some_and(|i| i.number == 42) {
            Some(16 + 20)
        } else {
            None
        };
        Self {
            inner: RegisterFile::new(def, UsbFsBehavior),
            irq_override,
        }
    }

    /// Override the USB NVIC IRQ number (e.g. `75` for F303 remapped `USB_LP`).
    #[must_use]
    pub fn with_irq(mut self, irq: u8) -> Self {
        self.irq_override = Some(16 + irq);
        self
    }
}
impl Peripheral for UsbFs {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }
    fn read(&mut self, a: u32) -> Result<u8, BusError> {
        self.inner.read(a)
    }
    fn write(&mut self, a: u32, v: u8) -> Result<(), BusError> {
        self.inner.write(a, v)
    }
    fn reset(&mut self) {
        self.inner.reset();
    }
    fn tick(&mut self, d: u64) {
        self.inner.tick(d);
    }
    fn name(&self) -> &'static str {
        "usb_fs"
    }
}
impl InterruptSource for UsbFs {
    fn exception_number(&self) -> Option<u8> {
        self.irq_override.or_else(|| self.inner.exception_number())
    }
    fn pending(&self) -> u32 {
        self.inner.pending()
    }
    fn acknowledge(&mut self, l: u32) {
        self.inner.acknowledge(l);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::svd::stm32f303xe::Stm32f303xe;
    fn w(c: &mut UsbFs, off: u32, v: u32) {
        let b = c.ranges()[0].base;
        for i in 0..4 {
            c.write(b + off + i, ((v >> (8 * i)) & 0xFF) as u8).unwrap();
        }
    }
    fn r(c: &mut UsbFs, off: u32) -> u32 {
        let b = c.ranges()[0].base;
        let mut v = 0;
        for i in 0..4 {
            v |= u32::from(c.read(b + off + i).unwrap()) << (8 * i);
        }
        v
    }
    #[test]
    fn usb_fs_ctr_latches() {
        let mut u = UsbFs::new_for::<Stm32f303xe>();
        w(&mut u, 0x4C, 1 << 7); // DADDR EF
        w(&mut u, 0x40, 1 << 15); // CNTR CTRM
        u.tick(1);
        assert_ne!(r(&mut u, 0x44) & (1 << 15), 0);
        assert_eq!(u.pending(), 1);
    }
}
