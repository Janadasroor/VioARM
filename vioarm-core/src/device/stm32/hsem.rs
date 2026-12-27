//! HSEM `0x58026400` (H7) — hardware semaphore.
//! `R0..R15` at 0x00..0x3C: bit31 LOCK, bit0-7 PROCID. Write PROCID+LOCK sets, read shows.

use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

#[derive(Clone, Debug, Default)]
struct HsemBehavior {
    pending_word: u32,
}

impl Behavior for HsemBehavior {
    // Hardware semaphores; lock state changes only on register writes.
    fn needs_tick() -> bool {
        false
    }
    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        // RM0453 §11.3.4: 1-step read-lock on RLR0..RLR31 (0x80..0xFC).
        if (0x80..0x100).contains(&offset) {
            let r_off = offset - 0x80;
            if let Some(cur) = view.try_get(r_off) {
                if cur & (1 << 31) != 0 {
                    return cur;
                }
                // Lock with CM4 COREID (0x4 << 8) and PROCID = 0.
                let locked = (1 << 31) | (0x4 << 8);
                view.try_set(r_off, locked);
                return locked;
            }
        }
        value
    }

    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        // R0..R31 (0x00..0x7C): 2-step lock and matching COREID/PROCID unlock.
        if offset < 0x80 {
            self.pending_word = (self.pending_word & !(0xFF << shift)) | (u32::from(val) << shift);
            let cur = view.get(offset);
            if shift != 24 {
                return cur;
            }
            let word = self.pending_word;
            if cur & (1 << 31) != 0 {
                // Unlock only when writing LOCK=0 with matching COREID/PROCID (bits [15:0]).
                if word & (1 << 31) == 0 && (word & 0xFFFF) == (cur & 0xFFFF) {
                    return 0;
                }
                return cur;
            }
            if word & (1 << 31) != 0 {
                return word;
            }
            return 0;
        }
        view.merged(offset, val, shift)
    }
}

/// Hardware semaphore.
#[derive(Debug)]
pub struct Hsem {
    inner: RegisterFile<HsemBehavior>,
}
impl Hsem {
    /// A new `Hsem` on another chip's device tables.
    #[must_use]
    pub fn new_for<D: Device>() -> Self {
        let def = D::peripheral("HSEM").expect("HSEM");
        Self {
            inner: RegisterFile::new(def, HsemBehavior::default()),
        }
    }
}
impl Peripheral for Hsem {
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
        "hsem"
    }
}
impl InterruptSource for Hsem {
    fn exception_number(&self) -> Option<u8> {
        self.inner.exception_number()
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
    use crate::device::svd::stm32h743::Stm32h743;
    fn w(c: &mut Hsem, off: u32, v: u32) {
        let b = c.ranges()[0].base;
        for i in 0..4 {
            c.write(b + off + i, ((v >> (8 * i)) & 0xFF) as u8).unwrap();
        }
    }
    fn r(c: &mut Hsem, off: u32) -> u32 {
        let b = c.ranges()[0].base;
        let mut v = 0;
        for i in 0..4 {
            v |= u32::from(c.read(b + off + i).unwrap()) << (8 * i);
        }
        v
    }
    #[test]
    fn hsem_lock_sets() {
        let mut h = Hsem::new_for::<Stm32h743>();
        w(&mut h, 0x00, 0x80000001);
        assert_eq!(r(&mut h, 0x00) & 0x80000000, 0x80000000);
        // Second lock should be ignored
        w(&mut h, 0x00, 0x80000002);
        assert_eq!(r(&mut h, 0x00) & 0xFF, 1);
    }
}
