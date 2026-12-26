//! STM32H5/U5 `ICACHE` and `DCACHE` behavioral stub (RM0481 §8–9 / RM0492 §8).
//!
//! `SR.BUSYF@0` and `SR.BUSYCMDF@3` read clear when idle (avoiding hangs on SVD
//! reset `SR = 0x0000_0001`), writing `CR.CACHEINV@1` self-clears and latches
//! `SR.BSYENDF@1`, writing `CR.STARTCMD@11` (DCACHE) self-clears and latches
//! `SR.CMDENDF@4`, and `FCR@0x0C` W1C-clears `SR[4:1]`.

use crate::device::svd::{Behavior, Device, RegisterFile, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;

const CR: u32 = 0x00;
const SR: u32 = 0x04;
const IER: u32 = 0x08;
const FCR: u32 = 0x0C;

const CR_CACHEINV: u32 = 1 << 1;
const CR_STARTCMD: u32 = 1 << 11;

const SR_BUSYF: u32 = 1 << 0;
const SR_BSYENDF: u32 = 1 << 1;
const SR_ERRF: u32 = 1 << 2;
const SR_BUSYCMDF: u32 = 1 << 3;
const SR_CMDENDF: u32 = 1 << 4;

#[derive(Debug, Default)]
struct CacheBehavior {
    sr_flags: u32,
}

impl Behavior for CacheBehavior {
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
        let lane = u32::from(val) << shift;
        let word = view.merged(offset, val, shift);
        match offset {
            CR => {
                if lane & CR_CACHEINV != 0 {
                    self.sr_flags |= SR_BSYENDF;
                }
                if lane & CR_STARTCMD != 0 {
                    self.sr_flags |= SR_CMDENDF;
                }
                word & !(CR_CACHEINV | CR_STARTCMD)
            }
            FCR => {
                self.sr_flags &= !(lane & (SR_BSYENDF | SR_ERRF | SR_CMDENDF));
                0
            }
            _ => word,
        }
    }

    fn on_read(&mut self, _view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        if offset == SR {
            // Never report BUSYF@0 or BUSYCMDF@3 stuck busy; reflect latched done/error flags.
            (value & !(SR_BUSYF | SR_BSYENDF | SR_ERRF | SR_BUSYCMDF | SR_CMDENDF)) | self.sr_flags
        } else {
            value
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let ier = view.try_get(IER).unwrap_or(0);
        u32::from((self.sr_flags & ier & (SR_BSYENDF | SR_ERRF | SR_CMDENDF)) != 0)
    }

    fn reset(&mut self) {
        self.sr_flags = 0;
    }
}

/// STM32H5/U5 instruction or data cache controller (`ICACHE` / `DCACHE`).
#[derive(Debug)]
pub struct Cache {
    inner: RegisterFile<CacheBehavior>,
    name: &'static str,
}

impl Cache {
    /// Mount `peripheral` (`"ICACHE"` or `"DCACHE"`) from `D`'s generated tables.
    ///
    /// # Panics
    /// Panics if `D`'s generated tables do not contain `peripheral`.
    #[must_use]
    pub fn new_for<D: Device>(peripheral: &str, name: &'static str) -> Self {
        let def = D::peripheral(peripheral)
            .unwrap_or_else(|| panic!("generated tables contain {peripheral}"));
        Self {
            inner: RegisterFile::new(def, CacheBehavior::default()),
            name,
        }
    }
}

impl Peripheral for Cache {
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
        self.name
    }
}

impl InterruptSource for Cache {
    fn exception_number(&self) -> Option<u8> {
        self.inner.exception_number()
    }
    fn pending(&self) -> u32 {
        self.inner.pending()
    }
    fn acknowledge(&mut self, lines: u32) {
        self.inner.acknowledge(lines);
    }
}
