//! RP2040 12-bit 5-channel SAR `ADC` peripheral (`0x4004_C000`, IRQ 22 `ADC_IRQ_FIFO`).
//!
//! - Channels `0..3`: external analog inputs `GP26..GP29` (`ADC0..ADC3`)
//! - Channel `4`: internal temperature sensor (~27 °C ≈ `0.706 V` ≈ code `876`)
//! - Supports `CS.START_ONCE`, `CS.START_MANY` (free-running), `CS.RROBIN`,
//!   `CS.READY`, 4-entry `FIFO` with `FCS.EN`/`SHIFT`/`LEVEL`/`THRESH`/`EMPTY`/
//!   `FULL`/`UNDER`/`OVER`, and `ADC_IRQ_FIFO` (IRQ 22).
//! - Registered with `name() = "adc"` so [`Machine::adc_inject_mv`] and
//!   `vioarm_cosim_adc_set_voltage` / XSPICE `vioarm_adc0..3` inject analog
//!   voltages directly into channels `0..3`.

use crate::device::rp2040::AtomicRegisterFile;
use crate::device::svd::{Behavior, Device, Registers};
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;

const ADC_CS: u32 = 0x00;
const ADC_RESULT: u32 = 0x04;
const ADC_FCS: u32 = 0x08;
const ADC_FIFO: u32 = 0x0C;
const ADC_DIV: u32 = 0x10;
const ADC_INTR: u32 = 0x14;
const ADC_INTE: u32 = 0x18;
const ADC_INTF: u32 = 0x1C;
const ADC_INTS: u32 = 0x20;

const CS_EN: u32 = 1 << 0;
const CS_TS_EN: u32 = 1 << 1;
const CS_START_ONCE: u32 = 1 << 2;
const CS_ERR_STICKY: u32 = 1 << 10;
const CS_START_MANY: u32 = 1 << 3;
const CS_READY: u32 = 1 << 8;

const FCS_EN: u32 = 1 << 0;
const FCS_SHIFT: u32 = 1 << 1;
const FCS_EMPTY: u32 = 1 << 8;
const FCS_FULL: u32 = 1 << 9;
const FCS_UNDER: u32 = 1 << 10;
const FCS_OVER: u32 = 1 << 11;

const FIFO_CAP: usize = 4;
const TEMP_SENSOR_DEFAULT_CODE: u16 = 876; // ~27 C at 3.3V VREF

/// RP2040 12-bit SAR ADC (`0x4004_C000`).
#[derive(Debug)]
pub struct Rp2040Adc {
    inner: AtomicRegisterFile<AdcBehavior>,
    latched_fifo: u32,
}

#[derive(Debug)]
struct AdcBehavior {
    channels: [u16; 5],
    fifo: VecDeque<u16>,
    underflow: bool,
    overflow: bool,
    free_run_acc: u64,
    last_popped: u16,
    pending_start_once: bool,
}

impl Default for AdcBehavior {
    fn default() -> Self {
        Self {
            channels: [0, 0, 0, 0, TEMP_SENSOR_DEFAULT_CODE],
            fifo: VecDeque::with_capacity(FIFO_CAP),
            underflow: false,
            overflow: false,
            free_run_acc: 0,
            last_popped: 0,
            pending_start_once: false,
        }
    }
}

impl AdcBehavior {
    fn convert_once(&mut self, view: &mut Registers<&mut [u32]>) {
        let cs = view.get(ADC_CS);
        let ainsel = ((cs >> 12) & 7) as usize;
        let sample = if ainsel == 4 {
            if (cs & CS_TS_EN) != 0 {
                self.channels[4] & 0x0FFF
            } else {
                0
            }
        } else if ainsel < 4 {
            self.channels[ainsel] & 0x0FFF
        } else {
            0
        };
        view.set(ADC_RESULT, u32::from(sample));

        let fcs = view.get(ADC_FCS);
        if (fcs & FCS_EN) != 0 {
            let val = if (fcs & FCS_SHIFT) != 0 {
                sample >> 4
            } else {
                sample
            };
            if self.fifo.len() < FIFO_CAP {
                self.fifo.push_back(val);
            } else {
                self.overflow = true;
            }
        }

        // Advance round-robin channel if RROBIN mask is non-zero.
        let rrobin = (cs >> 16) & 0x1F;
        if rrobin != 0 {
            for step in 1..=5 {
                let next_ch = (ainsel + step) % 5;
                if (rrobin & (1u32 << next_ch)) != 0 {
                    let updated = (cs & !(7 << 12)) | ((next_ch as u32) << 12);
                    view.set(ADC_CS, updated);
                    break;
                }
            }
        }
    }

    fn fifo_irq_raw(&self, view: &Registers<&[u32]>) -> bool {
        let fcs = view.get(ADC_FCS);
        let thresh = ((fcs >> 24) & 0xF) as usize;
        thresh > 0 && self.fifo.len() >= thresh
    }

    fn fifo_irq_raw_mut(&self, view: &Registers<&mut [u32]>) -> bool {
        let fcs = view.get(ADC_FCS);
        let thresh = ((fcs >> 24) & 0xF) as usize;
        thresh > 0 && self.fifo.len() >= thresh
    }
}

impl Behavior for AdcBehavior {
    fn on_write(
        &mut self,
        view: &mut Registers<&mut [u32]>,
        offset: u32,
        val: u8,
        shift: u32,
    ) -> u32 {
        let lane = u32::from(val) << shift;
        let next = view.merged(offset, val, shift);
        match offset {
            ADC_CS => {
                // START_ONCE is self-clearing after triggering a conversion.
                // Defer conversion until shift == 24 so a single 32-bit LE write
                // setting AINSEL/RROBIN + START_ONCE converts the new channel.
                if shift == 0 && (lane & CS_START_ONCE) != 0 {
                    self.pending_start_once = true;
                }
                let mut stored = next & !CS_START_ONCE;
                if (lane & CS_ERR_STICKY) != 0 {
                    stored &= !CS_ERR_STICKY;
                }
                view.set(ADC_CS, stored);
                if shift == 24 && self.pending_start_once {
                    self.pending_start_once = false;
                    if (stored & CS_EN) != 0 {
                        self.convert_once(view);
                    }
                }
                view.get(ADC_CS)
            }
            ADC_FCS => {
                // UNDER and OVER are write-1-to-clear.
                if (lane & FCS_UNDER) != 0 {
                    self.underflow = false;
                }
                if (lane & FCS_OVER) != 0 {
                    self.overflow = false;
                }
                next & !(FCS_EMPTY | FCS_FULL | FCS_UNDER | FCS_OVER | (0xF << 16))
            }
            _ => next,
        }
    }

    fn on_read(&mut self, view: &mut Registers<&mut [u32]>, offset: u32, value: u32) -> u32 {
        match offset {
            ADC_CS => {
                if (value & CS_EN) != 0 {
                    value | CS_READY
                } else {
                    value & !CS_READY
                }
            }
            ADC_FCS => {
                let mut fcs = value & !(FCS_EMPTY | FCS_FULL | FCS_UNDER | FCS_OVER | (0xF << 16));
                if self.fifo.is_empty() {
                    fcs |= FCS_EMPTY;
                }
                if self.fifo.len() >= FIFO_CAP {
                    fcs |= FCS_FULL;
                }
                if self.underflow {
                    fcs |= FCS_UNDER;
                }
                if self.overflow {
                    fcs |= FCS_OVER;
                }
                fcs |= ((self.fifo.len() as u32) & 0xF) << 16;
                fcs
            }
            ADC_FIFO => {
                if let Some(sample) = self.fifo.pop_front() {
                    self.last_popped = sample;
                    u32::from(sample)
                } else {
                    self.last_popped = 0;
                    self.underflow = true;
                    0
                }
            }
            ADC_INTR => u32::from(self.fifo_irq_raw_mut(view)),
            ADC_INTS => {
                let raw = u32::from(self.fifo_irq_raw_mut(view));
                (raw & view.get(ADC_INTE)) | (view.get(ADC_INTF) & 1)
            }
            _ => value,
        }
    }

    fn tick(&mut self, view: &mut Registers<&mut [u32]>, delta: u64) {
        let cs = view.get(ADC_CS);
        if (cs & (CS_EN | CS_START_MANY)) != (CS_EN | CS_START_MANY) {
            return;
        }
        // Minimum conversion period is 96 ADC clock cycles (48 MHz -> 500 ksps).
        let div_int = u64::from((view.get(ADC_DIV) >> 8) & 0xFFFF);
        let period = div_int.max(96);
        self.free_run_acc = self.free_run_acc.saturating_add(delta);
        if self.free_run_acc >= period {
            let count = (self.free_run_acc / period).min(FIFO_CAP as u64);
            self.free_run_acc %= period;
            for _ in 0..count {
                self.convert_once(view);
            }
        }
    }

    fn pending(&self, view: &Registers<&[u32]>) -> u32 {
        let raw = u32::from(self.fifo_irq_raw(view));
        u32::from(((raw & view.get(ADC_INTE)) | (view.get(ADC_INTF) & 1)) != 0)
    }

    fn reset(&mut self) {
        *self = Self::default();
    }

    fn drive_inputs(&mut self, _view: &mut Registers<&mut [u32]>, value: u32) {
        // Matches Machine::adc_inject_mv STM32/generic encoding:
        // bits 20:16 = channel + 1 (0 = broadcast to channels 0..3), bits 11:0 = 12-bit code.
        let ch_encoded = (value >> 16) & 0x1F;
        let code = (value & 0x0FFF) as u16;
        if ch_encoded == 0 {
            self.channels[..4].fill(code);
        } else {
            let ch = (ch_encoded - 1) as usize;
            if ch < self.channels.len() {
                self.channels[ch] = code;
            }
        }
    }
}

impl Rp2040Adc {
    /// Mount `ADC` from device table `D`.
    #[must_use]
    pub fn for_device<D: Device>() -> Self {
        let def = D::peripheral("ADC").expect("RP2040 ADC missing in SVD");
        let is_rp2350 = D::peripheral("PIO2").is_some();
        let exc = def
            .irqs
            .first()
            .map(|irq| 16 + irq.number)
            .or(Some(if is_rp2350 { 16 + 35 } else { 16 + 22 }));
        Self {
            inner: AtomicRegisterFile::new(def, AdcBehavior::default())
                .with_name("adc")
                .with_exception(exc),
            latched_fifo: 0,
        }
    }
}

impl Peripheral for Rp2040Adc {
    fn ranges(&self) -> &[Region] {
        self.inner.ranges()
    }
    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = (addr.wrapping_sub(self.inner.inner().def().base)) & 0x0FFF;
        if (ADC_FIFO..ADC_FIFO + 4).contains(&off) {
            let lane = off - ADC_FIFO;
            if lane == 0 {
                // Pop once on byte 0 and latch full 12-bit word for bytes 1..3 of an LDR.
                let lo = self.inner.read(addr)?;
                let sample = self.inner.inner().behavior().last_popped;
                self.latched_fifo = u32::from(sample);
                return Ok(lo);
            }
            return Ok(((self.latched_fifo >> (lane * 8)) & 0xFF) as u8);
        }
        self.inner.read(addr)
    }
    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        // ADC_FCS byte 1 holds only RO (EMPTY/FULL) and W1C (UNDER/OVER) bits.
        // Forward CLR (+0x3000) writes directly so `hw_clear_bits` clears
        // UNDER/OVER without affecting RW bits in bytes 0 or 3.
        let rel = addr.wrapping_sub(self.inner.ranges()[0].base);
        let alias = rel >> 12;
        let off = rel & 0x0FFF;
        if alias == 3 && off == ADC_FCS + 1 {
            self.inner.inner_mut().with_view(|_, beh| {
                if (val & (1 << 2)) != 0 {
                    beh.underflow = false;
                }
                if (val & (1 << 3)) != 0 {
                    beh.overflow = false;
                }
            });
            return Ok(());
        }
        self.inner.write(addr, val)
    }
    fn reset(&mut self) {
        self.inner.reset();
        self.latched_fifo = 0;
    }
    fn tick(&mut self, delta: u64) {
        self.inner.tick(delta);
    }
    fn name(&self) -> &'static str {
        "adc"
    }
    fn drive_inputs(&mut self, value: u32) {
        self.inner.drive_inputs(value);
    }
    fn adc_resolution_bits(&self) -> u8 {
        12
    }
}

impl InterruptSource for Rp2040Adc {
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
