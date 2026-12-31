//! Nordic nRF52840 `USBD` Full-Speed USB 2.0 device controller (`0x4002_7000`,
//! IRQ 39 `USBD`).
//!
//! - Supports `ENABLE` (`0x500` -> `EVENTCAUSE.READY` + `EVENTS_USBEVENT`),
//!   `USBPULLUP` (`0x504` -> `EVENTS_USBRESET`), `USBADDR` (`0x470`),
//!   `EPINEN`/`EPOUTEN`, `BMREQUESTTYPE`/`BREQUEST`/`WVALUE`/`WINDEX`/`WLENGTH`,
//!   `TASKS_STARTEPIN[0..7]`/`STARTEPOUT[0..7]`/`EP0STATUS`, `EVENTS_ENDEPIN[0..7]`/
//!   `ENDEPOUT[0..7]`/`EP0DATADONE`/`EP0SETUP`/`USBRESET`/`SOF`, and EasyDMA
//!   `EPIN[n]`/`EPOUT[n]` (`PTR`, `MAXCNT`, `AMOUNT`) via `dma_mailbox`.

use crate::device::nrf52::merge_byte;
use crate::device::stm32::dma::DmaUnit;
use crate::device::{InterruptSource, Peripheral};
use crate::error::BusError;
use crate::mem::bus::Region;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const BASE: u32 = 0x4002_7000;
const SIZE: u32 = 0x1000;

/// Nordic nRF52840 `USBD` peripheral (`0x4002_7000`, IRQ 39).
#[derive(Debug)]
pub struct Nrf52Usbd {
    ranges: [Region; 1],
    mailbox: Arc<Mutex<Vec<DmaUnit>>>,
    enable: u32,
    usbpullup: u32,
    usbaddr: u32,
    epinen: u32,
    epouten: u32,
    eventcause: u32,
    shorts: u32,
    epstatus: u32,
    framecntr: u32,
    inten: u32,
    ev_usbreset: u32,
    ev_started: u32,
    ev_endepin: [u32; 8],
    ev_ep0datadone: u32,
    ev_endepout: [u32; 8],
    ev_sof: u32,
    ev_usbevent: u32,
    ev_ep0setup: u32,
    ev_epdata: u32,
    epdatastatus: u32,
    setup: [u8; 8],
    size_epout: [u32; 8],
    epin_ptr: [u32; 8],
    epin_maxcnt: [u32; 8],
    epin_amount: [u32; 8],
    epout_ptr: [u32; 8],
    epout_maxcnt: [u32; 8],
    epout_amount: [u32; 8],
    /// Staging buffer for EasyDMA EPOUT -> SRAM delivery (offset `0x900..0x940`).
    epin_stage: [u8; 64],
    epout_stage: [u8; 64],
    halted_epin: [u32; 8],
    halted_epout: [u32; 8],
    dtoggle: u32,
    epstall: u32,
    ev_endisoin: u32,
    ev_endisoout: u32,
    isoin_ptr: u32,
    isoin_maxcnt: u32,
    isoin_amount: u32,
    isoout_ptr: u32,
    isoout_maxcnt: u32,
    isoout_amount: u32,
    host_rx: VecDeque<u8>,
    cycle_acc: u64,
}

impl Nrf52Usbd {
    /// Mount `USBD` at `0x4002_7000` (IRQ 39).
    #[must_use]
    pub fn new(mailbox: Arc<Mutex<Vec<DmaUnit>>>) -> Self {
        Self {
            ranges: [Region::new(BASE, SIZE)],
            mailbox,
            enable: 0,
            usbpullup: 0,
            usbaddr: 0,
            epinen: 1,  // EPIN0 enabled at reset
            epouten: 1, // EPOUT0 enabled at reset
            eventcause: 0,
            shorts: 0,
            epstatus: 0,
            framecntr: 0,
            inten: 0,
            ev_usbreset: 0,
            ev_started: 0,
            ev_endepin: [0; 8],
            ev_ep0datadone: 0,
            ev_endepout: [0; 8],
            ev_sof: 0,
            ev_usbevent: 0,
            ev_ep0setup: 0,
            ev_epdata: 0,
            epdatastatus: 0,
            setup: [0; 8],
            size_epout: [0; 8],
            epin_ptr: [0; 8],
            epin_maxcnt: [0; 8],
            epin_amount: [0; 8],
            epout_ptr: [0; 8],
            epout_maxcnt: [0; 8],
            epout_amount: [0; 8],
            epin_stage: [0; 64],
            epout_stage: [0; 64],
            halted_epin: [0; 8],
            halted_epout: [0; 8],
            dtoggle: 0x0000_0100,
            epstall: 0,
            ev_endisoin: 0,
            ev_endisoout: 0,
            isoin_ptr: 0,
            isoin_maxcnt: 0,
            isoin_amount: 0,
            isoout_ptr: 0,
            isoout_maxcnt: 0,
            isoout_amount: 0,
            host_rx: VecDeque::new(),
            cycle_acc: 0,
        }
    }

    fn start_epin(&mut self, ep: usize) {
        if (self.enable & 1) == 0 || (self.epinen & (1 << ep)) == 0 || self.halted_epin[ep] != 0 {
            return;
        }
        let cnt = self.epin_maxcnt[ep].min(64);
        if cnt > 0 && self.epin_ptr[ep] != 0 {
            let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
            mb.push((self.epin_ptr[ep], BASE + 0x940, cnt as u8));
        }
        self.epin_amount[ep] = cnt;
        self.ev_started = 1;
        self.epstatus |= 1 << ep;
        self.ev_endepin[ep] = 1;
        if ep == 0 {
            self.ev_ep0datadone = 1;
            if (self.shorts & (1 << 2)) != 0 {
                // EP0DATADONE_EP0STATUS: auto-complete status stage
                self.epstatus |= 1 << 0;
            }
        } else {
            self.epdatastatus |= 1 << ep;
            self.ev_epdata = 1;
        }
    }

    fn start_epout(&mut self, ep: usize) {
        if (self.enable & 1) == 0 || (self.epouten & (1 << ep)) == 0 || self.halted_epout[ep] != 0 {
            return;
        }
        let cnt = self.epout_maxcnt[ep].min(self.size_epout[ep].min(64));
        if cnt > 0 && self.epout_ptr[ep] != 0 {
            for i in 0..cnt as usize {
                self.epout_stage[i] = self.host_rx.pop_front().unwrap_or(0);
            }
            let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
            mb.push((BASE + 0x900, self.epout_ptr[ep], cnt as u8));
        }
        self.epout_amount[ep] = cnt;
        self.size_epout[ep] = self.size_epout[ep].saturating_sub(cnt);
        self.ev_started = 1;
        self.epstatus |= 1 << (16 + ep);
        self.ev_endepout[ep] = 1;
        if ep == 0 {
            if (self.shorts & (1 << 3)) != 0 {
                // ENDEPOUT0_EP0STATUS
                self.epstatus |= 1 << 16;
                self.ev_ep0datadone = 1;
            }
            if (self.shorts & (1 << 4)) != 0 {
                // ENDEPOUT0_EP0RCVOUT
                self.ev_ep0datadone = 1;
            }
            if (self.shorts & (1 << 0)) != 0 && self.ev_ep0datadone != 0 && self.epin_maxcnt[0] > 0
            {
                // EP0DATADONE_STARTEPIN0
                self.start_epin(0);
            }
        }
    }

    fn apply_epstall(&mut self, val: u32) {
        self.epstall = val & 0x187;
        let ep = (self.epstall & 7) as usize;
        let is_in = (self.epstall & 0x80) != 0;
        let stall = if (self.epstall & 0x100) != 0 { 1 } else { 0 };
        if is_in {
            self.halted_epin[ep] = stall;
        } else {
            self.halted_epout[ep] = stall;
        }
    }
}

impl Peripheral for Nrf52Usbd {
    fn ranges(&self) -> &[Region] {
        &self.ranges
    }

    fn read(&mut self, addr: u32) -> Result<u8, BusError> {
        let off = addr.wrapping_sub(BASE);
        if (0x900..0x940).contains(&off) {
            return Ok(self.epout_stage[(off - 0x900) as usize]);
        }
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let word = match reg {
            0x100 => self.ev_usbreset,
            0x104 => self.ev_started,
            r if (0x108..0x128).contains(&r) => self.ev_endepin[((r - 0x108) / 4) as usize],
            0x128 => self.ev_ep0datadone,
            0x12C => self.ev_endisoin,
            r if (0x130..0x150).contains(&r) => self.ev_endepout[((r - 0x130) / 4) as usize],
            0x150 => self.ev_endisoout,
            0x154 => self.ev_sof,
            0x158 => self.ev_usbevent,
            0x15C => self.ev_ep0setup,
            0x160 => self.ev_epdata,
            0x200 => self.shorts,
            0x300 | 0x304 | 0x308 => self.inten,
            0x400 => self.eventcause,
            r if (0x420..0x440).contains(&r) => self.halted_epin[((r - 0x420) / 4) as usize],
            r if (0x444..0x464).contains(&r) => self.halted_epout[((r - 0x444) / 4) as usize],
            0x468 => self.epstatus,
            0x46C => self.epdatastatus,
            0x470 => self.usbaddr,
            r if (0x480..0x4A0).contains(&r) => u32::from(self.setup[((r - 0x480) / 4) as usize]),
            r if (0x4A0..0x4C0).contains(&r) => self.size_epout[((r - 0x4A0) / 4) as usize],
            0x500 => self.enable,
            0x504 => self.usbpullup,
            0x50C => self.dtoggle,
            0x510 => self.epinen,
            0x514 => self.epouten,
            0x520 => self.framecntr & 0x7FF,
            r if (0x600..0x6A0).contains(&r) => {
                let ep = ((r - 0x600) / 0x14) as usize;
                match (r - 0x600) % 0x14 {
                    0x00 => self.epin_ptr[ep],
                    0x04 => self.epin_maxcnt[ep],
                    0x08 => self.epin_amount[ep],
                    _ => 0,
                }
            }
            0x6A0 => self.isoin_ptr,
            0x6A4 => self.isoin_maxcnt,
            0x6A8 => self.isoin_amount,
            r if (0x700..0x7A0).contains(&r) => {
                let ep = ((r - 0x700) / 0x14) as usize;
                match (r - 0x700) % 0x14 {
                    0x00 => self.epout_ptr[ep],
                    0x04 => self.epout_maxcnt[ep],
                    0x08 => self.epout_amount[ep],
                    _ => 0,
                }
            }
            0x7A0 => self.isoout_ptr,
            0x7A4 => self.isoout_maxcnt,
            0x7A8 => self.isoout_amount,
            _ => 0,
        };
        Ok(((word >> shift) & 0xFF) as u8)
    }

    fn write(&mut self, addr: u32, val: u8) -> Result<(), BusError> {
        let off = addr.wrapping_sub(BASE);
        if (0x940..0x980).contains(&off) {
            self.epin_stage[(off - 0x940) as usize] = val;
            return Ok(());
        }
        let reg = off & !3;
        let shift = (off & 3) * 8;
        let lane = u32::from(val) << shift;
        match reg {
            r if (0x004..0x024).contains(&r) && shift == 0 && (val & 1) != 0 => {
                self.start_epin(((r - 0x004) / 4) as usize);
            }
            r if (0x028..0x048).contains(&r) && shift == 0 && (val & 1) != 0 => {
                self.start_epout(((r - 0x028) / 4) as usize);
            }
            0x024 if shift == 0 && (val & 1) != 0 => {
                // TASKS_STARTISOIN
                if (self.enable & 1) != 0 && (self.epinen & (1 << 8)) != 0 {
                    let cnt = self.isoin_maxcnt.min(64);
                    if cnt > 0 && self.isoin_ptr != 0 {
                        let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
                        mb.push((self.isoin_ptr, BASE + 0x940, cnt as u8));
                    }
                    self.isoin_amount = cnt;
                    self.ev_started = 1;
                    self.ev_endisoin = 1;
                }
            }
            0x048 if shift == 0 && (val & 1) != 0 => {
                // TASKS_STARTISOOUT
                if (self.enable & 1) != 0 && (self.epouten & (1 << 8)) != 0 {
                    let cnt = self.isoout_maxcnt.min(64);
                    if cnt > 0 && self.isoout_ptr != 0 {
                        for i in 0..cnt as usize {
                            self.epout_stage[i] = self.host_rx.pop_front().unwrap_or(0);
                        }
                        let mut mb = self.mailbox.lock().unwrap_or_else(|e| e.into_inner());
                        mb.push((BASE + 0x900, self.isoout_ptr, cnt as u8));
                    }
                    self.isoout_amount = cnt;
                    self.ev_started = 1;
                    self.ev_endisoout = 1;
                }
            }
            0x04C if shift == 0 && (val & 1) != 0 => {
                // TASKS_EP0RCVOUT
                self.ev_ep0datadone = 1;
                if (self.shorts & (1 << 1)) != 0 {
                    self.start_epout(0);
                } else if (self.shorts & (1 << 2)) != 0 {
                    self.epstatus |= 1 << 0;
                }
            }
            0x050 if shift == 0 && (val & 1) != 0 => {
                // TASKS_EP0STATUS completes status stage
                self.ev_ep0datadone = 1;
            }
            0x054 if shift == 0 && (val & 1) != 0 => {
                // TASKS_EP0STALL stalls EP0 IN & OUT
                self.halted_epin[0] = 1;
                self.halted_epout[0] = 1;
            }
            0x100 => self.ev_usbreset = merge_byte(self.ev_usbreset, val, shift) & 1,
            0x104 => self.ev_started = merge_byte(self.ev_started, val, shift) & 1,
            r if (0x108..0x128).contains(&r) => {
                let ep = ((r - 0x108) / 4) as usize;
                self.ev_endepin[ep] = merge_byte(self.ev_endepin[ep], val, shift) & 1;
            }
            0x128 => self.ev_ep0datadone = merge_byte(self.ev_ep0datadone, val, shift) & 1,
            0x12C => self.ev_endisoin = merge_byte(self.ev_endisoin, val, shift) & 1,
            r if (0x130..0x150).contains(&r) => {
                let ep = ((r - 0x130) / 4) as usize;
                self.ev_endepout[ep] = merge_byte(self.ev_endepout[ep], val, shift) & 1;
            }
            0x150 => self.ev_endisoout = merge_byte(self.ev_endisoout, val, shift) & 1,
            0x154 => self.ev_sof = merge_byte(self.ev_sof, val, shift) & 1,
            0x158 => self.ev_usbevent = merge_byte(self.ev_usbevent, val, shift) & 1,
            0x15C => self.ev_ep0setup = merge_byte(self.ev_ep0setup, val, shift) & 1,
            0x160 => self.ev_epdata = merge_byte(self.ev_epdata, val, shift) & 1,
            0x200 => self.shorts = merge_byte(self.shorts, val, shift) & 0x1F,
            0x300 => self.inten = merge_byte(self.inten, val, shift),
            0x304 => self.inten |= lane,
            0x308 => self.inten &= !lane,
            0x400 => self.eventcause &= !lane, // W1C
            0x468 => self.epstatus &= !lane,
            0x46C => self.epdatastatus &= !lane,
            // SIZE.EPOUT[0..7] (0x4A0..0x4BF) is read-only per nRF52840 SVD.
            0x500 => {
                let next = merge_byte(self.enable, val, shift) & 1;
                if next == 1 && self.enable == 0 {
                    self.eventcause |= 1 << 11; // READY
                    self.ev_usbevent = 1;
                }
                self.enable = next;
            }
            0x504 => {
                let next = merge_byte(self.usbpullup, val, shift) & 1;
                if next == 1 && self.usbpullup == 0 && self.enable == 1 {
                    // Host detects pull-up -> emits USBRESET + GET_DESCRIPTOR SETUP
                    self.ev_usbreset = 1;
                    self.setup = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00];
                    self.ev_ep0setup = 1;
                }
                self.usbpullup = next;
            }
            0x50C => self.dtoggle = merge_byte(self.dtoggle, val, shift) & 0x387,
            0x510 => self.epinen = merge_byte(self.epinen, val, shift) & 0x1FF,
            0x514 => self.epouten = merge_byte(self.epouten, val, shift) & 0x1FF,
            0x518 => {
                let next = merge_byte(self.epstall, val, shift);
                self.epstall = next & 0x187;
                if shift == 24 {
                    self.apply_epstall(self.epstall);
                }
            }
            0x6A0 => self.isoin_ptr = merge_byte(self.isoin_ptr, val, shift),
            0x6A4 => self.isoin_maxcnt = merge_byte(self.isoin_maxcnt, val, shift) & 0x3FF,
            0x7A0 => self.isoout_ptr = merge_byte(self.isoout_ptr, val, shift),
            0x7A4 => self.isoout_maxcnt = merge_byte(self.isoout_maxcnt, val, shift) & 0x3FF,
            r if (0x600..0x6A0).contains(&r) => {
                let ep = ((r - 0x600) / 0x14) as usize;
                match (r - 0x600) % 0x14 {
                    0x00 => self.epin_ptr[ep] = merge_byte(self.epin_ptr[ep], val, shift),
                    0x04 => {
                        self.epin_maxcnt[ep] = merge_byte(self.epin_maxcnt[ep], val, shift) & 0x7F
                    }
                    _ => {}
                }
            }
            r if (0x700..0x7A0).contains(&r) => {
                let ep = ((r - 0x700) / 0x14) as usize;
                match (r - 0x700) % 0x14 {
                    0x00 => self.epout_ptr[ep] = merge_byte(self.epout_ptr[ep], val, shift),
                    0x04 => {
                        self.epout_maxcnt[ep] = merge_byte(self.epout_maxcnt[ep], val, shift) & 0x7F
                    }
                    _ => {}
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusError> {
        if addr == BASE + 0x518 {
            self.apply_epstall(val);
            return Ok(());
        }
        let [b0, b1, b2, b3] = val.to_le_bytes();
        self.write(addr, b0)?;
        self.write(addr.wrapping_add(1), b1)?;
        self.write(addr.wrapping_add(2), b2)?;
        self.write(addr.wrapping_add(3), b3)
    }

    fn tick(&mut self, cycles: u64) {
        if self.enable == 0 || self.usbpullup == 0 {
            return;
        }
        // 1 ms SOF frame at 64 MHz = 64_000 cycles
        self.cycle_acc += cycles;
        while self.cycle_acc >= 64_000 {
            self.cycle_acc -= 64_000;
            self.framecntr = (self.framecntr + 1) & 0x7FF;
            self.ev_sof = 1;
        }
    }

    fn reset(&mut self) {
        let mb = self.mailbox.clone();
        *self = Self::new(mb);
    }

    fn name(&self) -> &'static str {
        "usbd"
    }

    fn drive_inputs(&mut self, value: u32) {
        self.host_rx.push_back((value & 0xFF) as u8);
        self.size_epout[1] = self.host_rx.len().min(64) as u32;
        self.epdatastatus |= 1 << 17; // EPOUT1 data ready
        self.ev_epdata = 1;
    }
}

impl InterruptSource for Nrf52Usbd {
    fn exception_number(&self) -> Option<u8> {
        Some(16 + 39) // IRQ 39 USBD
    }

    fn pending(&self) -> u32 {
        let mut raw = 0u32;
        if self.ev_usbreset != 0 {
            raw |= 1 << 0;
        }
        if self.ev_started != 0 {
            raw |= 1 << 1;
        }
        for i in 0..8 {
            if self.ev_endepin[i] != 0 {
                raw |= 1 << (2 + i);
            }
            if self.ev_endepout[i] != 0 {
                raw |= 1 << (12 + i);
            }
        }
        if self.ev_ep0datadone != 0 {
            raw |= 1 << 10;
        }
        if self.ev_endisoin != 0 {
            raw |= 1 << 11;
        }
        if self.ev_endisoout != 0 {
            raw |= 1 << 20;
        }
        if self.ev_sof != 0 {
            raw |= 1 << 21;
        }
        if self.ev_usbevent != 0 {
            raw |= 1 << 22;
        }
        if self.ev_ep0setup != 0 {
            raw |= 1 << 23;
        }
        if self.ev_epdata != 0 {
            raw |= 1 << 24;
        }
        u32::from((raw & self.inten) != 0)
    }
}
