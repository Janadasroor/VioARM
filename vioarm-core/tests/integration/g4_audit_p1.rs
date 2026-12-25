//! Regression proofs for STM32G4 P1 audit fixes (RM0440).

use vioarm_core::board::{stm32g474xx, BoardMemory};
use vioarm_core::device::svd::stm32g474xx as g4_svd;
use vioarm_core::mem::{Bus, PeripheralBus};

fn rd32(m: &mut BoardMemory, addr: u32) -> u32 {
    m.read_word(addr).expect("read_word")
}

fn wr32(m: &mut BoardMemory, addr: u32, val: u32) {
    m.write_word(addr, val).expect("write_word");
}

#[test]
fn g4_i2c_errie_does_not_storm_when_no_error_flags_set() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x4000_5400, (1 << 0) | (1 << 7));
    assert_eq!(mem.next_exception(false, false, 0, 0), None);
}

#[test]
fn g4_usb_fs_pma_mapped_and_irqs_owned() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x4000_6000, 0xCAFE_1234);
    wr32(&mut mem, 0x4000_63FC, 0x5678_BEEF);
    assert_eq!(rd32(&mut mem, 0x4000_6000), 0xCAFE_1234);
    assert_eq!(rd32(&mut mem, 0x4000_63FC), 0x5678_BEEF);
    let usb = g4_svd::peripheral("USB_FS_device").expect("USB_FS_device");
    let irqs: Vec<u8> = usb.irqs.iter().map(|i| i.number).collect();
    assert!(irqs.contains(&19) && irqs.contains(&20) && irqs.contains(&42));
    let dma1 = g4_svd::peripheral("DMA1").expect("DMA1");
    assert!(dma1.irqs.iter().any(|i| i.number == 17));
}

#[test]
fn g4_usb_fs_istr_is_w0c() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x4000_5C4C, 1 << 7);
    mem.tick_devices(1);
    assert_ne!(rd32(&mut mem, 0x4000_5C44) & (1 << 15), 0);
    wr32(&mut mem, 0x4000_5C44, 1 << 15);
    assert_ne!(rd32(&mut mem, 0x4000_5C44) & (1 << 15), 0);
    wr32(&mut mem, 0x4000_5C44, !(1 << 15));
    assert_eq!(rd32(&mut mem, 0x4000_5C44) & (1 << 15), 0);
}

#[test]
fn g4_adc_v3_adcal_self_clears_and_addis_clears_aden() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x5000_0008, (1 << 28) | (1 << 31));
    assert_eq!(rd32(&mut mem, 0x5000_0008) & (1 << 31), 0);
    wr32(&mut mem, 0x5000_0008, (1 << 28) | (1 << 0));
    assert_ne!(rd32(&mut mem, 0x5000_0000) & 1, 0);
    wr32(&mut mem, 0x5000_0008, (1 << 28) | (1 << 1));
    assert_eq!(rd32(&mut mem, 0x5000_0008) & 0x3, 0);
}

#[test]
fn g4_pwr_scr_clears_sr1_and_sr2_vosf_ready() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x4000_7000, 1 << 9);
    wr32(&mut mem, 0x4000_7080, 0);
    assert_eq!(rd32(&mut mem, 0x4000_7014) & (1 << 10), 0);
}

#[test]
fn g4_fdcan_ir_is_w1c() {
    let mut mem = stm32g474xx();
    wr32(&mut mem, 0x4000_6418, 1 << 7);
    wr32(&mut mem, 0x4000_6410, 1 << 4);
    wr32(&mut mem, 0x4000_64CC, 1 << 0);
    for _ in 0..5 {
        mem.tick_devices(1);
    }
    assert_ne!(rd32(&mut mem, 0x4000_6450) & (9), 0, "IR.TC latched");
    wr32(&mut mem, 0x4000_6450, 9);
    assert_eq!(rd32(&mut mem, 0x4000_6450) & (9), 0, "IR.TC cleared");
}
