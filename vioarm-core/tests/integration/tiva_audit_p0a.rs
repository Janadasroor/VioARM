//! Regression tests for TI Tiva C (TM4C123 & TM4C129) P0a audit fixes:
//! - TM4C129 `SYSCTL` `PR*` (`0xA00..0xA9C`) read-only mirror of `RCGC* & PP* & !SR*`
//! - TM4C129 `EEPROM` 6 KB (96 blocks × 16 words, `EESIZE=0x0060_0600`, `EEHIDE0..2`) vs TM4C123 2 KB
//! - Package-specific `DID1` & `PP*` across `tm4c123gh6pm` (`0xA1`), `pz` (`0xC1`), `zrb` (`0xE3`),
//!   `tm4c1294ncpdt` (`0x1F`), and `tm4c129xnczad` (`0x32`, `PPGPIO=0x3_FFFF`, `PPLCD=1`, `PPOWIRE=1`)
//! - Per-pin NVIC IRQs on `GPIOP` and `GPIOQ` (pins `0..7` route to distinct vectors)

use vioarm_core::board;
use vioarm_core::device::svd::tm4c123gh6zrb::Tm4c123gh6zrb;
use vioarm_core::device::svd::tm4c1294ncpdt::Tm4c1294ncpdt;
use vioarm_core::device::ti::gpio::Gpio;
use vioarm_core::device::{InterruptSource, Peripheral};
use vioarm_core::mem::Bus;

const SYSCTL: u32 = 0x400F_E000;
const EEPROM: u32 = 0x400A_F000;

#[test]
fn tm4c129_sysctl_pr_mirrors_rcgc_and_is_read_only() {
    let mut mem = board::tm4c1294ncpdt();

    // Initially PRUART (0xA18) and PRGPIO (0xA08) are 0.
    assert_eq!(mem.read_word(SYSCTL + 0xA18).unwrap(), 0);
    assert_eq!(mem.read_word(SYSCTL + 0xA08).unwrap(), 0);

    // Enabling RCGCUART bit 0 & bit 3 mirrors into PRUART; writes to PRUART are ignored.
    mem.write_word(SYSCTL + 0x618, 0x09).unwrap();
    assert_eq!(mem.read_word(SYSCTL + 0xA18).unwrap(), 0x09);
    mem.write_word(SYSCTL + 0xA18, 0x00).unwrap();
    assert_eq!(
        mem.read_word(SYSCTL + 0xA18).unwrap(),
        0x09,
        "PRUART must stay RO"
    );

    // Holding UART0 in reset via SRUART clears PRUART bit 0 until released.
    mem.write_word(SYSCTL + 0x518, 0x01).unwrap();
    assert_eq!(mem.read_word(SYSCTL + 0xA18).unwrap(), 0x08);
    mem.write_word(SYSCTL + 0x518, 0x00).unwrap();
    assert_eq!(mem.read_word(SYSCTL + 0xA18).unwrap(), 0x09);
}

#[test]
fn tiva_package_did1_and_pp_capabilities() {
    let mut pm = board::tm4c123gh6pm();
    assert_eq!(pm.read_word(SYSCTL + 0x004).unwrap(), 0x10A1_606E);
    assert_eq!(pm.read_word(SYSCTL + 0x308).unwrap(), 0x0000_003F);
    assert_eq!(pm.read_word(SYSCTL + 0x320).unwrap(), 0x0000_000F);

    let mut pz = board::tm4c123gh6pz();
    assert_eq!(pz.read_word(SYSCTL + 0x004).unwrap(), 0x10C1_606E);
    assert_eq!(pz.read_word(SYSCTL + 0x308).unwrap(), 0x0000_03FF);
    assert_eq!(pz.read_word(SYSCTL + 0x320).unwrap(), 0x0000_003F);

    let mut zrb = board::tm4c123gh6zrb();
    assert_eq!(zrb.read_word(SYSCTL + 0x004).unwrap(), 0x10E3_606E);
    assert_eq!(zrb.read_word(SYSCTL + 0x308).unwrap(), 0x0000_7FFF);
    assert_eq!(zrb.read_word(SYSCTL + 0x320).unwrap(), 0x0000_003F);

    let mut t1294 = board::tm4c1294ncpdt();
    assert_eq!(t1294.read_word(SYSCTL + 0x004).unwrap(), 0x101F_C06E);
    assert_eq!(t1294.read_word(SYSCTL + 0x308).unwrap(), 0x0000_7FFF);
    assert_eq!(t1294.read_word(SYSCTL + 0x390).unwrap(), 0);
    assert_eq!(t1294.read_word(SYSCTL + 0x398).unwrap(), 0);

    let mut t129x = board::tm4c129xnczad();
    assert_eq!(t129x.read_word(SYSCTL + 0x004).unwrap(), 0x1032_E06E);
    assert_eq!(t129x.read_word(SYSCTL + 0x308).unwrap(), 0x0003_FFFF);
    assert_eq!(t129x.read_word(SYSCTL + 0x390).unwrap(), 1);
    assert_eq!(t129x.read_word(SYSCTL + 0x398).unwrap(), 1);
}

#[test]
fn tm4c129_eeprom_is_6kb_96_blocks_with_eehide1_and_eehide2() {
    let mut mem = board::tm4c1294ncpdt();

    // EESIZE@0x000 = 96 blocks (0x60) / 1536 words (0x600).
    assert_eq!(mem.read_word(EEPROM).unwrap(), 0x0060_0600);

    // Program block 95 (last block of 6 KB), offset 15.
    mem.write_word(EEPROM + 0x004, 95).unwrap(); // EEBLOCK = 95
    mem.write_word(EEPROM + 0x008, 15).unwrap(); // EEOFFSET = 15
    mem.write_word(EEPROM + 0x010, 0xCAFE_1294).unwrap(); // EERDWR
    assert_eq!(mem.read_word(EEPROM + 0x018).unwrap(), 0, "EEDONE ok");
    assert_eq!(mem.read_word(EEPROM + 0x010).unwrap(), 0xCAFE_1294);

    // Hide block 95 via EEHIDE2@0x058 bit 31 (64 + 31 = 95) -> reads erased & write fails NOPERM.
    mem.write_word(EEPROM + 0x058, 1 << 31).unwrap();
    assert_eq!(mem.read_word(EEPROM + 0x010).unwrap(), 0xFFFF_FFFF);
    mem.write_word(EEPROM + 0x010, 0x1111_2222).unwrap();
    assert_ne!(mem.read_word(EEPROM + 0x018).unwrap() & (1 << 4), 0);
}

#[test]
fn tiva_gpiop_and_gpioq_route_per_pin_irqs() {
    // TM4C1294 GPIOP (IRQs 76..83 -> exceptions 92..99).
    let shared = Gpio::new_shared();
    let mut gp = Gpio::for_aperture::<Tm4c1294ncpdt>("GPIOP", "GPIOP", shared);
    assert_eq!(gp.lines(), 0xFF);
    assert_eq!(gp.exception_for_line(0), Some(16 + 76));
    assert_eq!(gp.exception_for_line(5), Some(16 + 81));
    assert_eq!(gp.exception_for_line(7), Some(16 + 83));

    // Unmask pin 5 (IM@0x410), enable rising edge (IEV@0x40C), drive pin 5 high.
    let base = gp.ranges()[0].base;
    gp.write(base + 0x40C, 1 << 5).unwrap();
    gp.write(base + 0x410, 1 << 5).unwrap();
    gp.drive_inputs(1 << 5);
    assert_eq!(gp.pending(), 1 << 5);

    // TM4C123GH6ZRB GPIOQ (IRQs 124..131 -> exceptions 140..147).
    let shared_q = Gpio::new_shared();
    let gq = Gpio::for_aperture::<Tm4c123gh6zrb>("GPIOQ", "GPIOQ", shared_q);
    assert_eq!(gq.lines(), 0xFF);
    assert_eq!(gq.exception_for_line(0), Some(16 + 124));
    assert_eq!(gq.exception_for_line(7), Some(16 + 131));
}
