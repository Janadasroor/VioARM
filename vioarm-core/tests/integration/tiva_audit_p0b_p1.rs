//! Regression tests for TI Tiva C (TM4C123 & TM4C129) P0b/P1 audit fixes:
//! - `COMP` `ACMPPP@0xFC0` reports 2 comparators (`0x0003_0003`) on `tm4c123gh6pm` and
//!   3 comparators (`0x0007_0007`) on `tm4c123gh6pz`, `tm4c123gh6zrb`, `tm4c1294ncpdt`, `tm4c129xnczad`
//! - `PWM` `ENUPD@0x28` supports full 32-bit word reads and writes across all 4 byte lanes (`0x28..0x2C`)
//! - `SYSCTL129` `CAN0PDS/MPC` (`0x298/0x29C`) and `CAN1PDS/MPC` (`0x2A0/0x2A4`) answer without `Reserved`

use vioarm_core::board;
use vioarm_core::mem::Bus;

const SYSCTL: u32 = 0x400F_E000;
const COMP: u32 = 0x4003_C000;
const PWM0: u32 = 0x4002_8000;

#[test]
fn tiva_comp_acmppp_reports_2_on_pm_and_3_on_pz_zrb_129() {
    let mut pm = board::tm4c123gh6pm();
    assert_eq!(pm.read_word(COMP + 0xFC0).unwrap(), 0x0003_0003);

    for mut mem in [
        board::tm4c123gh6pz(),
        board::tm4c123gh6zrb(),
        board::tm4c1294ncpdt(),
        board::tm4c129xnczad(),
    ] {
        assert_eq!(mem.read_word(COMP + 0xFC0).unwrap(), 0x0007_0007);
    }
}

#[test]
fn tiva_pwm_enupd_supports_full_32bit_word_access() {
    for mut mem in [board::tm4c123gh6pm(), board::tm4c1294ncpdt()] {
        mem.write_word(PWM0 + 0x28, 0xAAAA_5555).unwrap();
        assert_eq!(mem.read_word(PWM0 + 0x28).unwrap(), 0xAAAA_5555);
    }
}

#[test]
fn tm4c129_sysctl_can_pds_and_mpc_registers_answer() {
    for mut mem in [board::tm4c1294ncpdt(), board::tm4c129xnczad()] {
        // CAN0PDS@0x298 and CAN1PDS@0x2A0 are RO 0x3F.
        assert_eq!(mem.read_word(SYSCTL + 0x298).unwrap(), 0x3F);
        assert_eq!(mem.read_word(SYSCTL + 0x2A0).unwrap(), 0x3F);
        mem.write_word(SYSCTL + 0x298, 0).unwrap();
        assert_eq!(mem.read_word(SYSCTL + 0x298).unwrap(), 0x3F);

        // CAN0MPC@0x29C and CAN1MPC@0x2A4 reset to 0x3 and are RW.
        assert_eq!(mem.read_word(SYSCTL + 0x29C).unwrap(), 0x3);
        assert_eq!(mem.read_word(SYSCTL + 0x2A4).unwrap(), 0x3);
        mem.write_word(SYSCTL + 0x29C, 0x1).unwrap();
        mem.write_word(SYSCTL + 0x2A4, 0x2).unwrap();
        assert_eq!(mem.read_word(SYSCTL + 0x29C).unwrap(), 0x1);
        assert_eq!(mem.read_word(SYSCTL + 0x2A4).unwrap(), 0x2);
    }
}
