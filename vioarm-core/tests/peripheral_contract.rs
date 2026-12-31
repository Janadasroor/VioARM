//! Branch 4 (QUALITY-ROADMAP): Shared Peripheral Conformance Contract across
//! all 6 supported MCU families (STM32 F1/F4/H7, RP2040, RP2350, nRF52840,
//! Renesas RA4M1, TI TM4C123).
//!
//! Verifies:
//! 1. Post-reset disabled peripherals stay silent (no spurious IRQs across 500 ticks).
//! 2. Out-of-window / unmapped addresses fail closed without panicking.
//! 3. `reset_devices()` restores SCB/NVIC state, bumps `config_epoch`, and
//!    returns the board to a clean silent state.
//! 4. Standalone peripheral `Device` implementations honor out-of-window error
//!    handling, disabled gating, and clean `reset()`.

use vioarm_core::board::{self, BoardMemory};
use vioarm_core::device::gpio::Gpio;
use vioarm_core::device::stm32::timer::Timer;
use vioarm_core::device::systick::SysTick;
use vioarm_core::device::InterruptSource;
use vioarm_core::mem::{Bus, PeripheralBus};

fn assert_board_contract(name: &str, mut mem: BoardMemory) {
    // 1. Fresh board after reset_devices(): ticking 500 cycles with all
    //    peripherals at reset state must not raise any spurious exception.
    mem.reset_devices();
    for _ in 0..500 {
        mem.tick_devices(1);
        assert_eq!(
            mem.next_exception(false, false, 0, 0),
            None,
            "{name}: spurious exception while all peripherals are disabled at reset"
        );
    }

    // 2. Unmapped / reserved addresses outside peripheral windows fail closed.
    assert!(
        mem.read(0x5FFF_FFFC).is_err(),
        "{name}: unmapped 0x5FFF_FFFC must return Err"
    );
    assert!(
        mem.write(0x5FFF_FFFC, 0xAA).is_err(),
        "{name}: write to unmapped 0x5FFF_FFFC must return Err"
    );

    // 3. Mutate SCB VTOR + NVIC ISER0/ISPR0, tick, then reset_devices().
    let e0 = mem.config_epoch();
    mem.write_word(0xE000_ED08, 0x0000_0400).unwrap(); // VTOR
    mem.write_word(0xE000_E100, 0x0000_000F).unwrap(); // NVIC ISER0
    mem.write_word(0xE000_E200, 0x0000_0003).unwrap(); // NVIC ISPR0
    mem.tick_devices(16);

    mem.reset_devices();
    assert!(
        mem.config_epoch() > e0,
        "{name}: reset_devices() must bump config_epoch"
    );
    assert_eq!(
        mem.read_word(0xE000_ED08).unwrap(),
        0,
        "{name}: VTOR not cleared by reset_devices()"
    );
    assert_eq!(
        mem.read_word(0xE000_E100).unwrap(),
        0,
        "{name}: NVIC ISER0 not cleared by reset_devices()"
    );
    assert_eq!(
        mem.read_word(0xE000_E200).unwrap(),
        0,
        "{name}: NVIC ISPR0 not cleared by reset_devices()"
    );

    // 4. Silence holds after reset as well.
    for _ in 0..200 {
        mem.tick_devices(1);
        assert_eq!(
            mem.next_exception(false, false, 0, 0),
            None,
            "{name}: spurious exception after reset_devices()"
        );
    }
}

fn assert_device_contract<D: InterruptSource>(name: &str, dev: &mut D) {
    let ranges = dev.ranges().to_vec();
    assert!(
        !ranges.is_empty(),
        "{name}: device must advertise >= 1 range"
    );
    let first = ranges[0];

    // Out-of-window probes strictly below and above the first window (if unmapped).
    if first.base >= 4 {
        let probe_lo = first.base - 4;
        if !ranges.iter().any(|r| r.contains(probe_lo)) {
            assert!(
                dev.read(probe_lo).is_err(),
                "{name}: out-of-window read at {probe_lo:#x} must fail closed"
            );
            assert!(
                dev.write(probe_lo, 0x5A).is_err(),
                "{name}: out-of-window write at {probe_lo:#x} must fail closed"
            );
        }
    }
    let probe_hi = first.base.saturating_add(first.len).saturating_add(0x1000);
    if !ranges.iter().any(|r| r.contains(probe_hi)) {
        assert!(
            dev.read(probe_hi).is_err(),
            "{name}: out-of-window read at {probe_hi:#x} must fail closed"
        );
        assert!(
            dev.write(probe_hi, 0x5A).is_err(),
            "{name}: out-of-window write at {probe_hi:#x} must fail closed"
        );
    }

    // Mutate state before reset to prove reset() actually clears active state.
    let _ = dev.write(first.base, 0xFF);
    dev.tick(10);

    // Reset device raises no pending IRQ over 200 ticks.
    dev.reset();
    for _ in 0..200 {
        dev.tick(1);
        assert_eq!(
            dev.pending(),
            0,
            "{name}: disabled device raised spurious IRQ"
        );
    }
}

#[test]
fn all_six_mcu_families_honor_board_peripheral_contract() {
    assert_board_contract("stm32f103", board::stm32f103());
    assert_board_contract("stm32f407", board::stm32f407());
    assert_board_contract("stm32h743", board::stm32h743());
    assert_board_contract("rp2040", board::rp2040());
    assert_board_contract("rp2350", board::rp2350());
    assert_board_contract("nrf52840", board::nrf52840());
    assert_board_contract("uno_r4_minima (ra4m1)", board::uno_r4_minima());
    assert_board_contract("tm4c123gh6pm", board::tm4c123gh6pm());
}

#[test]
fn standalone_devices_honor_device_contract() {
    assert_device_contract("Gpio", &mut Gpio::at(0x4001_0800));
    assert_device_contract("SysTick", &mut SysTick::new());
    assert_device_contract("Stm32Timer(tim2)", &mut Timer::tim2());
}
