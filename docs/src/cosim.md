# Co-simulation

VioARM couples to **VioMATRIXC** (the ngspice fork) for real-time mixed-signal
SPICE co-simulation: firmware PWM driving nonlinear `IRFZ44N`/`IRLZ44N` VDMOS
and `2N2222`/`2N3906` BJT stages, multi-channel ADC capture of analog nodes,
dual-DAC synthesis into active filters, and `vioarm_vdd` hardware brown-out
reset (BOR) recovery. SPICE owns virtual time; VioARM advances incrementally
in lockstep with dynamic CPU clock changes (e.g. `8 MHz HSI ↔ 72 MHz PLL`).

## Architecture

Three layers, each with a single responsibility:

- **`vioarm-cosim` (Rust, C ABI, `libvioarm_cosim.so`):** Exposes 41 `extern "C"`
  functions (`vioarm-cosim/include/vioarm_cosim.h`) for instance creation,
  `.bin`/`.hex`/`.elf` loading (including STM32 CubeIDE `0x0800_0000` boot-alias
  mapping), time stepping, digital pins, 32-channel ADC injection (`0..32`;
  note: the XSPICE shim exposes `vioarm_adc0..15`, `NUM_ADC_CH = 16`),
  dual-channel DAC readout (`0..=1`), VDD brown-out control, snapshots, and
  introspection. Status codes: `0` ok, `1` halted, `2` breakpoint, `< 0` error
  (detail in `vioarm_cosim_last_error`).
- **`vioarm-cosim/shim/vioarm_xspice_shim.c` (`libvioarm_xspice_shim.so`):**
  Thin XSPICE `d_cosim` + `viospice_jit` V2 bridge. Integrates MCU simulated
  time incrementally across SPICE steps (`delta_cycles / hz_before`, resyncing
  on mid-step PLL/BOR clock transitions), auto-scales `fast_quantum` above
  16 MHz, maps arbitrary `PA0;PB1;...` input/output/inout pin lists, and holds
  per-instance `cached_dac` state in `ShimCtx`.
- **VioMATRIXC XSPICE codemodels (`analog.cm`, `digital.cm`):**
  - `d_cosim` drives digital MCU pins (`STRONG` vs `HI-Z`).
  - `viospice_jit` resolves `vioarm_adc0..15` (node volts → millivolts),
    `vioarm_dac0..1` (held DAC voltage), and `vioarm_vdd` (rail voltage →
    hysteretic BOR reset below ~2.0 V, release above ~2.1 V).

Units: volts on the SPICE wire, millivolts at the C ABI seam.

## Netlist Authoring

```spice
* Digital MCU pins via XSPICE d_cosim
.model mcu d_cosim(
+  simulation="./libvioarm_xspice_shim.so"
+  lib_args=["stm32f103" "/path/to/fw.hex" "PA0" "PA1;PA2"]
+  delay=1n)
a_mcu [d_in0] [d_out0 d_out1] null mcu

* Analog ADC, DAC, and VDD brown-out bridges via viospice_jit
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_sense] v_adc0_mon jit_adc0
a_dac0 [0]       v_dac0     jit_dac0
a_vdd  [v_vdd]   v_vdd_mon  jit_vdd
```

- Load `analog.cm` and `digital.cm` via `spinit` (`SPICE_SCRIPTS`) before
  circuit parsing (never post-parse inside `.control`).
- Firmware can be CubeIDE `.hex` or `.elf` linked at `0x0800_0000` (auto-aliased
  to `0x0`) or raw `.bin`.
- External SPICE ADC injection locks out internal DAC→ADC loopback so the
  external analog network always owns the ADC node.
- Set `VIOMATRIXC_ROOT` if your VioMATRIXC checkout is not a sibling directory
  of VioARM, and `VIOARM_OUT_DIR` to override default `/tmp/...` plot outputs.

## Test Suites & Standalone Projects

All canonical runners live under `vioarm-cosim/shim/` (separate from the
legacy `cosim/tests/run.py` C++ shim runner):

- **300-Example Catalog (`examples_100/run_all_300.py`):** 14 domain suites
  (`suite_01_power_supply.py` .. `suite_14_robotics_aero_test.py`), 300/300
  examples using bare-metal STM32F103 hardware peripherals (`TIM2` IRQ/PWM,
  `DMA1_CH1` circular ADC, `EXTI0` IRQ, `WFI`, 72 MHz PLL) and nonlinear SPICE
  models (`IRFZ44N`/`IRLZ44N` VDMOS, `2N2222`/`2N3906` BJTs, Schottky/Zener/TVS
  clamps, Sallen-Key filters, `VSWITCH`).
- **13 Standalone Flagship Projects (`projects/proj1` .. `proj13`):**
  1. `proj1_stm32f4_buck.py` — STM32F4 closed-loop 20 kHz buck converter
  2. `proj2_stm32g4_boost.py` — STM32G4 closed-loop boost converter
  3. `proj3_tm4c123_motor.py` — TI TM4C123 DC motor speed controller
  4. `proj4_stm32h7_3phase.py` — STM32H7 3-phase VDMOS inverter
  5. `proj5_stm32u5_led_driver.py` — STM32U5 constant-current buck LED driver
  6. `proj6_stm32l4_charger.py` — STM32L4 CC/CV Li-Ion charger with BOR
  7. `proj7_stm32_oscilloscope.py` — 72 MHz STM32F103 hardware oscilloscope
  8. `proj8_stm32_buck_boost.py` — 72 MHz synchronous buck-boost SMPS
  9. `proj9_stm32_3ph_bldc.py` — 72 MHz 3-phase SVPWM BLDC inverter (`< 1 µs` EXTI0 OC trip)
  10. `proj10_stm32_lcr_meter.py` — 72 MHz precision LCR / impedance meter
  11. `proj11_stm32_audio_eq.py` — 72 MHz Q14 biquad audio EQ & soft-knee limiter
  12. `proj12_stm32_ev_bms.py` — 72 MHz EV 4-cell active-balancing BMS (`< 1 µs` SC trip)
  13. `proj13_stm32_engine_ecu.py` — 72 MHz automotive engine ECU (6-1 CKP, ignition, peak-and-hold injector, load-dump TVS)
- **Full-Stack & Benchmarks:** `run_cosim_tests.py` (7 core checks),
  `run_full_stack_cosim.py` (23 MCU families + 7 cross-family analog ADC checks),
  `test_cubeide_hex_multich.py`, `test_mosfet_inverter.py`,
  `bench_production_72mhz.py`, and `examples/run_all_examples.py`.

## Troubleshooting

- **Convergence failures:** Adjust SPICE solver tolerances (`reltol`, `trtol`,
  `uic`) or snubbers/ESR on switching nodes — never paper over SPICE instability
  on the digital side.
- **`d_cosim failed to load`:** Verify `libvioarm_xspice_shim.so` and
  `libvioarm_cosim.so` resolve via `ldd` (and `LD_LIBRARY_PATH` points at
  `target/release`).
- **Invalid pin specs:** `Cosim_setup` rejects malformed pin tokens in
  `lib_args` instead of silently shifting SPICE node indices.

## Non-STM32 Board Co-Simulation (RP2040, nRF52840, RA4M1)

Live ELF and Intel HEX VioMATRIXC SPICE co-simulation tests are included in `vioarm-cosim/shim/`:

- **Raspberry Pi Pico (`rp2040` / `pico`)** — `test_rp2040_pico_cosim.py`: 125 MHz `PLL_SYS`, `ADC0` (`vioarm_adc0`) → 20 kHz `PWM` (`PA0`/`GP0`) → RC low-pass filter + `GP25` onboard LED (`PB9`). Pin mapping: `PA0..15 = GP0..15`, `PB0..13 = GP16..29`.
- **Nordic nRF52840 (`nrf52840` / `nano33ble` / `feather_nrf52840` / `nrf52840_dk`)** — `test_nrf52840_cosim.py`: 64 MHz `HFXO`, `TIMER0` 100 µs ISR + `WFI`, EasyDMA `SAADC` (`AIN0`/`vioarm_adc0`) → EasyDMA `PWM0` (`PA0`/`P0.00`) → RC filter + `P0.13` (`PA13`) & `P1.15` (`PC15`) LEDs. Pin mapping: `PA = P0.0..15`, `PB = P0.16..31`, `PC = P1.0..15`.
- **Arduino UNO R4 (`ra4m1` / `uno_r4` / `uno_r4_minima` / `uno_r4_wifi`)** — `test_ra4m1_uno_r4_cosim.py`: 48 MHz `HOCO`, SysTick 100 µs ISR + `WFI`, 14-bit `ADC140` (`AN000`/`vioarm_adc0`) → `GPT320` 20 kHz PWM (`PB7`/`P107`/`D6`) → RC filter + `D13`/`P111` (`PB11`) LED + 12-bit `DAC12` (`A0`/`P014`/`vioarm_dac0`). Pin mapping: `PA = PORT0`, `PB = PORT1`, `PC = PORT3`, `PD = PORT4`.
