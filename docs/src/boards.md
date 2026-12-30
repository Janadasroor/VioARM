# Boards

| Board | Core | Flash | RAM | Peripherals |
|---|---|---|---|---|
| stm32f103 | M3 | 64 KiB | 20 KiB | GPIO(A–G)+USART(1–3+4/5)+TIM(1–14)+ADC+SPI+I2C+CAN+DMA2+FSMC+USB — 51/51 closed |
| stm32f107 | M3 | 256 KiB | 64 KiB | +ETH+USB+CAN2 — 47/47 closed |
| stm32f407 | M4 | 1 MiB | 128 KiB+CCM | +FPU+DMA F4 paced (TIM/ADC/SPI/USART request lines) |
| stm32h743 | M7 | 2 MiB | DTCM 128 KiB + AXI 512 KiB + SRAM1–4 + BKPSRAM | +FPU-DP+SDRAM+QSPI+`DTCM = 128 KiB (0x20000)`+`AXI SRAM = 512 KiB (0x80000)`+`SRAM1–4` (128+128+32+64 KiB)+`BKPSRAM` (4 KiB)+FDCAN1+LPTIM1-5 |
| **577 Dnames** | M0/M3/M4/M7/M33 | 16K–4M | 4K–3M | **577 D-names (`all_per_dnames()`) vs 521 concrete board constructors (`all_boards()`)**: `48` `SVD` donors + removal deltas (`per_dname.rs`); `F2`/`F7`/`G0` `IROM1/IRAM1`, `H7` `DTCM`, `RCC` `HPRE/PPRE` → `APB` timer ratios, `FLASH` `WS` fetch stalls. Newer STM32 families also supported: `stm32c0`, `stm32l0`, `stm32l1`, `stm32wl`, `stm32wb`, `stm32mp1`. |
| tm4c123gh6pz | M4F | 256 KiB | 32 KiB | Tiva C 123 100-pin: `Udma` behavioral (mounted in `board.rs`, proven by `udma_tm4c129x.rs`; not latch-only), only `SYSEXC` non-behavioral (66/67; 3rd comparator + GPIO G/H/J/K + I2C4/5; T3 firmware-proven). D-name coverage: **52** `tm4c123*` (donor `gh6pz`: 28 dice) |
| tm4c123gh6zrb | M4F | 256 KiB | 32 KiB | Tiva C 123 BGA: `Udma` behavioral (mounted in `board.rs`, proven by `udma_tm4c129x.rs`; not latch-only), only `SYSEXC` non-behavioral (71/72; GPIO L/M/N/P/Q; T3 firmware-proven). D-name coverage: **52** `tm4c123*` (donor `gh6zrb`: 9 dice) |
| tm4c123gh6pm | M4F | 256 KiB | 32 KiB | Tiva C: `Udma` behavioral (mounted in `board.rs`, proven by `udma_tm4c129x.rs`; not latch-only), only `SYSEXC` non-behavioral (57/58; T3 firmware-proven: Dhrystone 9.124, CoreMark valid, e2e; `ti-roadmap.md` P3). D-name coverage: **52** `tm4c123*` (donors: `gh6pm`: 15, `gh6pz`: 28, `gh6zrb`: 9) |
| tm4c1294ncpdt | M4F | 1 MiB | 256 KiB | Tiva C 129: `Udma` behavioral (mounted in `board.rs`, proven by `udma_tm4c129x.rs`; not latch-only), only `SYSEXC` non-behavioral (63/64; T3 firmware-proven: Dhrystone 9.124, CoreMark valid, e2e; `ti-roadmap.md` 129 T3). D-name coverage: **20** `tm4c129*` (donor `1294ncpdt`: 1 die) |
| rp2040 / pico | M0+ | 2 MiB XIP (`0x1000_0000`) + 16 KiB BootROM (`0x0`) | 264 KiB | Raspberry Pi Pico: `SIO`/`IO_BANK0`/`PADS_BANK0`, atomic `+0x1000/+0x2000/+0x3000` aliases, `RESETS`/`XOSC`/`ROSC`/`PLL_SYS` (125 MHz)/`PLL_USB`/`CLOCKS`, PL011 `UART0/1`, PL022 `SPI0/1`, DW `I2C0/1`, 12-ch `DMA`, 64-bit `TIMER` + 4 alarms, `WATCHDOG`, calendar `RTC`, `SIO` `INTERP0/1`, 8-slice `PWM`, 12-bit 5-ch `ADC`. Pinned `pico-sdk 2.2.0` SVD; live SPICE co-sim (`test_rp2040_pico_cosim.py`, audited in `audits/rp2040.md`). |
| nrf52840 / nano33ble / feather_nrf52840 / nrf52840_dk | M4F | 1 MiB (`0x0`) + 2 MiB QSPI XIP (`0x1200_0000`) | 256 KiB | Nordic nRF52840 (64 MHz): `CLOCK`/`POWER`, `P0`/`P1`/`GPIOTE`, `UART0`/`UARTE0..1`, `SPIM0..3`/`TWIM0..1`, `QSPI` (2 MiB XIP + EasyDMA + `CINSTRCONF`), `COMP`/`LPCOMP`, `TEMP`, `PPI` (20 ch + 6 groups + 32 `FORK`), `WDT`, `FICR`, EasyDMA `SAADC`, `TIMER0..4`, EasyDMA `PWM0..3`, `RTC0..2`, `RNG`, `NVMC`. Pinned `nrfx v3.11.0` SVD; live SPICE co-sim (`test_nrf52840_cosim.py`, audited in `audits/nrf52840.md`). |
| ra4m1 / uno_r4 / uno_r4_minima / uno_r4_wifi | M4F | 256 KiB Code (`0x0`) + 8 KiB Data (`0x4010_0000`) | 32 KiB | Arduino UNO R4 / Renesas RA4M1 (48 MHz): `SYSTEM`/`MSTP`, `ICU` (`IELSR0..31` dynamic ELC → NVIC IRQ 0..31), `PORT0..9`/`PFS`/`PMISC`, `SCI0/1/2/9` UART, `SPI0..1`, `IIC0..1`, `AGT0..1`, `GPT320..321`/`GPT162..167` PWM, 14-bit `ADC140`, 12-bit `DAC12` (`A0`), `WDT`, `RTC`. Pinned `ArduinoCore-renesas 1.5.3` SVD; live SPICE co-sim (`test_ra4m1_uno_r4_cosim.py`, audited in `audits/ra4m1.md`). |
| tm4c129xnczad | M4F | 1 MiB | 256 KiB | Tiva C 129 maximal superset: `Udma` behavioral (mounted in `board.rs`, proven by `udma_tm4c129x.rs`; not latch-only), only `SYSEXC` non-behavioral (71/72; T3 firmware-proven with the same 129 ELFs, tick-identical). D-name coverage: **20** `tm4c129*` (donors: `1294ncpdt`: 1, `129xnczad`: 19) |
| stm32f207/f217 | M3 | 256K–1M | 64–128K | `F4`-gen set, no `FPU`, `ETH`/`DCMI` per die, paced DMA + `LPTIM1` |
| stm32f722/f746/f767/f730 | M7 | 256K–2M | 64–512K | `F4`-gen set, `QUADSPI`/`FMC` latch, `F730` own donor, paced DMA + `LPTIM1` |
| stm32g031/g081/g050/g061/g0c1 | M0+ | 16–512K | 4–144K | `G031` behaviors, `FLASH`/`I2C`/`EXTI`/`SYSCFG` latch, `G0` `RCC`, `FDCAN`-cut + `LPTIM` |
| stm32u535/u575/u5g9 | M33 | 128K–4M | 128K–3M | `GPIO`/`TIM`/`USART`/`RTC`/`RNG`/`CRC`/`WDG`/`FDCAN`-cut/`LPTIM` + behavioral `SPI`, `ADC`, `FLASH` (`FlashL4`), `Cache`, `Gpdma`, `I3c`, `Octospi`, `Pka`, `Otfdec` |
| stm32h503/h533/h563 | M33 | 128K–2M | 32–640K | same M33 behavioral set (`SPI`, `ADC`, `FlashL4`, `Cache`, `Gpdma`, `I3c`, `Octospi`, `Pka`, `Otfdec`, `LPTIM`), `H533` own donor (`_S` aliases) |
| stm32wba55 | M33 | 512K–1M | 128–512K | same M33 behavioral set + behavioral `Ble::new_wba()` (`PacketBehavior`) |
| stm32l552/l562 | M33 | 256–512K | 128–256K | same M33 behavioral set + `ADC` (plain names); `stm32l552` aliases the `stm32l562` donor with crypto blocks stripped (`AES`, `OTFDEC1`, `PKA`, `SEC_AES`, `SEC_OTFDEC1`, `SEC_PKA`) |

## Pin labels (`vioarm boards --pins`)

HIL wiring needs human pin names, not SVD windows:

```sh
vioarm boards --pins stm32f103   # one board
vioarm boards --pins all         # all 20 tables
```

Tables live in `vioarm-core/src/pins.rs` (`pin_labels`, `PIN_BOARDS`):
`stm32f103`, `stm32f107`, `stm32f407`, `stm32f401`, `stm32f072`,
`stm32f030`, `stm32f031`, `stm32f042`, `stm32f091`, `stm32f100`,
`stm32f101`, `stm32f102`, `stm32f105`, `stm32f303xe`, `stm32l476`,
`stm32g474xx`, `stm32h743`, `stm32u575`, `stm32wba55`, `stm32l552`. Each row is `PIN: FUNCTION` in
the default alternate-function mapping firmware actually uses
(`PA9: USART1_TX`, `PC13: GPIO_O`, …); the full AF matrix is explicitly
out of scope. Unknown boards error with the valid list. `vioarm docs
boards` points here.

## Phase 0 audit: per-board peripheral tiers (`boards-roadmap.md`)

Generated by `cargo run -p vioarm-core --example board_audit`: each
family board is built, its SVD table walked, and every bus window
classified by the mounted device — `behavioral` (hand-written device,
T2-or-better) vs `latch` (pure `NoBehavior` register file, T1).
System-block windows (`0xE000_0000+`: NVIC/SCB/SysTick) are `core`
modeled in the CPU, not on the bus. Variants (`stm32f030c6`, …)
delegate to their family constructor, so the 21 families below are the
complete behavioral picture (1,046 bus windows: **1,045 behavioral**,
1 latch, plus 60 core-owned — re-audited after the address-coverage
fix, which also closed shared-name `I2C` and sub-window `ETH`/`USB`
instances on their boards).

Caveats: `behavioral` includes handshake-only stubs (`LTDC`/`DMA2D`/
`BDMA`/`MDMA`/`SAI4`/`DFSDM`/`HRTIM` on `h743` and friends — IRQs
latch, data paths descoped); promoting those is Phase B work. The
`f0x*` generics are intentionally minimal SVD donor tables, not real
boards — the real F0 boards are `f030/f031/f042/f072/f091`.

| Board | Bus windows | Behavioral | Latch | Core |
|---|---|---|---|---|
| stm32f030 | 30 | 30 | 0 | 1 |
| stm32f031 | 27 | 27 | 0 | 1 |
| stm32f042 | 33 | 33 | 0 | 1 |
| stm32f072 | 42 | 42 | 0 | 1 |
| stm32f091 | 45 | 45 | 0 | 1 |
| stm32f0x0 | 36 | 36 | 0 | 3 |
| stm32f0x1 | 46 | 46 | 0 | 3 |
| stm32f0x2 | 41 | 41 | 0 | 3 |
| stm32f0x8 | 46 | 46 | 0 | 3 |
| stm32f0xx | 36 | 36 | 0 | 1 |
| stm32f100 | 46 | 46 | 0 | 2 |
| stm32f101 | 44 | 44 | 0 | 2 |
| stm32f102 | 23 | 23 | 0 | 2 |
| stm32f103 | 51 | 51 | 0 | 2 |
| stm32f105 | 43 | 43 | 0 | 2 |
| stm32f107 | 47 | 47 | 0 | 2 |
| stm32f303xe | 56 | 56 | 0 | 3 |
| stm32f407 | 82 | 82 | 0 | 9 |
| stm32g474xx | 82 | 82 | 0 | 9 |
| stm32h743 | 119 | 118 | 1 | 0 |
| stm32l476 | 71 | 71 | 0 | 9 |

Per-board detail (latch lists are the Phase C work items):

- `stm32f030` — **closed (Phase C): 30/30 behavioral, zero latch.** T3 (firmware-proven on this
   board): GPIO/USART/TIM/ADC (`chip_cmsis_500`); everything else T2, including direct-poke proofs
   (`f030_closeout.rs`) for GPIOD/F, USART2 loopback, SPI2 shift, I2C2 new-gen NACK, TIM6/14–17,
   RTC calendar + alarm A, Flash erase + program, and DBGMCU `IDCODE 0x10000444`. New models:
   `DBGMCU` (board-supplied `IDCODE`) and the I2C new-generation engine (also repairs F0 mounts
   elsewhere). Documented limits: UART/SPI/I2C DMA unwired on this density; I2C 10-bit/`RELOAD`/
   SMBus unmodeled; FSMC/SDIO absent from the die (not in table). Pins verified (`boards --pins
   stm32f030`: `PA9: USART1_TX`, `PA5: GPIO_O`, …).
- `stm32f031` — **closed (Phase C): 27/27 behavioral, zero latch.** No firmware touches this board
   yet, so all T2, including direct-poke proofs (`f031_closeout.rs`) for GPIOF, TIM3/14/16/17, RTC
   calendar + alarm A, TSC acquisition, CEC transmit-end, Flash erase + program, and DBGMCU
   `IDCODE 0x10000444`. New mounts reuse shared drivers (`TSC`/`CEC` handshake models,
   `tim15+` constructors from the f030 round). Documented limits: same F0 set as f030 (no DMA for
   UART/SPI/I2C, I2C 10-bit/`RELOAD`/SMBus unmodeled). Pins verified (`boards --pins stm32f031`:
   `PA9: USART1_TX`, `PB6/7: I2C1`, …).
- `stm32f042` — **closed (Phase C): 33/33 behavioral, zero latch.** T3 (firmware-proven on this
   board): COMP hysteresis (`comp_hyst.rs`); everything else T2, including 14 direct-poke proofs
   (`f042_closeout.rs`): GPIOC/F, USART2 loopback, SPI2 shift, ADC convert, DMA M2M, TIM3/14/16/17,
   RTC calendar + alarm, TSC acquisition, CEC transmit-end, CAN init + filter + injected RX, USB
   enumeration tick, Flash erase + program, DBGMCU `IDCODE 0x10000445` (`DEV_ID 0x445`), EXTI
   software interrupt (regression guard). No new
   models (shared drivers throughout; explicit USB latch replaced by `UsbFs`). Documented limits:
   same F0 set as f030/f031. Pins verified (`boards --pins stm32f042`: `PA9: USART1_TX`,
   `PA11/12: USB_DM/DP`, …).
- `stm32f072` — **closed (Phase C): 42/42 behavioral, zero latch.** T3 (firmware-proven on this
   board): CRC + DAC (`full_soc_gap_fill`), GPIO (`toggles_gpio`), SPI (`shifts_spi`); everything
   else T2, including 10 direct-poke proofs (`f072_closeout.rs`): USART4 loopback, ADC convert,
   TIM14–17, RTC calendar + alarm, CEC transmit-end, CAN init + filter + injected RX, USB
   enumeration tick, CRS sync-ok, Flash erase + program, DBGMCU `IDCODE 0x10000448`
   (`DEV_ID 0x448`). New work: `usart4_for` constructor (F0 names the 4th port `USART4`); also
   synced the dead `f0_full_board` template. Documented limits: same F0 set as f030–f042. Pins
   verified (`boards --pins stm32f072`: `PA9: USART1_TX`, `PA2/3: USART2`, …).
- `stm32f091` — **closed (Phase C): 45/45 behavioral, zero latch.** No firmware touches this board
   yet, so all T2, including 13 direct-poke proofs (`f091_closeout.rs`): GPIOE, USART3/4/6/7/8
   loopbacks, ADC convert, TIM6/7/14–17, RTC calendar + alarm, TSC acquisition, CAN init + filter +
   injected RX, USB enumeration tick, CRS sync-ok, Flash erase + program, DBGMCU `IDCODE 0x10000442`
   (`DEV_ID 0x442`), COMP output, EXTI software interrupt (regression guard). New work: `usart7_for`/`usart8_for` constructors (eight-port F0 parts).
   Documented limits: same F0 set as f030–f072. Pins verified (`boards --pins stm32f091`:
   `PA9: USART1_TX`, `PA11/12: USB_DM/DP`, …).
- `stm32f0x0` — **closed (Phase C): 36/36 behavioral, zero latch.** Generic donor table (no single
   silicon; intentionally minimal), so all T2 by construction, with 13 direct-poke proofs
   (`f0x0_closeout.rs`): GPIO C/D/F, USART2–6 loopbacks, SPI1 shift, I2C1 new-gen NACK, 8 timers,
   EXTI software interrupt, DMA1 M2M, ADC convert, PWR/CRC windows, RTC calendar + alarm, USB tick,
   Flash erase + program, DBGMCU placeholder `IDCODE`. New work: `usart5_for` constructor; removed a
   dead `SYSCFG_COMP` latch pin. No pin table (generics aren't headline boards).
- `stm32f0x1` — **closed (Phase C): 46/46 behavioral, zero latch.** Generic donor table (no single
   silicon; intentionally minimal), so all T2 by construction, with 19 direct-poke proofs
   (`f0x1_closeout.rs`): 6 GPIOs, 8 USART loopbacks, SPI1 shift, I2C1 new-gen NACK, 9 timers, EXTI
   software interrupt, DMA1 + DMA2 M2M, `SYSCFG_COMP` routing latch, ADC convert, DAC convert,
   PWR/CRC windows, RTC calendar + alarm, TSC acquisition, CEC transmit-end, CAN init + filter +
   injected RX, USB tick, CRS sync-ok, Flash erase + program, DBGMCU placeholder `IDCODE`.
   `SYSCFG_COMP` mounts through the `Syscfg` fallback (COMP CSR latches; unmodeled). No pin table
   (generics aren't headline boards).
- `stm32f0x2` — **closed (Phase C): 41/41 behavioral, zero latch.** Generic donor table (no single
   silicon; intentionally minimal), so all T2 by construction, with 19 direct-poke proofs
   (`f0x2_closeout.rs`): 6 GPIOs, 4 USART loopbacks, SPI1 shift, I2C1 new-gen NACK, 9 timers, EXTI
   software interrupt, DMA1 M2M, `SYSCFG_COMP` routing latch, ADC convert, DAC convert, PWR/CRC
   windows, RTC calendar + alarm, TSC acquisition, CEC transmit-end, CAN init + filter +
   injected RX, USB tick, CRS sync-ok, Flash erase + program, DBGMCU placeholder `IDCODE`. No pin
   table (generics aren't headline boards).
- `stm32f0x8` — **closed (Phase C): 46/46 behavioral, zero latch.** Generic donor table (layout
   identical to `f0x1`; no single silicon), so all T2 by construction, with 19 direct-poke proofs
   (`f0x8_closeout.rs`, mirroring `f0x1`). No pin table (generics aren't headline boards).
- `stm32f0xx` — **closed (Phase C): 36/36 behavioral, zero latch.** Generic donor table (no single
   silicon; intentionally minimal), so all T2 by construction, with 17 direct-poke proofs
   (`f0xx_closeout.rs`): 6 GPIOs, 2 USART loopbacks, SPI1 shift, I2C1 new-gen NACK, 8 timers, EXTI
   software interrupt, DMA M2M, SYSCFG routing latch, ADC convert, DAC convert, COMP output,
   PWR/CRC windows, RTC calendar + alarm, TSC acquisition, CEC transmit-end, Flash erase +
   program, DBGMCU placeholder `IDCODE`. No pin table (generics aren't headline boards).
- `stm32f100` — **closed (Phase C): 46/46 behavioral, zero latch.** No firmware touches this board
   yet, so all T2, including 10 direct-poke proofs (`f100_closeout.rs`): GPIOD–G, UART4/5 loopbacks,
   10 timers, I2C2 `AF`, SPI2/3 shift, DAC convert, F1-CEC handshake, BKP round-trip, DMA2 M2M,
   FSMC gating with DWT/SysTick reachability guards. New work: F1 `CEC` engine; `FSMC` control
   window trimmed to its register span (this table grants `0xfffff400`, which shadowed the core
   block). Documented limits: F1 `DBGMCU` unmodeled (core-owned window); UART4/5 CPU-only.
- `stm32f101` — **closed (Phase C): 44/44 behavioral, zero latch.** No firmware touches this board
   yet, so all T2, including 10 direct-poke proofs (`f101_closeout.rs`): GPIOD–G, UART4/5 loopbacks,
   9 timers, I2C2 `AF`, SPI2/3 shift, DAC convert, BKP round-trip, PWR/CRC windows, DMA2 M2M, FSMC
   gating with DWT/SysTick reachability guards. Documented limits: F1 `DBGMCU` unmodeled;
   UART4/5 CPU-only.
- `stm32f102` — **closed (Phase C): 23/23 behavioral, zero latch.** No firmware touches this board
   yet, so all T2, including 4 direct-poke proofs (`f102_closeout.rs`): GPIOD, DMA2 M2M, BKP
   round-trip + RTC config mode, PWR/CRC windows. Smallest table of the line (23 windows).
- `stm32f103` — **closed (Phase C): 51/51 behavioral, zero latch.** T3 (firmware-proven on this
   board): Dhrystone, CoreMark, SPI, USART1, ADC1, DAC, I2C1, DMA1, RTC/BKP, IWDG/WWDG; everything
   else T2, including direct-poke proofs (`f103_closeout.rs`) for GPIO D–G, UART4/5, TIM5/8–14
   (`TIM8_UP` on IRQ 44), DMA2, CAN (init + filter + injected RX), ADC3→DMA2 (exactly 1985 for
   1600 mV), FSMC bank gating, and USB-FS enumeration tick. Documented limits: UART4/5 CPU-only
   (no DMA on this density, like SPI2/3); DMA routes beyond TIM2-UP/ADC1/SPI1/ADC3 unwired; USB PMA
   transfers unmodeled and the vendored table lists only the WKUP IRQ; FSMC transfers/ECC
   unmodeled; CAN loopback/silent unmodeled. Memory stays medium-density (64 KiB/20 KiB) against
   the full 53-entry table.
- `stm32f105` — **closed (Phase C): 43/43 behavioral, zero latch.** T3 (firmware-proven on this
   board): CAN1 fabric arbitration (`fabric_uart_can.rs`); everything else T2, including 10
   direct-poke proofs (`f105_closeout.rs`): GPIOD/E, UART4/5 loopbacks, 5 timers, I2C1 `AF`, SPI2/3
   shift, ADC2 convert, DAC convert, BKP round-trip, USB-OTG-FS init path, PWR/CRC windows.
   Documented limits: UART4/5 CPU-only; USB host paths lib-proven (B1 on F4 tables). Pins verified
   (`boards --pins stm32f105`: `PA9: USART1_TX`, `PA11/12: USB_DM/DP`, …).
- `stm32f107` — **closed (Phase C): 47/47 behavioral, zero latch** (nothing to mount; the
   address-coverage re-audit credits the shared-name `I2Cx` and sub-window `ETH`/`USB_OTG` instances
   the name matcher missed). T3 (firmware-proven on this board): Embench-IoT 19/19 + TFLM
   `hello_world` (CPU), GPIO/USART1/TIM2 (`real_firmware` legs), USART1 + SPI (fabric ping-pong/pair
   with real C firmware), CAN (fabric arbitration + `RX0` ISR dispatch), ETH and USB_OTG_FS (ISR
   dispatch; data paths lib-proven on f107 tables). Everything else T2 on shared drivers. Pins
   verified (`boards --pins stm32f107`: `PA9: USART1_TX`, `PA11/12: USB_DM/DP`, …).
- `stm32f303xe` — **closed (Phase C): 56/56 behavioral, zero latch.** T3 (firmware-proven on this
   board): CRC + DAC1/2 (gap-fill), GPIO, plus GPIO/USART/TIM/ADC (`chip_cmsis_500`); everything
   else T2, including 7 direct-poke proofs (`f303xe_closeout.rs`): GPIOG/H, UART4/5 loopbacks, RTC
   calendar + alarm, SPI3/4 + I2Sext shift, I2C3 new-gen NACK, ADC3 convert + `ADC3_4` common,
   Flash erase + program (2 KiB pages). New work: `adc34_common_for` fallback, `Spi::spi_for`
   (I2Sext windows), `ADC3`/`4` joined to the common state. Documented limits: I2S protocol,
   UART4/5 DMA. Pins verified (`boards --pins stm32f303xe`).
- `stm32f407` — **closed (Phase C): 82/82 behavioral, zero latch.** T3 (firmware-proven on this
   board): GPIO/USART/TIM2, `ADC1_2` interrupt conversion, Flash programming, DMA M2M, USB host
   HID (`usb_host_hid_split.rs`); everything else T2, including 11 direct-poke proofs
   (`f407_closeout.rs`): GPIOF–K, UART7/8 loopbacks, 8 timers, RNG stream, DCMI capture, FSMC
   gating, LTDC reload, SHA-1 vector, SPI4–6 + I2Sext shift, SAI1 FIFO, CRYP AES-128-ECB vector.
   New work: F4 `CRYP` AES engine (shared FIPS core; TDES/DES/GCM documented unmodeled),
   `uart7/8_for` constructors, `SAI1` via the shared SAI engine. Documented limits: UART7/8
   CPU-only; F1 `DBGMCU` unmodeled. Pins verified (`boards --pins stm32f407`).
- `stm32g474xx` — **closed (Phase C): 82/82 behavioral, zero latch.** No firmware aboard so
  all T2, including 8 direct-poke proofs (`g474_closeout.rs`): FDCAN1/2/3 loopback round-trips
  over the shared message RAM, CORDIC cos60/sin60, FMAC FIR moving average, TAMP backup +
  tamper-wipe, UCPD frame send + drain, GPIOA `BSRR`. New models: integer `CORDIC` (circular +
  hyperbolic q31), `FMAC` FIR/IIR polling filter, `TAMP` (backup domain survives reset),
  `UCPD` PD message engine, `FdcanCut::fdcan3_for`; plus a real cross-instance find —
  controllers sharing one `FdcanMailbox` stole each other's results, now tagged by owner
  (`FDCAN1` worked alone and masked it; `FDCAN2/3` proved it). Mount notes: message RAM is
  CMSIS `SRAMCAN_BASE 0x4000A400` with the HAL 848-byte per-instance stride (the SVD's
  duplicate `FDCAN` window there is shadowed by the RAM attach); the tables' G4 FDCAN1/2/3
  carry every register the cut engine touches. Documented limits: CORDIC sqrt/ln, FMAC DMA,
  UCPD Type-C analog state machine, FDCAN bit-timing/error-frames unmodeled.
- `stm32h743` — **closed (Phase C): 118/119 behavioral, one documented latch.** T3:
  ETH checksum/MMC (`eth_h7_echo.rs`), USB host (`usb_host_enumeration.rs`), FDCAN full loopback
  (`fdcan_boards.rs`); everything else T2, including 8 direct-poke proofs (`h743_closeout.rs`):
  RTC calendar + alarm A, UART4/5/7/8 CPU loopbacks, SYSCFG comp-cell `READY`, Flash bank-1
  program + sector erase, 3 delay-block `LNGF` reports, CCU calibration walk + watchdog,
  DBGMCU `IDC 0x10006450`. New models: H7 `SYSCFG` (comp-cell `EN→READY` timing),
  `FlashH7` (dual-bank unlock/program/sector-erase over the shared gate, per-bank `EOP`/
  `WRPERR` attribution; bank 2 stays locked — the table marks `KEYR2` read-only),
  `DLYB`×3 (`LNGF` = enabled path), `CAN_CCU` (`CALS` walk per HAL state encodings,
  calibration watchdog, W1C `IR`), H7 `DBGMCU` (`DEV_ID 0x450`); shared mounts for new-gen
  `RTC` (PRLH gate retired), `UART4`/`5`/`7`/`8`, `Flash` name fallback. Documented limits:
  `AXI` a proven latch (`axi_latch_is_complete`: whole-window reachability,
  ID resets, RO rejection, issuing/QoS program/readback — interconnect
  issuing/QoS tuning, no firmware-observable dynamics —
  T2 by the contract-driver rule); option-byte reload, WPSN protection, flash CRC/ECC,
  OTP, CALS counters, DLYB phase granularity unmodeled.
- `stm32l476` — **closed (Phase C): 71/71 behavioral, zero latch.** No firmware aboard so
  all T2, including 14 direct-poke proofs (`l476_closeout.rs`): GPIOF/G/H `BSRR`, UART4 CPU
  loopback, SPI1 shift, I2C1 NACK, ADC1 conversion, DAC1 hold, DMA1 M2M, RTC calendar + alarm,
  LCD enable + update handshake, firewall arm + freeze, CAN1 filter + RX, Flash page-erase +
  program, TSC acquisition, RNG stream. New models: L4 `FLASH` (own offsets, `PNB`/`BKER`
  page erase, bank mass; table-reset `LOCK` re-lock hazard fixed like F4), `LCD` (segment
  RAM, `UDD`/`UDR` handshake, `FCRSF` sync, `SOF` ticks), `FIREWALL` (segment descriptors
  freeze at `FPA` arm); `Dfsdm::new_for_name`, `SWPMI1` fallback; shared mounts throughout
  (DMA1/2 on the request fabric, ADC1–3 joined to `ADC_Common`, SAI1/2, LPTIM1/2, OTG_FS,
  QUADSPI, FMC, DCMI, CAN1, SDMMC1, VREFBUF, CRS, OPAMP, TSC, COMP, RNG). Documented
  limits: ADC/DAC/serial DMA unwired (CPU-only); option bytes, PCROP, flash ECC, LCD blink
  timing, firewall violation trapping unmodeled.
