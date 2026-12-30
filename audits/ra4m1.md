# Renesas RA4M1 (`R7FA4M1AB`) audit: core, serial & ICU peripherals (RA4M1 HM Rev 1.00)

Source SVD: `packs/Renesas.RA4M1_DFP/SVD/R7FA4M1AB.svd` (`arduino/ArduinoCore-renesas 1.5.3`, SHA-256 `16fa81c1541e01835142a65295a9ecc14d1983c0e40fb39da8eb01e80daa9059`).
Date: 2026-12-30. Status legend: `[ ]` open, `[x]` fixed + regression-tested.

## SYSTEM (`vioarm-core/src/device/ra4m1/system.rs`, HM §9 / §13)

- [x] `system.rs` `PRCR` (`0x3FE`, 16-bit): previously committed `PRC[3,1,0]` on the low-byte write before checking `PRKEY == 0xA5` on the high byte (`0x3FF`); fixed to latch the low byte and update `PRCR` only when `PRKEY == 0xA5` — **P0 wrong-behavior**.
- [x] Note: `SCKDIVCR` initializes to `0x0000_0000` (48 MHz HOCO / 1, matching Arduino UNO R4 post-bootloader state) so bare-metal sketches run at 48 MHz out of reset; writes to `SCKDIVCR` and `SCKSCR` dynamically update `ClockState`.

## GPIO (`vioarm-core/src/device/ra4m1/gpio.rs`, HM §19)

- [x] `gpio.rs` `PCNTR4` (`0x0C`: `EOSR[15:0]` / `EORR[31:16]`) and `PCNTR2.EIDR[31:16]`: previously unmodeled; implemented event output data state (`eodr`) and reflected it in `PCNTR2[31:16]` — **P1 missing-behavior**.

## GPT & AGT (`vioarm-core/src/device/ra4m1/timers.rs`, HM §§22, 24)

- [x] `timers.rs` `GPT` `GTBER` (`0x40`) buffer transfer (`GTPBR -> GTPR` when `PR[17:16] != 0`, `GTCCRC -> GTCCRA` when `CCRA[17:16/1:0] != 0`, `GTCCRE -> GTCCRB` when `CCRB[3:2] != 0`) on counter overflow: previously omitted, required by Arduino UNO R4 `analogWrite()` glitch-free PWM updates — **P1 missing-behavior**.
- [x] `timers.rs` `GPT` `GTWP` (`0x00`): checked `PRKEY == 0xA5` on byte 1 (`shift == 8`) before updating `WP` — **P1 wrong-behavior**.
- [x] `timers.rs` `AGT0/1` & `GPT0..7`: wired underflow (`AGT0_INT = 0x1E`, `AGT1_INT = 0x21`) and overflow/compare-A (`GPTn_OVF`, `GPTn_CCMPA`) events into `ICU` (`IELSR0..31`) — **P1 missing-behavior**.

## ADC140 & DAC12 (`vioarm-core/src/device/ra4m1/analog.rs`, HM §§35, 36)

- [x] `analog.rs` `ADC140`: wired scan-complete event `ADC0_SCAN_END = 0x29` into `ICU` and added `ADTSDR` (`0x01A`) temperature sensor readback — **P1 missing-behavior**.

## ICU, SPI0..1, IIC0..1 (`icu.rs`, `spi.rs`, `iic.rs`, HM §§13, 30, 32)

- [x] `icu.rs` (`ICU`, `0x4000_6000`): 32 programmable `IELSR0..31` slots mapping ELC event IDs (`0x01..0xFF`) to NVIC IRQ 0..31 (`lines() = 0xFFFF_FFFF`), `IR` W0C clearing, `IRQCR0..15`, `NMIER`/`NMISR`/`NMICLR`, `DELSR0..3`, `SELSR0`, `WUPEN`.
- [x] `spi.rs` (`SPI0` `0x4007_2000`, `SPI1` `0x4007_2100`): `SPCR`, `SPPCR` (`SPLP`/`SPLP2` loopback), `SPSR` (`SPRF`/`SPTEF`), `SPDR` (16/32-bit), `SPDCR`, `SPCMD0`, host TX/RX, and `ICU` event firing (`SPI0_RXI/TXI/IDLE`, `SPI1_RXI/TXI/IDLE`).
- [x] `iic.rs` (`IIC0` `0x4005_3000`, `IIC1` `0x4005_3100`): `ICCR1`/`ICCR2` master `START`/`RESTART`/`STOP` state machine, `ICSR2` (`TDRE`/`TEND`/`RDRF`/`START`/`STOP`), `ICDRT`/`ICDRR`, and `ICU` event firing (`IIC0/1` `RXI`/`TXI`/`TEI`/`ERI`).

## DMAC0..3 (`vioarm-core/src/device/ra4m1/dmac.rs`, RA4M1 HM §17)

- [x] `dmac.rs` Repeat (`DMTMD.MD = 1`) and Block (`MD = 2`) modes with `DMCRB` count and `DTS` (`0 = dst`, `1 = src`) address reload: previously only Normal mode (`MD = 0`) executed — **P0 missing-behavior**.

## Patch 82 — Deep 6-Track Audit Fixes (3 P0, 12 P1 + 1 XSPICE Shim P1)

- **[P0] `ICU` ELC event codes (`icu.rs`)**: Aligned all 16 `IIC0/1`, `GPT0..7`, and `SPI0/1` ELC event codes with official Renesas FSP `bsp_elc.h`.
- **[P0] `GPT.GTBER` bit layout (`timers.rs`)**: Fixed `BD[1:0]` buffer-disable gating and `CCRA[17:16]`/`CCRB[19:18]`/`PR[21:20]` transfer selectors.
- **[P0] `PORT0..9` 16-bit aliases & `[P1]` `PFS_HA`/`PFS_BY` (`device.rs`, `mem/system.rs`, `ra4m1/gpio.rs`)**: Added width-aware `Peripheral::read_u16/write_u16/read_u32/write_u32` dispatch so 16-bit `PODR/PDR/EIDR/PIDR/PORR/POSR/EORR/EOSR` and `PmnPFS_HA`/`PmnPFS_BY` coexist cleanly with 32-bit `PCNTR1..4`/`PmnPFS`.
- **[P1] `SYSTEM`/`MSTP`/`GPT`/`AGT`/`WDT`/`RTC`/`SPI`/`ADC140` & XSPICE Shim**: Enforced `PRCR` (`PRC0`/`PRC1` shared with `MSTP`) and `GPT.GTWP`; fixed `RSTSR1`/`GTST` W0C and `RSTSR2.CWSF` W1S; scoped `AGTMR2.CKS` to `TCK=4|6` and gated `TCMAF`/`TCMBF` on `AGTCMSR`; added `WDT` window check (`REFEF`) + write-once lock; implemented `RTC` day→month→year leap-year & 12h/24h rollover; fixed 16-bit `SPI.SPDR_HA` writes; upgraded `ADC140` to native 14-bit precision; rejected `> MAX_PINS` overflow in `vioarm_xspice_shim.c`.

## Patch 83 — 8-Track Deep Audit Fixes (3 P0, Core P1s)

- **[P0] `SYSTEM::reset()` & `MSTP::reset()` (`system.rs`)**: Preserved and cleared the shared `Arc<AtomicU16>` `PRCR` handle across reset so `PRC1` write protection remains coupled to `MSTPCRB/C/D`.
- **[P0] `RTC.RHRCNT` 12-hour rollover (`wdt_rtc.rs`)**: Fixed 12-hour AM/PM toggle and day carry to fire on `11 -> 12` (`11:59 PM -> 12:00 AM` + day++), and preserved bit 6 (`PM`) in `RHRCNT` writes (`& 0x7F`).
- **[P1] `WDT`/`GPIO`/`PFS`/`AGT`/`GPT`/`SCI`/`SPI`/`IIC`/`DMAC`**: Removed premature `cfg_locked` on `WDTCR+1`; added `P300PFS`/`P914PFS`/`P915PFS` reset defaults, `PORT` `eodr` reset & `PCNTR4` readback, coherent `PFS::write_u16` at `lane == 0`, `AGT` multi-period wrapped compare checks, `GPT.GTBER` double-buffer + `CCRSWT`, `SCI` `FCR.TFRST/RFRST`, `SPI` `SPDCR.SPRDTD`, per-bit `IIC.ICIER` ERI gating, and `DMAC` `DMOFR`/`DTS==2`/`DMREQ.CLRS`/`DMCRAH`.
