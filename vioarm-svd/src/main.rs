#![warn(missing_docs)]
//! `vioarm-svd`: turn a CMSIS `*.svd` device description into the register
//! tables `vioarm-core` consumes.
//!
//! Defaults point at the workspace's STM32F103 pack; pass two paths to emit a
//! different device to a different output file.

use vioarm_svd::{emit, svd};

use std::env;
use std::fs;

const DEFAULT_SVD: &str = "packs/Keil.STM32F1xx_DFP/SVD/STM32F103xx.svd";
const DEFAULT_OUT: &str = "vioarm-svd-tables/src/stm32f103.rs";

fn main() {
    let args: Vec<String> = env::args().collect();
    let (svd_path, out_path) = match args.as_slice() {
        [_] | [] => (DEFAULT_SVD, DEFAULT_OUT),
        [_, svd, out] => (svd.as_str(), out.as_str()),
        [_, ..] => {
            eprintln!("usage: vioarm-svd [<svd> <out.rs>]");
            std::process::exit(1);
        }
    };

    let xml = fs::read_to_string(svd_path)
        .unwrap_or_else(|e| die(&format!("cannot read {svd_path}: {e}")));
    let model = svd::parse(&xml).unwrap_or_else(|e| die(&e.to_string()));
    let code = emit::emit(&model, svd_path, out_path);
    fs::write(out_path, code).unwrap_or_else(|e| die(&format!("cannot write {out_path}: {e}")));

    let periphs = model.peripherals.len();
    let regs: usize = model.peripherals.iter().map(|p| p.registers.len()).sum();
    let fields: usize = model
        .peripherals
        .iter()
        .flat_map(|p| p.registers.iter())
        .map(|r| r.fields.len())
        .sum();
    println!(
        "wrote {out_path}: {periphs} peripherals, {regs} registers, {fields} fields (device {})",
        model.device
    );
}

fn die(msg: &str) -> ! {
    eprintln!("error: {msg}");
    std::process::exit(1);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every committed table must regenerate byte-for-byte from its SVD
    /// source. This is the codegen-hardening invariant: the generator is
    /// deterministic (no timestamps, no map iteration order leaking through),
    /// and the checked-in tables stay in lockstep with the packs. A drift here
    /// means the tables were hand-edited or `emit` gained nondeterminism.
    ///
    /// The leading `//!` doc header embeds the exact CLI `source`/`out` path
    /// strings it was produced with (which legitimately differ between
    /// machines and invocations), so comparison starts at the `use super::`
    /// import that opens the actual table.
    #[test]
    fn committed_tables_regenerate_identically() {
        let workspace = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .expect("vioarm-svd should sit one level under the workspace root");
        let pairs: &[(&str, &str)] = &[
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F030.svd",
                "vioarm-svd-tables/src/stm32f030.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F031x.svd",
                "vioarm-svd-tables/src/stm32f031.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F042x.svd",
                "vioarm-svd-tables/src/stm32f042.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/SVD/STM32F072x.svd",
                "vioarm-svd-tables/src/stm32f072.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F091x.svd",
                "vioarm-svd-tables/src/stm32f091.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F0x0.svd",
                "vioarm-svd-tables/src/stm32f0x0.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F0x1.svd",
                "vioarm-svd-tables/src/stm32f0x1.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F0x2.svd",
                "vioarm-svd-tables/src/stm32f0x2.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F0x8.svd",
                "vioarm-svd-tables/src/stm32f0x8.rs",
            ),
            (
                "packs/Keil.STM32F0xx_DFP/CMSIS/SVD/STM32F0xx.svd",
                "vioarm-svd-tables/src/stm32f0xx.rs",
            ),
            (
                "packs/Keil.STM32F1xx_DFP/SVD/STM32F100xx.svd",
                "vioarm-svd-tables/src/stm32f100.rs",
            ),
            (
                "packs/Keil.STM32F1xx_DFP/SVD/STM32F101xx.svd",
                "vioarm-svd-tables/src/stm32f101.rs",
            ),
            (
                "packs/Keil.STM32F1xx_DFP/SVD/STM32F102xx.svd",
                "vioarm-svd-tables/src/stm32f102.rs",
            ),
            (
                "packs/Keil.STM32F1xx_DFP/SVD/STM32F103xx.svd",
                "vioarm-svd-tables/src/stm32f103.rs",
            ),
            (
                "packs/Keil.STM32F1xx_DFP/SVD/STM32F105xx.svd",
                "vioarm-svd-tables/src/stm32f105.rs",
            ),
            (
                "packs/Keil.STM32F1xx_DFP/SVD/STM32F107xx.svd",
                "vioarm-svd-tables/src/stm32f107.rs",
            ),
            (
                "packs/Keil.STM32F3xx_DFP/SVD/STM32F303xE.svd",
                "vioarm-svd-tables/src/stm32f303xe.rs",
            ),
            (
                "packs/Keil.STM32F4xx_DFP/SVD/STM32F407.svd",
                "vioarm-svd-tables/src/stm32f407.rs",
            ),
            (
                "packs/Keil.STM32L4xx_DFP/SVD/STM32L476.svd",
                "vioarm-svd-tables/src/stm32l476.rs",
            ),
            (
                "packs/Keil.STM32G4xx_DFP/SVD/STM32G474xx.svd",
                "vioarm-svd-tables/src/stm32g474xx.rs",
            ),
            (
                "packs/Keil.STM32H7xx_DFP/SVD/STM32H743.svd",
                "vioarm-svd-tables/src/stm32h743.rs",
            ),
            (
                "packs/Keil.STM32F2xx_DFP/CMSIS/SVD/STM32F207.svd",
                "vioarm-svd-tables/src/stm32f207.rs",
            ),
            (
                "packs/Keil.STM32F2xx_DFP/CMSIS/SVD/STM32F217.svd",
                "vioarm-svd-tables/src/stm32f217.rs",
            ),
            (
                "packs/Keil.STM32F7xx_DFP/CMSIS/SVD/STM32F722.svd",
                "vioarm-svd-tables/src/stm32f722.rs",
            ),
            (
                "packs/Keil.STM32F7xx_DFP/CMSIS/SVD/STM32F730.svd",
                "vioarm-svd-tables/src/stm32f730.rs",
            ),
            (
                "packs/Keil.STM32F7xx_DFP/CMSIS/SVD/STM32F746.svd",
                "vioarm-svd-tables/src/stm32f746.rs",
            ),
            (
                "packs/Keil.STM32F7xx_DFP/CMSIS/SVD/STM32F767.svd",
                "vioarm-svd-tables/src/stm32f767.rs",
            ),
            (
                "packs/Keil.STM32G0xx_DFP/CMSIS/SVD/STM32G031.svd",
                "vioarm-svd-tables/src/stm32g031.rs",
            ),
            (
                "packs/Keil.STM32G0xx_DFP/CMSIS/SVD/STM32G050.svd",
                "vioarm-svd-tables/src/stm32g050.rs",
            ),
            (
                "packs/Keil.STM32G0xx_DFP/CMSIS/SVD/STM32G061.svd",
                "vioarm-svd-tables/src/stm32g061.rs",
            ),
            (
                "packs/Keil.STM32G0xx_DFP/CMSIS/SVD/STM32G081.svd",
                "vioarm-svd-tables/src/stm32g081.rs",
            ),
            (
                "packs/Keil.STM32G0xx_DFP/CMSIS/SVD/STM32G0C1.svd",
                "vioarm-svd-tables/src/stm32g0c1.rs",
            ),
            (
                "packs/Keil.STM32U5xx_DFP/CMSIS/SVD/STM32U535.svd",
                "vioarm-svd-tables/src/stm32u535.rs",
            ),
            (
                "packs/Keil.STM32U5xx_DFP/CMSIS/SVD/STM32U575.svd",
                "vioarm-svd-tables/src/stm32u575.rs",
            ),
            (
                "packs/Keil.STM32U5xx_DFP/CMSIS/SVD/STM32U5G9.svd",
                "vioarm-svd-tables/src/stm32u5g9.rs",
            ),
            (
                "packs/Keil.STM32H5xx_DFP/CMSIS/SVD/STM32H503.svd",
                "vioarm-svd-tables/src/stm32h503.rs",
            ),
            (
                "packs/Keil.STM32H5xx_DFP/CMSIS/SVD/STM32H533.svd",
                "vioarm-svd-tables/src/stm32h533.rs",
            ),
            (
                "packs/Keil.STM32H5xx_DFP/CMSIS/SVD/STM32H563.svd",
                "vioarm-svd-tables/src/stm32h563.rs",
            ),
            (
                "packs/Keil.STM32WBAxx_DFP/CMSIS/SVD/STM32WBA55.svd",
                "vioarm-svd-tables/src/stm32wba55.rs",
            ),
            (
                "packs/Keil.STM32L5xx_DFP/CMSIS/SVD/STM32L562.svd",
                "vioarm-svd-tables/src/stm32l562.rs",
            ),
            (
                "packs/Keil.TM4C_DFP/SVD/TM4C123/TM4C123GH6PM.svd",
                "vioarm-svd-tables/src/tm4c123gh6pm.rs",
            ),
            (
                "packs/Keil.TM4C_DFP/SVD/TM4C123/TM4C123GH6PZ.svd",
                "vioarm-svd-tables/src/tm4c123gh6pz.rs",
            ),
            (
                "packs/Keil.TM4C_DFP/SVD/TM4C123/TM4C123GH6ZRB.svd",
                "vioarm-svd-tables/src/tm4c123gh6zrb.rs",
            ),
            (
                "packs/Keil.TM4C_DFP/SVD/TM4C129/TM4C1294NCPDT.svd",
                "vioarm-svd-tables/src/tm4c1294ncpdt.rs",
            ),
            (
                "packs/Keil.TM4C_DFP/SVD/TM4C129/TM4C129XNCZAD.svd",
                "vioarm-svd-tables/src/tm4c129xnczad.rs",
            ),
            (
                "packs/RaspberryPi.RP2040_DFP/SVD/RP2040.svd",
                "vioarm-svd-tables/src/rp2040.rs",
            ),
            (
                "packs/RaspberryPi.RP2350_DFP/SVD/RP2350.svd",
                "vioarm-svd-tables/src/rp2350.rs",
            ),
            (
                "packs/NordicSemiconductor.nRF52840_DFP/SVD/nrf52840.svd",
                "vioarm-svd-tables/src/nrf52840.rs",
            ),
            (
                "packs/Renesas.RA4M1_DFP/SVD/R7FA4M1AB.svd",
                "vioarm-svd-tables/src/ra4m1.rs",
            ),
        ];
        // Strict mode (`VIOARM_REQUIRE_PACKS`, set by `cargo xtask packs
        // --verify`) turns a missing pack from a skip into a failure, so the
        // verify gate can never go vacuous-green with `checked 0`.
        let strict = std::env::var_os("VIOARM_REQUIRE_PACKS").is_some();
        let mut checked = 0;
        for (svd_rel, out_rel) in pairs {
            let svd_path = workspace.join(svd_rel);
            let out_path = workspace.join(out_rel);
            // Packs are gitignored: on machines without them (CI) skip the
            // pair instead of failing; `xtask packs --fetch` restores it.
            if !svd_path.is_file() {
                if strict {
                    panic!("{svd_rel}: packs not vendored here (VIOARM_REQUIRE_PACKS is set)");
                }
                eprintln!("skipping {svd_rel}: packs not vendored here");
                continue;
            }
            checked += 1;
            let xml = fs::read_to_string(&svd_path)
                .unwrap_or_else(|e| panic!("cannot read {}: {e}", svd_path.display()));
            let model =
                svd::parse(&xml).unwrap_or_else(|e| panic!("parse {}: {e}", svd_path.display()));
            let generated = emit::emit(&model, svd_rel, out_rel);
            let committed = fs::read_to_string(&out_path)
                .unwrap_or_else(|e| panic!("cannot read {}: {e}", out_path.display()));
            let generated_body = table_body(&generated);
            let committed_body = table_body(&committed);
            assert_eq!(
                generated_body,
                committed_body,
                "{out_rel} is stale: regenerate it with `cargo run -p vioarm-svd -- {svd_rel} {out_rel}`"
            );
        }
        eprintln!("checked {checked} committed tables against packs");
        if strict {
            assert_eq!(
                checked,
                pairs.len(),
                "VIOARM_REQUIRE_PACKS: expected every pair checked"
            );
        }
    }

    /// Strip the `//!` header so the regenerated table can be compared with a
    /// committed one regardless of the path strings the header embeds.
    fn table_body(src: &str) -> &str {
        let marker = "use super::{Access, Device, FieldDef, IrqDef, PeripheralDef, RegisterDef};";
        src.split_once(marker).map_or(src, |(_, body)| body)
    }
}
