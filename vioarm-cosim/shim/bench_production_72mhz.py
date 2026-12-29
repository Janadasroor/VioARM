#!/usr/bin/env python3
"""Production-Scale 72 MHz STM32F103 PLL + TIM1/TIM2 + DMA1 + IRFZ44N VDMOS Benchmark.

Compiles `fw/stm32f103_72mhz_prod.c` to a real CubeIDE 0x0800_0000 `.hex` file
and runs 3 controlled 40 ms (2 full 50 Hz AC cycles) benchmarks to isolate the
exact real-world bottleneck breakdown:
  - Run A: VioARM standalone via libvioarm_cosim.so (72 MHz PLL, 2.88M cycles, DMA1 + TIM1/TIM2)
  - Run B: VioARM + Idealized SPICE H-bridge (`SW` switches, 40 ms)
  - Run C: VioARM + Real Nonlinear 4x IRFZ44N VDMOS MOSFET H-bridge (40 ms + 2x load step @ 20 ms)
"""
from __future__ import annotations

import ctypes
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

SHIM_DIR = Path(__file__).resolve().parent
FW_DIR = SHIM_DIR / "fw"
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[2]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
COSIM_SO = _VIOARM_ROOT / "target/release/libvioarm_cosim.so"
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
WORK = Path("/tmp/vioarm_prod_72mhz_bench")


def compile_hex() -> tuple[Path, Path]:
    WORK.mkdir(parents=True, exist_ok=True)
    elf = WORK / "stm32f103_72mhz_prod.elf"
    hex_path = WORK / "stm32f103_72mhz_prod.hex"
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m3",
            "-mthumb",
            "-O2",
            "-Wall",
            "-Wextra",
            "-ffreestanding",
            "-nostdlib",
            f"-T{FW_DIR / 'stm32f103_0800.ld'}",
            str(FW_DIR / "stm32f103_72mhz_prod.c"),
            "-o",
            str(elf),
        ],
        check=True,
    )
    subprocess.run(
        ["arm-none-eabi-objcopy", "-O", "ihex", str(elf), str(hex_path)],
        check=True,
    )
    header = hex_path.read_text().splitlines()[0].strip()
    assert header == ":020000040800F2", f"Unexpected HEX header: {header!r}"
    return elf, hex_path


def bench_standalone(hex_path: Path, sim_s: float = 0.040) -> dict:
    lib = ctypes.CDLL(str(COSIM_SO))
    lib.vioarm_cosim_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_uint32, ctypes.c_uint32]
    lib.vioarm_cosim_create.restype = ctypes.c_void_p
    lib.vioarm_cosim_cpu_hz.argtypes = [ctypes.c_void_p]
    lib.vioarm_cosim_cpu_hz.restype = ctypes.c_uint32
    lib.vioarm_cosim_get_cycles.argtypes = [ctypes.c_void_p]
    lib.vioarm_cosim_get_cycles.restype = ctypes.c_uint64
    lib.vioarm_cosim_step_duration.argtypes = [ctypes.c_void_p, ctypes.c_double]
    lib.vioarm_cosim_step_duration.restype = ctypes.c_int32
    lib.vioarm_cosim_set_external_voltage.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_double]
    lib.vioarm_cosim_destroy.argtypes = [ctypes.c_void_p]

    data = hex_path.read_bytes()
    t_load0 = time.perf_counter()
    h = lib.vioarm_cosim_create(b"stm32f103", data, len(data), 1, 0)  # VIOARM_FW_HEX = 1
    load_ms = (time.perf_counter() - t_load0) * 1e3
    assert h, "vioarm_cosim_create failed"

    hz_boot = lib.vioarm_cosim_cpu_hz(h)
    lib.vioarm_cosim_set_external_voltage(h, 0, 1.65)
    # Step 100 us to let SystemClock_Config_72MHz() lock PLL
    lib.vioarm_cosim_step_duration(h, 100e-6)
    hz_pll = lib.vioarm_cosim_cpu_hz(h)

    cyc0 = lib.vioarm_cosim_get_cycles(h)
    t0 = time.perf_counter()
    # Step in 5 us chunks (8,000 chunks = 40 ms, matching SPICE d_cosim call cadence!)
    n_steps = int(round(sim_s / 5e-6))
    for _ in range(n_steps):
        rc = lib.vioarm_cosim_step_duration(h, 5e-6)
        assert rc == 0, f"step_duration failed rc={rc}"
    wall_s = time.perf_counter() - t0
    cyc1 = lib.vioarm_cosim_get_cycles(h)
    lib.vioarm_cosim_destroy(h)

    cycles = cyc1 - cyc0
    return {
        "load_ms": load_ms,
        "hz_boot": hz_boot,
        "hz_pll": hz_pll,
        "cycles": cycles,
        "wall_s": wall_s,
        "mcps": (cycles / wall_s) / 1e6,
    }


def run_spice_bench(hex_path: Path, mode: str) -> dict:
    (WORK / "spinit").write_text(
        "* VioMATRIXC local spinit\n"
        "if $?xspice_enabled\n"
        f" codemodel {ANALOG_CM}\n"
        f" codemodel {DIGITAL_CM}\n"
        "end\n"
    )
    shim_link = WORK / "libvioarm_xspice_shim.so"
    if not shim_link.exists():
        shim_link.symlink_to(SHIM_SO)

    wave = WORK / f"wave_{mode}.dat"
    cir = WORK / f"bench_{mode}.cir"

    if mode == "ideal_sw":
        bridge = """
* Idealized 24 V H-bridge using native SPICE SW switches
.model sw_hi sw(vt=1.65 vh=0.1 ron=30m roff=1e9)
Vbus v_bus 0 DC 24
S_ah v_bus v_a cmd_ah 0 sw_hi
S_al v_a   0   cmd_al 0 sw_hi
S_bh v_bus v_b cmd_bh 0 sw_hi
S_bl v_b   0   cmd_bl 0 sw_hi
"""
    else:
        bridge = """
* Real IRFZ44N-class N-channel Power VDMOS MOSFETs (body diode + nonlinear Cgd/Cgs + Rds_on)
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
.options method=gear reltol=3e-3

* Smooth hardware dead-time (~180 ns turn-on delay, ~25 ns turn-off)
Rdt_ah cmd_ah dt_ah 1k
Cdt_ah dt_ah  0     120p
Rdt_al cmd_al dt_al 1k
Cdt_al dt_al  0     120p
Rdt_bh cmd_bh dt_bh 1k
Cdt_bh dt_bh  0     120p
Rdt_bl cmd_bl dt_bl 1k
Cdt_bl dt_bl  0     120p

* Isolated 12 V half-bridge gate drivers + 10 Ohm Rg
B_gah g_ah_drv v_a V = 6 * (1 + tanh(4 * (V(dt_ah) - 2.4)))
Rg_ah g_ah_drv g_ah 10
B_gal g_al_drv 0   V = 6 * (1 + tanh(4 * (V(dt_al) - 2.4)))
Rg_al g_al_drv g_al 10
B_gbh g_bh_drv v_b V = 6 * (1 + tanh(4 * (V(dt_bh) - 2.4)))
Rg_bh g_bh_drv g_bh 10
B_gbl g_bl_drv 0   V = 6 * (1 + tanh(4 * (V(dt_bl) - 2.4)))
Rg_gbl g_bl_drv g_bl 10

* 24 V DC bus & 4x IRFZ44N Power MOSFET H-bridge
Vbus v_bus 0 DC 24
M_ah v_bus g_ah v_a v_a IRFZ44N
M_al v_a   g_al 0   0   IRFZ44N
M_bh v_bus g_bh v_b v_b IRFZ44N
M_bl v_b   g_bl 0   0   IRFZ44N
"""

    cir.write_text(f"""* Production 72 MHz STM32F103 PLL + TIM1/TIM2 + DMA1 + {mode} 40 ms Benchmark
.model mcu d_cosim(simulation="{shim_link}"
+ lib_args=["stm32f103" "{hex_path}" "-" "PA1;PA2;PA3;PA4"] delay=1n)
.model jit_adc viospice_jit(jit_id="vioarm_adc0")
.model dac1 dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0
+ input_load=5e-12 t_rise=50n t_fall=50n)
.model sw_load sw(vt=1.5 vh=0.1 ron=0.05 roff=1e9)

a_mcu null [d_ah d_al d_bh d_bl] null mcu
a_gah [d_ah] [cmd_ah] dac1
a_gal [d_al] [cmd_al] dac1
a_gbh [d_bh] [cmd_bh] dac1
a_gbl [d_bl] [cmd_bl] dac1
{bridge}
* Differential LC low-pass output filter (2 x 1 mH, 0.3 Ohm ESR, 22 uF -> fc ~ 760 Hz)
R_l1 v_a   v_la    0.3
L_f1 v_la  v_out_p 1m
R_l2 v_b   v_lb    0.3
L_f2 v_lb  v_out_n 1m
C_f  v_out_p v_out_n 22u
R_gnd v_out_n 0 100k

* Nominal 20 Ohm AC load + 20 Ohm step load at t = 20 ms (total 10 Ohm)
R_load v_out_p v_out_n 20
V_lstep v_lctrl 0 PWL(0 0  19.9m 0  20.1m 3.3  40m 3.3)
S_step v_out_p v_lsw v_lctrl 0 sw_load
R_step v_lsw v_out_n 20

* Differential AC sense (0..3.3 V centered at 1.65 V, +/-24 V -> 0.0667 V/V)
B_vac  v_ac   0 V = V(v_out_p) - V(v_out_n)
R_vac  v_ac   0 1Meg
B_sens v_sens 0 V = 1.65 + 0.06 * (V(v_out_p) - V(v_out_n))
a_adc0 [v_sens] v_adc_mon jit_adc
Rmon v_adc_mon 0 1Meg

.tran 1u 40m 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_ac) i(Vbus)
quit
.endc
.end
""")

    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(WORK)
    env["LD_LIBRARY_PATH"] = f"{_VIOARM_ROOT / 'target' / 'release'}:" + env.get("LD_LIBRARY_PATH", "")
    t0 = time.perf_counter()
    res = subprocess.run([str(NGSPICE), "-b", str(cir)], capture_output=True, text=True, env=env, timeout=120)
    wall_s = time.perf_counter() - t0
    if res.returncode != 0:
        raise RuntimeError(f"ngspice {mode} failed: {res.stderr[:500]}")

    arr = np.loadtxt(wave, skiprows=1)
    t = arr[:, 0]
    vac = arr[:, 1]
    ibus = -arr[:, 3]  # positive out of Vbus

    def analyze(t0_s: float, t1_s: float, r_load: float) -> dict:
        m = (t >= t0_s) & (t <= t1_s)
        tu = np.linspace(t0_s, t1_s, 4096, endpoint=False)
        vu = np.interp(tu, t[m], vac[m])
        vrms = float(np.sqrt(np.mean(vu ** 2)))
        fft = np.abs(np.fft.rfft(vu))
        f1 = fft[1]
        harm = float(np.sqrt(np.sum(fft[2:40] ** 2)))
        thd_pct = (harm / f1 * 100.0) if f1 > 0 else 0.0
        p_out = (vrms ** 2) / r_load
        p_in = float(np.mean(24.0 * np.interp(tu, t[m], ibus[m])))
        eff = (p_out / p_in * 100.0) if p_in > 0 else 0.0
        return {"vrms": vrms, "thd": thd_pct, "eff": eff}

    c1 = analyze(0.000, 0.020, 20.0)
    c2 = analyze(0.020, 0.040, 10.0)
    return {"mode": mode, "wall_s": wall_s, "rows": len(t), "cyc1": c1, "cyc2": c2}


def main() -> None:
    elf, hex_path = compile_hex()
    print(f"Compiled CubeIDE 0x0800_0000 firmware: ELF={elf.stat().st_size} B, HEX={hex_path.stat().st_size} B")

    print("\n--- Run A: VioARM Standalone (40 ms @ 72 MHz PLL + TIM1/TIM2 + DMA1 + WFI) ---")
    sa = bench_standalone(hex_path, 0.040)
    print(
        f"  HEX load+mirror: {sa['load_ms']:.2f} ms | Clock: {sa['hz_boot']/1e6:.0f} MHz -> {sa['hz_pll']/1e6:.0f} MHz (PLL x9)\n"
        f"  40 ms simulated: {sa['cycles']:,} cycles in {sa['wall_s']:.3f} s ({sa['mcps']:.2f} Mcycles/s)"
    )

    print("\n--- Run B: VioARM + Idealized SPICE SW H-Bridge (40 ms, 50 Hz AC) ---")
    sb = run_spice_bench(hex_path, "ideal_sw")
    print(
        f"  Wall time: {sb['wall_s']:.3f} s ({sb['rows']:,} SPICE rows)\n"
        f"  Cycle 1 (20 Ohm): {sb['cyc1']['vrms']:.3f} Vrms, THD={sb['cyc1']['thd']:.2f}%, Eff={sb['cyc1']['eff']:.1f}%\n"
        f"  Cycle 2 (10 Ohm): {sb['cyc2']['vrms']:.3f} Vrms, THD={sb['cyc2']['thd']:.2f}%, Eff={sb['cyc2']['eff']:.1f}%"
    )

    print("\n--- Run C: VioARM + Real Nonlinear 4x IRFZ44N VDMOS MOSFET H-Bridge (40 ms) ---")
    sc = run_spice_bench(hex_path, "vdmos")
    print(
        f"  Wall time: {sc['wall_s']:.3f} s ({sc['rows']:,} SPICE rows)\n"
        f"  Cycle 1 (20 Ohm): {sc['cyc1']['vrms']:.3f} Vrms, THD={sc['cyc1']['thd']:.2f}%, Eff={sc['cyc1']['eff']:.1f}%\n"
        f"  Cycle 2 (10 Ohm): {sc['cyc2']['vrms']:.3f} Vrms, THD={sc['cyc2']['thd']:.2f}%, Eff={sc['cyc2']['eff']:.1f}%"
    )

    vioarm_pct = (sa["wall_s"] / sc["wall_s"]) * 100.0
    spice_linear_pct = max(0.0, (sb["wall_s"] - sa["wall_s"]) / sc["wall_s"] * 100.0)
    vdmos_nl_pct = max(0.0, (sc["wall_s"] - sb["wall_s"]) / sc["wall_s"] * 100.0)
    hex_load_pct = (sa["load_ms"] / 1000.0 / sc["wall_s"]) * 100.0

    print("\n=== BOTTLENECK ATTRIBUTION (40 ms @ 72 MHz Production Co-Simulation) ===")
    print(f"  1. CubeIDE .HEX parse + 0x0800_0000 mirror : {sa['load_ms']:7.2f} ms ({hex_load_pct:5.2f}%)")
    print(f"  2. VioARM 72 MHz CPU + TIM1/TIM2 + DMA1    : {sa['wall_s']*1e3:7.1f} ms ({vioarm_pct:5.1f}%)")
    print(f"  3. XSPICE Bridge + Linear LC/SW Circuit    : {(sb['wall_s']-sa['wall_s'])*1e3:7.1f} ms ({spice_linear_pct:5.1f}%)")
    print(f"  4. Nonlinear 4x IRFZ44N VDMOS Newton Solver: {(sc['wall_s']-sb['wall_s'])*1e3:7.1f} ms ({vdmos_nl_pct:5.1f}%)")
    print(f"  TOTAL (Run C full nonlinear VDMOS co-sim)  : {sc['wall_s']*1e3:7.1f} ms (100.0%)")

    assert sa["hz_pll"] == 72_000_000, f"Expected 72 MHz PLL, got {sa['hz_pll']}"
    assert 11.4 <= sc["cyc2"]["vrms"] <= 12.6, f"VDMOS Vrms out of spec: {sc['cyc2']['vrms']}"
    assert sc["cyc2"]["thd"] < 3.0, f"VDMOS THD too high: {sc['cyc2']['thd']}"
    print("\nPRODUCTION 72 MHz PLL + DMA1 + VDMOS BENCHMARK PASSED!")


if __name__ == "__main__":
    main()
