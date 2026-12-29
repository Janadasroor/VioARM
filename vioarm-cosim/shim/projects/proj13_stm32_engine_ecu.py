#!/usr/bin/env python3
"""Project 13: Real 72 MHz STM32F103 Automotive Ignition & Sequential Fuel Injection ECU.

Compiles `fw/stm32f103_engine_ecu.c` to a CubeIDE 0x0800_0000 `.hex` image and
co-simulates it live in VioMATRIXC SPICE wired to a complete automotive power plant:
  - 12 V battery bus with 18 V load-dump TVS protection (clamps a 36 V surge pulse)
  - 12 V 6-1 missing-tooth crankshaft position (CKP) wheel conditioned by 2N2222 NPN -> PA0 (EXTI0)
  - VDMOS ignition coil driver (R-L primary + 40 V Zener spark clamp) driven by PB0
  - VDMOS peak-and-hold fuel injector (R-L coil + 36 V Zener + 0.5 ohm shunt) driven by PB2
  - MAP (CH0) and TPS (CH1) analog sensors captured via DMA1_CH1 while main loop sleeps in WFI:
      * 0.0 - 2.6 ms: Idle/low load (MAP = 1.0 V, TPS = 0.6 V)
      * 2.6 - 5.6 ms: Wide-open throttle (MAP = 2.6 V, TPS = 2.8 V) -> PB4 HIGH_LD & longer injection
"""
from __future__ import annotations

import os
import subprocess
import time
from pathlib import Path

import numpy as np

PROJ_DIR = Path(__file__).resolve().parent
SHIM_DIR = PROJ_DIR.parent
FW_DIR = SHIM_DIR / "fw"
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[3]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
WORK = Path("/tmp/vioarm_proj13_engine_ecu")


def build_hex() -> Path:
    WORK.mkdir(parents=True, exist_ok=True)
    elf = WORK / "stm32f103_engine_ecu.elf"
    hex_path = WORK / "stm32f103_engine_ecu.hex"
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
            str(FW_DIR / "stm32f103_engine_ecu.c"),
            "-o",
            str(elf),
        ],
        check=True,
    )
    subprocess.run(["arm-none-eabi-objcopy", "-O", "ihex", str(elf), str(hex_path)], check=True)
    header = hex_path.read_text().splitlines()[0].strip()
    assert header == ":020000040800F2", f"Unexpected HEX header: {header!r}"
    return hex_path


def make_ckp_pwl(t_end: float = 5.6e-3) -> str:
    """Build a 12 V 6-1 missing-tooth CKP wheel waveform (200 us slot, 400 us gap, 1.2 ms/rev)."""
    pts: list[tuple[float, float]] = [(0.0, 0.0)]
    slot = 200e-6
    pulse_w = 80e-6
    tr = 2e-6
    rev = 0
    while True:
        base = rev * 6 * slot
        if base > t_end:
            break
        # 5 teeth present (slots 0..4), slot 5 missing -> 400 us gap before next rev's tooth 0
        for tooth in range(5):
            t0 = base + tooth * slot + 20e-6
            if t0 + pulse_w + tr > t_end:
                break
            pts.append((t0, 0.0))
            pts.append((t0 + tr, 12.0))
            pts.append((t0 + pulse_w, 12.0))
            pts.append((t0 + pulse_w + tr, 0.0))
        rev += 1
    pts.append((t_end, 0.0))
    return " ".join(f"{t:.6g} {v:.2f}" for t, v in pts)


def run_sim(hex_path: Path) -> tuple[Path, float]:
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

    ckp_pwl = make_ckp_pwl(5.6e-3)
    wave = WORK / "engine_ecu.dat"
    cir = WORK / "proj13_engine_ecu.cir"
    cir.write_text(f"""* Project 13: Real 72 MHz STM32F103 Automotive Ignition & Sequential Fuel Injection ECU
.model mcu d_cosim(simulation="{shim_link}"
+ lib_args=["stm32f103" "{hex_path}" "PA0" "PB0;PB1;PB2;PB3;PB4;PB5"] delay=1n)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 out_undef=0.0 t_rise=30n t_fall=30n)
.model q_2n2222 NPN(IS=1e-14 BF=180 VAF=100 RB=10 RC=1)
.model m_auto VDMOS(Vto=1.5 Kp=15 Rd=0.05 Rs=0.05 Cgs=100p Cgd=40p)
.model d_tvs18 D(Is=1e-12 N=1.0 Rs=0.2 BV=18.0 IBV=1m)
.model d_z36   D(Is=1e-12 N=1.0 Rs=0.3 BV=36.0 IBV=1m)
.model d_z40   D(Is=1e-12 N=1.0 Rs=0.3 BV=40.0 IBV=1m)

* 1) MCU digital co-sim block
a_in  [v_pb0] [d_pb0] a2d
a_mcu [d_pb0] [d_ign1 d_ign2 d_inj d_sync d_ld d_hb] null mcu
a_out [d_ign1 d_ign2 d_inj d_sync d_ld d_hb] [v_ign1 v_ign2 v_inj v_sync v_ld v_hb] d2a
Rpa0 v_ign1 0 100k
Rpa1 v_ign2 0 100k
Rpa2 v_inj  0 100k
Rpa3 v_sync 0 100k
Rpa4 v_ld   0 100k
Rpa5 v_hb   0 100k

* 2) 12 V Battery Bus + Load-Dump Surge + 18 V TVS Protection
V_bat v_bat_raw 0 PWL(0 12.0  4.10m 12.0  4.15m 36.0  4.45m 36.0  4.50m 12.0  5.6m 12.0)
R_bat v_bat_raw v_bus 2.0
D_tvs 0 v_bus d_tvs18

* 3) 12 V 6-1 Missing-Tooth CKP Wheel + 2N2222 NPN Conditioning -> PB0 (EXTI0)
V_ckp v_ckp_raw 0 PWL({ckp_pwl})
R_ckp_b v_ckp_raw v_ckp_base 10k
Q_ckp v_pb0 v_ckp_base 0 q_2n2222
V_3v3 v_3v3 0 DC 3.3
R_ckp_pu v_3v3 v_pb0 4.7k

* 4) VDMOS Ignition Coil Driver (R-L primary + 40 V Zener spark clamp)
R_ign_g v_ign1 v_ign_gate 100
M_ign v_ign_d v_ign_gate 0 0 m_auto
R_ign_coil v_bus v_ign_mid 2.0
L_ign_coil v_ign_mid v_ign_d 1.5m
D_z40 0 v_ign_d d_z40

* 5) VDMOS Peak-and-Hold Fuel Injector (R-L coil + 36 V Zener + 0.5 ohm shunt)
R_inj_g v_inj v_inj_gate 100
M_inj v_inj_d v_inj_gate v_shunt v_shunt m_auto
R_shunt v_shunt 0 0.5
R_inj_coil v_bus v_inj_mid 3.0
L_inj_coil v_inj_mid v_inj_d 1.2m
D_z36 0 v_inj_d d_z36

* 6) MAP (CH0) and TPS (CH1) Analog Sensors -> VioARM ADC1 + DMA1_CH1
V_map v_map 0 PWL(0 1.0  2.55m 1.0  2.65m 2.6  5.6m 2.6)
V_tps v_tps 0 PWL(0 0.6  2.55m 0.6  2.65m 2.8  5.6m 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_map] v_map_mon jit_adc0
a_adc1 [v_tps] v_tps_mon jit_adc1
Rm0 v_map_mon 0 1Meg
Rm1 v_tps_mon 0 1Meg

.tran 2u 5.6m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bus) v(v_pb0) v(v_ign1) v(v_ign2) v(v_ign_d) v(v_inj) v(v_inj_d) v(v_shunt) v(v_sync) v(v_ld) v(v_hb)
quit
.endc
.end
""")

    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(WORK)
    env["LD_LIBRARY_PATH"] = f"{_VIOARM_ROOT / 'target' / 'release'}:" + env.get("LD_LIBRARY_PATH", "")
    t0 = time.perf_counter()
    res = subprocess.run([str(NGSPICE), "-b", str(cir)], capture_output=True, text=True, env=env, timeout=60)
    dt = time.perf_counter() - t0
    if res.returncode != 0:
        raise RuntimeError(f"ngspice failed (rc={res.returncode}):\n{res.stderr[:800]}")
    return wave, dt


def main() -> None:
    hex_path = build_hex()
    wave, elapsed = run_sim(hex_path)
    arr = np.loadtxt(wave, skiprows=1)
    t = arr[:, 0]
    (
        v_bus, v_pb0, v_ign1, v_ign2, v_ign_d,
        v_inj, v_inj_d, v_shunt, v_sync, v_ld, v_hb,
    ) = [arr[:, 2 * i + 1] for i in range(11)]

    i_inj = v_shunt / 0.5

    sync_max = float(np.max(v_sync))
    sync_t_ms = float(t[np.argmax(v_sync > 1.65)] * 1e3) if sync_max > 1.65 else -1.0

    ign1_edges = int(np.sum((v_ign1[:-1] < 1.65) & (v_ign1[1:] >= 1.65)))
    ign2_edges = int(np.sum((v_ign2[:-1] < 1.65) & (v_ign2[1:] >= 1.65)))
    ign_clamp_max = float(np.max(v_ign_d))

    inj_edges = int(np.sum((v_inj[:-1] < 1.65) & (v_inj[1:] >= 1.65)))
    inj_clamp_max = float(np.max(v_inj_d))
    i_inj_peak = float(np.max(i_inj))

    # Measure TVS load-dump clamp (raw surge reaches 36 V during 4.15 - 4.45 ms)
    m_dump = (t >= 4.15e-3) & (t <= 4.45e-3)
    bus_dump_max = float(np.max(v_bus[m_dump]))
    bus_nom = float(np.mean(v_bus[(t >= 0.5e-3) & (t <= 3.5e-3)]))

    # Measure idle vs WOT load flag (PA4)
    ld_idle = float(np.mean(v_ld[(t >= 1.0e-3) & (t <= 2.4e-3)]))
    ld_wot = float(np.mean(v_ld[(t >= 3.0e-3) & (t <= 5.5e-3)]))

    hb_edges = int(np.sum((v_hb[:-1] < 1.65) & (v_hb[1:] >= 1.65)))

    print(f"\n=== Project 13: Real 72 MHz STM32F103 Automotive Engine ECU ({hex_path.stat().st_size} B .hex, {elapsed:.2f} s) ===")
    print(f"  CKP Sync Lock (EXTI0/PA0) : sync_max = {sync_max:.2f} V, locked @ {sync_t_ms:.2f} ms")
    print(f"  Ignition Sequential Drive : CH1={ign1_edges} pulses, CH2={ign2_edges} pulses, 40V Zener clamp peak = {ign_clamp_max:.2f} V")
    print(f"  Injector Peak-and-Hold    : {inj_edges} gate edges (incl. hold PWM), peak I = {i_inj_peak:.2f} A, 36V clamp = {inj_clamp_max:.2f} V")
    print(f"  12V Bus + 18V Load-Dump   : nominal = {bus_nom:.2f} V, clamped 36V dump peak = {bus_dump_max:.2f} V")
    print(f"  DMA1 MAP/TPS Load Control : idle HIGH_LD = {ld_idle:.2f} V, WOT HIGH_LD = {ld_wot:.2f} V, WFI HB edges = {hb_edges}")

    assert elapsed < 5.0, f"Wall time exceeded 5.0 s budget: {elapsed:.2f} s"
    assert sync_max > 3.0 and 0.5 <= sync_t_ms <= 2.5, f"CKP sync failed: max={sync_max}, t={sync_t_ms}"
    assert ign1_edges >= 2 and ign2_edges >= 2, f"Sequential ignition failed: CH1={ign1_edges}, CH2={ign2_edges}"
    assert 35.0 <= ign_clamp_max <= 48.0, f"40V ignition Zener clamp out of range: {ign_clamp_max:.2f} V"
    assert inj_edges >= 6 and i_inj_peak >= 1.0, f"Peak-and-hold injector failed: edges={inj_edges}, Ipk={i_inj_peak:.2f} A"
    assert 31.0 <= inj_clamp_max <= 44.0, f"36V injector Zener clamp out of range: {inj_clamp_max:.2f} V"
    assert 17.5 <= bus_dump_max <= 22.0, f"18V TVS load-dump clamp out of range: {bus_dump_max:.2f} V"
    assert ld_idle < 0.5 and ld_wot > 2.8, f"DMA MAP/TPS load detection failed: idle={ld_idle:.2f}, wot={ld_wot:.2f}"
    assert hb_edges >= 5, f"WFI/DMA1 heartbeat failed: {hb_edges}"
    print("\nPROJECT 13 REAL STM32 ENGINE ECU PASSED ALL ASSERTIONS!")


if __name__ == "__main__":
    main()
