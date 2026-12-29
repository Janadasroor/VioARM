"""Shared harness for the 100-example CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE suite."""
from __future__ import annotations

import concurrent.futures
import json
import os
import subprocess
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
SHIM_DIR = SUITE_DIR.parent
EXAMPLES_COMMON_H_DIR = SHIM_DIR / "examples"
LD_SCRIPT = SHIM_DIR / "fw" / "stm32f103_0800.ld"
SHIM_SO = SHIM_DIR / "libvioarm_xspice_shim.so"
_VIOARM_ROOT = Path(__file__).resolve().parents[3]
_VIOMATRIXC_ROOT = Path(os.environ.get("VIOMATRIXC_ROOT", str(_VIOARM_ROOT.parent / "VioMATRIXC")))
NGSPICE = _VIOMATRIXC_ROOT / "release/src/ngspice"
ANALOG_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/analog/analog.cm"
DIGITAL_CM = _VIOMATRIXC_ROOT / "release/src/xspice/icm/digital/digital.cm"
WORK_ROOT = Path("/tmp/vioarm_examples_100")


@dataclass
class ExampleResult:
    num: int
    suite: str
    slug: str
    title: str
    hex_bytes: int
    elapsed_s: float
    passed: bool
    summary: str


def build_and_run(
    num: int,
    suite: str,
    slug: str,
    title: str,
    c_code: str,
    netlist_fn: Callable[[Path, Path, Path], str],
    n_signals: int,
    verify_fn: Callable[[np.ndarray, list[np.ndarray]], tuple[bool, str]],
    timeout_s: int = 30,
) -> ExampleResult:
    """Compile C -> CubeIDE 0x0800_0000 .hex, simulate in VioMATRIXC SPICE, verify."""
    t0 = time.perf_counter()
    work = WORK_ROOT / f"ex{num:03d}_{slug}"
    work.mkdir(parents=True, exist_ok=True)

    c_path = work / "main.c"
    elf_path = work / "fw.elf"
    hex_path = work / "fw.hex"
    cir_path = work / "circuit.cir"
    wave_path = work / "wave.txt"

    c_path.write_text(c_code)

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
            f"-I{EXAMPLES_COMMON_H_DIR}",
            f"-T{LD_SCRIPT}",
            str(c_path),
            "-o",
            str(elf_path),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    subprocess.run(
        ["arm-none-eabi-objcopy", "-O", "ihex", str(elf_path), str(hex_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    header = hex_path.read_text().splitlines()[0].strip()
    if header != ":020000040800F2":
        raise RuntimeError(f"ex{num:03d}: unexpected HEX header {header!r}")

    (work / "spinit").write_text(
        "* VioMATRIXC local spinit\n"
        "if $?xspice_enabled\n"
        f" codemodel {ANALOG_CM}\n"
        f" codemodel {DIGITAL_CM}\n"
        "end\n"
    )
    shim_link = work / "libvioarm_xspice_shim.so"
    if shim_link.is_symlink() or shim_link.exists():
        shim_link.unlink()
    shim_link.symlink_to(SHIM_SO)

    cir_path.write_text(netlist_fn(shim_link, hex_path, wave_path))

    env = os.environ.copy()
    env["SPICE_SCRIPTS"] = str(work)
    env["LD_LIBRARY_PATH"] = f"{_VIOARM_ROOT / 'target' / 'release'}:" + env.get("LD_LIBRARY_PATH", "")
    res = subprocess.run(
        [str(NGSPICE), "-b", str(cir_path)],
        capture_output=True,
        text=True,
        env=env,
        timeout=timeout_s,
    )
    if res.returncode != 0:
        raise RuntimeError(f"ex{num:03d} ngspice rc={res.returncode}: {res.stderr[:400]}")

    data = np.loadtxt(wave_path, skiprows=1)
    if data.ndim == 1:
        data = data[None, :]
    t = data[:, 0]
    ys = [data[:, 2 * i + 1] for i in range(n_signals)]
    ok, summary = verify_fn(t, ys)

    return ExampleResult(
        num=num,
        suite=suite,
        slug=slug,
        title=title,
        hex_bytes=hex_path.stat().st_size,
        elapsed_s=round(time.perf_counter() - t0, 3),
        passed=bool(ok),
        summary=summary,
    )


def val_at(t: np.ndarray, y: np.ndarray, target_t: float) -> float:
    return float(np.interp(target_t, t, y))


def avg_in(t: np.ndarray, y: np.ndarray, t0: float, t1: float) -> float:
    mask = (t >= t0) & (t <= t1)
    return float(np.mean(y[mask])) if np.any(mask) else float("nan")


def ptp_in(t: np.ndarray, y: np.ndarray, t0: float, t1: float) -> float:
    mask = (t >= t0) & (t <= t1)
    return float(np.ptp(y[mask])) if np.any(mask) else float("nan")


def run_suite(suite_name: str, runners: list[Callable[[], ExampleResult]], max_workers: int = 6) -> list[ExampleResult]:
    t0 = time.perf_counter()
    results: list[ExampleResult] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=max_workers) as ex:
        futs = [ex.submit(fn) for fn in runners]
        for fut in futs:
            results.append(fut.result())
    results.sort(key=lambda r: r.num)
    passed = sum(1 for r in results if r.passed)
    print(f"\n=== {suite_name}: {passed}/{len(results)} PASSED in {time.perf_counter() - t0:.2f}s ===")
    for r in results:
        st = "PASS" if r.passed else "FAIL"
        print(f"  [{r.num:03d}] {st:4s} {r.title:<42s} ({r.hex_bytes:4d}B, {r.elapsed_s:.2f}s) | {r.summary}")
    out_json = WORK_ROOT / f"{suite_name}_results.json"
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps([asdict(r) for r in results], indent=2))
    return results
