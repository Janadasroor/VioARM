#!/usr/bin/env python3
"""Fetch CMSIS device packs into the packs/ directory (which is gitignored).

Usage:
    python3 scripts/fetch_packs.py            # fetch everything listed in PACKS
    python3 scripts/fetch_packs.py STM32F1    # fetch a single family by name
    python3 scripts/fetch_packs.py --list     # print the configured pack list
"""

from __future__ import annotations

import argparse
import hashlib
import shutil
import sys
import time
import urllib.request
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PACKS_DIR = ROOT / "packs"

# name: pack coordinates. Mirrors packs/PROVENANCE.md exactly (vendor,
# DFP name, version, SHA256); every pre-downloaded pack must appear here
# so a fresh machine reproduces packs/ byte-identically.
# URL pattern follows the CMSIS pack convention:
#   <base_url>/<Vendor>.<Name>.<Version>.pack
PACKS: dict[str, dict[str, str]] = {
    "STM32F0": {
        "vendor": "Keil",
        "name": "STM32F0xx_DFP",
        "version": "2.1.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "ba8a448690a4cb7a0dd7284e179f93256e6d7b7710e4e8ca75b360a2456b8684",
    },
    "STM32F1": {
        "vendor": "Keil",
        "name": "STM32F1xx_DFP",
        "version": "2.4.1",
        "url": "https://www.keil.com/pack/",
        "sha256": "807ea15da5b172b916bbc47b2b87f1e621240ad208d38e82a417a2ef8191e9d1",
    },
    "STM32F2": {
        "vendor": "Keil",
        "name": "STM32F2xx_DFP",
        "version": "3.1.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "0c36d60606fd52d559d7527ac780c9021014ab50c69418ec810a40ed2d7b6ae5",
    },
    "STM32F3": {
        "vendor": "Keil",
        "name": "STM32F3xx_DFP",
        "version": "2.2.2",
        "url": "https://www.keil.com/pack/",
        "sha256": "47a41da7268a2cba41eab8a2f6222ac76aad6cc67afc2f892e9069c46e038e30",
    },
    "STM32F4": {
        "vendor": "Keil",
        "name": "STM32F4xx_DFP",
        "version": "2.17.1",
        "url": "https://www.keil.com/pack/",
        "sha256": "c7e0f3595aa5ee4c2da2c0de79598b8a91fc5f4f77e16c3b39c674429fb0f4eb",
    },
    "STM32F7": {
        # Pack retained locally; sha256 pinned from the fetched file
        # (PROVENANCE also records the extracted .pdsc hash).
        "vendor": "Keil",
        "name": "STM32F7xx_DFP",
        "version": "2.15.1",
        "url": "https://www.keil.com/pack/",
        "sha256": "74d3664bafa0c909775418fdddf41594b905df0037e2771e6fe3f704ce931326",
    },
    "STM32G0": {
        # Same as F7: pack retained locally, sha256 pinned from the file.
        "vendor": "Keil",
        "name": "STM32G0xx_DFP",
        "version": "1.4.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "6545f547e8d0711d2a6188f9b044300a8291b06525bb481aa9bd7f62c1421142",
    },
    "STM32G4": {
        "vendor": "Keil",
        "name": "STM32G4xx_DFP",
        "version": "1.5.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "5c878bb8b2de2120153b9570e789ea216b9a1a0903dbe1e154ceb1ff0a4d2972",
    },
    "STM32H5": {
        "vendor": "Keil",
        "name": "STM32H5xx_DFP",
        "version": "2.3.1",
        "url": "https://www.keil.com/pack/",
        "sha256": "906b2f8802845ed21c4bc31512a816065991bd9839f1441d0126a667a50347b1",
    },
    "STM32H7": {
        "vendor": "Keil",
        "name": "STM32H7xx_DFP",
        "version": "3.1.1",
        "url": "https://www.keil.com/pack/",
        "sha256": "53ef531aa7ec36ec5b9c489789fdeda6de5abeb3f9c1b91fb1d96f941b98bbd7",
    },
    "STM32L4": {
        "vendor": "Keil",
        "name": "STM32L4xx_DFP",
        "version": "2.6.2",
        "url": "https://www.keil.com/pack/",
        "sha256": "28c4985f0d0fcbcf2e97eea1cc496d0f243e8a54955008ed32e08c45c47c7c5b",
    },
    "STM32L5": {
        "vendor": "Keil",
        "name": "STM32L5xx_DFP",
        "version": "2.1.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "190ebdd8615107f9be69cd7a8bd9710e4c4240ed69c5886a5d7694a6d8c74c31",
    },
    "STM32U5": {
        "vendor": "Keil",
        "name": "STM32U5xx_DFP",
        "version": "3.2.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "e320687fe534f2fe6902e9bcdee981315abea26c4ca547142af9b9439e958be6",
    },
    "STM32WBA": {
        "vendor": "Keil",
        "name": "STM32WBAxx_DFP",
        "version": "2.2.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "629532e024093307f0a46e47abbf1fe7826923720d9ad108684b0955316ea51a",
    },
    "ARM-CMSIS": {
        "vendor": "ARM",
        "name": "CMSIS",
        "version": "5.9.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "14b366f2821ee5d32f0d3bf48ef9657ca45347261d0531263580848e9d36f8f4",
    },
    "TM4C": {
        "vendor": "Keil",
        "name": "TM4C_DFP",
        "version": "1.1.0",
        "url": "https://www.keil.com/pack/",
        "sha256": "127dcaf64e1b64674ae902239b6afa612701d8a73031492d65205f9aee2a5e8e",
    },
    "RP2040": {
        "vendor": "RaspberryPi",
        "name": "RP2040_DFP",
        "version": "2.2.0",
        "url": "https://raw.githubusercontent.com/raspberrypi/pico-sdk/2.2.0/src/rp2040/hardware_regs/RP2040.svd",
        "svd_file": "RP2040.svd",
        "sha256": "49f53398e0496b6de0849faf17a9f4e58565af311b98b727e4ebeee964619bc6",
    },
    "RP2350": {
        "vendor": "RaspberryPi",
        "name": "RP2350_DFP",
        "version": "2.2.0",
        "url": "https://raw.githubusercontent.com/raspberrypi/pico-sdk/2.2.0/src/rp2350/hardware_regs/RP2350.svd",
        "svd_file": "RP2350.svd",
        "sha256": "f1180d39bbc0e7c01b1a418bc61493c8450e25732f33bf2b0df381255078014c",
    },
    "NRF52840": {
        "vendor": "NordicSemiconductor",
        "name": "nRF52840_DFP",
        "version": "3.11.0",
        "url": "https://raw.githubusercontent.com/NordicSemiconductor/nrfx/v3.11.0/mdk/nrf52840.svd",
        "svd_file": "nrf52840.svd",
        "sha256": "da7c15ccf7f5323101ee5e4a17f10bbf9d1c504902c47fa9d8226fda42ed82b4",
    },
    "ra4m1": {
        "vendor": "Renesas",
        "name": "RA4M1_DFP",
        "version": "1.5.3",
        "url": "https://raw.githubusercontent.com/arduino/ArduinoCore-renesas/1.5.3/svd/R7FA4M1AB.svd",
        "svd_file": "R7FA4M1AB.svd",
        "sha256": "16fa81c1541e01835142a65295a9ecc14d1983c0e40fb39da8eb01e80daa9059",
    },
}


def sha256_of(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def download(url: str, dest: Path, want_hash: str | None = None) -> None:
    """Download with retries, resume, and atomic replace.

    keil.com resets connections mid-file (Errno 104 / curl 56). A partial
    download resumes via Range into a .part file; dest is only replaced
    after the hash verifies, so a killed fetch never poisons the cache.
    """
    part = dest.with_name(dest.name + ".part")
    for attempt in range(1, 21):
        try:
            resume_from = part.stat().st_size if part.exists() else 0
            req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0 (compatible; Google-Agent; +https://developers.google.com/crawling/docs/crawlers-fetchers/google-agent)"})
            if resume_from:
                req.add_header("Range", f"bytes={resume_from}-")
            with urllib.request.urlopen(req, timeout=120) as resp:
                mode = "ab" if resume_from and resp.status == 206 else "wb"
                expected = resp.headers.get("Content-Length")
                start_sz = resume_from if mode == "ab" else 0
                with open(part, mode) as f:
                    shutil.copyfileobj(resp, f)
                if expected is not None:
                    got_sz = part.stat().st_size - start_sz
                    if got_sz < int(expected):
                        raise IOError(f"truncated download: {got_sz} < {expected} bytes")
            break
        except Exception as e:
            print(f"attempt {attempt}/20 failed: {e}")
            if attempt == 20:
                raise SystemExit(f"download failed after 20 attempts: {url}")
            time.sleep(1 if 'truncated' in str(e) else min(30, 3 * attempt))
    if want_hash:
        got = sha256_of(part)
        if got != want_hash:
            part.unlink(missing_ok=True)
            raise SystemExit(f"hash mismatch on {dest.name}: got {got}, want {want_hash}")
        print(f"sha256 ok: {dest.name}")
    part.replace(dest)
    print(f"saved {dest} ({dest.stat().st_size} bytes)")


def fetch(name: str, force: bool = False) -> Path:
    if name not in PACKS:
        print(f"error: unknown pack '{name}'; choices: {', '.join(PACKS)}", file=sys.stderr)
        sys.exit(1)

    pack = PACKS[name]
    extract_dir = PACKS_DIR / f"{pack['vendor']}.{pack['name']}"
    want_hash = pack.get("sha256")

    if "svd_file" in pack:
        svd_dir = extract_dir / "SVD"
        dest = svd_dir / pack["svd_file"]
        svd_dir.mkdir(parents=True, exist_ok=True)
        if dest.exists() and not force:
            if want_hash:
                got = sha256_of(dest)
                if got != want_hash:
                    print(f"hash mismatch on cached {dest.name}: got {got}, want {want_hash}")
                    print("refetch with --force")
                    sys.exit(1)
            print(f"already present: {dest.relative_to(ROOT)} (use --force to refetch)")
            return dest
        print(f"fetching {pack['url']}")
        download(pack["url"], dest, want_hash)
        print(f"done: {dest.relative_to(ROOT)}")
        return dest

    filename = f"{pack['vendor']}.{pack['name']}.{pack['version']}.pack"
    url = pack["url"] + filename
    dest = PACKS_DIR / filename

    PACKS_DIR.mkdir(parents=True, exist_ok=True)

    if dest.exists() and extract_dir.exists() and not force:
        if want_hash:
            got = sha256_of(dest)
            if got != want_hash:
                print(f"hash mismatch on cached {dest.name}: got {got}, want {want_hash}")
                print("refetch with --force")
                sys.exit(1)
        print(f"already present: {dest.name} (use --force to refetch)")
        return dest

    print(f"fetching {url}")
    download(url, dest, want_hash)

    print(f"extracting to {extract_dir}")
    with zipfile.ZipFile(dest) as zf:
        zf.extractall(extract_dir)
    print(f"done: {extract_dir}")
    # Normalize SVD location: F0/F3 packs use CMSIS/SVD, F1 uses SVD.
    # The link is relative so packs/ stays relocatable across machines;
    # a stale link (e.g. an absolute one from an older fetch) is repaired.
    cmsis_svd = extract_dir / "CMSIS" / "SVD"
    top_svd = extract_dir / "SVD"
    if cmsis_svd.exists():
        if top_svd.is_symlink() and top_svd.resolve() != cmsis_svd.resolve():
            top_svd.unlink()
        if not top_svd.exists():
            try:
                top_svd.symlink_to(Path("CMSIS/SVD"), target_is_directory=True)
            except Exception:
                shutil.copytree(cmsis_svd, top_svd)
            print(f"linked {cmsis_svd} -> {top_svd}")
    return dest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("names", nargs="*", help="pack family names to fetch")
    parser.add_argument("--list", action="store_true", help="list configured packs")
    parser.add_argument("--force", action="store_true", help="refetch even if present")
    args = parser.parse_args()

    if args.list:
        for name, pack in PACKS.items():
            print(f"{name}: {pack['vendor']}.{pack['name']} {pack['version']}")
        return 0

    names = args.names or list(PACKS)
    for name in names:
        fetch(name, force=args.force)
    return 0


if __name__ == "__main__":
    sys.exit(main())