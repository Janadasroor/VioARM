#!/usr/bin/env bash
# Build a self-contained VioARM + XSPICE co-simulation release bundle in dist/vioarm-cosim/.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VIOMATRIXC_ROOT="${VIOMATRIXC_ROOT:-${ROOT}/../VioMATRIXC}"
DIST="${ROOT}/dist/vioarm-cosim"

echo "[1/3] Building release vioarm-cli and libvioarm_cosim.so..."
(cd "${ROOT}" && cargo build --release -p vioarm-cli -p vioarm-cosim)

echo "[2/3] Building libvioarm_xspice_shim.so..."
mkdir -p "${DIST}/bin" "${DIST}/lib" "${DIST}/include"
cp "${ROOT}/target/release/vioarm-cli" "${DIST}/bin/"
cp "${ROOT}/target/release/libvioarm_cosim.so" "${DIST}/lib/"
ln -sf libvioarm_cosim.so "${DIST}/lib/libvioarm_cosim.so.1"
cp "${ROOT}/vioarm-cosim/include/vioarm_cosim.h" "${DIST}/include/"

if [[ -d "${VIOMATRIXC_ROOT}/src/include" ]]; then
  gcc -O2 -shared -fPIC \
    -I"${ROOT}/vioarm-cosim/include" \
    -I"${VIOMATRIXC_ROOT}/src/include" \
    "${ROOT}/vioarm-cosim/shim/vioarm_xspice_shim.c" \
    -L"${DIST}/lib" -lvioarm_cosim '-Wl,-rpath,$ORIGIN' \
    -o "${DIST}/lib/libvioarm_xspice_shim.so"
  cp "${DIST}/lib/libvioarm_xspice_shim.so" "${ROOT}/vioarm-cosim/shim/libvioarm_xspice_shim.so"
else
  echo "WARN: VIOMATRIXC_ROOT (${VIOMATRIXC_ROOT}) headers not found; skipping XSPICE shim build."
fi

echo "[3/3] Writing bundle manifest..."
cat > "${DIST}/README.txt" << 'EOF'
VioARM + VioMATRIXC Co-Simulation Release Bundle
================================================
bin/vioarm-cli                Standalone ARM Cortex-M ISS / GDB / trace CLI
lib/libvioarm_cosim.so        C ABI co-simulation shared library
lib/libvioarm_xspice_shim.so  VioMATRIXC XSPICE d_cosim shim (ELF/HEX/BIN auto-detect)
include/vioarm_cosim.h        C ABI header

Usage:
  export PATH="$PWD/bin:$PATH"
  vioarm-cli docs
  vioarm-cli run firmware.elf --board stm32f407 --semihost
EOF

ls -lh "${DIST}/bin" "${DIST}/lib" "${DIST}/include"
echo "Bundle ready: ${DIST}"
