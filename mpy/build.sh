#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# Build MicroPython firmware for ibScalePhotonFeederV2 (Raspberry Pi RP2354A).
#
# Usage:
#   ./build.sh                     # build factory.uf2, firmware.uf2, and firmware.gpfw
#   ./build.sh clean               # clean build directory
#   ./build.sh deploy              # build, then load firmware.uf2 into the inactive A/B slot
#                                  # via picotool (first flash of a blank board: use factory.uf2)
#   SKIP_OTA=1 ./build.sh          # skip generating firmware.gpfw
#   MICROPYTHON_DIR=/path/to/micropython ./build.sh
#
# Environment overrides:
#   MICROPYTHON_DIR=...            # path to MicroPython checkout
#   PICOTOOL=...                   # path to picotool binary
#   JOBS=4                         # limit build parallelism (default: nproc)
#   BOARD=PhotonFeederRP2350       # target board name
#   SKIP_OTA=1                     # skip packing firmware.gpfw OTA bundle
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
DEFAULT_SRC="${REPO_ROOT}/vendor/micropython"
SRC="${MICROPYTHON_DIR:-${DEFAULT_SRC}}"
JOBS="${JOBS:-$(nproc)}"

TARGET_BOARD="${BOARD:-PhotonFeederRP2350}"
BOARD_DIR_ARG=("BOARD_DIR=${SCRIPT_DIR}")
BUILD_DIR="${SCRIPT_DIR}/build/${TARGET_BOARD}"

# Handle 'clean' argument before requiring MicroPython sources
if [ "${1:-}" = "clean" ]; then
    echo "==> Cleaning build directory: ${BUILD_DIR}"
    rm -rf "${BUILD_DIR}"
    exit 0
fi

# Handle 'deploy' here instead of the rp2 Makefile's target, which runs a bare `picotool` from
# PATH before the partition table / factory UF2 exist.
DEPLOY=0
if [ "${1:-}" = "deploy" ]; then
    DEPLOY=1
    shift
fi

# 0. firmware/__init__.py __version__ is the single source of truth; main.py keeps a copy for the
#    early boot banner. Fail fast if they drift.
_ver_re='__version__[[:space:]]*=[[:space:]]*"([^"]+)"'
_pkg_ver="$(sed -nE "s/^${_ver_re}.*/\1/p" "${SCRIPT_DIR}/firmware/__init__.py" | head -1)"
_main_ver="$(sed -nE 's/^FROZEN_VERSION[[:space:]]*=[[:space:]]*"([^"]+)".*/\1/p' "${SCRIPT_DIR}/firmware/main.py" | head -1)"
if [ -z "${_pkg_ver}" ] || [ "${_pkg_ver}" != "${_main_ver}" ]; then
    echo "Error: version mismatch: firmware/__init__.py='${_pkg_ver}' main.py FROZEN_VERSION='${_main_ver}'" >&2
    exit 1
fi

# 1. Ensure MicroPython source tree is present
if [ ! -f "${SRC}/py/mpconfig.h" ] && [ "${SRC}" = "${REPO_ROOT}/vendor/micropython" ] && [ -f "${REPO_ROOT}/.gitmodules" ]; then
    echo "==> Initializing vendor/micropython submodule..."
    git -C "${REPO_ROOT}" submodule update --init vendor/micropython
fi

if [ ! -f "${SRC}/py/mpconfig.h" ]; then
    echo "Error: MicroPython source directory '${SRC}' not found (missing py/mpconfig.h)." >&2
    echo "Run 'git submodule update --init vendor/micropython' from the repository root or export MICROPYTHON_DIR=/path/to/micropython and retry." >&2
    exit 1
fi

# 2. Ensure mpy-cross compiler is built and up to date
echo "==> Building/checking mpy-cross compiler..."
make -C "${SRC}/mpy-cross" -j"${JOBS}"

# 3. Ensure port submodules (pico-sdk, tinyusb, etc.) are up to date
echo "==> Ensuring RP2 port submodules are initialized..."
make -C "${SRC}/ports/rp2" \
    BOARD="${TARGET_BOARD}" \
    "${BOARD_DIR_ARG[@]}" \
    BUILD="${BUILD_DIR}" \
    submodules

# 4. Compile firmware
echo "==> Compiling MicroPython firmware for ${TARGET_BOARD}..."
make -C "${SRC}/ports/rp2" \
    BOARD="${TARGET_BOARD}" \
    "${BOARD_DIR_ARG[@]}" \
    BUILD="${BUILD_DIR}" \
    -j"${JOBS}" \
    "$@"

# 5. Locate picotool and generate partition table + combined factory.uf2
PICOTOOL_BIN=""
for cand in \
    "${PICOTOOL:-}" \
    "${BUILD_DIR}/_deps/picotool/picotool" \
    "${CMAKE_PREFIX_PATH:-}/picotool" \
    "$(command -v picotool 2>/dev/null || true)"; do
    if [ -n "${cand}" ] && [ -x "${cand}" ]; then
        PICOTOOL_BIN="${cand}"
        break
    fi
done

if [ -f "${BUILD_DIR}/firmware.bin" ] && [ -n "${PICOTOOL_BIN}" ]; then
    echo "==> Generating partition table UF2: ${BUILD_DIR}/partition_table.uf2..."
    "${PICOTOOL_BIN}" partition create \
        --singleton --no-btstack-flash-bank --abs-block 0x101fff00 \
        "${SCRIPT_DIR}/partitions.json" "${BUILD_DIR}/partition_table.uf2"
    echo "==> Combining factory UF2: ${BUILD_DIR}/factory.uf2..."
    python3 "${SCRIPT_DIR}/pack_ota.py" --make-factory-uf2 \
        --pt "${BUILD_DIR}/partition_table.uf2" \
        --firmware-bin "${BUILD_DIR}/firmware.bin" \
        --out "${BUILD_DIR}/factory.uf2"
elif [ -f "${BUILD_DIR}/firmware.bin" ]; then
    echo "Warning: picotool not found; skipped partition_table.uf2 and factory.uf2." >&2
fi

# 6. Pack native A/B .gpfw v2 OTA bundle (unless SKIP_OTA=1)
if [ -f "${BUILD_DIR}/firmware.bin" ] && [ "${SKIP_OTA:-0}" != "1" ]; then
    echo "==> Packing native A/B OTA bundle: ${BUILD_DIR}/firmware.gpfw..."
    python3 "${SCRIPT_DIR}/pack_ota.py" \
        --firmware-bin "${BUILD_DIR}/firmware.bin" \
        --out "${BUILD_DIR}/firmware.gpfw"
fi

# 7. Collect the licenses that must accompany the binaries
if [ -f "${BUILD_DIR}/firmware.bin" ]; then
    python3 "${SCRIPT_DIR}/pack_licenses.py" --micropython "${SRC}" \
        --out "${BUILD_DIR}/THIRD_PARTY_LICENSES.txt"
fi

# 8. Display build results
if [ -f "${BUILD_DIR}/firmware.uf2" ]; then
    echo
    echo "=========================================="
    echo "  Build successful! Output in: ${BUILD_DIR}"
    echo "=========================================="
    ls -lh "${BUILD_DIR}"/{factory,partition_table,firmware}.{uf2,gpfw,bin,elf} 2>/dev/null || true
fi

# 9. Optional deploy: the UF2 family ID lets picotool route it into the inactive A/B partition,
#    leaving the partition table and the LittleFS config partition untouched.
if [ "${DEPLOY}" = "1" ]; then
    if [ -z "${PICOTOOL_BIN}" ]; then
        echo "Error: deploy needs picotool (set PICOTOOL=/path/to/picotool)." >&2
        exit 1
    fi
    echo "==> Deploying ${BUILD_DIR}/firmware.uf2 via ${PICOTOOL_BIN}..."
    "${PICOTOOL_BIN}" load -v -x "${BUILD_DIR}/firmware.uf2" -f
fi
