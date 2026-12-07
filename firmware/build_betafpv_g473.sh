#!/usr/bin/env bash
# Build custom Betaflight 2025.12 firmware for BETAFPV CUBE G4 (BETAFPVG473_V3)
# with:
#   - RX MSP Override channel freshness check (upstream PR #15217)
#   - MSP_RAW_RC_ORIGINAL (243) pre-override RC readback
#   - USE_RX_MSP & USE_RX_MSP_OVERRIDE enabled
#
# Output:
#   build/firmware/betaflight_BETAFPVG473_V3.hex
#   build/firmware/betaflight_BETAFPVG473_V3.bin
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
SRC_BF="${REPO_ROOT}/flyrat_play/gazebo/third_party/betaflight"
WORK_DIR="${REPO_ROOT}/build/firmware/betaflight"
OUT_DIR="${REPO_ROOT}/build/firmware"
PATCH_DIR="${SCRIPT_DIR}/patches"
BASE_REF="${BF_BASE_REF:-origin/2025.12-maintenance}"
JOBS="${JOBS:-$(nproc)}"

mkdir -p "${OUT_DIR}"

if [ ! -d "${WORK_DIR}/.git" ]; then
    echo "[firmware] creating local clone from ${SRC_BF}..."
    rm -rf "${WORK_DIR}"
    git clone --shared --no-checkout "${SRC_BF}" "${WORK_DIR}"
fi

cd "${WORK_DIR}"
git fetch "${SRC_BF}" "+refs/remotes/origin/2025.12-maintenance:refs/remotes/origin/2025.12-maintenance" >/dev/null 2>&1 || true
git checkout -f -B flyrat-g473 "${BASE_REF}"
git clean -fd

# Hydrate config submodule from local reference to avoid network flakiness
if [ -d "${SRC_BF}/src/config/.git" ] || [ -f "${SRC_BF}/src/config/.git" ]; then
    git submodule update --init --reference "${SRC_BF}/src/config" src/config
else
    git submodule update --init src/config
fi

# Reset any previous patches and apply cleanly
for patch in "${PATCH_DIR}"/*.patch; do
    echo "[firmware] applying $(basename "${patch}")..."
    git apply --check "${patch}"
    git apply "${patch}"
done

# Note: Betaflight local (non-CLOUD_BUILD) builds include USE_RX_MSP, USE_RX_MSP_OVERRIDE,
# USE_SERIALRX_SBUS, USE_OSD, USE_TELEMETRY, USE_LED_STRIP by default via common_pre.h.
GCC_VER="$(arm-none-eabi-gcc -dumpversion)"
echo "[firmware] building CONFIG=BETAFPVG473_V3 (gcc=${GCC_VER}, jobs=${JOBS})..."
make CONFIG=BETAFPVG473_V3 GCC_REQUIRED_VERSION="${GCC_VER}" -j"${JOBS}"

HEX_FILE="$(ls -1 obj/betaflight_*_BETAFPVG473_V3.hex | head -n 1)"
ELF_FILE="$(ls -1 obj/main/betaflight_*_BETAFPVG473_V3.elf | head -n 1)"
if [ ! -f "${HEX_FILE}" ] || [ ! -f "${ELF_FILE}" ]; then
    echo "error: expected firmware artifacts not found in ${WORK_DIR}/obj" >&2
    exit 1
fi

cp -f "${HEX_FILE}" "${OUT_DIR}/betaflight_BETAFPVG473_V3.hex"
arm-none-eabi-objcopy -O binary "${ELF_FILE}" "${OUT_DIR}/betaflight_BETAFPVG473_V3.bin"

echo "[firmware] built:"
ls -lh "${OUT_DIR}/betaflight_BETAFPVG473_V3.hex" "${OUT_DIR}/betaflight_BETAFPVG473_V3.bin"
# Verify MSP_RAW_RC_ORIGINAL and rxMspOverride freshness symbols are linked in (LTO-safe)
arm-none-eabi-nm "${ELF_FILE}" | grep -E "rawRcOriginal|lastRxMspRcFrameMs" || {
    echo "error: expected MSP override / 243 symbols missing from ELF!" >&2
    exit 1
}
echo "[firmware] symbols verified OK."
