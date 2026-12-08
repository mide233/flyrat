#!/usr/bin/env bash
#
# Unified build script for flyrat: host libraries/pilot, ROS 2 workspace,
# Gazebo + Betaflight SITL simulation, RK3566 cross-compilation, and BETAFPV
# CUBE G4 flight-controller firmware.
#
# Usage:
#   .script/build_all.sh [options]
#
# Target selection (default: --lib --pilot --sim --ros):
#   --lib               build host libflyrat core, tools, and unit tests
#   --pilot             build host flyrat_pilot, forwarder, recorder, and tests
#   --ros               build the ROS 2 workspace (flyrat_play/ros2_ws)
#   --sim               build Betaflight SITL ELF and Gazebo bridge plugin
#   --arm               cross-compile the RK3566 (aarch64) onboard binaries
#   --static-forwarder  with --arm, also build the fully static forwarder
#   --firmware          build the custom BETAFPV CUBE G4 Betaflight firmware
#
# Modifiers:
#   --no-tests          skip ctest runs on host builds
#   --no-sim            in default full mode, skip simulation artifacts
#   --no-ros            in default full mode, skip the ROS 2 workspace
#   --debug             configure host CMake builds as Debug (default: Release)
#   --clean             remove the selected build directories before building
#   -h, --help          show this help
#
# Outputs:
#   build/host/libflyrat                      host core library, tests, and tools
#   build/host/pilot                          host flyrat_pilot, forwarder, recorder, decode_bench
#   build/arm/                                stripped RK3566 binaries
#   build/firmware/                           BETAFPVG473_V3 .hex/.bin firmware
#   flyrat_play/ros2_ws/install/              ROS 2 packages
#   flyrat_play/gazebo/third_party/...        Betaflight SITL ELF & libBetaflightPlugin.so
#
# Environment:
#   JOBS                parallel compile jobs (default: nproc)
#   BETAFLIGHT_TARGET   SITL target name (default: SITL)
#
set -euo pipefail

usage() {
    awk 'NR > 1 && /^set -euo pipefail/ { exit } NR > 1 { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_ROOT="${REPO_ROOT}/build"
HOST_BUILD="${BUILD_ROOT}/host"
JOBS="${JOBS:-$(nproc)}"

SEL_LIB=0
SEL_PILOT=0
SEL_SIM=0
SEL_ROS=0
SEL_ARM=0
SEL_FIRMWARE=0
EXPLICIT_TARGET=0

SKIP_SIM=0
SKIP_ROS=0
STATIC_FORWARDER=0
RUN_TESTS=1
BUILD_TYPE=Release
CLEAN=0

for arg in "$@"; do
    case "${arg}" in
        --lib) SEL_LIB=1; EXPLICIT_TARGET=1 ;;
        --pilot) SEL_PILOT=1; EXPLICIT_TARGET=1 ;;
        --sim) SEL_SIM=1; EXPLICIT_TARGET=1 ;;
        --ros) SEL_ROS=1; EXPLICIT_TARGET=1 ;;
        --arm) SEL_ARM=1; EXPLICIT_TARGET=1 ;;
        --static-forwarder) SEL_ARM=1; STATIC_FORWARDER=1; EXPLICIT_TARGET=1 ;;
        --firmware) SEL_FIRMWARE=1; EXPLICIT_TARGET=1 ;;
        --no-tests) RUN_TESTS=0 ;;
        --no-sim) SKIP_SIM=1 ;;
        --no-ros) SKIP_ROS=1 ;;
        --debug) BUILD_TYPE=Debug ;;
        --clean) CLEAN=1 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "error: unknown argument: ${arg}" >&2; usage >&2; exit 2 ;;
    esac
done

if [ "${EXPLICIT_TARGET}" -eq 0 ]; then
    SEL_LIB=1
    SEL_PILOT=1
    SEL_SIM=$((1 - SKIP_SIM))
    SEL_ROS=$((1 - SKIP_ROS))
fi

CLEAN_ARG=()
[ "${CLEAN}" -eq 1 ] && CLEAN_ARG=(--clean)

build_sim() {
    local sim_dir="${REPO_ROOT}/flyrat_play/gazebo"
    local bf_dir="${sim_dir}/third_party/betaflight"
    local aero_dir="${sim_dir}/third_party/aeroloop_gazebo"
    local target="${BETAFLIGHT_TARGET:-SITL}"

    if [ ! -d "${bf_dir}" ]; then
        echo "error: ${bf_dir} not found; run: git submodule update --init --recursive" >&2
        exit 1
    fi
    if [ ! -d "${aero_dir}" ]; then
        echo "error: ${aero_dir} not found; run: git submodule update --init --recursive" >&2
        exit 1
    fi
    if ! pkg-config --exists gz-sim8; then
        echo "error: gz-sim8 development files not found (need Gazebo Harmonic)." >&2
        exit 1
    fi

    echo "[build_all] building Betaflight SITL (TARGET=${target}, jobs=${JOBS})..."
    (
        cd "${bf_dir}"
        git submodule update --init
        if [ "${CLEAN}" -eq 1 ]; then
            make clean
        fi
        make "TARGET=${target}" -j"${JOBS}"
    )
    local elf="${bf_dir}/obj/main/betaflight_${target}.elf"
    if [ ! -f "${elf}" ]; then
        echo "error: expected SITL artifact not found: ${elf}" >&2
        exit 1
    fi
    echo "[build_all] Betaflight SITL: ${elf}"

    echo "[build_all] building Gazebo Betaflight plugin..."
    (
        cd "${aero_dir}"
        if ! grep -q "waitMs = 2;" plugins/BetaflightPlugin.cc; then
            echo "error: ${aero_dir} is missing the physics-thread fix; update submodules" >&2
            exit 1
        fi
        rm -rf plugins/build
        ./build_plugin.sh
    )
    local plugin="${aero_dir}/plugins/build/libBetaflightPlugin.so"
    if [ ! -f "${plugin}" ]; then
        echo "error: expected Gazebo plugin not found: ${plugin}" >&2
        exit 1
    fi
    echo "[build_all] Gazebo plugin: ${plugin}"
}

if [ "${SEL_LIB}" -eq 1 ]; then
    if [ "${CLEAN}" -eq 1 ]; then
        echo "[build_all] cleaning ${HOST_BUILD}/libflyrat"
        rm -rf "${HOST_BUILD}/libflyrat"
    fi
    cmake -S "${REPO_ROOT}/libflyrat" -B "${HOST_BUILD}/libflyrat" \
        -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"
    cmake --build "${HOST_BUILD}/libflyrat" -j "${JOBS}"
    if [ "${RUN_TESTS}" -eq 1 ]; then
        ctest --test-dir "${HOST_BUILD}/libflyrat" --output-on-failure
    fi
    echo "[build_all] host libflyrat: ${HOST_BUILD}/libflyrat"
fi

if [ "${SEL_PILOT}" -eq 1 ]; then
    if [ "${CLEAN}" -eq 1 ]; then
        echo "[build_all] cleaning ${HOST_BUILD}/pilot"
        rm -rf "${HOST_BUILD}/pilot"
    fi
    cmake -S "${REPO_ROOT}/flyrat_pilot" -B "${HOST_BUILD}/pilot" \
        -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"
    cmake --build "${HOST_BUILD}/pilot" -j "${JOBS}"
    if [ "${RUN_TESTS}" -eq 1 ]; then
        ctest --test-dir "${HOST_BUILD}/pilot" --output-on-failure
    fi
    echo "[build_all] host flyrat_pilot: ${HOST_BUILD}/pilot/flyrat_pilot"
fi

if [ "${SEL_SIM}" -eq 1 ]; then
    build_sim
fi

if [ "${SEL_ROS}" -eq 1 ]; then
    "${SCRIPT_DIR}/build_ros2.sh" "${CLEAN_ARG[@]}"
fi

if [ "${SEL_ARM}" -eq 1 ]; then
    ARM_ARGS=("${CLEAN_ARG[@]}")
    [ "${STATIC_FORWARDER}" -eq 1 ] && ARM_ARGS+=(--static-forwarder)
    "${SCRIPT_DIR}/build_pilot_arm.sh" "${ARM_ARGS[@]}"
fi

if [ "${SEL_FIRMWARE}" -eq 1 ]; then
    "${REPO_ROOT}/firmware/build_betafpv_g473.sh"
fi

echo "[build_all] all requested artifacts built"
