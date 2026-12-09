#!/usr/bin/env bash
#
# Unified entry point for all real-vehicle operational flows on the
# BETAFPV CUBE G4 + downward OV9281 + downward VL53L5CX + RK3566 platform.
#
# Usage:
#   .script/bringup.sh slam|pilot    [start_foxglove:=true] [fps:=25] [decode:=mpp] ...
#   .script/bringup.sh wifi          [host:=192.168.1.201] [port:=5001] [foxglove:=true]
#   .script/bringup.sh sensors|real  [launch arguments...]
#   .script/bringup.sh raw|calib     [output:=DIR] [duration:=90s] [fps:=20] [preview:=true] ...
#
# Run `.script/bringup.sh <mode> --help` for mode-specific options.
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_WS="${FLYRAT_ROS_WS:-${REPO_ROOT}/flyrat_play/ros2_ws}"

ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
WS_SETUP="${ROS_WS}/install/setup.bash"

usage() {
    cat <<'EOF'
Usage:
  .script/bringup.sh slam|pilot    [start_foxglove:=true] [fps:=25] [decode:=mpp] ...
  .script/bringup.sh wifi          [HOST|host:=IP] [port:=5001] [foxglove:=true|false]
  .script/bringup.sh sensors|real  [launch arguments...]
  .script/bringup.sh raw|calib     [output:=DIR] [duration:=90s] [fps:=20] [preview:=true] ...

Run `.script/bringup.sh <mode> --help` for mode-specific options.
EOF
}

slam_usage() {
    cat <<'EOF'

One-command onboard SLAM + loop closure + 2.5D mapping bring-up:

  adb push -> adb forward 5001 -> device flyrat_pilot (OpenVINS + ToF + LoopMapper)
           -> host flyrat_pilot_bridge -> ROS 2 topics/TF -> Foxglove

Usage:
  .script/bringup.sh slam [start_foxglove:=true] [fps:=25] [decode:=mpp] ...

Environment:
  ROS_DISTRO          ROS 2 distribution (default: jazzy)
  FLYRAT_ROS_WS       ROS 2 workspace (default: <repo>/flyrat_play/ros2_ws)
  FLYRAT_PILOT_BIN    Host aarch64 binary (default: <repo>/build/arm/flyrat_pilot)
  FLYRAT_PUSH_PILOT   Set to 0 to skip pushing the binary
  ADB_SERIAL          Device serial when several devices are connected

Options:
  fps:=N                  Delivered camera/SLAM rate (default: 25; OV9281 captures at 210 fps)
  width:=N / height:=N    Mono image size (default: 640 x 400)
  decode:=mpp|cpu         MJPEG decoder (default: mpp, falls back to cpu on error)
  tof:=true|false         Enable downward VL53L5CX ToF (default: true, owns i2c-2)
  tof_resolution:=4|8     ToF zone grid: 4 (4x4, default) or 8 (8x8)
  tof_hz:=N               ToF ranging rate (default: 60 for 4x4, max 15 for 8x8)
  tof_lever_z:=M          Override ToF z offset from IMU (default: read from camera YAML)
  tof_delay_ms:=MS        ToF timestamp delay compensation (default: 0)
  mapping:=true|false     Enable async DBoW2 LoopMapper & 2.5D elevation grid (default: true)
  vocab:=PATH             Device path to DBoW2 brief_k10L6.bin (default: auto-detect)
  brief_pattern:=PATH     Device path to brief_pattern.yml (default: auto-detect)
  trajectory:=PATH        Device TUM odom trajectory (default: /tmp/flyrat_pilot.tum)
  map_trajectory:=PATH    Device TUM loop-closed map trajectory (optional)
  trace:=DIR              Enable per-stage CSV tracing on the device; pulled to <repo>/trace/
  record:=DIR             Record mono JPEG + IMU + ToF + poses to <DIR>/sensor_bag.bin
  replay:=DIR             Replay a recorded bag; skips camera and MSP
  velocity_log:=PATH      Write per-frame VIO/ToF velocity CSV on the device
  max_frames:=N           Stop after N processed frames (0 = run until Ctrl-C)
  start_foxglove:=true    Also start foxglove_bridge on ws://0.0.0.0:8765
  camera_config:=PATH     Host mono+IMU+ToF YAML pushed to device
  imu_config:=PATH        Host IMU intrinsics YAML pushed to device
  local_port:=PORT        TCP port forwarded over adb (default: 5001)
  map_frame:=... / world_frame:=... / body_frame:=... / publish_tf:=...
                          Forwarded to pilot_bridge.launch.py
  control:=true           Enable VIO/ToF velocity hold (default: off)
  control_stage:=MODE     alt, forward, or full (default: alt)
  hover_throttle:=X       Hover throttle 0..1 (default: 0.5)
  max_speed:=MPS / max_climb:=MPS / max_tilt:=DEG / min_height:=M
  pitch_sign:=S / roll_sign:=S / control_rate:=HZ / control_log:=PATH
  control_dry_run:=true / control_ignore_armed:=true

EOF
}

wifi_usage() {
    cat <<'EOF'

Monitor a flying vehicle over WiFi without USB/adb:

  vehicle flyrat_pilot (0.0.0.0:5001) -> host flyrat_pilot_bridge -> ROS 2 / Foxglove

Usage:
  .script/bringup.sh wifi [HOST|host:=IP] [port:=5001] [foxglove:=true|false]
                          [foxglove_port:=8765] [camera_config:=PATH]

Defaults:
  HOST            192.168.1.201
  port            5001
  foxglove        true
  foxglove_port   8765

EOF
}

raw_usage() {
    cat <<'EOF'

Record raw BETAFPV G4 IMU counts and native downward mono OV9281 MJPEG on the
vehicle for Kalibr calibration, then pull to the host.

Usage:
  .script/bringup.sh raw [output:=DIR] [duration:=90s] [fps:=20]
      [capture_fps:=0] [camera_width:=640] [camera_height:=400]
      [imu_hz:=200] [local:=DIR] [check:=true] [export:=true]
      [require_capture:=true] [push:=0] [preview:=true]
      [preview_port:=5000] [foxglove:=true] [foxglove_port:=8765]
      [imu_corrections:=false]

Notes:
  capture_fps:=0 requests the sensor maximum (210 fps at 640x400 on OV9281)
  while delivering at fps:=20 to keep exposure short for Kalibr.
  preview:=true streams the exact raw IMU and mono frames to the host ROS 2
  receiver and Foxglove bridge (imu_corrections defaults to false).

Environment:
  ADB_SERIAL       adb device serial when several devices are attached
  BUILD_DIR        host cross-build directory (default <repo>/build/arm)
  FLYRAT_PUSH_RAW  0 skips pushing the binary
  ROS_DISTRO       ROS 2 distribution (default jazzy)
  FLYRAT_ROS_WS    ROS 2 workspace (default <repo>/flyrat_play/ros2_ws)

EOF
}

init_adb() {
    ADB=(adb)
    if [ -n "${ADB_SERIAL:-}" ]; then
        ADB+=(-s "${ADB_SERIAL}")
    fi
}

require_adb_device() {
    if ! "${ADB[@]}" get-state >/dev/null 2>&1; then
        echo "error: $1" >&2
        exit 1
    fi
}

source_ros_workspace() {
    local ros_setup="${1:-${ROS_SETUP}}"
    local ws_setup="${2:-${WS_SETUP}}"
    set +u
    # shellcheck disable=SC1090
    source "${ros_setup}"
    # shellcheck disable=SC1090
    source "${ws_setup}"
    set -u
}

parse_duration() {
    case "$1" in
        *h) echo $(( ${1%h} * 3600 )) ;;
        *m) echo $(( ${1%m} * 60 )) ;;
        *s) echo "${1%s}" ;;
        *) echo "$1" ;;
    esac
}

stop_device_processes() {
    local pattern
    for pattern in "$@"; do
        "${ADB[@]}" shell "pkill -INT -f '^${pattern}' 2>/dev/null || true" \
            >/dev/null 2>&1 || true
    done
}

install_cleanup_trap() {
    # shellcheck disable=SC2064
    trap "$1" EXIT INT TERM
}

has_arg() {
    local prefix="$1"
    local arg
    for arg in "${LAUNCH_ARGS[@]}"; do
        [[ "${arg}" == "${prefix}"* ]] && return 0
    done
    return 1
}

# ---------------------------------------------------------------------------
# sensors|real: raw sensor forwarding + optional host odometry_node
# ---------------------------------------------------------------------------
run_sensors() {
    for arg in "$@"; do
        case "${arg}" in
            -h|--help)
                echo "Usage: .script/bringup.sh sensors [start_odometry:=true|false] [start_foxglove:=true] [camera_fps:=30] [record:=true ...]"
                exit 0 ;;
        esac
    done

    HOST_BINARY="${FLYRAT_SENSOR_FORWARDER:-${REPO_ROOT}/build/arm/flyrat_sensor_forwarder}"
    DEVICE_BINARY="${FLYRAT_DEVICE_BINARY:-/tmp/flyrat_sensor_forwarder}"

    if [ ! -f "${ROS_SETUP}" ]; then
        echo "ROS 2 ${ROS_DISTRO} not found: ${ROS_SETUP}" >&2
        exit 1
    fi
    if [ ! -f "${WS_SETUP}" ]; then
        echo "workspace not built: ${WS_SETUP}" >&2
        echo "Build it first: .script/build_ros2.sh" >&2
        exit 1
    fi

    init_adb
    echo "[bringup] adb devices:"
    "${ADB[@]}" devices
    require_adb_device "no adb device. Connect the RK3566 or set ADB_SERIAL."

    LAUNCH_ARGS=()
    LOCAL_PORT=5000
    START_ADB_FORWARD=1
    START_DEVICE=1
    RECORD=0
    RECORD_PATH=""
    RECORD_TOPICS="/flyrat/sensors/imu /flyrat/sensors/mono/compressed /flyrat/sensors/tof_0"
    RECORD_IMU_ONLY=0
    RECORD_STORAGE=mcap
    RECORD_DURATION=0
    RECORD_WARMUP=5
    RECORD_PID=""
    WATCHDOG_PID=""

    for arg in "$@"; do
        case "${arg}" in
            device_binary:=*) DEVICE_BINARY="${arg#device_binary:=}"; LAUNCH_ARGS+=("${arg}") ;;
            local_port:=*) LOCAL_PORT="${arg#local_port:=}"; LAUNCH_ARGS+=("${arg}") ;;
            start_adb_forward:=false|start_adb_forward:=0) START_ADB_FORWARD=0; LAUNCH_ARGS+=("${arg}") ;;
            start_device:=false|start_device:=0) START_DEVICE=0; LAUNCH_ARGS+=("${arg}") ;;
            record:=true|record:=1) RECORD=1 ;;
            record:=*) RECORD=0 ;;
            record_path:=*) RECORD_PATH="${arg#record_path:=}" ;;
            record_topics:=*) RECORD_TOPICS="${arg#record_topics:=}" ;;
            record_imu_only:=true|record_imu_only:=1) RECORD_IMU_ONLY=1 ;;
            record_imu_only:=*) RECORD_IMU_ONLY=0 ;;
            record_storage:=*) RECORD_STORAGE="${arg#record_storage:=}" ;;
            record_duration:=*) RECORD_DURATION="${arg#record_duration:=}" ;;
            record_warmup:=*) RECORD_WARMUP="${arg#record_warmup:=}" ;;
            -h|--help)
                echo "Usage: .script/bringup.sh sensors [start_odometry:=true|false] [start_foxglove:=true] [camera_fps:=30] [record:=true ...]"
                exit 0 ;;
            *) LAUNCH_ARGS+=("${arg}") ;;
        esac
    done

    RECORD_DURATION="$(parse_duration "${RECORD_DURATION}")"
    if ! [[ "${RECORD_DURATION}" =~ ^[0-9]+$ ]]; then
        echo "error: record_duration must be seconds, or use a suffix such as 30m/3h" >&2
        exit 1
    fi
    if ! [[ "${RECORD_WARMUP}" =~ ^[0-9]+$ ]]; then
        echo "error: record_warmup must be a non-negative integer number of seconds" >&2
        exit 1
    fi

    # Stop any running onboard pilot that owns /dev/video10, /dev/i2c-2, /dev/ttyS3.
    stop_device_processes /tmp/flyrat_pilot /userdata/flyrat/bin/flyrat_pilot

    if [ "${FLYRAT_PUSH_FORWARDER:-1}" != "0" ] && [ -f "${HOST_BINARY}" ]; then
        echo "[bringup] pushing ${HOST_BINARY} -> ${DEVICE_BINARY}"
        "${ADB[@]}" push "${HOST_BINARY}" "${DEVICE_BINARY}" >/dev/null
        "${ADB[@]}" shell "chmod +x ${DEVICE_BINARY}"
    elif ! "${ADB[@]}" shell "test -x ${DEVICE_BINARY}" 2>/dev/null; then
        echo "error: ${DEVICE_BINARY} is missing on the device." >&2
        echo "Build it first: .script/build_pilot_arm.sh" >&2
        exit 1
    fi

    source_ros_workspace

    if [ "${RECORD}" -eq 1 ]; then
        if [ -z "${RECORD_PATH}" ]; then
            RECORD_PATH="/tmp/flyrat_bags/$(date +%Y%m%d_%H%M%S)"
        fi
        mkdir -p "$(dirname "${RECORD_PATH}")"
        if [ "${RECORD_IMU_ONLY}" -eq 1 ]; then
            RECORD_TOPICS="/flyrat/sensors/imu"
        fi
        # shellcheck disable=SC2206
        RECORD_TOPIC_ARRAY=(${RECORD_TOPICS})
        if [ "${#RECORD_TOPIC_ARRAY[@]}" -eq 0 ]; then
            echo "error: record_topics is empty" >&2
            exit 1
        fi
        echo "[bringup] recording ${RECORD_TOPIC_ARRAY[*]} -> ${RECORD_PATH}"
        ros2 bag record -s "${RECORD_STORAGE}" -o "${RECORD_PATH}" \
            --topics "${RECORD_TOPIC_ARRAY[@]}" \
            --max-cache-size 268435456 \
            >"${RECORD_PATH}.log" 2>&1 &
        RECORD_PID=$!
        if [ "${RECORD_DURATION}" -gt 0 ]; then
            (
                if [ "${RECORD_WARMUP}" -gt 0 ]; then
                    echo "[bringup] recording warmup: ${RECORD_WARMUP}s (device startup)"
                    sleep "${RECORD_WARMUP}"
                fi
                remaining="${RECORD_DURATION}"
                while [ "${remaining}" -gt 0 ]; do
                    if [ "${remaining}" -le 10 ] || [ $((remaining % 60)) -eq 0 ]; then
                        echo "[bringup] recording stops in ${remaining}s"
                    fi
                    sleep 1
                    remaining=$((remaining - 1))
                done
                echo "[bringup] recording duration reached; finalizing ${RECORD_PATH}"
                kill -TERM "${RECORD_PID}" 2>/dev/null || true
                wait "${RECORD_PID}" 2>/dev/null || true
                echo "[bringup] bag finalized: ${RECORD_PATH}"
                echo "[bringup] bringup is still running; press Ctrl-C to stop it"
            ) &
            WATCHDOG_PID=$!
        fi
    fi

    if [ "${RECORD}" -eq 1 ] && [ "${RECORD_IMU_ONLY}" -eq 0 ] && ! has_arg 'camera_fps:='; then
        LAUNCH_ARGS+=("camera_fps:=30")
    fi

    has_arg 'device_binary:=' || LAUNCH_ARGS+=("device_binary:=${DEVICE_BINARY}")
    if [ -n "${ADB_SERIAL:-}" ]; then
        has_arg 'adb_serial:=' || LAUNCH_ARGS+=("adb_serial:=${ADB_SERIAL}")
    fi

    cleanup_sensors() {
        if [ -n "${WATCHDOG_PID}" ] && kill -0 "${WATCHDOG_PID}" 2>/dev/null; then
            kill -TERM "${WATCHDOG_PID}" 2>/dev/null || true
            wait "${WATCHDOG_PID}" 2>/dev/null || true
        fi
        if [ -n "${RECORD_PID}" ] && kill -0 "${RECORD_PID}" 2>/dev/null; then
            kill -TERM "${RECORD_PID}" 2>/dev/null || true
            wait "${RECORD_PID}" 2>/dev/null || true
        fi
        if [ "${START_ADB_FORWARD}" -eq 1 ]; then
            "${ADB[@]}" forward --remove "tcp:${LOCAL_PORT}" >/dev/null 2>&1 || true
        fi
        if [ "${START_DEVICE}" -eq 1 ]; then
            stop_device_processes "${DEVICE_BINARY}"
        fi
    }
    install_cleanup_trap cleanup_sensors

    ros2 launch flyrat_odometry bringup.launch.py "${LAUNCH_ARGS[@]}"
}

# ---------------------------------------------------------------------------
# slam|pilot: adb push -> adb forward 5001 -> device flyrat_pilot -> bridge
# ---------------------------------------------------------------------------
run_slam() {
    HOST_BINARY="${FLYRAT_PILOT_BIN:-${REPO_ROOT}/build/arm/flyrat_pilot}"
    DEVICE_BINARY="/tmp/flyrat_pilot"
    DEVICE_DIR="/tmp/flyrat/config"
    LOCAL_PORT=5001
    CAMERA_CONFIG="${REPO_ROOT}/libflyrat/configs/camera/ov9281_640x400.yaml"
    IMU_CONFIG="${REPO_ROOT}/flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml"
    WIDTH=640
    HEIGHT=400
    FPS=25
    MAX_FRAMES=0
    DECODE=mpp
    TRACE=""
    RECORD=""
    REPLAY=""
    TOF=1
    TOF_RESOLUTION=4
    TOF_HZ=60
    TOF_LEVER_Z=""
    TOF_DELAY_MS=0.0
    MAPPING=1
    VOCAB=""
    BRIEF_PATTERN=""
    VELOCITY_LOG=""
    CONTROL=0
    CONTROL_STAGE=alt
    HOVER_THROTTLE=0.5
    CONTROL_MAX_SPEED=1.0
    CONTROL_MAX_CLIMB=0.8
    CONTROL_MAX_TILT=20.0
    CONTROL_MIN_HEIGHT=0.2
    CONTROL_PITCH_SIGN=1.0
    CONTROL_ROLL_SIGN=1.0
    CONTROL_LOG=""
    CONTROL_RATE=50
    CONTROL_DRY_RUN=0
    CONTROL_IGNORE_ARMED=0
    STAMP_SOURCE=device
    TIME_OFFSET=0.0
    TRAJECTORY="/tmp/flyrat_pilot.tum"
    MAP_TRAJECTORY=""
    START_FOXGLOVE=0
    LAUNCH_ARGS=()
    FOXGLOVE_PID=""

    for arg in "$@"; do
        case "${arg}" in
            start_foxglove:=true|start_foxglove:=1) START_FOXGLOVE=1 ;;
            start_foxglove:=*) START_FOXGLOVE=0 ;;
            width:=*) WIDTH="${arg#width:=}" ;;
            height:=*) HEIGHT="${arg#height:=}" ;;
            fps:=*) FPS="${arg#fps:=}" ;;
            max_frames:=*) MAX_FRAMES="${arg#max_frames:=}" ;;
            decode:=*) DECODE="${arg#decode:=}" ;;
            trace:=off|trace:=0) TRACE="" ;;
            trace:=*) TRACE="${arg#trace:=}" ;;
            record:=*) RECORD="${arg#record:=}" ;;
            replay:=*) REPLAY="${arg#replay:=}" ;;
            tof:=true|tof:=1) TOF=1 ;;
            tof:=*) TOF=0 ;;
            tof_resolution:=*) TOF_RESOLUTION="${arg#tof_resolution:=}" ;;
            tof_hz:=*) TOF_HZ="${arg#tof_hz:=}" ;;
            tof_lever_z:=*) TOF_LEVER_Z="${arg#tof_lever_z:=}" ;;
            tof_delay_ms:=*) TOF_DELAY_MS="${arg#tof_delay_ms:=}" ;;
            mapping:=true|mapping:=1) MAPPING=1 ;;
            mapping:=*) MAPPING=0 ;;
            vocab:=*) VOCAB="${arg#vocab:=}" ;;
            brief_pattern:=*) BRIEF_PATTERN="${arg#brief_pattern:=}" ;;
            velocity_log:=*) VELOCITY_LOG="${arg#velocity_log:=}" ;;
            control:=true|control:=1) CONTROL=1 ;;
            control:=*) CONTROL=0 ;;
            control_stage:=*) CONTROL_STAGE="${arg#control_stage:=}" ;;
            hover_throttle:=*) HOVER_THROTTLE="${arg#hover_throttle:=}" ;;
            max_speed:=*) CONTROL_MAX_SPEED="${arg#max_speed:=}" ;;
            max_climb:=*) CONTROL_MAX_CLIMB="${arg#max_climb:=}" ;;
            max_tilt:=*) CONTROL_MAX_TILT="${arg#max_tilt:=}" ;;
            min_height:=*) CONTROL_MIN_HEIGHT="${arg#min_height:=}" ;;
            pitch_sign:=*) CONTROL_PITCH_SIGN="${arg#pitch_sign:=}" ;;
            roll_sign:=*) CONTROL_ROLL_SIGN="${arg#roll_sign:=}" ;;
            control_log:=*) CONTROL_LOG="${arg#control_log:=}" ;;
            control_rate:=*) CONTROL_RATE="${arg#control_rate:=}" ;;
            control_dry_run:=true|control_dry_run:=1) CONTROL_DRY_RUN=1 ;;
            control_dry_run:=*) CONTROL_DRY_RUN=0 ;;
            control_ignore_armed:=true|control_ignore_armed:=1) CONTROL_IGNORE_ARMED=1 ;;
            control_ignore_armed:=*) CONTROL_IGNORE_ARMED=0 ;;
            stamp_source:=*) STAMP_SOURCE="${arg#stamp_source:=}" ;;
            time_offset:=*) TIME_OFFSET="${arg#time_offset:=}" ;;
            trajectory:=*) TRAJECTORY="${arg#trajectory:=}" ;;
            map_trajectory:=*) MAP_TRAJECTORY="${arg#map_trajectory:=}" ;;
            local_port:=*) LOCAL_PORT="${arg#local_port:=}" ;;
            camera_config:=*) CAMERA_CONFIG="${arg#camera_config:=}" ;;
            imu_config:=*) IMU_CONFIG="${arg#imu_config:=}" ;;
            map_frame:=*|world_frame:=*|body_frame:=*|publish_tf:=*) LAUNCH_ARGS+=("${arg}") ;;
            -h|--help) slam_usage; exit 0 ;;
            *) echo "error: unknown argument: ${arg}" >&2; slam_usage >&2; exit 2 ;;
        esac
    done

    if [ -n "${RECORD}" ] && [ -n "${REPLAY}" ]; then
        echo "error: record:= and replay:= are mutually exclusive" >&2
        exit 2
    fi
    if [ "${CONTROL}" -eq 1 ] && [ -n "${REPLAY}" ]; then
        echo "error: control:=true is only supported with live camera/MSP" >&2
        exit 2
    fi
    case "${DECODE}" in
        cpu|mpp) ;;
        *) echo "error: decode must be 'cpu' or 'mpp'" >&2; exit 2 ;;
    esac
    case "${TOF_RESOLUTION}" in
        4|8) ;;
        *) echo "error: tof_resolution must be 4 or 8" >&2; exit 2 ;;
    esac
    if [ "${TOF_RESOLUTION}" -eq 8 ] && [ "${TOF_HZ}" -gt 15 ]; then
        TOF_HZ=15
    fi
    if [ -n "${TOF_LEVER_Z}" ]; then
        case "${TOF_LEVER_Z}" in
            *[!0-9eE+.-]*) echo "error: tof_lever_z must be a number" >&2; exit 2 ;;
        esac
    fi
    case "${TOF_DELAY_MS}" in
        ""|*[!0-9eE+.-]*) echo "error: tof_delay_ms must be a number" >&2; exit 2 ;;
    esac
    case "${CONTROL_STAGE}" in
        alt|forward|full) ;;
        *) echo "error: control_stage must be alt, forward, or full" >&2; exit 2 ;;
    esac
    for control_number in "${HOVER_THROTTLE}" "${CONTROL_MAX_SPEED}" \
        "${CONTROL_MAX_CLIMB}" "${CONTROL_MAX_TILT}" "${CONTROL_MIN_HEIGHT}" \
        "${CONTROL_PITCH_SIGN}" "${CONTROL_ROLL_SIGN}" "${CONTROL_RATE}"; do
        case "${control_number}" in
            ""|*[!0-9eE+.-]*)
                echo "error: control numeric options must be numbers" >&2
                exit 2 ;;
        esac
    done

    if [ ! -f "${ROS_SETUP}" ]; then
        echo "error: ROS 2 ${ROS_DISTRO} not found: ${ROS_SETUP}" >&2
        exit 1
    fi
    if [ ! -f "${WS_SETUP}" ]; then
        echo "error: workspace not built: ${WS_SETUP}" >&2
        echo "Build it first: .script/build_ros2.sh" >&2
        exit 1
    fi
    if [ ! -f "${CAMERA_CONFIG}" ]; then
        echo "error: camera calibration not found: ${CAMERA_CONFIG}" >&2
        exit 1
    fi
    if [ ! -f "${IMU_CONFIG}" ]; then
        echo "error: IMU calibration not found: ${IMU_CONFIG}" >&2
        exit 1
    fi

    init_adb
    echo "[bringup] adb devices:"
    "${ADB[@]}" devices
    require_adb_device "no adb device. Connect the RK3566 or set ADB_SERIAL."

    # Stop any existing process holding /dev/video10, /dev/i2c-2, or /dev/ttyS3.
    stop_device_processes "${DEVICE_BINARY}" /userdata/flyrat/bin/flyrat_pilot /tmp/flyrat_sensor_forwarder

    if [ "${FLYRAT_PUSH_PILOT:-1}" != "0" ]; then
        if [ ! -f "${HOST_BINARY}" ]; then
            echo "error: ${HOST_BINARY} not found." >&2
            echo "Build it with .script/build_pilot_arm.sh" >&2
            exit 1
        fi
        echo "[bringup] pushing ${HOST_BINARY} -> ${DEVICE_BINARY}"
        "${ADB[@]}" push "${HOST_BINARY}" "${DEVICE_BINARY}" >/dev/null
        "${ADB[@]}" shell "chmod +x ${DEVICE_BINARY}"
    else
        "${ADB[@]}" shell "test -x ${DEVICE_BINARY}" || {
            echo "error: ${DEVICE_BINARY} is missing on the device." >&2
            exit 1
        }
    fi

    echo "[bringup] pushing calibration files to ${DEVICE_DIR}"
    "${ADB[@]}" shell "mkdir -p ${DEVICE_DIR}"
    "${ADB[@]}" push "${CAMERA_CONFIG}" "${DEVICE_DIR}/camera.yaml" >/dev/null
    "${ADB[@]}" push "${IMU_CONFIG}" "${DEVICE_DIR}/imu.yaml" >/dev/null

    cleanup_slam() {
        if [ "${START_FOXGLOVE}" -eq 1 ] && [ -n "${FOXGLOVE_PID}" ] \
            && kill -0 "${FOXGLOVE_PID}" 2>/dev/null; then
            kill -TERM "${FOXGLOVE_PID}" 2>/dev/null || true
            wait "${FOXGLOVE_PID}" 2>/dev/null || true
        fi
        stop_device_processes "${DEVICE_BINARY}"
        # Allow flyrat_pilot to flush trajectories / bag footer before pulling logs.
        sleep 1
        if [ -n "${TRACE}" ] \
            && "${ADB[@]}" shell "test -d ${TRACE}" >/dev/null 2>&1; then
            mkdir -p "${REPO_ROOT}/trace"
            if "${ADB[@]}" pull "${TRACE}" "${REPO_ROOT}/trace/" >/dev/null 2>&1; then
                echo "[bringup] trace saved to ${REPO_ROOT}/trace/$(basename "${TRACE}")"
            fi
        fi
        if [ -n "${CONTROL_LOG}" ] \
            && "${ADB[@]}" shell "test -f ${CONTROL_LOG}" >/dev/null 2>&1; then
            mkdir -p "${REPO_ROOT}/control"
            if "${ADB[@]}" pull "${CONTROL_LOG}" "${REPO_ROOT}/control/" >/dev/null 2>&1; then
                echo "[bringup] control log saved to ${REPO_ROOT}/control/$(basename "${CONTROL_LOG}")"
            fi
        fi
        "${ADB[@]}" forward --remove "tcp:${LOCAL_PORT}" >/dev/null 2>&1 || true
    }
    install_cleanup_trap cleanup_slam

    "${ADB[@]}" forward --remove "tcp:${LOCAL_PORT}" >/dev/null 2>&1 || true
    "${ADB[@]}" forward "tcp:${LOCAL_PORT}" "tcp:${LOCAL_PORT}" >/dev/null

    source_ros_workspace

    if [ "${START_FOXGLOVE}" -eq 1 ]; then
        "${SCRIPT_DIR}/foxglove.sh" >/tmp/flyrat_foxglove.log 2>&1 &
        FOXGLOVE_PID=$!
        echo "[bringup] foxglove bridge started (log: /tmp/flyrat_foxglove.log)"
    fi

    SOURCE="camera ${WIDTH}x${HEIGHT}@${FPS}"
    if [ -n "${REPLAY}" ]; then
        SOURCE="replay ${REPLAY}"
    fi
    echo "[bringup] starting onboard OpenVINS+ToF+LoopMapper (decode ${DECODE}, ${SOURCE}${TRACE:+, trace ${TRACE}})"
    "${ADB_CMD[@]}" shell 'for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do [ -w "$g" ] && echo performance > "$g"; done' 2>/dev/null || true
    DEVICE_ARGS=(
        --camera-config "${DEVICE_DIR}/camera.yaml"
        --imu-config "${DEVICE_DIR}/imu.yaml"
        --msp-device /dev/ttyS3
        --camera-device /dev/video10
        --width "${WIDTH}"
        --height "${HEIGHT}"
        --fps "${FPS}"
        --max-frames "${MAX_FRAMES}"
        --decode "${DECODE}"
        --pose-port "${LOCAL_PORT}"
        --trajectory "${TRAJECTORY}"
    )
    if [ -n "${MAP_TRAJECTORY}" ]; then
        DEVICE_ARGS+=(--map-trajectory "${MAP_TRAJECTORY}")
    fi
    if [ "${TOF}" -eq 1 ]; then
        DEVICE_ARGS+=(--tof --tof-resolution "${TOF_RESOLUTION}" --tof-hz "${TOF_HZ}" --tof-delay-ms "${TOF_DELAY_MS}")
        if [ -n "${TOF_LEVER_Z}" ]; then
            DEVICE_ARGS+=(--tof-lever-z "${TOF_LEVER_Z}")
        fi
    fi
    if [ "${MAPPING}" -eq 0 ]; then
        DEVICE_ARGS+=(--no-mapping)
    fi
    if [ -n "${VOCAB}" ]; then
        DEVICE_ARGS+=(--vocab "${VOCAB}")
    fi
    if [ -n "${BRIEF_PATTERN}" ]; then
        DEVICE_ARGS+=(--brief-pattern "${BRIEF_PATTERN}")
    fi
    if [ -n "${VELOCITY_LOG}" ]; then
        DEVICE_ARGS+=(--velocity-log "${VELOCITY_LOG}")
    fi
    if [ "${CONTROL}" -eq 1 ]; then
        DEVICE_ARGS+=(--control --control-stage "${CONTROL_STAGE}"
            --hover-throttle "${HOVER_THROTTLE}"
            --max-speed "${CONTROL_MAX_SPEED}"
            --max-climb "${CONTROL_MAX_CLIMB}"
            --max-tilt "${CONTROL_MAX_TILT}"
            --min-height "${CONTROL_MIN_HEIGHT}"
            --pitch-sign "${CONTROL_PITCH_SIGN}"
            --roll-sign "${CONTROL_ROLL_SIGN}"
            --control-rate "${CONTROL_RATE}")
        if [ -n "${CONTROL_LOG}" ]; then
            DEVICE_ARGS+=(--control-log "${CONTROL_LOG}")
        fi
        if [ "${CONTROL_DRY_RUN}" -eq 1 ]; then
            DEVICE_ARGS+=(--control-dry-run)
        fi
        if [ "${CONTROL_IGNORE_ARMED}" -eq 1 ]; then
            DEVICE_ARGS+=(--control-ignore-armed)
        fi
        if [ "${TOF}" -ne 1 ]; then
            echo "[bringup] warning: control without tof:=true; altitude hold will use VIO vertical velocity" >&2
        fi
    fi
    if [ -n "${TRACE}" ]; then
        DEVICE_ARGS+=(--trace "${TRACE}")
    fi
    if [ -n "${RECORD}" ]; then
        DEVICE_ARGS+=(--record "${RECORD}")
    fi
    if [ -n "${REPLAY}" ]; then
        DEVICE_ARGS+=(--replay "${REPLAY}")
    fi
    "${ADB[@]}" shell "exec ${DEVICE_BINARY} ${DEVICE_ARGS[*]}" &

    echo "[bringup] host bridge on tcp:${LOCAL_PORT}"
    ros2 launch flyrat_pilot_bridge pilot_bridge.launch.py \
        port:="${LOCAL_PORT}" \
        camera_config_path:="${CAMERA_CONFIG}" \
        stamp_source:="${STAMP_SOURCE}" \
        time_offset:="${TIME_OFFSET}" \
        "${LAUNCH_ARGS[@]+"${LAUNCH_ARGS[@]}"}"
}

# ---------------------------------------------------------------------------
# wifi: monitor an onboard flyrat_pilot over WiFi (no USB/adb required)
# ---------------------------------------------------------------------------
run_wifi() {
    local host="192.168.1.201"
    local port="5001"
    local foxglove_port="8765"
    local start_foxglove=1
    local camera_config="${REPO_ROOT}/libflyrat/configs/camera/ov9281_640x400.yaml"

    for arg in "$@"; do
        case "${arg}" in
            host:=*) host="${arg#host:=}" ;;
            port:=*) port="${arg#port:=}" ;;
            foxglove:=true|foxglove:=1) start_foxglove=1 ;;
            foxglove:=false|foxglove:=0|--no-foxglove) start_foxglove=0 ;;
            foxglove_port:=*) foxglove_port="${arg#foxglove_port:=}" ;;
            camera_config:=*) camera_config="${arg#camera_config:=}" ;;
            -h|--help) wifi_usage; exit 0 ;;
            -*) echo "error: unknown argument: ${arg}" >&2; wifi_usage >&2; exit 2 ;;
            *) host="${arg}" ;;
        esac
    done

    if [ ! -f "${ROS_SETUP}" ]; then
        echo "error: ROS 2 ${ROS_DISTRO} not found: ${ROS_SETUP}" >&2
        exit 1
    fi
    if [ ! -f "${WS_SETUP}" ]; then
        echo "error: workspace not built: ${WS_SETUP}; run .script/build_ros2.sh" >&2
        exit 1
    fi

    source_ros_workspace

    if ! ping -c 1 -W 2 "${host}" >/dev/null 2>&1; then
        echo "[wifi] warning: ${host} does not answer ping; continuing anyway" >&2
    fi

    local bridge_log="/tmp/flyrat_bridge.log"
    local foxglove_log="/tmp/flyrat_foxglove.log"
    BRIDGE_PID=""
    FOXGLOVE_PID=""

    cleanup_wifi() {
        trap - INT TERM EXIT
        if [ -n "${FOXGLOVE_PID}" ] && kill -0 "${FOXGLOVE_PID}" 2>/dev/null; then
            kill -INT "${FOXGLOVE_PID}" 2>/dev/null || true
        fi
        if [ -n "${BRIDGE_PID}" ] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
            kill -INT "${BRIDGE_PID}" 2>/dev/null || true
        fi
        wait 2>/dev/null || true
    }
    install_cleanup_trap cleanup_wifi

    : >"${bridge_log}"
    ros2 launch flyrat_pilot_bridge pilot_bridge.launch.py \
        host:="${host}" port:="${port}" camera_config_path:="${camera_config}" \
        >"${bridge_log}" 2>&1 &
    BRIDGE_PID=$!

    sleep 2
    if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
        echo "[wifi] bridge failed to start; log follows:" >&2
        tail -n 40 "${bridge_log}" >&2
        exit 1
    fi

    echo "[wifi] telemetry: tcp ${host}:${port} -> /flyrat/odometry/*, /flyrat/map/*, /flyrat/sensors/{imu,tof_0}"
    echo "[wifi] bridge log: ${bridge_log}"

    if [ "${start_foxglove}" -eq 1 ]; then
        : >"${foxglove_log}"
        "${SCRIPT_DIR}/foxglove.sh" --port "${foxglove_port}" >"${foxglove_log}" 2>&1 &
        FOXGLOVE_PID=$!
        echo "[wifi] foxglove: ws://localhost:${foxglove_port} (log: ${foxglove_log})"
    fi

    echo "[wifi] press Ctrl-C to stop"
    wait "${BRIDGE_PID}"
}

# ---------------------------------------------------------------------------
# raw|calib: record raw IMU counts + native mono MJPEG, pull, optional export
# ---------------------------------------------------------------------------
run_raw() {
    BUILD_DIR="${BUILD_DIR:-${REPO_ROOT}/build/arm}"
    DEVICE_BINARY="/tmp/flyrat_raw_recorder"
    LOCAL_ROOT="${LOCAL_ROOT:-${REPO_ROOT}/flyrat_raw}"
    REMOTE_DIR=""
    DURATION="0"
    FPS="20"
    CAPTURE_FPS="0"
    IMU_HZ="200"
    MSP_DEVICE="/dev/ttyS3"
    MSP_BAUD="921600"
    CAMERA_DEVICE="/dev/video10"
    CAMERA_WIDTH="640"
    CAMERA_HEIGHT="400"
    CHECK=0
    EXPORT=0
    REQUIRE_CAPTURE=0
    PREVIEW=0
    FOXGLOVE=1
    PREVIEW_PORT=5000
    FOXGLOVE_PORT=8765
    IMU_CORRECTIONS="false"
    PUSH="${FLYRAT_PUSH_RAW:-1}"

    for arg in "$@"; do
        case "${arg}" in
            output:=*) REMOTE_DIR="${arg#output:=}" ;;
            local:=*) LOCAL_ROOT="${arg#local:=}" ;;
            duration:=*) DURATION="${arg#duration:=}" ;;
            fps:=*) FPS="${arg#fps:=}" ;;
            capture_fps:=*) CAPTURE_FPS="${arg#capture_fps:=}" ;;
            imu_hz:=*) IMU_HZ="${arg#imu_hz:=}" ;;
            msp_device:=*) MSP_DEVICE="${arg#msp_device:=}" ;;
            msp_baud:=*) MSP_BAUD="${arg#msp_baud:=}" ;;
            camera_device:=*) CAMERA_DEVICE="${arg#camera_device:=}" ;;
            camera_width:=*) CAMERA_WIDTH="${arg#camera_width:=}" ;;
            camera_height:=*) CAMERA_HEIGHT="${arg#camera_height:=}" ;;
            check:=true) CHECK=1 ;;
            check:=false) CHECK=0 ;;
            export:=true) EXPORT=1 ;;
            export:=false) EXPORT=0 ;;
            require_capture:=true) REQUIRE_CAPTURE=1 ;;
            require_capture:=false) REQUIRE_CAPTURE=0 ;;
            preview:=true) PREVIEW=1 ;;
            preview:=false) PREVIEW=0 ;;
            preview_port:=*) PREVIEW_PORT="${arg#preview_port:=}" ;;
            foxglove:=true) FOXGLOVE=1 ;;
            foxglove:=false) FOXGLOVE=0 ;;
            foxglove_port:=*) FOXGLOVE_PORT="${arg#foxglove_port:=}" ;;
            imu_corrections:=true) IMU_CORRECTIONS="true" ;;
            imu_corrections:=false) IMU_CORRECTIONS="false" ;;
            push:=0) PUSH=0 ;;
            push:=1) PUSH=1 ;;
            -h|--help) raw_usage; exit 0 ;;
            *) echo "error: unknown argument: ${arg}" >&2; exit 2 ;;
        esac
    done

    init_adb
    require_adb_device "no adb device; check USB and ADB_SERIAL"

    if [ "${PUSH}" -eq 1 ]; then
        HOST_BINARY="${BUILD_DIR}/flyrat_raw_recorder"
        if [ ! -x "${HOST_BINARY}" ]; then
            echo "error: ${HOST_BINARY} not found; run .script/build_pilot_arm.sh" >&2
            exit 1
        fi
        echo "[raw] pushing ${HOST_BINARY} -> ${DEVICE_BINARY}"
        "${ADB[@]}" push "${HOST_BINARY}" "${DEVICE_BINARY}" >/dev/null
        "${ADB[@]}" shell "chmod +x ${DEVICE_BINARY}"
    fi

    stop_device_processes /tmp/flyrat_sensor_forwarder /tmp/flyrat_pilot /userdata/flyrat/bin/flyrat_pilot "${DEVICE_BINARY}"

    DEVICE_ARGS=(
        --msp-device "${MSP_DEVICE}"
        --msp-baud "${MSP_BAUD}"
        --imu-hz "${IMU_HZ}"
        --camera-device "${CAMERA_DEVICE}"
        --camera-width "${CAMERA_WIDTH}"
        --camera-height "${CAMERA_HEIGHT}"
        --camera-capture-fps "${CAPTURE_FPS}"
        --camera-fps "${FPS}"
    )
    if [ "${REQUIRE_CAPTURE}" -eq 1 ]; then
        DEVICE_ARGS+=(--require-capture-fps)
    fi
    if [ "${PREVIEW}" -eq 1 ]; then
        DEVICE_ARGS+=(--preview --preview-address 127.0.0.1
            --preview-port "${PREVIEW_PORT}")
    fi

    if [ "${CHECK}" -eq 1 ]; then
        echo "[raw] checking devices"
        exec "${ADB[@]}" shell "exec ${DEVICE_BINARY} --check ${DEVICE_ARGS[*]}"
    fi

    if [ -z "${REMOTE_DIR}" ]; then
        REMOTE_DIR="/userdata/flyrat_raw/$(date +%Y%m%d_%H%M%S)"
    fi
    REMOTE_DIR="${REMOTE_DIR%/}"
    "${ADB[@]}" shell "mkdir -p '${REMOTE_DIR}'"

    PREVIEW_PID=""
    FOXGLOVE_PID=""
    RECORD_PID=""

    start_preview() {
        if [ ! -f "${ROS_SETUP}" ]; then
            echo "error: ROS 2 setup not found: ${ROS_SETUP}" >&2
            exit 1
        fi
        if [ ! -f "${WS_SETUP}" ]; then
            echo "error: ROS workspace not built: ${WS_SETUP}; run .script/build_ros2.sh" >&2
            exit 1
        fi

        source_ros_workspace

        "${ADB[@]}" forward --remove "tcp:${PREVIEW_PORT}" >/dev/null 2>&1 || true
        echo "[preview] adb forward tcp:${PREVIEW_PORT} -> tcp:${PREVIEW_PORT}"
        if ! "${ADB[@]}" forward "tcp:${PREVIEW_PORT}" "tcp:${PREVIEW_PORT}" >/dev/null; then
            echo "error: adb forward failed for tcp:${PREVIEW_PORT}" >&2
            exit 1
        fi

        echo "[preview] sensor receiver: imu_corrections:=${IMU_CORRECTIONS}"
        ros2 launch flyrat_sensors sensors.launch.py \
            host:=127.0.0.1 \
            port:="${PREVIEW_PORT}" \
            imu_corrections:="${IMU_CORRECTIONS}" \
            >/tmp/flyrat_raw_preview.log 2>&1 &
        PREVIEW_PID=$!

        if [ "${FOXGLOVE}" -eq 1 ]; then
            echo "[preview] Foxglove: ws://<this-host>:${FOXGLOVE_PORT}"
            "${SCRIPT_DIR}/foxglove.sh" --port "${FOXGLOVE_PORT}" \
                >/tmp/flyrat_foxglove.log 2>&1 &
            FOXGLOVE_PID=$!
        fi

        echo "[preview] topics: /flyrat/sensors/imu"
        echo "[preview]         /flyrat/sensors/mono/image_raw"
        echo "[preview]         /flyrat/sensors/mono/compressed"
        echo "[preview]         /flyrat/sensors/tof_0"
    }

    cleanup_raw() {
        if [ -n "${FOXGLOVE_PID}" ] && kill -0 "${FOXGLOVE_PID}" 2>/dev/null; then
            kill -TERM "${FOXGLOVE_PID}" 2>/dev/null || true
            wait "${FOXGLOVE_PID}" 2>/dev/null || true
        fi
        if [ -n "${PREVIEW_PID}" ] && kill -0 "${PREVIEW_PID}" 2>/dev/null; then
            kill -TERM "${PREVIEW_PID}" 2>/dev/null || true
            wait "${PREVIEW_PID}" 2>/dev/null || true
        fi
        if [ "${PREVIEW}" -eq 1 ]; then
            "${ADB[@]}" forward --remove "tcp:${PREVIEW_PORT}" >/dev/null 2>&1 || true
        fi
        if [ -n "${RECORD_PID}" ] && kill -0 "${RECORD_PID}" 2>/dev/null; then
            kill "${RECORD_PID}" 2>/dev/null || true
        fi
        stop_device_processes "${DEVICE_BINARY}"
        if [ -n "${RECORD_PID}" ]; then
            sleep 1
        fi
    }
    install_cleanup_trap cleanup_raw

    if [ "${PREVIEW}" -eq 1 ]; then
        start_preview
    fi

    echo "[raw] recording ${CAMERA_WIDTH}x${CAMERA_HEIGHT} for ${DURATION} at ${FPS} fps (capture ${CAPTURE_FPS:-max}) to ${REMOTE_DIR}"
    "${ADB[@]}" shell "exec ${DEVICE_BINARY} --output ${REMOTE_DIR} --duration ${DURATION} ${DEVICE_ARGS[*]}" &
    RECORD_PID=$!

    set +e
    wait "${RECORD_PID}"
    STATUS=$?
    set -e
    RECORD_PID=""

    LOCAL_TARGET="${LOCAL_ROOT}/$(basename "${REMOTE_DIR}")"
    mkdir -p "${LOCAL_ROOT}" "${LOCAL_TARGET}"
    echo "[raw] pulling ${REMOTE_DIR} -> ${LOCAL_TARGET}"
    "${ADB[@]}" pull "${REMOTE_DIR}/." "${LOCAL_TARGET}" >/dev/null
    echo "[raw] local bag: ${LOCAL_TARGET}"

    if [ "${EXPORT}" -eq 1 ]; then
        EXPORT_DIR="${LOCAL_TARGET}_export"
        python3 "${REPO_ROOT}/flyrat_pilot/tools/raw_export.py" \
            --input "${LOCAL_TARGET}" --output "${EXPORT_DIR}"
        echo "[raw] kalibr folder: ${EXPORT_DIR}"
    fi

    if [ "${STATUS}" -ne 0 ]; then
        echo "error: recorder exited with status ${STATUS}" >&2
        exit "${STATUS}"
    fi
}

if [ "$#" -eq 0 ]; then
    usage
    exit 1
fi

mode="$1"
shift

case "${mode}" in
    sensors|real)
        run_sensors "$@"
        ;;
    slam|pilot)
        run_slam "$@"
        ;;
    wifi|monitor)
        run_wifi "$@"
        ;;
    raw|calib)
        run_raw "$@"
        ;;
    -h|--help|help)
        usage
        ;;
    *)
        echo "error: unknown mode '${mode}'" >&2
        usage >&2
        exit 1
        ;;
esac
