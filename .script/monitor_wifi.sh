#!/usr/bin/env bash
#
# Monitor a flying vehicle over WiFi: bridge the telemetry stream from the
# on-vehicle flyrat_pilot into ROS 2 and (optionally) start the Foxglove bridge.
#
# The vehicle must already be running the pilot with
#   --pose-address 0.0.0.0 --pose-port 5001
# which is what /userdata/flyrat/run/record.sh and pilot.sh now pass by default.
#
# Usage:
#   .script/monitor_wifi.sh [HOST] [--port PORT] [--no-foxglove] [--foxglove-port PORT]
#
#   HOST              vehicle address (default 192.168.1.201)
#   --port PORT       telemetry TCP port on the vehicle (default 5001)
#   --no-foxglove     only run the bridge, do not start foxglove_bridge
#   --foxglove-port   Foxglove websocket port (default 8765)
#
# Environment:
#   ROS_DISTRO        ROS 2 distribution (default jazzy)
#
# Ctrl-C stops both the bridge and the Foxglove bridge.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

usage() {
    awk 'NR > 1 && /^set -euo pipefail/ { exit } NR > 1 { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
}

HOST=192.168.1.201
PORT=5001
FOXGLOVE_PORT=8765
START_FOXGLOVE=1

while [ $# -gt 0 ]; do
    case "$1" in
        --port)
            PORT="${2:?--port requires a value}"
            shift 2
            ;;
        --no-foxglove)
            START_FOXGLOVE=0
            shift
            ;;
        --foxglove-port)
            FOXGLOVE_PORT="${2:?--foxglove-port requires a value}"
            shift 2
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        -*)
            echo "unknown argument: $1" >&2
            usage >&2
            exit 2
            ;;
        *)
            HOST="$1"
            shift
            ;;
    esac
done

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
WS_SETUP="${REPO_ROOT}/flyrat_play/ros2_ws/install/setup.bash"

if [ ! -f "${ROS_SETUP}" ]; then
    echo "ROS 2 ${ROS_DISTRO} not found: ${ROS_SETUP}" >&2
    exit 1
fi
if [ ! -f "${WS_SETUP}" ]; then
    echo "workspace not built: ${WS_SETUP}" >&2
    echo "run: cd ${REPO_ROOT} && ./.script/build_ros2.sh" >&2
    exit 1
fi

# ROS setup scripts read unset variables (AMENT_TRACE_SETUP_FILES), which
# trips `set -u`; relax it only while sourcing.
set +u
# shellcheck disable=SC1090
source "${ROS_SETUP}"
# shellcheck disable=SC1090
source "${WS_SETUP}"
set -u

if ! ping -c 1 -W 2 "${HOST}" >/dev/null 2>&1; then
    echo "warning: ${HOST} does not answer ping; continuing anyway" >&2
fi

BRIDGE_LOG=/tmp/flyrat_bridge.log
FOXGLOVE_LOG=/tmp/flyrat_foxglove.log
BRIDGE_PID=""
FOXGLOVE_PID=""

cleanup() {
    trap - INT TERM EXIT
    if [ -n "${FOXGLOVE_PID}" ] && kill -0 "${FOXGLOVE_PID}" 2>/dev/null; then
        kill -INT "${FOXGLOVE_PID}" 2>/dev/null || true
    fi
    if [ -n "${BRIDGE_PID}" ] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
        kill -INT "${BRIDGE_PID}" 2>/dev/null || true
    fi
    wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

: >"${BRIDGE_LOG}"
ros2 launch flyrat_pilot_bridge pilot_bridge.launch.py \
    host:="${HOST}" port:="${PORT}" >"${BRIDGE_LOG}" 2>&1 &
BRIDGE_PID=$!

# Give the node time to create its publishers before checking it is alive.
sleep 2
if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    echo "bridge failed to start; log follows:" >&2
    tail -n 40 "${BRIDGE_LOG}" >&2
    exit 1
fi

echo "telemetry: tcp ${HOST}:${PORT} -> /flyrat/odometry/*, /flyrat/sensors/imu, /flyrat/sensors/tof_0..3"
echo "bridge log: ${BRIDGE_LOG}"

if [ "${START_FOXGLOVE}" -eq 1 ]; then
    : >"${FOXGLOVE_LOG}"
    "${SCRIPT_DIR}/foxglove.sh" --port "${FOXGLOVE_PORT}" \
        >"${FOXGLOVE_LOG}" 2>&1 &
    FOXGLOVE_PID=$!
    echo "foxglove: ws://localhost:${FOXGLOVE_PORT} (log: ${FOXGLOVE_LOG})"
else
    echo "foxglove: skipped (--no-foxglove)"
fi

echo "press Ctrl-C to stop"
wait "${BRIDGE_PID}"
