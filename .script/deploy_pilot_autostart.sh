#!/usr/bin/env bash
#
# Install flyrat_pilot as a boot service on the flight computer.
#
# The flight computer runs Buildroot with sysvinit. /tmp is a tmpfs that is
# wiped on every reboot, so a binary and configs pushed there disappear as soon
# as the aircraft is power cycled. This script installs everything under
# /userdata/flyrat (persistent ext4) and adds an init script that starts one
# pilot process per boot.
#
# Layout on the device:
#   /userdata/flyrat/bin/flyrat_pilot          stripped aarch64 binary
#   /userdata/flyrat/config/camera.yaml        camera intrinsics
#   /userdata/flyrat/config/imu.yaml           IMU intrinsics
#   /userdata/flyrat/run/pilot.sh              launcher (retry, log rotation)
#   /userdata/flyrat/run/autostart             remove this file to disable
#   /userdata/flyrat/data/log/pilot_*.log      stdout/stderr per attempt
#   /userdata/flyrat/data/control/control_*.csv
#   /userdata/flyrat/data/traj/traj_*.tum
#   /etc/init.d/S60flyrat-pilot                init script
#
# Usage:
#   .script/deploy_pilot_autostart.sh [--no-start] [--stage alt|forward|full]
#
#   --no-start   install the files but do not start the service now
#   --stage      velocity-hold stage the service enters on AUX4 (default alt)
#
# Environment:
#   ADB_SERIAL            device serial (required when several are attached)
#   FLYRAT_STAGE          same as --stage, used when the flag is absent
#   FLYRAT_HOVER_THROTTLE default 0.535 (1535 us from the MSP RC stick range)
#   FLYRAT_CONTROL_RATE   default 50 Hz
#   BIN                   pilot binary (default build/arm/flyrat_pilot)
#   CAMERA_CONFIG         default libflyrat/configs/camera/uvc_640x480.yaml
#   IMU_CONFIG            default flyrat_play/ros2_ws/src/flyrat_sensors/\
#                         config/imu_intrinsics.yaml
#
# The service is deliberately not restarted after a long run: if the pilot dies
# in the air the flight controller falls back to the receiver after ~300 ms,
# and a restart would take MSP control again while the aircraft is flying.
# Only attempts that die within 60 s (warmup failures) are retried.
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

STAGE="${FLYRAT_STAGE:-alt}"
START=1
while [ $# -gt 0 ]; do
    case "$1" in
    --no-start) START=0 ;;
    --stage)
        STAGE="${2:?--stage needs a value}"
        shift
        ;;
    -h | --help)
        sed -n '2,45p' "${BASH_SOURCE[0]}"
        exit 0
        ;;
    *)
        echo "unknown argument: $1" >&2
        exit 2
        ;;
    esac
    shift
done

case "${STAGE}" in
alt | forward | full) ;;
*)
    echo "--stage must be alt, forward or full" >&2
    exit 2
    ;;
esac

BIN="${BIN:-${REPO_ROOT}/build/arm/flyrat_pilot}"
CAMERA_CONFIG="${CAMERA_CONFIG:-${REPO_ROOT}/libflyrat/configs/camera/uvc_640x480.yaml}"
IMU_CONFIG="${IMU_CONFIG:-${REPO_ROOT}/flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml}"
HOVER="${FLYRAT_HOVER_THROTTLE:-0.535}"
RATE="${FLYRAT_CONTROL_RATE:-50}"

for path in "${BIN}" "${CAMERA_CONFIG}" "${IMU_CONFIG}"; do
    [ -f "${path}" ] || {
        echo "missing: ${path}" >&2
        exit 1
    }
done

ADB=(adb)
if [ -n "${ADB_SERIAL:-}" ]; then
    ADB+=(-s "${ADB_SERIAL}")
fi

TMP="$(mktemp -d)"
trap 'rm -rf "${TMP}"' EXIT

cat >"${TMP}/pilot.sh" <<PILOT
#!/bin/sh
# Written by .script/deploy_pilot_autostart.sh -- edit the script, not this file.
set -u

BASE=/userdata/flyrat
CAM=/dev/v4l/by-id/usb-DECXIN_DECXIN_Camera_01.00.00-video-index0
MSP=/dev/ttyS3
STAGE="\${FLYRAT_STAGE:-${STAGE}}"
HOVER="\${FLYRAT_HOVER_THROTTLE:-${HOVER}}"
RATE="\${FLYRAT_CONTROL_RATE:-${RATE}}"

mkdir -p "\$BASE/data/log" "\$BASE/data/control" "\$BASE/data/traj"

prune() {
    ls -1t "\$1"/\$3 2>/dev/null | tail -n +\$((\$2 + 1)) | while read -r f; do rm -f "\$f"; done
}

wait_for() {
    i=0
    while [ ! -e "\$1" ] && [ "\$i" -lt "\$2" ]; do
        sleep 1
        i=\$((i + 1))
    done
    [ -e "\$1" ]
}

wait_for "\$CAM" 30 || { echo "camera not found: \$CAM"; exit 1; }
wait_for "\$MSP" 10 || { echo "msp device not found: \$MSP"; exit 1; }
sleep 3

stamp=\$(date +%Y%m%d_%H%M%S)
attempt=1
while [ "\$attempt" -le 3 ]; do
    name="\${stamp}_try\${attempt}"
    start=\$(date +%s)
    "\$BASE/bin/flyrat_pilot" \\
        --camera-config "\$BASE/config/camera.yaml" \\
        --imu-config "\$BASE/config/imu.yaml" \\
        --msp-device "\$MSP" \\
        --camera-device "\$CAM" \\
        --fps 25 --decode mpp --tof \\
        --control --control-stage "\$STAGE" \\
        --hover-throttle "\$HOVER" \\
        --control-rate "\$RATE" \\
        --control-log "\$BASE/data/control/control_\${name}.csv" \\
        --trajectory "\$BASE/data/traj/traj_\${name}.tum" \\
        >>"\$BASE/data/log/pilot_\${name}.log" 2>&1
    rc=\$?
    runtime=\$((\$(date +%s) - start))
    prune "\$BASE/data/log" 20 'pilot_*.log'
    prune "\$BASE/data/control" 20 'control_*.csv'
    prune "\$BASE/data/traj" 20 'traj_*.tum'
    if [ "\$runtime" -ge 60 ]; then
        echo "pilot exited after \${runtime}s (rc=\$rc); not restarting"
        exit "\$rc"
    fi
    echo "pilot exited after \${runtime}s (rc=\$rc); retry \$attempt"
    attempt=\$((attempt + 1))
    sleep 5
done
exit 1
PILOT

cat >"${TMP}/S60flyrat-pilot" <<'INIT'
#!/bin/sh
### BEGIN INIT INFO
# Provides:          flyrat-pilot
# Required-Start:
# Required-Stop:
# Default-Start:     S
# Default-Stop:
# Description:       flyrat VIO + ToF velocity hold
### END INIT INFO

NAME=flyrat-pilot
BASE=/userdata/flyrat
RUN="$BASE/run/pilot.sh"
PIDFILE=/var/run/$NAME.pid

start() {
    if [ ! -x "$RUN" ]; then
        echo "$RUN is missing or not executable"
        return 1
    fi
    if [ ! -e "$BASE/run/autostart" ]; then
        echo "$NAME disabled: $BASE/run/autostart is absent"
        return 0
    fi
    if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
        echo "$NAME already running"
        return 0
    fi
    printf "Starting %s: " "$NAME"
    # setsid makes the launcher a session leader so stop() can signal the
    # launcher and the pilot process as one group.
    setsid "$RUN" >/dev/null 2>&1 &
    echo $! >"$PIDFILE"
    echo "ok"
}

stop() {
    printf "Stopping %s: " "$NAME"
    if [ -f "$PIDFILE" ]; then
        pid="$(cat "$PIDFILE")"
        kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null
        sleep 2
        kill -KILL -- "-$pid" 2>/dev/null || true
        rm -f "$PIDFILE"
    fi
    echo "ok"
}

case "$1" in
start) start ;;
stop) stop ;;
restart | reload)
    stop
    sleep 1
    start
    ;;
status)
    if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
        echo "$NAME running (pid $(cat "$PIDFILE"))"
    else
        echo "$NAME stopped"
    fi
    ;;
*)
    echo "Usage: $0 {start|stop|restart|status}"
    exit 1
    ;;
esac
INIT

echo "==> installing to /userdata/flyrat"
"${ADB[@]}" shell 'mkdir -p /userdata/flyrat/bin /userdata/flyrat/config /userdata/flyrat/run /userdata/flyrat/data/log /userdata/flyrat/data/control /userdata/flyrat/data/traj'
"${ADB[@]}" push "${BIN}" /userdata/flyrat/bin/flyrat_pilot >/dev/null
"${ADB[@]}" push "${CAMERA_CONFIG}" /userdata/flyrat/config/camera.yaml >/dev/null
"${ADB[@]}" push "${IMU_CONFIG}" /userdata/flyrat/config/imu.yaml >/dev/null
"${ADB[@]}" push "${TMP}/pilot.sh" /userdata/flyrat/run/pilot.sh >/dev/null
"${ADB[@]}" push "${TMP}/S60flyrat-pilot" /etc/init.d/S60flyrat-pilot >/dev/null

"${ADB[@]}" shell 'chmod 755 /userdata/flyrat/bin/flyrat_pilot /userdata/flyrat/run/pilot.sh /etc/init.d/S60flyrat-pilot; touch /userdata/flyrat/run/autostart'

echo "==> installed:"
"${ADB[@]}" shell 'ls -l /userdata/flyrat/bin/flyrat_pilot /userdata/flyrat/config/*.yaml /etc/init.d/S60flyrat-pilot; md5sum /userdata/flyrat/bin/flyrat_pilot'
md5sum "${BIN}"

if [ "${START}" -eq 1 ]; then
    echo "==> starting service"
    "${ADB[@]}" shell '/etc/init.d/S60flyrat-pilot restart; sleep 2; /etc/init.d/S60flyrat-pilot status'
fi
