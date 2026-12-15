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
#   /userdata/flyrat/run/pilot.sh              control launcher (retry, rotation)
#   /userdata/flyrat/run/record.sh             record-only launcher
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
#   FLYRAT_POSE_ADDRESS   telemetry listen address, default 0.0.0.0 (WiFi)
#   FLYRAT_POSE_PORT      telemetry listen port, default 5001
#   FLYRAT_AUTOSTART      1 to enable boot start (default), 0 keeps it disabled
#   BIN                   pilot binary (default build/arm/flyrat_pilot)
#   CAMERA_CONFIG         default libflyrat/configs/camera/ov9281_640x400.yaml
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
CAMERA_CONFIG="${CAMERA_CONFIG:-${REPO_ROOT}/libflyrat/configs/camera/ov9281_640x400.yaml}"
BRIEF_PATTERN="${BRIEF_PATTERN:-${REPO_ROOT}/libflyrat/configs/vocab/brief_pattern.yml}"
IMU_CONFIG="${IMU_CONFIG:-${REPO_ROOT}/flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml}"
HOVER="${FLYRAT_HOVER_THROTTLE:-0.43}"
RATE="${FLYRAT_CONTROL_RATE:-50}"
RECORD_DEFAULT="${FLYRAT_RECORD:-0}"
AUTOSTART="${FLYRAT_AUTOSTART:-1}"
case "${AUTOSTART}" in
0 | 1) ;;
*)
    echo "FLYRAT_AUTOSTART must be 0 or 1" >&2
    exit 2
    ;;
esac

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
CAM=/dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0
MSP=/dev/ttyS3
STAGE="\${FLYRAT_STAGE:-${STAGE}}"
HOVER="\${FLYRAT_HOVER_THROTTLE:-${HOVER}}"
RATE="\${FLYRAT_CONTROL_RATE:-${RATE}}"
POSE_ADDRESS="\${FLYRAT_POSE_ADDRESS:-0.0.0.0}"
POSE_PORT="\${FLYRAT_POSE_PORT:-5001}"
# FLYRAT_RECORD=1 also writes the raw FLYRATB2 bag next to the CSV logs. It is
# opt-in because the control launcher is the autostart entry point.
RECORD="\${FLYRAT_RECORD:-${RECORD_DEFAULT}}"
RAW="\$BASE/raw"

mkdir -p "\$BASE/data/log" "\$BASE/data/control" "\$BASE/data/traj" "\$RAW"

prune() {
    ls -1t "\$1"/\$3 2>/dev/null | tail -n +\$((\$2 + 1)) | while read -r f; do rm -f "\$f"; done
}

prune_dirs() {
    ls -1dt "\$1"/*/ 2>/dev/null | tail -n +\$((\$2 + 1)) | while read -r d; do rm -rf "\$d"; done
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
for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
    [ -w "\$g" ] && echo performance > "\$g" 2>/dev/null || true
done
sleep 3

# Wait briefly for chrony to sync the clock so log filenames carry real dates;
# monotonic ClockMapper protects SLAM even if the clock steps later.
year=\$(date +%Y)
i=0
while [ "\$year" -lt 2020 ] && [ "\$i" -lt 10 ]; do
    sleep 1
    i=\$((i + 1))
    year=\$(date +%Y)
done

# Persistent monotonic run counter prevents filename collisions when rebooting
# on a board without RTC (where wall-clock defaults to 2017-08-04 09:00:xx).
seq_file="\$BASE/data/run_seq"
seq=0
[ -f "\$seq_file" ] && seq=\$(cat "\$seq_file" 2>/dev/null || echo 0)
seq=\$((seq + 1))
echo "\$seq" > "\$seq_file"
run_tag=\$(printf 'r%04d' "\$seq")
stamp="\${run_tag}_\$(date +%Y%m%d_%H%M%S)"
attempt=1
while [ "\$attempt" -le 3 ]; do
    name="\${stamp}_try\${attempt}"
    if [ "\$RECORD" = "1" ]; then
        rec_args="--record \$RAW/\$name"
    else
        rec_args=""
    fi
    start=\$(date +%s)
    "\$BASE/bin/flyrat_pilot" \\
        --camera-config "\$BASE/config/camera.yaml" \\
        --imu-config "\$BASE/config/imu.yaml" \\
        --msp-device "\$MSP" \\
        --camera-device "\$CAM" \\
        --width 640 --height 400 --fps 25 --decode mpp --tof \\
        --control --control-stage "\$STAGE" \\
        --hover-throttle "\$HOVER" \\
        --control-rate "\$RATE" \\
        --pose-address "\$POSE_ADDRESS" --pose-port "\$POSE_PORT" \\
        --control-log "\$BASE/data/control/control_\${name}.csv" \\
        --velocity-log "\$BASE/data/control/velocity_\${name}.csv" \\
        \$rec_args \\
        --trajectory "\$BASE/data/traj/traj_\${name}.tum" \\
        --map-trajectory "\$BASE/data/traj/map_\${name}.tum" \\
        >>"\$BASE/data/log/pilot_\${name}.log" 2>&1
    rc=\$?
    runtime=\$((\$(date +%s) - start))
    prune "\$BASE/data/log" 20 'pilot_*.log'
    prune "\$BASE/data/control" 20 'control_*.csv'
    prune "\$BASE/data/control" 20 'velocity_*.csv'
    prune "\$BASE/data/traj" 20 'traj_*.tum'
    prune_dirs "\$RAW" 3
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

cat >"${TMP}/record.sh" <<RECORD
#!/bin/sh
# Written by .script/deploy_pilot_autostart.sh -- edit the script, not this file.
# Record-only launcher: same camera/IMU/ToF pipeline as pilot.sh but WITHOUT
# --control, so the flight controller is never overridden. The bag is written
# for offline VIO replay (flyrat_pilot --replay DIR).
set -u

BASE=/userdata/flyrat
CAM=/dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0
MSP=/dev/ttyS3
POSE_ADDRESS="\${FLYRAT_POSE_ADDRESS:-0.0.0.0}"
POSE_PORT="\${FLYRAT_POSE_PORT:-5001}"
RAW="\$BASE/raw"

mkdir -p "\$RAW" "\$BASE/data/log" "\$BASE/data/traj"

prune_dirs() {
    ls -1dt "\$1"/*/ 2>/dev/null | tail -n +\$((\$2 + 1)) | while read -r d; do rm -rf "\$d"; done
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
for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
    [ -w "\$g" ] && echo performance > "\$g" 2>/dev/null || true
done
sleep 3

# Wait briefly for chrony to sync the clock so log filenames carry real dates;
# monotonic ClockMapper protects SLAM even if the clock steps later.
year=\$(date +%Y)
i=0
while [ "\$year" -lt 2020 ] && [ "\$i" -lt 10 ]; do
    sleep 1
    i=\$((i + 1))
    year=\$(date +%Y)
done

year=\$(date +%Y)
i=0
while [ "\$year" -lt 2020 ] && [ "\$i" -lt 25 ]; do
    sleep 1
    i=\$((i + 1))
    year=\$(date +%Y)
done
[ "\$year" -lt 2020 ] && echo "warning: clock still reads \$year"

# Persistent monotonic run counter prevents filename collisions when rebooting
# on a board without RTC (where wall-clock defaults to 2017-08-04 09:00:xx).
seq_file="\$BASE/data/run_seq"
seq=0
[ -f "\$seq_file" ] && seq=\$(cat "\$seq_file" 2>/dev/null || echo 0)
seq=\$((seq + 1))
echo "\$seq" > "\$seq_file"
run_tag=\$(printf 'r%04d' "\$seq")
stamp="\${run_tag}_\$(date +%Y%m%d_%H%M%S)"_\$\$
dir="\$RAW/\$stamp"

echo "record: bag dir \$dir, telemetry \$POSE_ADDRESS:\$POSE_PORT"
"\$BASE/bin/flyrat_pilot" \\
    --camera-config "\$BASE/config/camera.yaml" \\
    --imu-config "\$BASE/config/imu.yaml" \\
    --msp-device "\$MSP" \\
    --camera-device "\$CAM" \\
    --width 640 --height 400 --fps 25 --decode mpp --tof \\
    --pose-address "\$POSE_ADDRESS" --pose-port "\$POSE_PORT" \\
    --record "\$dir" \\
    --trajectory "\$BASE/data/traj/traj_\${stamp}.tum" \\
    --map-trajectory "\$BASE/data/traj/map_\${stamp}.tum" \\
    >>"\$BASE/data/log/record_\${stamp}.log" 2>&1
rc=\$?
echo "record exited rc=\$rc after bag dir \$dir"
prune_dirs "\$RAW" 3
exit "\$rc"
RECORD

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
"${ADB[@]}" shell 'mkdir -p /userdata/flyrat/bin /userdata/flyrat/config /userdata/flyrat/vocab /userdata/flyrat/run /userdata/flyrat/data/log /userdata/flyrat/data/control /userdata/flyrat/data/traj'
"${ADB[@]}" push "${BIN}" /userdata/flyrat/bin/flyrat_pilot >/dev/null
"${ADB[@]}" push "${CAMERA_CONFIG}" /userdata/flyrat/config/camera.yaml >/dev/null
"${ADB[@]}" push "${IMU_CONFIG}" /userdata/flyrat/config/imu.yaml >/dev/null
if [ -f "${BRIEF_PATTERN}" ]; then
    "${ADB[@]}" push "${BRIEF_PATTERN}" /userdata/flyrat/vocab/brief_pattern.yml >/dev/null
fi
VOCAB_BIN="${VOCAB_BIN:-${REPO_ROOT}/build/vocab/brief_k10L6.bin}"
if [ -f "${VOCAB_BIN}" ] && ! "${ADB[@]}" shell 'test -s /userdata/flyrat/vocab/brief_k10L6.bin' 2>/dev/null; then
    echo "==> pushing DBoW2 vocabulary (${VOCAB_BIN})"
    "${ADB[@]}" push "${VOCAB_BIN}" /userdata/flyrat/vocab/brief_k10L6.bin >/dev/null
fi
"${ADB[@]}" push "${TMP}/pilot.sh" /userdata/flyrat/run/pilot.sh >/dev/null
"${ADB[@]}" push "${TMP}/record.sh" /userdata/flyrat/run/record.sh >/dev/null
"${ADB[@]}" push "${TMP}/S60flyrat-pilot" /etc/init.d/S60flyrat-pilot >/dev/null

"${ADB[@]}" shell 'chmod 755 /userdata/flyrat/bin/flyrat_pilot /userdata/flyrat/run/pilot.sh /userdata/flyrat/run/record.sh /etc/init.d/S60flyrat-pilot'
if [ "${AUTOSTART}" -eq 1 ]; then
    "${ADB[@]}" shell 'touch /userdata/flyrat/run/autostart'
else
    echo "==> boot autostart left disabled (FLYRAT_AUTOSTART=0)"
fi

echo "==> installed:"
"${ADB[@]}" shell 'ls -l /userdata/flyrat/bin/flyrat_pilot /userdata/flyrat/config/*.yaml /etc/init.d/S60flyrat-pilot; md5sum /userdata/flyrat/bin/flyrat_pilot'
md5sum "${BIN}"

if [ "${START}" -eq 1 ]; then
    echo "==> starting service"
    "${ADB[@]}" shell '/etc/init.d/S60flyrat-pilot restart; sleep 2; /etc/init.d/S60flyrat-pilot status'
fi
