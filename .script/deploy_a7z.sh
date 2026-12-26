#!/usr/bin/env bash
#
# Deploy cross-compiled ARM64 flyrat binaries, configs, DBoW2 vocabulary,
# launcher scripts, and systemd unit to the Radxa Cubie A7Z over SSH.
#
# Safe defaults:
#   - installs flyrat-pilot.service DISABLED (does not auto-start on boot)
#   - does NOT start the service immediately unless --start is passed
#   - defaults to FLYRAT_CONTROL=0 (SLAM-only; pass --control 1 for velocity hold)
#
# Usage:
#   .script/deploy_a7z.sh [--enable|--disable] [--start|--no-start]
#                         [--control 0|1] [--control-mode angle|acro]
#                         [--stage alt|forward|full]
#                         [--trajectory-mode hover|line|square]
#                         [--trajectory-span M] [--acro-max-rate-dps D]
#                         [--control-rate HZ] [--control-dry-run]
#                         [--record 0|1]
#
# Environment:
#   HOST                     SSH alias or user@ip (default: flyrat-a7z)
#   REMOTE_DIR               Remote install prefix (default: /home/radxa/flyrat)
#   BUILD_DIR                Local cross build dir (default: <repo>/build/arm)
#   FLYRAT_CONTROL_MODE      angle or acro (default: acro)
#   FLYRAT_TRAJECTORY_MODE   hover, line or square (default: hover)
#   FLYRAT_TRAJECTORY_SPAN   line/square span in metres (default: 1.0)
#   FLYRAT_ACRO_MAX_RATE_DPS Betaflight linear ACRO full-stick dps (default: 400)
#   FLYRAT_ESDF_D_SLOW       ESDF slowdown distance in metres (default: 1.00)
#   FLYRAT_ESDF_D_STOP       ESDF hard-stop distance in metres (default: 0.45)
#   FLYRAT_TAKEOFF_HEIGHT    ground auto-takeoff height in m, 0 disables (default: 1.00)
#   FLYRAT_CONTROL_DRY_RUN   0 or 1 (default: 0)
#   FLYRAT_HOVER_THROTTLE    default: 0.35
#   FLYRAT_VBAT_REF          default: 11.4 (0 disables voltage feedforward)
#   FLYRAT_CONTROL_RATE      default: 100 (acro) or 50 (angle)
#   FLYRAT_TOF_COUNT         default: 2
#   FLYRAT_FPS               default: 30
#   FLYRAT_POSE_ADDRESS      default: 0.0.0.0
#   FLYRAT_POSE_PORT         default: 5001
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
HOST="${HOST:-flyrat-a7z}"
REMOTE_DIR="${REMOTE_DIR:-/home/radxa/flyrat}"
BUILD_DIR="${BUILD_DIR:-${REPO_ROOT}/build/arm}"

AUTOSTART="${FLYRAT_AUTOSTART:-0}"
START=0
STAGE="${FLYRAT_STAGE:-alt}"
CONTROL="${FLYRAT_CONTROL:-0}"
CONTROL_MODE="${FLYRAT_CONTROL_MODE:-acro}"
TRAJ_MODE="${FLYRAT_TRAJECTORY_MODE:-hover}"
TRAJ_SPAN="${FLYRAT_TRAJECTORY_SPAN:-1.0}"
ACRO_MAX_RATE="${FLYRAT_ACRO_MAX_RATE_DPS:-400}"
ESDF_D_SLOW="${FLYRAT_ESDF_D_SLOW:-1.00}"
ESDF_D_STOP="${FLYRAT_ESDF_D_STOP:-0.45}"
TAKEOFF_HEIGHT="${FLYRAT_TAKEOFF_HEIGHT:-1.00}"
CONTROL_DRY_RUN="${FLYRAT_CONTROL_DRY_RUN:-0}"
RECORD="${FLYRAT_RECORD:-0}"
HOVER="${FLYRAT_HOVER_THROTTLE:-0.35}"
VBAT_REF="${FLYRAT_VBAT_REF:-11.4}"
RATE="${FLYRAT_CONTROL_RATE:-}"
TOF_COUNT="${FLYRAT_TOF_COUNT:-2}"
FPS="${FLYRAT_FPS:-30}"
POSE_ADDRESS="${FLYRAT_POSE_ADDRESS:-0.0.0.0}"
POSE_PORT="${FLYRAT_POSE_PORT:-5001}"

while [ $# -gt 0 ]; do
    case "$1" in
        --enable) AUTOSTART=1 ;;
        --disable) AUTOSTART=0 ;;
        --start) START=1 ;;
        --no-start) START=0 ;;
        --stage)
            STAGE="${2:?--stage needs alt|forward|full}"
            shift
            ;;
        --control)
            CONTROL="${2:?--control needs 0 or 1}"
            shift
            ;;
        --control-mode)
            CONTROL_MODE="${2:?--control-mode needs angle or acro}"
            shift
            ;;
        --trajectory-mode)
            TRAJ_MODE="${2:?--trajectory-mode needs hover|line|square}"
            shift
            ;;
        --trajectory-span)
            TRAJ_SPAN="${2:?--trajectory-span needs metres}"
            shift
            ;;
        --acro-max-rate-dps)
            ACRO_MAX_RATE="${2:?--acro-max-rate-dps needs dps}"
            shift
            ;;
        --control-rate)
            RATE="${2:?--control-rate needs Hz}"
            shift
            ;;
        --control-dry-run)
            CONTROL_DRY_RUN=1
            ;;
        --record)
            RECORD="${2:?--record needs 0 or 1}"
            shift
            ;;
        -h|--help)
            awk 'NR > 1 && /^set -euo pipefail/ { exit } NR > 1 { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
            exit 0
            ;;
        *)
            echo "error: unknown argument: $1" >&2
            exit 2
            ;;
    esac
    shift
done

case "${CONTROL_MODE}" in
    angle|acro) ;;
    *) echo "error: --control-mode must be angle or acro" >&2; exit 2 ;;
esac
case "${TRAJ_MODE}" in
    hover|line|square) ;;
    *) echo "error: --trajectory-mode must be hover, line or square" >&2; exit 2 ;;
esac
case "${CONTROL_DRY_RUN}" in
    0|1) ;;
    *) echo "error: FLYRAT_CONTROL_DRY_RUN must be 0 or 1" >&2; exit 2 ;;
esac
if [ -z "${RATE}" ]; then
    if [ "${CONTROL_MODE}" = "acro" ]; then
        RATE=100
    else
        RATE=50
    fi
fi
case "${STAGE}" in
    alt|forward|full) ;;
    *) echo "error: --stage must be alt, forward or full" >&2; exit 2 ;;
esac
case "${CONTROL}" in
    0|1) ;;
    *) echo "error: --control must be 0 or 1" >&2; exit 2 ;;
esac
case "${RECORD}" in
    0|1) ;;
    *) echo "error: --record must be 0 or 1" >&2; exit 2 ;;
esac
case "${AUTOSTART}" in
    0|1) ;;
    *) echo "error: FLYRAT_AUTOSTART must be 0 or 1" >&2; exit 2 ;;
esac

BINS=(
    flyrat_pilot
    decode_bench
    flyrat_sensor_forwarder
    flyrat_raw_recorder
)

for bin in "${BINS[@]}"; do
    if [ ! -f "${BUILD_DIR}/${bin}" ]; then
        echo "error: missing ${BUILD_DIR}/${bin}; run .script/build_pilot_arm.sh first" >&2
        exit 1
    fi
done

TMP="$(mktemp -d)"
trap 'rm -rf "${TMP}"' EXIT

cat >"${TMP}/pilot.env" <<EOF
# Managed by .script/deploy_a7z.sh
FLYRAT_CONTROL=${CONTROL}
FLYRAT_CONTROL_MODE=${CONTROL_MODE}
FLYRAT_STAGE=${STAGE}
FLYRAT_TRAJECTORY_MODE=${TRAJ_MODE}
FLYRAT_TRAJECTORY_SPAN=${TRAJ_SPAN}
FLYRAT_ACRO_MAX_RATE_DPS=${ACRO_MAX_RATE}
FLYRAT_ESDF_D_SLOW=${ESDF_D_SLOW}
FLYRAT_ESDF_D_STOP=${ESDF_D_STOP}
FLYRAT_TAKEOFF_HEIGHT=${TAKEOFF_HEIGHT}
FLYRAT_CONTROL_DRY_RUN=${CONTROL_DRY_RUN}
FLYRAT_HOVER_THROTTLE=${HOVER}
FLYRAT_VBAT_REF=${VBAT_REF}
FLYRAT_CONTROL_RATE=${RATE}
FLYRAT_RECORD=${RECORD}
FLYRAT_TOF_COUNT=${TOF_COUNT}
FLYRAT_FPS=${FPS}
FLYRAT_POSE_ADDRESS=${POSE_ADDRESS}
FLYRAT_POSE_PORT=${POSE_PORT}
EOF

cat >"${TMP}/pilot.sh" <<EOF
#!/usr/bin/env bash
# Managed by .script/deploy_a7z.sh -- edit the deploy script, not this file.
set -u

BASE="${REMOTE_DIR}"
CAM="/dev/flyrat_cam_down"
MSP="/dev/ttyAS4"
I2C="/dev/i2c-7"
GPIO_CHIP="/dev/gpiochip0"

CONTROL="\${FLYRAT_CONTROL:-${CONTROL}}"
CONTROL_MODE="\${FLYRAT_CONTROL_MODE:-${CONTROL_MODE}}"
STAGE="\${FLYRAT_STAGE:-${STAGE}}"
TRAJ_MODE="\${FLYRAT_TRAJECTORY_MODE:-${TRAJ_MODE}}"
TRAJ_SPAN="\${FLYRAT_TRAJECTORY_SPAN:-${TRAJ_SPAN}}"
ACRO_MAX_RATE="\${FLYRAT_ACRO_MAX_RATE_DPS:-${ACRO_MAX_RATE}}"
ESDF_D_SLOW="\${FLYRAT_ESDF_D_SLOW:-${ESDF_D_SLOW}}"
ESDF_D_STOP="\${FLYRAT_ESDF_D_STOP:-${ESDF_D_STOP}}"
TAKEOFF_HEIGHT="\${FLYRAT_TAKEOFF_HEIGHT:-${TAKEOFF_HEIGHT}}"
CONTROL_DRY_RUN="\${FLYRAT_CONTROL_DRY_RUN:-${CONTROL_DRY_RUN}}"
HOVER="\${FLYRAT_HOVER_THROTTLE:-${HOVER}}"
VBAT_REF="\${FLYRAT_VBAT_REF:-${VBAT_REF}}"
RATE="\${FLYRAT_CONTROL_RATE:-${RATE}}"
RECORD="\${FLYRAT_RECORD:-${RECORD}}"
TOF_COUNT="\${FLYRAT_TOF_COUNT:-${TOF_COUNT}}"
FPS="\${FLYRAT_FPS:-${FPS}}"
POSE_ADDRESS="\${FLYRAT_POSE_ADDRESS:-${POSE_ADDRESS}}"
POSE_PORT="\${FLYRAT_POSE_PORT:-${POSE_PORT}}"

RAW="\${BASE}/raw"
mkdir -p "\${BASE}/data/log" "\${BASE}/data/control" "\${BASE}/data/traj" "\${RAW}"

prune_files() {
    ls -1t "\$1"/\$3 2>/dev/null | tail -n +\$((\$2 + 1)) | while IFS= read -r f; do rm -f "\$f"; done
}

prune_dirs() {
    ls -1dt "\$1"/*/ 2>/dev/null | tail -n +\$((\$2 + 1)) | while IFS= read -r d; do rm -rf "\$d"; done
}

wait_for() {
    local dev="\$1" timeout_s="\$2" i=0
    while [ ! -e "\$dev" ] && [ "\$i" -lt "\$timeout_s" ]; do
        sleep 1
        i=\$((i + 1))
    done
    [ -e "\$dev" ]
}

wait_for "\$CAM" 30 || { echo "camera not found: \$CAM" >&2; exit 1; }
wait_for "\$MSP" 10 || { echo "msp device not found: \$MSP" >&2; exit 1; }
wait_for "\$I2C" 10 || { echo "i2c device not found: \$I2C" >&2; exit 1; }
wait_for "\$GPIO_CHIP" 10 || { echo "gpiochip not found: \$GPIO_CHIP" >&2; exit 1; }

# Persistent monotonic run counter prevents filename collisions without RTC.
seq_file="\${BASE}/data/run_seq"
seq=0
[ -f "\$seq_file" ] && seq=\$(cat "\$seq_file" 2>/dev/null || echo 0)
case "\$seq" in
    ''|*[!0-9]*) seq=0 ;;
esac
seq=\$((seq + 1))
printf '%d\n' "\$seq" > "\$seq_file"
run_tag=\$(printf 'r%04d' "\$seq")
stamp="\${run_tag}_\$(date +%Y%m%d_%H%M%S)"

attempt=1
while [ "\$attempt" -le 3 ]; do
    name="\${stamp}_try\${attempt}"
    extra_args=()
    if [ "\$RECORD" = "1" ]; then
        extra_args+=(--record "\${RAW}/\${name}")
    fi
    if [ "\$CONTROL" = "1" ]; then
        extra_args+=(
            --control
            --control-mode "\$CONTROL_MODE"
            --hover-throttle "\$HOVER"
            --vbat-ref "\$VBAT_REF"
            --control-rate "\$RATE"
            --control-log "\${BASE}/data/control/control_\${name}.csv"
        )
        if [ "\$CONTROL_MODE" = "acro" ]; then
            extra_args+=(
                --trajectory-mode "\$TRAJ_MODE"
                --trajectory-span "\$TRAJ_SPAN"
                --acro-max-rate-dps "\$ACRO_MAX_RATE"
                --esdf-d-slow "\$ESDF_D_SLOW"
                --esdf-d-stop "\$ESDF_D_STOP"
                --takeoff-height "\$TAKEOFF_HEIGHT"
            )
        else
            extra_args+=(--control-stage "\$STAGE")
        fi
        if [ "\$CONTROL_DRY_RUN" = "1" ]; then
            extra_args+=(--control-dry-run)
        fi
    fi

    start_s=\$(date +%s)
    "\${BASE}/bin/flyrat_pilot" \\
        --camera-config "\${BASE}/configs/ov9281_640x400.yaml" \\
        --imu-config "\${BASE}/configs/imu_intrinsics.yaml" \\
        --msp-device "\$MSP" \\
        --msp-baud 500000 \\
        --tof --tof-i2c "\$I2C" --tof-gpio-chip "\$GPIO_CHIP" --tof-count "\$TOF_COUNT" \\
        --camera-device "\$CAM" \\
        --width 640 --height 400 --fps "\$FPS" --decode cpu \\
        --pose-address "\$POSE_ADDRESS" --pose-port "\$POSE_PORT" \\
        --velocity-log "\${BASE}/data/control/velocity_\${name}.csv" \\
        --trajectory "\${BASE}/data/traj/traj_\${name}.tum" \\
        --map-trajectory "\${BASE}/data/traj/map_\${name}.tum" \\
        "\${extra_args[@]}" \\
        >>"\${BASE}/data/log/pilot_\${name}.log" 2>&1
    rc=\$?
    runtime=\$((\$(date +%s) - start_s))

    prune_files "\${BASE}/data/log" 20 'pilot_*.log'
    prune_files "\${BASE}/data/control" 20 'control_*.csv'
    prune_files "\${BASE}/data/control" 20 'velocity_*.csv'
    prune_files "\${BASE}/data/traj" 20 'traj_*.tum'
    prune_files "\${BASE}/data/traj" 20 'map_*.tum'
    prune_dirs "\${RAW}" 5

    # Clean stop (SIGINT/SIGTERM) never retries.
    if [ "\$rc" -eq 0 ] || [ "\$rc" -eq 130 ] || [ "\$rc" -eq 143 ]; then
        echo "pilot exited cleanly after \${runtime}s (rc=\$rc)"
        exit 0
    fi
    # Mid-flight safety guard: never restart and re-take MSP after >= 60 s run.
    if [ "\$runtime" -ge 60 ]; then
        echo "pilot exited after \${runtime}s (rc=\$rc); not restarting"
        exit "\$rc"
    fi
    echo "pilot exited after \${runtime}s (rc=\$rc); retry \${attempt}/3"
    attempt=\$((attempt + 1))
    sleep 5
done
exit 1
EOF

cat >"${TMP}/record.sh" <<EOF
#!/usr/bin/env bash
# Managed by .script/deploy_a7z.sh -- record-only launcher (never passes --control).
set -u

BASE="${REMOTE_DIR}"
CAM="/dev/flyrat_cam_down"
MSP="/dev/ttyAS4"
I2C="/dev/i2c-7"
GPIO_CHIP="/dev/gpiochip0"
TOF_COUNT="\${FLYRAT_TOF_COUNT:-${TOF_COUNT}}"
FPS="\${FLYRAT_FPS:-${FPS}}"
POSE_ADDRESS="\${FLYRAT_POSE_ADDRESS:-${POSE_ADDRESS}}"
POSE_PORT="\${FLYRAT_POSE_PORT:-${POSE_PORT}}"
RAW="\${BASE}/raw"

mkdir -p "\${RAW}" "\${BASE}/data/log" "\${BASE}/data/traj"

prune_dirs() {
    ls -1dt "\$1"/*/ 2>/dev/null | tail -n +\$((\$2 + 1)) | while IFS= read -r d; do rm -rf "\$d"; done
}

seq_file="\${BASE}/data/run_seq"
seq=0
[ -f "\$seq_file" ] && seq=\$(cat "\$seq_file" 2>/dev/null || echo 0)
case "\$seq" in
    ''|*[!0-9]*) seq=0 ;;
esac
seq=\$((seq + 1))
printf '%d\n' "\$seq" > "\$seq_file"
stamp="\$(printf 'r%04d' "\$seq")_\$(date +%Y%m%d_%H%M%S)"
dir="\${RAW}/\${stamp}"

echo "record: bag dir \${dir}, telemetry \${POSE_ADDRESS}:\${POSE_PORT}"
"\${BASE}/bin/flyrat_pilot" \\
    --camera-config "\${BASE}/configs/ov9281_640x400.yaml" \\
    --imu-config "\${BASE}/configs/imu_intrinsics.yaml" \\
    --msp-device "\$MSP" \\
    --msp-baud 500000 \\
    --tof --tof-i2c "\$I2C" --tof-gpio-chip "\$GPIO_CHIP" --tof-count "\$TOF_COUNT" \\
    --camera-device "\$CAM" \\
    --width 640 --height 400 --fps "\$FPS" --decode cpu \\
    --pose-address "\$POSE_ADDRESS" --pose-port "\$POSE_PORT" \\
    --record "\$dir" \\
    --trajectory "\${BASE}/data/traj/traj_\${stamp}.tum" \\
    --map-trajectory "\${BASE}/data/traj/map_\${stamp}.tum" \\
    >>"\${BASE}/data/log/record_\${stamp}.log" 2>&1
rc=\$?
prune_dirs "\${RAW}" 5
exit "\$rc"
EOF

cat >"${TMP}/flyrat-pilot.service" <<EOF
[Unit]
Description=flyrat VIO + Dual-ToF + LoopMapper flight runtime
After=local-fs.target network-online.target systemd-udev-settle.service
Wants=network-online.target

[Service]
Type=simple
User=radxa
Group=radxa
SupplementaryGroups=dialout i2c video gpio
WorkingDirectory=${REMOTE_DIR}
EnvironmentFile=-${REMOTE_DIR}/pilot.env
ExecStart=${REMOTE_DIR}/run/pilot.sh
KillMode=control-group
KillSignal=SIGINT
TimeoutStopSec=10
Restart=no
Nice=-10
LimitRTPRIO=99
LimitMEMLOCK=infinity
AmbientCapabilities=CAP_SYS_NICE

[Install]
WantedBy=multi-user.target
EOF

echo "[deploy] target: ${HOST}:${REMOTE_DIR}"
ssh -o BatchMode=yes -o ConnectTimeout=5 "${HOST}" \
    "mkdir -p '${REMOTE_DIR}/bin' '${REMOTE_DIR}/configs' '${REMOTE_DIR}/vocab' '${REMOTE_DIR}/run' '${REMOTE_DIR}/data/log' '${REMOTE_DIR}/data/control' '${REMOTE_DIR}/data/traj' '${REMOTE_DIR}/raw' '${REMOTE_DIR}/logs'"

echo "[deploy] copying binaries..."
scp -q "${BUILD_DIR}/flyrat_pilot" \
       "${BUILD_DIR}/decode_bench" \
       "${BUILD_DIR}/flyrat_sensor_forwarder" \
       "${BUILD_DIR}/flyrat_raw_recorder" \
       "${HOST}:${REMOTE_DIR}/bin/"

echo "[deploy] copying configs and launcher scripts..."
scp -q "${REPO_ROOT}/libflyrat/configs/camera/ov9281_640x400.yaml" \
       "${REPO_ROOT}/flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml" \
       "${HOST}:${REMOTE_DIR}/configs/"
scp -q "${TMP}/pilot.env" "${HOST}:${REMOTE_DIR}/pilot.env"
scp -q "${TMP}/pilot.sh" "${TMP}/record.sh" "${HOST}:${REMOTE_DIR}/run/"
scp -q "${TMP}/flyrat-pilot.service" "${HOST}:/tmp/flyrat-pilot.service"

if [ -f "${REPO_ROOT}/libflyrat/configs/vocab/brief_pattern.yml" ]; then
    scp -q "${REPO_ROOT}/libflyrat/configs/vocab/brief_pattern.yml" \
           "${HOST}:${REMOTE_DIR}/vocab/"
fi

VOCAB_BIN="${REPO_ROOT}/build/vocab/brief_k10L6.bin"
if [ -f "${VOCAB_BIN}" ]; then
    local_size="$(stat -c%s "${VOCAB_BIN}")"
    remote_size="$(ssh -o BatchMode=yes "${HOST}" "stat -c%s '${REMOTE_DIR}/vocab/brief_k10L6.bin' 2>/dev/null || echo 0")"
    if [ "${local_size}" != "${remote_size}" ]; then
        echo "[deploy] copying brief_k10L6.bin (${local_size} bytes)..."
        scp -q "${VOCAB_BIN}" "${HOST}:${REMOTE_DIR}/vocab/brief_k10L6.bin"
    else
        echo "[deploy] brief_k10L6.bin already up to date (${local_size} bytes)"
    fi
fi

ssh -o BatchMode=yes "${HOST}" "set -e
chmod +x '${REMOTE_DIR}/bin/'* '${REMOTE_DIR}/run/'*.sh
sudo install -m 644 /tmp/flyrat-pilot.service /etc/systemd/system/flyrat-pilot.service
rm -f /tmp/flyrat-pilot.service
sudo systemctl daemon-reload
if [ '${AUTOSTART}' -eq 1 ]; then
    sudo systemctl enable flyrat-pilot.service
else
    sudo systemctl disable flyrat-pilot.service >/dev/null 2>&1 || true
fi
echo \"[deploy] service enabled: \$(systemctl is-enabled flyrat-pilot.service 2>/dev/null || true)\"
ls -lh '${REMOTE_DIR}/bin' '${REMOTE_DIR}/configs' '${REMOTE_DIR}/run' '${REMOTE_DIR}/vocab'
"

if [ "${START}" -eq 1 ]; then
    echo "[deploy] restarting flyrat-pilot.service..."
    ssh -o BatchMode=yes "${HOST}" "sudo systemctl restart flyrat-pilot.service && sleep 2 && systemctl is-active flyrat-pilot.service"
fi

echo "[deploy] done."
