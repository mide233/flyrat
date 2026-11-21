#!/usr/bin/env python3
"""Summarise a flyrat sensor bag for VIO divergence analysis.

Streams the bag once and prints:

- record counts and time span per sensor,
- the accelerometer magnitude per phase (the motor-on deficit),
- the down-facing ToF height and the VIO height per phase.

The accelerometer magnitude is the key number: rigid-body motion preserves
|a|, so a mean well below g while the ToF shows a climb can only come from the
measurement, not the trajectory.

Usage:
    analyze_flight_divergence.py BAG [--npz OUT.npz]
"""
import argparse
import struct
from collections import Counter

import numpy as np

HEADER = 24
RECORD = struct.Struct("<IIQd")
GRAVITY = 9.80665
KIND = {1: "camera", 2: "imu", 3: "tof", 4: "baro", 5: "pose"}


def read_bag(path):
    """Yield (type, sequence, stamp_s, payload) for every complete record."""
    with open(path, "rb") as stream:
        head = stream.read(HEADER)
        magic = head[:8].rstrip(b"\0").decode()
        if not magic.startswith("FLYRATB"):
            raise SystemExit(f"bad magic {magic!r}")
        struct.unpack("<IIII", head[8:HEADER])
        while True:
            record = stream.read(HEADER)
            if len(record) != HEADER:
                break
            kind, size, sequence, stamp = RECORD.unpack(record)
            payload = stream.read(size)
            if len(payload) != size:
                break
            yield kind, sequence, stamp, payload


def decode_tof(payload):
    """Down-facing ToF record: sensor, resolution, temp, zones."""
    if len(payload) < 8:
        return None
    sensor = payload[0]
    zones = payload[3]
    if len(payload) != 8 + 4 * zones:
        return None
    data = np.frombuffer(payload, dtype=np.uint8, offset=8)
    data = data.reshape(zones, 4)
    return {
        "sensor": sensor,
        "distance_mm": data[:, 0:2].copy().view("<i2").reshape(zones),
        "status": data[:, 2],
        "nb": data[:, 3],
    }


def extract(path):
    imu, poses, tof_t, tof_dist, tof_status, tof_nb = [], [], [], [], [], []
    counts = Counter()
    spans = {}
    for kind, sequence, stamp, payload in read_bag(path):
        counts[kind] += 1
        spans.setdefault(kind, [stamp, stamp])
        spans[kind][1] = stamp
        if kind == 2 and len(payload) == 6 * 8:
            imu.append((stamp, *np.frombuffer(payload, dtype="<f8")))
        elif kind == 5 and len(payload) >= 58:
            values = struct.unpack("<7d", payload[:56])
            poses.append((stamp, *values, payload[56], payload[57]))
        elif kind == 3:
            frame = decode_tof(payload)
            if frame and frame["sensor"] == 0:
                tof_t.append(stamp)
                tof_dist.append(frame["distance_mm"])
                tof_status.append(frame["status"])
                tof_nb.append(frame["nb"])
    imu = np.array(imu, dtype=np.float64)
    return {
        "imu": imu,
        "poses": np.array(poses, dtype=np.float64),
        "tof_t": np.array(tof_t),
        "tof_dist": np.array(tof_dist, dtype=np.int16),
        "tof_status": np.array(tof_status, dtype=np.uint8),
        "tof_nb": np.array(tof_nb, dtype=np.uint8),
        "counts": counts,
        "spans": spans,
    }


def tof_height(data):
    """Median zone range in metres, or NaN when the frame has no target."""
    valid = (data["tof_status"] == 5) | (data["tof_status"] == 9)
    valid &= data["tof_nb"] > 0
    valid &= data["tof_dist"] >= 20
    usable = valid.sum(axis=1) >= 8
    heights = np.full(len(data["tof_t"]), np.nan)
    rows = np.where(usable)[0]
    for row in rows:
        heights[row] = np.median(data["tof_dist"][row][valid[row]]) / 1000.0
    return heights


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag")
    parser.add_argument("--npz", help="also save the extracted arrays here")
    args = parser.parse_args()

    data = extract(args.bag)
    imu = data["imu"]
    t = imu[:, 0] - imu[0, 0]
    accel = imu[:, 1:4]
    gyro = np.degrees(imu[:, 4:7])
    norm = np.linalg.norm(accel, axis=1)
    poses = data["poses"]
    pose_t = poses[:, 0] - imu[0, 0]
    height = tof_height(data)
    tof_t = data["tof_t"] - imu[0, 0]

    print(f"bag {args.bag}")
    for kind in sorted(data["counts"]):
        start, end = data["spans"][kind]
        print(f"  {KIND.get(kind, kind):7s} {data['counts'][kind]:7d} records "
              f"{start - imu[0, 0]:7.1f}..{end - imu[0, 0]:7.1f} s")
    print(f"  imu median dt {np.median(np.diff(t)) * 1e3:.2f} ms, "
          f"poses last at {pose_t[-1]:.1f} s")

    phases = [
        ("ground", 120.0, 200.0),
        ("spinup", 203.0, 206.0),
        ("climb", 207.0, 210.0),
        ("flight", 210.0, 220.0),
        ("descend", 220.0, 226.0),
        ("landed", 240.0, 260.0),
    ]
    print("\nphase      n_imu   |a|    |a|-g   gyro_rms  tof_h   vio_z")
    for name, begin, end in phases:
        imu_mask = (t >= begin) & (t < end)
        tof_mask = (tof_t >= begin) & (tof_t < end) & np.isfinite(height)
        pose_mask = (pose_t >= begin) & (pose_t < end)
        if imu_mask.sum() == 0:
            continue
        tof_text = (f"{np.median(height[tof_mask]):6.2f}"
                    if tof_mask.sum() else "    --")
        z_text = f"{poses[pose_mask, 3][-1]:+6.2f}" if pose_mask.sum() else "    --"
        print(f"{name:9s} {imu_mask.sum():6d} {norm[imu_mask].mean():6.3f} "
              f"{norm[imu_mask].mean() - GRAVITY:+7.2f} "
              f"{np.sqrt((gyro[imu_mask] ** 2).sum(axis=1).mean()):8.2f} "
              f"{tof_text}  {z_text}")

    print("\nThe |a|-g column is the vertical acceleration the estimator "
          "believes it sees.")
    print("Any mean below -0.2 m/s^2 that is not matched by a ToF descent "
          "points at the accelerometer, not the trajectory.")

    if args.npz:
        np.savez(args.npz, **{key: value for key, value in data.items()
                              if key not in ("counts", "spans")})
        print(f"\nsaved {args.npz}")


if __name__ == "__main__":
    main()
