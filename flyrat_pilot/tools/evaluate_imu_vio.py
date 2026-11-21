#!/usr/bin/env python3
"""Evaluate the IMU stream exactly as the pilot feeds it to VIO.

pipeline_loop.cpp hands odometry.track() one IMU window per camera frame:

    begin = previous frame stamp (or frame - imu_history for the first frame)
    end   = frame stamp + imu_lookahead
    samples with begin < timestamp <= end

MspInteract stamps every sample with the local clock when the MSP reply is
parsed, so these timestamps are receive times, not sensor times. This script
reproduces that selection from a sensor bag (bag IMU records are the same
converted samples pushed into ImuBuffer) and reports:

  * acquisition quality: rate, dt distribution, gaps, duplicates, jitter
  * per-frame coverage: sample count vs expected, window edges, interior gaps
  * static-segment bias and scale, as VIO sees it and converted back to the
    nominal raw MSP counts
  * spectrum and band energy of the longest static segment
  * the az [6, 14] m/s^2 occupancy test (static band vs real oscillation)
  * how far the Foxglove topic would differ if the bridge converts the same
    raw counts (needs --imu-config; the bridge drops the Kalibr matrices)

Usage:
    evaluate_imu_vio.py BAG [--history 0.1] [--lookahead 0.01]
                            [--imu-config imu.yaml] [--json OUT] [--top N]

BAG may be "-" to read a bag from stdin.
"""
import argparse
import json
import os
import struct
import sys
from collections import Counter

import numpy as np

HEADER_BYTES = 24
RECORD = struct.Struct("<IIQd")
GRAVITY = 9.80665
KIND = {1: "camera", 2: "imu", 3: "tof", 4: "baro", 5: "pose"}
EXPECTED_IMU_HZ = 200.0


def read_bag(path):
    """Yield (type, sequence, stamp_s, payload) for every complete record."""
    stream = sys.stdin.buffer if path == "-" else open(path, "rb")
    with stream:
        head = stream.read(HEADER_BYTES)
        if len(head) != HEADER_BYTES or not head[:8].startswith(b"FLYRATB"):
            raise SystemExit("not a FLYRATB bag")
        width, height, fps, _ = struct.unpack("<IIII", head[8:HEADER_BYTES])
        while True:
            record = stream.read(HEADER_BYTES)
            if len(record) != HEADER_BYTES:
                break
            kind, size, sequence, stamp = RECORD.unpack(record)
            payload = stream.read(size)
            if len(payload) != size:
                break
            yield kind, sequence, stamp, payload
        yield "info", (width, height, fps), 0.0, b""


def load_bag(path):
    info = (0, 0, 0)
    counts = Counter()
    imu_t, imu_a, imu_g = [], [], []
    frame_t = []
    pose_states = Counter()
    for kind, sequence, stamp, payload in read_bag(path):
        if kind == "info":
            info = sequence
            continue
        counts[kind] += 1
        if kind == 2 and len(payload) == 48:
            values = struct.unpack("<6d", payload)
            imu_t.append(stamp)
            imu_a.append(values[:3])
            imu_g.append(values[3:])
        elif kind == 1:
            frame_t.append(stamp)
        elif kind == 5 and len(payload) >= 58:
            pose_states[payload[57]] += 1
    data = {
        "info": info,
        "counts": counts,
        "t": np.asarray(imu_t, dtype=np.float64),
        "acc": np.asarray(imu_a, dtype=np.float64).reshape(-1, 3),
        "gyr": np.asarray(imu_g, dtype=np.float64).reshape(-1, 3),
        "frames": np.asarray(frame_t, dtype=np.float64),
        "pose_states": pose_states,
    }
    return data


def load_imu_config(path):
    """Minimal reader for flyrat_sensors/config/imu_intrinsics.yaml."""
    try:
        import yaml
    except ImportError:
        raise SystemExit("--imu-config needs PyYAML")
    with open(path) as stream:
        root = yaml.safe_load(stream)
    params = root["sensor_receiver"]["ros__parameters"]
    cfg = {
        "enable": bool(params.get("imu_intrinsics_enable", False)),
        "offset": float(params.get("imu_time_offset", 0.0)),
        "acc_lsb_per_g": float(params.get("acc_lsb_per_g", 2048.0)),
        "gyro_lsb_per_dps": float(params.get("gyro_lsb_per_dps", 16.4)),
        "acc_M": np.asarray(params.get("imu_acc_M", np.eye(3).ravel()),
                            dtype=np.float64).reshape(3, 3),
        "gyr_M": np.asarray(params.get("imu_gyr_M", np.eye(3).ravel()),
                            dtype=np.float64).reshape(3, 3),
        "gyr_A": np.asarray(params.get("imu_gyr_A", np.zeros(9)),
                            dtype=np.float64).reshape(3, 3),
        "gyr_C": np.asarray(params.get("imu_gyr_C_gyro_i", np.eye(3).ravel()),
                            dtype=np.float64).reshape(3, 3),
    }
    return cfg


def window_selection(imu_t, frame_t, history, lookahead):
    """Replicate the per-frame IMU window selection of pipeline_loop.cpp."""
    windows = []
    dropped_duplicate = 0
    last = -1.0
    for stamp in frame_t:
        if stamp <= last + 1e-6:
            dropped_duplicate += 1
            continue
        begin = last if last >= 0.0 else stamp - history
        end = stamp + lookahead
        lo = np.searchsorted(imu_t, begin, side="right")
        hi = np.searchsorted(imu_t, end, side="right")
        windows.append((begin, end, lo, hi))
        last = stamp
    return windows, dropped_duplicate


def longest_true_run(mask):
    best_len = 0
    best_start = 0
    run = 0
    start = 0
    for index, value in enumerate(mask):
        if value:
            if run == 0:
                start = index
            run += 1
            if run > best_len:
                best_len = run
                best_start = start
        else:
            run = 0
    return best_start, best_len


def spectrum(signal, fs, top):
    n = len(signal)
    window = np.hanning(n)
    spectrum = np.abs(np.fft.rfft((signal - signal.mean()) * window))
    amplitude = 2.0 * spectrum / window.sum()
    freq = np.fft.rfftfreq(n, d=1.0 / fs)
    band = (freq >= 2.0) & (freq <= min(95.0, fs * 0.5 - 1.0))
    order = np.argsort(amplitude[band])[-top:][::-1]
    peaks = [(float(freq[band][i]), float(amplitude[band][i])) for i in order]
    bands = {}
    for lo, hi in ((0.0, 5.0), (5.0, 20.0), (20.0, 50.0), (50.0, 95.0)):
        sel = (freq >= lo) & (freq < hi)
        bands[f"{lo:g}-{hi:g}Hz"] = float(np.sqrt(np.sum(amplitude[sel] ** 2)))
    return peaks, bands


def static_window(t, acc, gyr, length=5.0, step=1.0, gyro_dps=0.5, acc_std=0.15):
    """Return (start, end, quiet) for the longest quiet segment.

    If no 5 s window meets both thresholds, fall back to the lowest-motion
    window so the bias numbers are still reported, with quiet=False.
    """
    if len(t) < 20:
        return None
    t0 = t[0]
    gyro_norm = np.degrees(np.linalg.norm(gyr, axis=1))
    acc_norm = np.linalg.norm(acc, axis=1)
    mask = []
    scores = []
    edges = []
    start = 0.0
    while t0 + start + length <= t[-1]:
        sel = (t - t0 >= start) & (t - t0 < start + length)
        if sel.sum() > 50:
            gyro_mean = gyro_norm[sel].mean()
            spread = acc_norm[sel].std()
            mask.append(bool(gyro_mean < gyro_dps and spread < acc_std))
            scores.append(gyro_mean / gyro_dps + spread / acc_std)
            edges.append((start, start + length))
        start += step
    if not mask:
        return None
    index, run = longest_true_run(mask)
    if run == 0:
        index = int(np.argmin(scores))
        return edges[index][0] + t0, edges[index][1] + t0, False
    return edges[index][0] + t0, edges[index + run - 1][1] + t0, True


def raw_from_vio(acc, gyr, cfg):
    """Invert the pilot calibration to nominal raw MSP counts."""
    acc_body = acc.T
    acc_raw = cfg["acc_M"] @ acc_body
    # w_body = C^T inv(M) (w_raw - A C a_body)  =>
    # w_raw  = M inv(C)^T w_body + A C a_body
    gyro_si = gyr.T
    inv_c_t = np.linalg.inv(cfg["gyr_C"]).T
    gyr_raw_si = cfg["gyr_M"] @ (inv_c_t @ gyro_si) + cfg["gyr_A"] @ (
        cfg["gyr_C"] @ acc_body)
    acc_counts = acc_raw / GRAVITY * cfg["acc_lsb_per_g"]
    gyr_counts = gyr_raw_si / (np.pi / 180.0) * cfg["gyro_lsb_per_dps"]
    return acc_counts.T, gyr_counts.T


def main():
    parser = argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", help="sensor_bag.bin path, or - for stdin")
    parser.add_argument("--history", type=float, default=0.1,
        help="imu_history used by the recorded run (default 0.1 s)")
    parser.add_argument("--lookahead", type=float, default=0.01,
        help="imu_lookahead used by the recorded run (default 0.01 s)")
    parser.add_argument("--imu-config", help="imu.yaml for raw/bridge comparison")
    parser.add_argument("--json", help="write all numbers to this JSON file")
    parser.add_argument("--top", type=int, default=5, help="spectral peaks to show")
    args = parser.parse_args()
    if args.bag != "-" and os.path.isdir(args.bag):
        args.bag = os.path.join(args.bag, "sensor_bag.bin")

    data = load_bag(args.bag)
    imu_t = data["t"]
    acc = data["acc"]
    gyr = data["gyr"]
    frames = data["frames"]
    if len(imu_t) < 2:
        raise SystemExit("bag has no IMU records")

    cfg = load_imu_config(args.imu_config) if args.imu_config else None
    report = {"bag": args.bag, "records": dict(data["counts"]),
              "pose_states": dict(data["pose_states"])}

    width, height, fps = data["info"]
    span = imu_t[-1] - imu_t[0]
    dt = np.diff(imu_t)
    rate = (len(imu_t) - 1) / span
    report["imu"] = {
        "samples": len(imu_t), "span_s": span, "rate_hz": rate,
        "dt_p50_ms": float(np.percentile(dt, 50) * 1e3),
        "dt_p95_ms": float(np.percentile(dt, 95) * 1e3),
        "dt_p99_ms": float(np.percentile(dt, 99) * 1e3),
        "dt_max_ms": float(dt.max() * 1e3),
        "gaps_20ms": int((dt > 0.02).sum()),
        "gaps_50ms": int((dt > 0.05).sum()),
        "nonmonotonic": int((dt <= 0).sum()),
        "distinct_dt": int(len(np.unique(np.round(dt, 6)))),
    }

    print(f"bag      : {args.bag} ({width}x{height}@{fps})")
    print(f"records  : " + ", ".join(
        f"{KIND.get(k, k)}={v}" for k, v in sorted(data["counts"].items())))
    print(f"imu      : {len(imu_t)} samples, {span:.2f} s, {rate:.2f} Hz, "
          f"dt p50={report['imu']['dt_p50_ms']:.3f} ms "
          f"p99={report['imu']['dt_p99_ms']:.3f} ms "
          f"max={report['imu']['dt_max_ms']:.3f} ms, "
          f"gaps>20ms={report['imu']['gaps_20ms']}")
    print(f"           nonmonotonic={report['imu']['nonmonotonic']} "
          f"distinct_dt={report['imu']['distinct_dt']}")

    # ---- per-frame VIO windows -------------------------------------------
    windows, dropped = window_selection(imu_t, frames, args.history, args.lookahead)
    counts = np.array([hi - lo for _, _, lo, hi in windows], dtype=np.int64)
    expected = np.array([(end - begin) * rate for begin, end, _, _ in windows])
    lead = np.array([imu_t[lo] - begin if hi > lo else 0.0
                     for begin, _, lo, hi in windows])
    tail = np.array([end - imu_t[hi - 1] if hi > lo else 0.0
                     for _, end, lo, hi in windows])
    inner_gap = np.zeros(len(windows))
    for index, (_, _, lo, hi) in enumerate(windows):
        if hi - lo > 1:
            inner_gap[index] = np.diff(imu_t[lo:hi]).max()

    # Samples offered to track() more than once are skipped by
    # SchurvinsBackend (timestamp <= last_imu_timestamp), so the estimator
    # integrates each sample exactly once. Rebuild that deduped stream.
    offered = np.zeros(len(imu_t), dtype=bool)
    fresh_counts = np.zeros(len(windows), dtype=np.int64)
    integrated = []
    expected_new = np.zeros(len(windows))
    last_end = None
    for index, (begin, end, lo, hi) in enumerate(windows):
        offered[lo:hi] = True
        seg = imu_t[lo:hi]
        if len(integrated):
            carry = integrated[-1]
            fresh = seg[seg > carry]
        else:
            fresh = seg
        fresh_counts[index] = len(fresh)
        integrated.extend(fresh.tolist())
        expected_new[index] = (end - (begin if last_end is None else last_end)) * rate
        last_end = end
    integrated = np.asarray(integrated, dtype=np.float64)
    integrated_gaps = np.diff(integrated) if len(integrated) > 1 else np.zeros(1)

    report["windows"] = {
        "frames": len(frames), "used": len(windows),
        "dropped_duplicate": dropped,
        "offered_min": int(counts.min()) if len(counts) else 0,
        "offered_p50": float(np.median(counts)) if len(counts) else 0.0,
        "offered_max": int(counts.max()) if len(counts) else 0,
        "expect_min": float(expected.min()) if len(expected) else 0.0,
        "expect_max": float(expected.max()) if len(expected) else 0.0,
        "fresh_min": int(fresh_counts.min()) if len(fresh_counts) else 0,
        "fresh_p50": float(np.median(fresh_counts)) if len(fresh_counts) else 0.0,
        "fresh_max": int(fresh_counts.max()) if len(fresh_counts) else 0,
        "fresh_ratio_min": float((fresh_counts / np.maximum(expected_new, 1e-9)).min())
        if len(fresh_counts) else 0.0,
        "windows_below_90pct": int((fresh_counts < 0.9 * expected_new).sum()),
        "windows_below_50pct": int((fresh_counts < 0.5 * expected_new).sum()),
        "lead_ms_p95": float(np.percentile(lead, 95) * 1e3) if len(lead) else 0.0,
        "lead_ms_max": float(lead.max() * 1e3) if len(lead) else 0.0,
        "tail_ms_p95": float(np.percentile(tail, 95) * 1e3) if len(tail) else 0.0,
        "tail_ms_max": float(tail.max() * 1e3) if len(tail) else 0.0,
        "inner_gap_ms_max": float(inner_gap.max() * 1e3) if len(inner_gap) else 0.0,
        "samples_outside_windows": int((~offered).sum()),
        "samples_offered_twice": int(counts.sum() - offered.sum()),
        "integrated_samples": int(len(integrated)),
        "integrated_rate_hz": float((len(integrated) - 1)
                                    / (integrated[-1] - integrated[0]))
        if len(integrated) > 1 else 0.0,
        "integrated_gaps_20ms": int((integrated_gaps > 0.02).sum()),
        "integrated_gap_max_ms": float(integrated_gaps.max() * 1e3)
        if len(integrated) else 0.0,
    }
    if len(windows):
        print(f"windows  : frames={len(frames)} used={len(windows)} "
              f"(duplicate frame stamps dropped {dropped})")
        print(f"           offered/frame min={counts.min()} "
              f"p50={np.median(counts):.0f} max={counts.max()} "
              f"(expected {expected.min():.1f}-{expected.max():.1f})")
        print(f"           new/frame min={fresh_counts.min()} "
              f"p50={np.median(fresh_counts):.0f} max={fresh_counts.max()}, "
              f"windows<90%: {report['windows']['windows_below_90pct']}"
              f"/{len(windows)}, <50%: {report['windows']['windows_below_50pct']}")
        print(f"           first sample after begin: p95={report['windows']['lead_ms_p95']:.2f} ms "
              f"max={report['windows']['lead_ms_max']:.2f} ms; "
              f"last to end: p95={report['windows']['tail_ms_p95']:.2f} ms "
              f"max={report['windows']['tail_ms_max']:.2f} ms")
        print(f"           offered twice (backend dedupes)={report['windows']['samples_offered_twice']}, "
              f"never offered={report['windows']['samples_outside_windows']}")
        print(f"           integrated stream: {len(integrated)} samples, "
              f"{report['windows']['integrated_rate_hz']:.2f} Hz, "
              f"gaps>20ms={report['windows']['integrated_gaps_20ms']} "
              f"max={report['windows']['integrated_gap_max_ms']:.2f} ms")

    # ---- static segment ---------------------------------------------------
    segment = static_window(imu_t, acc, gyr)
    report["static"] = None
    if segment is not None:
        start_s, end_s, quiet = segment
        segment = (start_s, end_s)
        sel = (imu_t >= segment[0]) & (imu_t <= segment[1])
        acc_s = acc[sel]
        gyr_s = gyr[sel]
        acc_norm = np.linalg.norm(acc_s, axis=1)
        gyro_dps = np.degrees(np.linalg.norm(gyr_s, axis=1))
        static = {
            "start_s": float(segment[0] - imu_t[0]),
            "end_s": float(segment[1] - imu_t[0]),
            "samples": int(sel.sum()),
            "met_thresholds": bool(quiet),
            "acc_mean": acc_s.mean(axis=0).tolist(),
            "acc_norm_mean": float(acc_norm.mean()),
            "acc_deficit_pct": float((acc_norm.mean() / GRAVITY - 1.0) * 100.0),
            "acc_std": acc_s.std(axis=0).tolist(),
            "gyro_mean_dps": np.degrees(gyr_s.mean(axis=0)).tolist(),
            "gyro_rms_dps": float(gyro_dps.mean()),
            "gyro_std_dps": np.degrees(gyr_s.std(axis=0)).tolist(),
        }
        if cfg and cfg["enable"]:
            acc_counts, gyr_counts = raw_from_vio(acc_s, gyr_s, cfg)
            raw_norm = np.linalg.norm(acc_counts, axis=1) / cfg["acc_lsb_per_g"]
            static["raw_acc_deficit_pct"] = float((raw_norm.mean() - 1.0) * 100.0)
            static["raw_gyro_mean_dps"] = (
                gyr_counts.mean(axis=0) / cfg["gyro_lsb_per_dps"]).tolist()
            bridge_norm = raw_norm * GRAVITY
            static["bridge_vs_vio_pct"] = float(
                (bridge_norm / acc_norm - 1.0).mean() * 100.0)
            static["bridge_vs_vio_ratio"] = (bridge_norm / acc_norm).tolist()[:3]
        report["static"] = static
        print(f"static   : t={static['start_s']:.1f}-{static['end_s']:.1f} s "
              f"({static['samples']} samples)"
              + ("" if quiet else " [lowest-motion, thresholds not met]"))
        print(f"           |a|={static['acc_norm_mean']:.4f} m/s^2 "
              f"(vs g {static['acc_deficit_pct']:+.2f}%), "
              f"noise std={np.round(static['acc_std'], 4).tolist()}")
        if "raw_acc_deficit_pct" in static:
            print(f"           nominal raw |a|={GRAVITY * (1 + static['raw_acc_deficit_pct'] / 100):.4f}"
                  f" (vs g {static['raw_acc_deficit_pct']:+.2f}%); "
                  f"bridge-vs-VIO magnitude {static['bridge_vs_vio_pct']:+.3f}%")
        print(f"           gyro mean={np.round(static['gyro_mean_dps'], 3).tolist()} dps, "
              f"rms={static['gyro_rms_dps']:.3f} dps")
        # A 60 s slice keeps the FFT resolution usable; the static segment can
        # be minutes long.
        mid = 0.5 * (segment[0] + segment[1])
        spec_lo = max(segment[0], mid - 30.0)
        spec_hi = min(segment[1], spec_lo + 60.0)
        sel_spec = (imu_t >= spec_lo) & (imu_t <= spec_hi)
        peaks, bands = spectrum(acc_s[sel_spec[sel], 2], rate, args.top)
        report["static"]["spectrum_az"] = {"peaks": peaks, "bands": bands,
                                           "window_s": float(spec_hi - spec_lo)}
        print("           az spectrum 2-95 Hz: " + ", ".join(
            f"{f:.1f}Hz {a:.4f}" for f, a in peaks))
        print("           az band rms: " + ", ".join(
            f"{k}={v:.4f}" for k, v in bands.items()))

    # ---- az band occupancy -----------------------------------------------
    az = acc[:, 2]
    inside = (az >= 6.0) & (az <= 14.0)
    start, run = longest_true_run(inside)
    band = {
        "inside_frac": float(inside.mean()),
        "longest_inside_s": float(run / rate),
        "longest_inside_start_s": float((imu_t[start] - imu_t[0]) if run else 0.0),
    }
    if run > 1:
        seg = az[start:start + run]
        seg_t = imu_t[start:start + run]
        crossings = int(np.sum(np.diff(np.signbit(seg - 10.0)) != 0))
        band.update({
            "segment_mean": float(seg.mean()),
            "segment_std": float(seg.std()),
            "segment_pp": float(seg.max() - seg.min()),
            "zero_cross_per_s": float(crossings / max(seg_t[-1] - seg_t[0], 1e-9)),
        })

    # Per-second view: a segment that "sits inside 6-14" and one that
    # "oscillates across 6-14" both satisfy the naive test. The per-second std
    # separates them.
    rel = imu_t - imu_t[0]
    second = np.floor(rel).astype(np.int64)
    edges = np.searchsorted(second, np.arange(second[-1] + 2))
    sec_min, sec_max, sec_std = [], [], []
    for index in range(len(edges) - 1):
        values = az[edges[index]:edges[index + 1]]
        if len(values) < 20:
            continue
        sec_min.append(values.min())
        sec_max.append(values.max())
        sec_std.append(values.std())
    sec_min = np.asarray(sec_min)
    sec_max = np.asarray(sec_max)
    sec_std = np.asarray(sec_std)
    quiet = (sec_min >= 6.0) & (sec_max <= 14.0)
    sec_start, sec_run = longest_true_run(quiet)
    band["seconds_total"] = int(len(sec_std))
    band["longest_quiet_run_s"] = int(sec_run)
    band["quiet_run_start_s"] = int(sec_start)
    band["quiet_run_std_p50"] = float(np.median(sec_std[sec_start:sec_start + sec_run])) \
        if sec_run else 0.0
    band["quiet_run_std_max"] = float(sec_std[sec_start:sec_start + sec_run].max()) \
        if sec_run else 0.0
    band["seconds_crossing_band"] = int(np.sum((sec_min <= 6.0) & (sec_max >= 14.0)))
    report["az_band"] = band
    print(f"az band  : inside [6,14] {band['inside_frac'] * 100:.1f}%, longest run "
          f"{band['longest_inside_s']:.1f} s at t={band['longest_inside_start_s']:.1f} s")
    if "segment_std" in band:
        print(f"           run az mean={band['segment_mean']:.3f} std={band['segment_std']:.3f} "
              f"ptp={band['segment_pp']:.3f} crossings={band['zero_cross_per_s']:.2f}/s")
    print(f"           per-second: {band['longest_quiet_run_s']} s fully inside "
          f"[6,14] at t={band['quiet_run_start_s']} s "
          f"(std p50={band['quiet_run_std_p50']:.3f} max={band['quiet_run_std_max']:.3f}), "
          f"{band['seconds_crossing_band']}/{band['seconds_total']} s cross both edges")

    if args.json:
        with open(args.json, "w") as stream:
            json.dump(report, stream, indent=2)
        print(f"json     : {args.json}")


if __name__ == "__main__":
    main()
