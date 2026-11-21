#!/usr/bin/env python3
"""Cut a FLYRATB2 bag down to a time window.

Records are copied verbatim; the 24-byte file header (magic, width, height,
fps) is kept, so the result is a normal bag that --replay and the evaluators
read directly. Stamps stay absolute, which keeps trajectories and external
logs aligned.

Usage:
  trim_bag.py IN OUT --from-seconds 1040        # keep [first + 1040 s, end]
  trim_bag.py IN OUT --last-seconds 80          # keep the last 80 s
  trim_bag.py IN OUT --from-seconds 1040 --to-seconds 1090
"""
import argparse
import struct
import sys

HEADER = struct.Struct("<IIQd")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input")
    parser.add_argument("output")
    parser.add_argument("--from-seconds", type=float,
        help="keep records stamped at or after first stamp + this")
    parser.add_argument("--to-seconds", type=float,
        help="stop at first stamp + this (must be after --from-seconds)")
    parser.add_argument("--last-seconds", type=float,
        help="keep only the last N seconds (overrides --from-seconds)")
    args = parser.parse_args()

    src = open(args.input, "rb")
    magic = src.read(24)
    if len(magic) < 24 or magic[:8] not in (b"FLYRATB1", b"FLYRATB2"):
        raise SystemExit(f"{args.input}: not a FLYRATB bag")

    # Pass 1: find the stamp range.
    first = last = None
    while True:
        raw = src.read(24)
        if len(raw) < 24:
            break
        kind, size, _, stamp = HEADER.unpack(raw)
        if size > 8 * 1024 * 1024:
            raise SystemExit(f"bad record size {size} at offset before last")
        src.seek(size, 1)
        if first is None:
            first = stamp
        last = stamp
    if first is None:
        raise SystemExit("empty bag")

    span = last - first
    start = first + (args.from_seconds or 0.0)
    if args.last_seconds is not None:
        start = last - args.last_seconds
    end = last + 1.0 if args.to_seconds is None else first + args.to_seconds
    if end <= start:
        raise SystemExit(f"empty window: start {start:.3f} end {end:.3f}")

    src.seek(0)
    src.read(24)
    counts = {}
    kept_counts = {}
    total = kept = 0
    kept_first = kept_last = None
    with open(args.output, "wb") as dst:
        dst.write(magic)
        while True:
            raw = src.read(24)
            if len(raw) < 24:
                break
            kind, size, seq, stamp = HEADER.unpack(raw)
            payload = src.read(size)
            if len(payload) < size:
                break
            total += 1
            counts[kind] = counts.get(kind, 0) + 1
            if start <= stamp < end:
                dst.write(raw)
                dst.write(payload)
                kept += 1
                kept_counts[kind] = kept_counts.get(kind, 0) + 1
                if kept_first is None:
                    kept_first = stamp
                kept_last = stamp

    print(f"in : {args.input}")
    print(f"out: {args.output}")
    print(f"span {span:.1f} s, records {total}, kept {kept} "
          f"({(kept_first if kept_first is not None else 0) - first:.1f} .. "
          f"{(kept_last if kept_last is not None else 0) - first:.1f} s)")
    names = {1: "camera", 2: "imu", 3: "tof", 5: "pose"}
    print("kept by type: " + ", ".join(
        f"{names.get(k, k)}={v}" for k, v in sorted(kept_counts.items())))


if __name__ == "__main__":
    main()
