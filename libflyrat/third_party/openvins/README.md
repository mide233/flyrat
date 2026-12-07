# OpenVINS (vendored)

This directory contains the ROS-independent C++ core of
[OpenVINS](https://github.com/rpng/open_vins) (`ov_core`, `ov_init`, `ov_msckf`),
an on-manifold MSCKF visual-inertial odometry system.

- Upstream commit: `69488123ed9362dd44b6f28e7f4680abbff1442b`
- License: **GPL-3.0** (see `LICENSE`). Linking `flyrat_openvins` into
  `flyrat_pilot` / `flyrat_odometry` makes the combined binary subject to the
  GPL-3.0; `libflyrat`'s own sources remain MIT.

## Local modifications

1. Excluded ROS 1/2 visualizers, simulators, dataset runners, and `TrackAruco`
   (which requires `opencv_contrib` `aruco`, absent from the minimal static
   ARM64 OpenCV sysroot).
2. Guarded `#include "track/TrackAruco.h"` and `TrackAruco` construction in
   `ov_msckf/src/core/VioManager.cpp` behind `#ifdef ENABLE_ARUCO_TAGS`.
3. Downward VL53L5CX ToF height fusion is implemented externally in
   `libflyrat/src/odometry/openvins_backend.cpp` via `StateHelper::EKFUpdate()`
   without modifying OpenVINS's core filter internals.
