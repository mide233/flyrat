// SPDX-License-Identifier: MIT
//
// Down-facing VL53L5CX height extraction for the vertical velocity observer.
#pragma once

#include <Eigen/Geometry>

#include "flyrat/hardware/tof.hpp"

namespace flyrat::estimation {

struct TofHeightConfig {
    // ToF sensor position in the body frame. z is negative when the sensor is
    // mounted below the IMU origin.
    double lever_arm_z = 0.0;
    // Rotation from ToF sensor frame (x right, y down, z optical axis) to body FLU.
    // Default matches ov9281_640x400.yaml downward mount (cam/ToF +z -> body -z).
    Eigen::Matrix3d R_body_tof = (Eigen::Matrix3d() << 0.0, 1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, -1.0)
                                     .finished();
    double fov_deg = 45.0;
    int min_valid_zones = 6;
    double min_range_m = 0.03;
    double max_range_m = 3.5;
    // Maximum roll/pitch tilt from upright (deg) where downward ToF is trusted.
    // Aggressive banks and 360-deg rolls/flips exceed this and automatically
    // disable ToF aiding so OpenVINS relies purely on 6-DoF IMU + vision.
    double max_tilt_deg = 25.0;
    // Maximum world-Z interquartile range (p75 - p25, meters) across valid zones
    // for the surface underneath to be considered a flat floor (<= 0 disables).
    // Rejects table edges, boxes, and hands partially entering the 4x4 FoV.
    double max_spread_m = 0.12;
};

struct TofHeightSample {
    double height_m = 0.0;
    double spread_m = 0.0;
    double stamp_s = 0.0;
    bool valid = false;
    bool planar = false;
    int valid_zones = 0;
    double tilt_deg = 0.0;
};

// `body_to_world` is the VIO/IMU body orientation. The returned height is the
// body origin height above the floor: range * cos(tilt) - lever_arm_z.
TofHeightSample extract_downward_height(const hardware::TofFrame& frame,
    const Eigen::Quaterniond& body_to_world, double stamp_s,
    const TofHeightConfig& config);

} // namespace flyrat::estimation
