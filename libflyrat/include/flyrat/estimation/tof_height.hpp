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
    int min_valid_zones = 4;
    double min_range_m = 0.03;
    double max_range_m = 3.5;
    double max_tilt_deg = 30.0;
};

struct TofHeightSample {
    double height_m = 0.0;
    double stamp_s = 0.0;
    bool valid = false;
    int valid_zones = 0;
    double tilt_deg = 0.0;
};

// `body_to_world` is the VIO/IMU body orientation. The returned height is the
// body origin height above the floor: range * cos(tilt) - lever_arm_z.
TofHeightSample extract_downward_height(const hardware::TofFrame& frame,
    const Eigen::Quaterniond& body_to_world, double stamp_s,
    const TofHeightConfig& config);

} // namespace flyrat::estimation
