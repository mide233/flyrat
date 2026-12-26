// SPDX-License-Identifier: MIT
//
// Per-frame vertical state: turns the down-facing ToF frame into a height and
// feeds it to the 1-D vertical Kalman filter. The filter propagates velocity
// into height, so the reported climb rate is defined by what the range actually
// did; no VIO vertical velocity is consumed.
#pragma once

#include <iosfwd>
#include <optional>

#include "flyrat/estimation/tof_height.hpp"
#include "flyrat/estimation/vertical_kalman.hpp"
#include "flyrat/hardware/tof.hpp"

namespace flyrat::pilot {

// Result of one extraction + correction step. The raw ToF fields are reported
// even when the corrector rejects the measurement, so the CSV and the status
// line can show why the vertical estimate fell back to VIO.
struct VerticalSample {
    double z = 0.0;
    double vz = 0.0;
    double tof_height = 0.0;
    double error_m = 0.0;
    double tof_age_s = 0.0;
    bool tof_valid = false;
    bool vertical_valid = false;
    bool degraded = true;
    double tof_ms = 0.0;
    double vertical_ms = 0.0;
};

class VerticalPipeline {
public:
    // `lever_arm_z` is the ToF sensor position in the body frame.
    VerticalPipeline(double lever_arm_z,
        const flyrat::estimation::VerticalKalmanConfig& config);

    // `vio_z` is the raw VIO height above the origin, `world_velocity` the raw
    // VIO velocity and `body_to_world` the VIO attitude used to project the ToF
    // range. `tof_delay_s` compensates the sensor pipeline latency.
    VerticalSample update(double stamp_s, double vio_z,
        const Eigen::Vector3d& world_velocity, bool vio_valid,
        const std::optional<flyrat::hardware::TofFrame>& tof_frame,
        double tof_stamp_s, double tof_delay_s,
        const Eigen::Quaterniond& body_to_world,
        double accel_z = 0.0, bool accel_valid = false);

    void reset();

    const flyrat::estimation::TofHeightConfig& tof_config() const
    {
        return tof_config_;
    }

    flyrat::estimation::TofHeightConfig& tof_config_mut()
    {
        return tof_config_;
    }

private:
    flyrat::estimation::TofHeightConfig tof_config_;
    flyrat::estimation::VerticalKalmanFilter filter_;
    bool have_tof_stamp_ = false;
    double last_tof_stamp_s_ = 0.0;
};

// The CSV is the offline record used to tune the corrector and to compare the
// VIO velocity against the controller; keep the column order stable and only
// append new columns at the end.
void writeVerticalCsvHeader(std::ostream& out);
void writeVerticalCsvRow(std::ostream& out, double stamp_s, double raw_z,
    const Eigen::Vector3d& world_velocity, const VerticalSample& sample);

} // namespace flyrat::pilot
