// SPDX-License-Identifier: MIT
//
// Nonlinear SE(3) geometric (DFBC / Lee-Faessler) quadrotor controller.
// Outputs collective thrust acceleration + FLU body angular rates directly for
// Betaflight ACRO mode. Serves both as a lightweight standalone controller and
// as the zero-latency fallback when Ommpc fails to converge.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "flyrat/ommpc.hpp"

namespace flyrat {

struct Se3ControllerConfig {
    double kp_xy = 3.5;
    double kv_xy = 2.8;
    double kp_z = 4.0;
    double kv_z = 3.0;
    double kr_rp = 5.5;
    double kr_yaw = 2.5;
    double max_tilt_deg = 28.0;
    double max_pos_err_m = 0.8;
    double max_body_rate_xy = 5.0;
    double max_body_rate_z = 3.0;
    double min_thrust_accel = 2.0;
    double max_thrust_accel = 24.0;
    double gravity = 9.80665;
    double thrust_to_accel = 9.80665 / 0.35;
};

class Se3GeometricController {
public:
    explicit Se3GeometricController(Se3ControllerConfig config = {});

    MpcCommand compute(const MpcState& state, const MpcReference& reference) const;

    // Safe attitude-leveling fallback (e.g. VIO loss using FC MSP_ATTITUDE).
    MpcCommand levelCommand(const Eigen::Quaterniond& attitude,
        double vz_des, double vz_meas, double thrust_to_accel) const;

    void set_thrust_to_accel(double value);
    const Se3ControllerConfig& config() const { return config_; }

private:
    Se3ControllerConfig config_;
};

} // namespace flyrat
