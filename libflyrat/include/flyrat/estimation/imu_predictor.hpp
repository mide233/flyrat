// SPDX-License-Identifier: MIT
//
// High-rate (200 Hz) IMU forward state predictor for latency compensation.
//
// Propagates a delayed 25 Hz VIO anchor state (p, v, q, ba, bg) at t_vio
// forward through all buffered 200 Hz IMU samples up to the latest sample,
// eliminating ~40-70 ms of camera/OpenVINS processing + sample-and-hold lag
// for the 50-200 Hz flight controller and future trajectory trackers.
//
// Conventions:
//   world frame : gravity-aligned FLU (+z up, gravity = (0, 0, -g))
//   body frame  : ROS FLU (+x forward, +y left, +z up)
//   orientation : q_world_body (transforms body vectors into world frame)
//   accel       : specific force in body FLU (reads (0, 0, +g) upright at rest)
#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace flyrat::estimation {

struct ImuPredictorSample {
    double timestamp = 0.0;
    Eigen::Vector3d accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct ImuAnchorState {
    double timestamp = 0.0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d bias_accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_gyro = Eigen::Vector3d::Zero();
    bool valid = false;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct ImuPredictorConfig {
    double gravity = 9.80665;
    // Maximum forward propagation horizon (seconds) from anchor timestamp.
    // Caps open-loop drift if VIO stalls before timeout triggers HOLD.
    double max_horizon_s = 0.15;
    // Maximum allowed single IMU step (seconds); larger gaps stop propagation.
    double max_step_s = 0.05;
    // Reject single corrupted/impact spikes above these bounds.
    double max_accel_mps2 = 35.0;
    double max_gyro_rad_s = 15.0;
};

struct PredictedState {
    double timestamp = 0.0;
    double horizon_s = 0.0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d world_accel = Eigen::Vector3d::Zero();
    double body_accel_z = 0.0;
    bool body_accel_z_valid = false;
    Eigen::Vector3d body_rate = Eigen::Vector3d::Zero();
    double yaw_rad = 0.0;
    std::size_t samples_used = 0;
    bool valid = false;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// Midpoint (RK2) SE(3) strapdown propagation from `anchor` forward across
// monotonically ordered `samples`. Samples at or before `anchor.timestamp`
// provide the left boundary acceleration/rate when available.
PredictedState predict_state_from_imu(
    const ImuAnchorState& anchor,
    const std::vector<ImuPredictorSample>& samples,
    const ImuPredictorConfig& config = {});

} // namespace flyrat::estimation
