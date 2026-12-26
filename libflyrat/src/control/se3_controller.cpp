// SPDX-License-Identifier: MIT
#include "flyrat/control/se3_controller.hpp"

#include <algorithm>
#include <cmath>

#include "flyrat/so3.hpp"

namespace flyrat {

Se3GeometricController::Se3GeometricController(Se3ControllerConfig config)
    : config_(config)
{
    if (config_.thrust_to_accel <= 1e-3) {
        config_.thrust_to_accel = config_.gravity / 0.35;
    }
}

void Se3GeometricController::set_thrust_to_accel(double value)
{
    if (value > 1e-3) {
        config_.thrust_to_accel = value;
    }
}

MpcCommand Se3GeometricController::compute(
    const MpcState& state, const MpcReference& reference) const
{
    MpcCommand cmd;

    Eigen::Vector3d e_p = reference.position - state.position;
    const double ep_norm = e_p.norm();
    if (config_.max_pos_err_m > 0.0 && ep_norm > config_.max_pos_err_m) {
        e_p *= (config_.max_pos_err_m / ep_norm);
    }
    const Eigen::Vector3d e_v = reference.velocity - state.velocity;

    Eigen::Vector3d a_des;
    a_des.x() = reference.acceleration.x() + config_.kp_xy * e_p.x() + config_.kv_xy * e_v.x();
    a_des.y() = reference.acceleration.y() + config_.kp_xy * e_p.y() + config_.kv_xy * e_v.y();
    a_des.z() = reference.acceleration.z() + config_.kp_z * e_p.z() + config_.kv_z * e_v.z();

    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double max_a_xy = config_.gravity * std::tan(
        std::clamp(config_.max_tilt_deg, 5.0, 65.0) * kDegToRad);
    const double a_xy_norm = a_des.head<2>().norm();
    if (a_xy_norm > max_a_xy && a_xy_norm > 1e-9) {
        a_des.head<2>() *= (max_a_xy / a_xy_norm);
    }

    const Eigen::Quaterniond q_des = Ommpc::attitude_from_acceleration(
        a_des, reference.yaw, config_.gravity);
    const Eigen::Matrix3d R_meas = state.attitude.normalized().toRotationMatrix();
    const Eigen::Matrix3d R_des = q_des.toRotationMatrix();

    // Attitude error in body frame: R_meas^T * R_des.
    const Eigen::Vector3d e_R = so3::log(R_meas.transpose() * R_des);

    Eigen::Vector3d omega;
    omega.x() = std::clamp(config_.kr_rp * e_R.x(),
        -config_.max_body_rate_xy, config_.max_body_rate_xy);
    omega.y() = std::clamp(config_.kr_rp * e_R.y(),
        -config_.max_body_rate_xy, config_.max_body_rate_xy);
    omega.z() = std::clamp(config_.kr_yaw * e_R.z() + reference.yaw_rate,
        -config_.max_body_rate_z, config_.max_body_rate_z);

    // Project desired specific force onto current body thrust axis.
    const Eigen::Vector3d f_des = a_des + Eigen::Vector3d(0.0, 0.0, config_.gravity);
    const double thrust_accel = std::clamp(
        f_des.dot(R_meas.col(2)),
        config_.min_thrust_accel, config_.max_thrust_accel);

    cmd.body_rates = omega;
    cmd.thrust_accel = thrust_accel;
    cmd.thrust = std::clamp(thrust_accel / config_.thrust_to_accel, 0.0, 1.0);
    cmd.solved = true;
    return cmd;
}

MpcCommand Se3GeometricController::levelCommand(
    const Eigen::Quaterniond& attitude,
    double vz_des, double vz_meas, double thrust_to_accel) const
{
    MpcCommand cmd;
    const Eigen::Matrix3d R = attitude.normalized().toRotationMatrix();
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const Eigen::Matrix3d R_level
        = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d e_R = so3::log(R.transpose() * R_level);

    cmd.body_rates.x() = std::clamp(config_.kr_rp * e_R.x(),
        -config_.max_body_rate_xy, config_.max_body_rate_xy);
    cmd.body_rates.y() = std::clamp(config_.kr_rp * e_R.y(),
        -config_.max_body_rate_xy, config_.max_body_rate_xy);
    cmd.body_rates.z() = 0.0;

    const double cos_tilt = std::clamp(R(2, 2), 0.6, 1.0);
    const double a_z = std::clamp(config_.kv_z * (vz_des - vz_meas), -4.0, 4.0);
    const double f_z = (config_.gravity + a_z) / cos_tilt;
    cmd.thrust_accel = std::clamp(f_z, config_.min_thrust_accel, config_.max_thrust_accel);
    const double t2a = (thrust_to_accel > 1e-3) ? thrust_to_accel : config_.thrust_to_accel;
    cmd.thrust = std::clamp(cmd.thrust_accel / t2a, 0.0, 1.0);
    cmd.solved = true;
    return cmd;
}

} // namespace flyrat
