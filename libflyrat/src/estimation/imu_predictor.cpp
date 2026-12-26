// SPDX-License-Identifier: MIT
#include "flyrat/estimation/imu_predictor.hpp"

#include <algorithm>
#include <cmath>

namespace flyrat::estimation {
namespace {

Eigen::Quaterniond exp_so3(const Eigen::Vector3d& omega_dt)
{
    const double theta = omega_dt.norm();
    if (theta < 1e-8) {
        const Eigen::Vector3d half = 0.5 * omega_dt;
        return Eigen::Quaterniond(1.0, half.x(), half.y(), half.z()).normalized();
    }
    const double half_theta = 0.5 * theta;
    const double s = std::sin(half_theta) / theta;
    return Eigen::Quaterniond(std::cos(half_theta),
        omega_dt.x() * s, omega_dt.y() * s, omega_dt.z() * s);
}

double yaw_from_quaternion(const Eigen::Quaterniond& q)
{
    const Eigen::Matrix3d R = q.toRotationMatrix();
    return std::atan2(R(1, 0), R(0, 0));
}

} // namespace

PredictedState predict_state_from_imu(
    const ImuAnchorState& anchor,
    const std::vector<ImuPredictorSample>& samples,
    const ImuPredictorConfig& config)
{
    PredictedState out;
    if (!anchor.valid || !anchor.position.allFinite() || !anchor.velocity.allFinite()
        || !anchor.bias_accel.allFinite() || !anchor.bias_gyro.allFinite()) {
        return out;
    }

    Eigen::Quaterniond q = anchor.orientation;
    if (q.squaredNorm() < 1e-12 || !q.coeffs().allFinite()) {
        return out;
    }
    q.normalize();

    Eigen::Vector3d p = anchor.position;
    Eigen::Vector3d v = anchor.velocity;
    const Eigen::Vector3d ba = anchor.bias_accel;
    const Eigen::Vector3d bg = anchor.bias_gyro;
    const Eigen::Vector3d g_vec(0.0, 0.0, config.gravity);

    double t_cur = anchor.timestamp;
    const double t_max = anchor.timestamp + std::max(0.0, config.max_horizon_s);

    // Seed the left boundary with the most recent sample <= anchor.timestamp
    // so the very first sub-interval [t_anchor, t_first] uses midpoint values.
    bool have_prev = false;
    Eigen::Vector3d prev_a = Eigen::Vector3d::Zero();
    Eigen::Vector3d prev_w = Eigen::Vector3d::Zero();

    Eigen::Vector3d last_world_accel = Eigen::Vector3d::Zero();
    double last_body_accel_z = 0.0;
    Eigen::Vector3d last_body_rate = Eigen::Vector3d::Zero();
    struct AccelStep {
        double t_end;
        double dt;
        Eigen::Vector3d a_world;
        double az_body;
    };
    std::vector<AccelStep> accel_steps;
    accel_steps.reserve(32);
    std::size_t used = 0;

    for (const auto& s : samples) {
        if (!std::isfinite(s.timestamp) || !s.accel.allFinite() || !s.gyro.allFinite()) {
            continue;
        }
        const Eigen::Vector3d a_corr = s.accel - ba;
        const Eigen::Vector3d w_corr = s.gyro - bg;
        if (a_corr.norm() > config.max_accel_mps2 || w_corr.norm() > config.max_gyro_rad_s) {
            continue;
        }

        if (s.timestamp <= anchor.timestamp) {
            prev_a = a_corr;
            prev_w = w_corr;
            have_prev = true;
            continue;
        }
        if (s.timestamp <= t_cur) {
            continue;
        }
        if (s.timestamp > t_max) {
            break;
        }

        const double dt = s.timestamp - t_cur;
        if (dt <= 0.0) {
            continue;
        }
        if (dt > config.max_step_s) {
            // Stop before integrating across a large IMU dropout.
            break;
        }

        const Eigen::Vector3d a0 = have_prev ? prev_a : a_corr;
        const Eigen::Vector3d w0 = have_prev ? prev_w : w_corr;
        const Eigen::Vector3d w_mid = 0.5 * (w0 + w_corr);

        const Eigen::Quaterniond q_next = (q * exp_so3(w_mid * dt)).normalized();
        const Eigen::Vector3d a_world = 0.5 * (q * a0 + q_next * a_corr) - g_vec;

        p += v * dt + 0.5 * a_world * dt * dt;
        v += a_world * dt;
        q = q_next;

        const double az_body = 0.5 * (a0.z() + a_corr.z());
        last_world_accel = a_world;
        last_body_accel_z = az_body;
        accel_steps.push_back({ s.timestamp, dt, a_world, az_body });
        last_body_rate = w_corr;
        prev_a = a_corr;
        prev_w = w_corr;
        have_prev = true;
        t_cur = s.timestamp;
        ++used;
    }

    // Trailing 25 ms dt-weighted average of world_accel suppresses high-frequency
    // spinning-prop vibration (~2.2x lower std) without adding EKF step spikes.
    Eigen::Vector3d avg_world_accel = last_world_accel;
    double avg_body_accel_z = last_body_accel_z;
    if (!accel_steps.empty()) {
        constexpr double kAccelWindowS = 0.025;
        const double t_cut = t_cur - kAccelWindowS;
        Eigen::Vector3d a_sum = Eigen::Vector3d::Zero();
        double az_body_sum = 0.0;
        double dt_sum = 0.0;
        for (auto it = accel_steps.rbegin(); it != accel_steps.rend(); ++it) {
            a_sum += it->a_world * it->dt;
            az_body_sum += it->az_body * it->dt;
            dt_sum += it->dt;
            if (it->t_end - it->dt <= t_cut) {
                break;
            }
        }
        if (dt_sum > 1e-6) {
            avg_world_accel = a_sum / dt_sum;
            avg_body_accel_z = az_body_sum / dt_sum;
        }
    }

    out.timestamp = t_cur;
    out.horizon_s = t_cur - anchor.timestamp;
    out.position = p;
    out.velocity = v;
    out.orientation = q;
    out.world_accel = avg_world_accel;
    out.body_accel_z = avg_body_accel_z;
    out.body_accel_z_valid = (used > 0) && std::isfinite(avg_body_accel_z);
    out.body_rate = last_body_rate;
    out.yaw_rad = yaw_from_quaternion(q);
    out.samples_used = used;
    out.valid = p.allFinite() && v.allFinite() && q.coeffs().allFinite();
    return out;
}

} // namespace flyrat::estimation
