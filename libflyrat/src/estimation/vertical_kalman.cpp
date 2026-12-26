// SPDX-License-Identifier: MIT
#include "flyrat/estimation/vertical_kalman.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace flyrat::estimation {
namespace {

double medianOf(std::vector<double>& values)
{
    std::sort(values.begin(), values.end());
    const std::size_t middle = values.size() / 2;
    return values.size() % 2 == 0
        ? 0.5 * (values[middle - 1] + values[middle])
        : values[middle];
}

} // namespace

VerticalKalmanFilter::VerticalKalmanFilter(VerticalKalmanConfig config)
    : config_(config)
{
    if (config_.measurement_sigma_m <= 0.0) {
        config_.measurement_sigma_m = 0.02;
    }
    if (config_.accel_noise <= 0.0) {
        config_.accel_noise = 1.5;
    }
    if (config_.imu_accel_noise <= 0.0) {
        config_.imu_accel_noise = 0.35;
    }
    if (config_.max_gate_m < config_.gate_m) {
        config_.max_gate_m = config_.gate_m;
    }
    if (config_.max_p00 <= 0.0) {
        config_.max_p00 = 0.25;
    }
    if (config_.max_p11 <= 0.0) {
        config_.max_p11 = 1.0;
    }
    if (config_.floor_step_stability_m <= 0.0) {
        config_.floor_step_stability_m = 0.08;
    }
    if (config_.vio_z_sigma_m <= 0.0) {
        config_.vio_z_sigma_m = 0.25;
    }
    if (config_.vio_vz_sigma_mps <= 0.0) {
        config_.vio_vz_sigma_mps = 0.30;
    }
    if (config_.tof_step_diff_m <= 0.0) {
        config_.tof_step_diff_m = 0.08;
    }
    config_.init_samples = std::clamp(config_.init_samples, 1, 8);
}

void VerticalKalmanFilter::reset()
{
    initialized_ = false;
    have_last_stamp_ = false;
    have_measurement_ = false;
    have_rejected_tof_ = false;
    have_prev_step_ = false;
    rejected_since_s_ = -1.0;
    last_stamp_s_ = 0.0;
    last_measurement_stamp_s_ = 0.0;
    last_rejected_tof_h_ = 0.0;
    prev_step_tof_h_ = 0.0;
    prev_step_vio_z_ = 0.0;
    prev_step_stamp_s_ = 0.0;
    z_ = 0.0;
    velocity_mps_ = 0.0;
    floor_z_ = 0.0;
    p00_ = 0.0;
    p01_ = 0.0;
    p11_ = 0.0;
    init_count_ = 0;
}

VerticalKalmanOutput VerticalKalmanFilter::update(const VerticalKalmanInput& input)
{
    VerticalKalmanOutput output;

    const double tof_age = input.tof.valid
        ? std::max(0.0, input.stamp_s - input.tof.stamp_s)
        : std::numeric_limits<double>::infinity();
    output.tof_age_s = tof_age;

    // Prediction uses the elapsed time since the previous call, so the filter
    // runs at whatever rate the pipeline is called at.
    const double dt = have_last_stamp_
        ? std::clamp(input.stamp_s - last_stamp_s_, 0.0, 0.5)
        : 0.0;
    last_stamp_s_ = input.stamp_s;
    have_last_stamp_ = true;

    if (initialized_ && dt > 0.0) {
        double q = config_.accel_noise;
        if (input.accel_valid && std::isfinite(input.accel_z)) {
            const double az = std::clamp(input.accel_z, -20.0, 20.0);
            z_ += velocity_mps_ * dt + 0.5 * az * dt * dt;
            velocity_mps_ += az * dt;
            q = config_.imu_accel_noise;
        } else {
            z_ += velocity_mps_ * dt;
        }
        // Continuous-time white acceleration model.
        const double dt2 = dt * dt;
        p00_ += dt * (2.0 * p01_ + dt * (p11_ + q * dt2 / 3.0));
        p01_ += dt * (p11_ + q * dt2 / 2.0);
        p11_ += q * dt;
        p00_ = std::min(p00_, config_.max_p00);
        p11_ = std::min(p11_, config_.max_p11);
        const double max_p01 = std::sqrt(std::max(0.0, p00_ * p11_));
        p01_ = std::clamp(p01_, -max_p01, max_p01);
    }

    const bool measurement_usable = input.tof.valid
        && std::isfinite(input.tof.height_m) && tof_age <= config_.tof_timeout_s;

    if (!initialized_) {
        if (measurement_usable && input.new_measurement) {
            if (init_count_ < 8) {
                init_height_[init_count_] = input.tof.height_m;
                init_vio_[init_count_] = input.vio_z;
                ++init_count_;
            }
            if (init_count_ >= config_.init_samples) {
                std::vector<double> heights(init_height_,
                    init_height_ + init_count_);
                std::vector<double> vios(init_vio_, init_vio_ + init_count_);
                const double h0 = medianOf(heights);
                const double z0 = medianOf(vios);
                if (h0 < 0.25 && std::abs(z0) < 0.15) {
                    // Low-altitude ground liftoff: anchor world floor at z = 0
                    // so reported z directly equals true AGL height_m.
                    floor_z_ = 0.0;
                    z_ = h0;
                } else {
                    z_ = z0;
                    floor_z_ = z_ - h0;
                }
                velocity_mps_ = 0.0;
                const double r = config_.measurement_sigma_m
                    * config_.measurement_sigma_m;
                p00_ = r;
                p01_ = 0.0;
                p11_ = config_.initial_velocity_sigma
                    * config_.initial_velocity_sigma;
                initialized_ = true;
                last_measurement_stamp_s_ = input.tof.stamp_s;
                have_measurement_ = true;
            }
        }
        output.z = input.vio_z;
        output.vz = 0.0;
        output.floor_z = floor_z_;
        output.initialized = initialized_;
        output.degraded = true;
        return output;
    }

    // Gentle VIO velocity & position aiding: prevents quadratic IMU bias
    // runaway and floor_z drift lock-in when ToF is rejected over obstacles.
    if (input.vio_vz_valid && std::isfinite(input.vio_vz)) {
        const double rvz = config_.vio_vz_sigma_mps * config_.vio_vz_sigma_mps;
        const double svz = p11_ + rvz;
        const double k0v = p01_ / svz;
        const double k1v = p11_ / svz;
        const double inn_vz = input.vio_vz - velocity_mps_;
        z_ += k0v * inn_vz;
        velocity_mps_ += k1v * inn_vz;
        const double np00 = std::max(p00_ - k0v * p01_, 1e-9);
        const double np01 = p01_ - k0v * p11_;
        const double np11 = std::max((1.0 - k1v) * p11_, 1e-9);
        p00_ = np00;
        p01_ = np01;
        p11_ = np11;
    }
    if (input.vio_vz_valid && input.vio_valid && std::isfinite(input.vio_z)) {
        const double rz = config_.vio_z_sigma_m * config_.vio_z_sigma_m;
        const double sz = p00_ + rz;
        const double k0z = p00_ / sz;
        const double k1z = p01_ / sz;
        const double inn_z = input.vio_z - z_;
        z_ += k0z * inn_z;
        velocity_mps_ += k1z * inn_z;
        const double np00 = std::max((1.0 - k0z) * p00_, 1e-9);
        const double np01 = (1.0 - k0z) * p01_;
        const double np11 = std::max(p11_ - k1z * p01_, 1e-9);
        p00_ = np00;
        p01_ = np01;
        p11_ = np11;
    }

    if (measurement_usable && input.new_measurement
        && input.tof.stamp_s > last_measurement_stamp_s_) {
        bool step_jump = false;
        if (input.vio_vz_valid && input.vio_valid && have_prev_step_
            && (input.stamp_s - prev_step_stamp_s_) < 0.5) {
            const double dh_tof = input.tof.height_m - prev_step_tof_h_;
            const double dz_vio = input.vio_z - prev_step_vio_z_;
            step_jump = std::fabs(dh_tof - dz_vio) > config_.tof_step_diff_m;
        }
        have_prev_step_ = true;
        prev_step_tof_h_ = input.tof.height_m;
        prev_step_vio_z_ = input.vio_z;
        prev_step_stamp_s_ = input.stamp_s;

        const double h_pred = z_ - floor_z_;
        const double innovation = input.tof.height_m - h_pred;
        const double r = config_.measurement_sigma_m
            * config_.measurement_sigma_m;
        const double s = p00_ + r;
        const double gate = std::clamp(
            config_.gate_sigma * std::sqrt(std::max(s, 0.0)),
            config_.gate_m, config_.max_gate_m);

        if (step_jump || std::fabs(innovation) > gate) {
            // Compare against the height captured at the START of the
            // rejection window, not the previous sample, so a continuously
            // ramping surface (e.g. moving obstacle edge) cannot masquerade
            // as a stable new floor plane.
            if (!have_rejected_tof_
                || std::fabs(input.tof.height_m - last_rejected_tof_h_)
                    > config_.floor_step_stability_m) {
                rejected_since_s_ = input.stamp_s;
                last_rejected_tof_h_ = input.tof.height_m;
                have_rejected_tof_ = true;
            }

            if (input.stamp_s - rejected_since_s_ >= config_.reanchor_after_s) {
                // New stable surface detected beneath the drone: shift only
                // floor_z_ so world z and vz remain continuous (no spike!).
                floor_z_ = z_ - input.tof.height_m;
                p00_ = r;
                p01_ = 0.0;
                rejected_since_s_ = -1.0;
                have_rejected_tof_ = false;
                last_measurement_stamp_s_ = input.tof.stamp_s;
                have_measurement_ = true;
            }
        } else {
            const double k0 = p00_ / s;
            const double k1 = p01_ / s;
            z_ += k0 * innovation;
            velocity_mps_ += k1 * innovation;
            const double p00 = (1.0 - k0) * p00_;
            const double p01 = (1.0 - k0) * p01_;
            const double p11 = p11_ - k1 * p01_;
            p00_ = std::max(p00, 1e-9);
            p01_ = p01;
            p11_ = std::max(p11, 1e-9);
            rejected_since_s_ = -1.0;
            have_rejected_tof_ = false;
            last_measurement_stamp_s_ = input.tof.stamp_s;
            have_measurement_ = true;
            output.innovation_m = innovation;
        }
    }

    const double age = have_measurement_
        ? std::max(0.0, input.stamp_s - last_measurement_stamp_s_)
        : std::numeric_limits<double>::infinity();

    output.z = z_;
    output.vz = velocity_mps_;
    output.height_m = z_ - floor_z_;
    output.floor_z = floor_z_;
    output.velocity_sigma = std::sqrt(std::max(p11_, 0.0));
    output.tof_age_s = age;
    output.initialized = true;

    if (age <= config_.invalid_timeout_s) {
        output.vertical_valid = true;
        output.degraded = age > config_.tof_timeout_s;
    } else {
        output.vertical_valid = false;
        output.degraded = true;
    }
    return output;
}

} // namespace flyrat::estimation
