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
    config_.init_samples = std::clamp(config_.init_samples, 1, 8);
}

void VerticalKalmanFilter::reset()
{
    initialized_ = false;
    have_last_stamp_ = false;
    have_measurement_ = false;
    have_ref_ = false;
    rejected_since_s_ = -1.0;
    last_stamp_s_ = 0.0;
    last_measurement_stamp_s_ = 0.0;
    height_m_ = 0.0;
    velocity_mps_ = 0.0;
    p00_ = 0.0;
    p01_ = 0.0;
    p11_ = 0.0;
    height_ref_m_ = 0.0;
    vio_ref_m_ = 0.0;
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
        height_m_ += velocity_mps_ * dt;
        // Continuous-time white acceleration model.
        const double q = config_.accel_noise;
        const double dt2 = dt * dt;
        p00_ += dt * (2.0 * p01_ + dt * (p11_ + q * dt2 / 3.0));
        p01_ += dt * (p11_ + q * dt2 / 2.0);
        p11_ += q * dt;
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
                height_m_ = medianOf(heights);
                height_ref_m_ = height_m_;
                vio_ref_m_ = medianOf(vios);
                have_ref_ = true;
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
        output.initialized = initialized_;
        output.degraded = true;
        return output;
    }

    if (measurement_usable && input.new_measurement
        && input.tof.stamp_s > last_measurement_stamp_s_) {
        const double innovation = input.tof.height_m - height_m_;
        const double r = config_.measurement_sigma_m
            * config_.measurement_sigma_m;
        const double s = p00_ + r;
        const double gate = std::max(config_.gate_m,
            config_.gate_sigma * std::sqrt(std::max(s, 0.0)));

        if (std::fabs(innovation) > gate) {
            if (rejected_since_s_ < 0.0) {
                rejected_since_s_ = input.stamp_s;
            }
            if (input.stamp_s - rejected_since_s_ > config_.reanchor_after_s) {
                // The floor reference or the range jumped: trust the new
                // measurement and restart the height/velocity pair.
                height_m_ = input.tof.height_m;
                velocity_mps_ = 0.0;
                p00_ = r;
                p01_ = 0.0;
                p11_ = config_.initial_velocity_sigma
                    * config_.initial_velocity_sigma;
                rejected_since_s_ = -1.0;
                output.degraded = true;
            }
        } else {
            const double k0 = p00_ / s;
            const double k1 = p01_ / s;
            height_m_ += k0 * innovation;
            velocity_mps_ += k1 * innovation;
            const double p00 = (1.0 - k0) * p00_;
            const double p01 = (1.0 - k0) * p01_;
            const double p11 = p11_ - k1 * p01_;
            p00_ = std::max(p00, 1e-9);
            p01_ = p01;
            p11_ = std::max(p11, 1e-9);
            rejected_since_s_ = -1.0;
            last_measurement_stamp_s_ = input.tof.stamp_s;
            have_measurement_ = true;
            output.innovation_m = innovation;
        }
    }

    const double age = have_measurement_
        ? std::max(0.0, input.stamp_s - last_measurement_stamp_s_)
        : std::numeric_limits<double>::infinity();

    output.height_m = height_m_;
    output.vz = velocity_mps_;
    output.velocity_sigma = std::sqrt(std::max(p11_, 0.0));
    output.initialized = true;
    if (have_ref_) {
        output.z = height_m_ - height_ref_m_ + vio_ref_m_;
    } else {
        output.z = input.vio_z;
    }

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
