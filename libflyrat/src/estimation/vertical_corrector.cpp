// SPDX-License-Identifier: MIT
#include "flyrat/estimation/vertical_corrector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace flyrat::estimation {
namespace {

double median(std::vector<double>& values)
{
    std::sort(values.begin(), values.end());
    const std::size_t middle = values.size() / 2;
    return values.size() % 2 == 0
        ? 0.5 * (values[middle - 1] + values[middle])
        : values[middle];
}

} // namespace

VerticalCorrector::VerticalCorrector(VerticalCorrectorConfig config)
    : config_(config)
{
}

void VerticalCorrector::reset()
{
    initialized_ = false;
    have_last_ = false;
    have_tof_ = false;
    h0_ = 0.0;
    filtered_error_ = 0.0;
    bias_ = 0.0;
    last_stamp_s_ = 0.0;
    last_tof_stamp_s_ = 0.0;
    last_z_offset_ = 0.0;
    last_vz_offset_ = 0.0;
    last_tof_height_ = 0.0;
    have_last_tof_height_ = false;
    bad_error_since_s_ = -1.0;
    init_count_ = 0;
}

VerticalOutput VerticalCorrector::update(const VerticalInput& input)
{
    VerticalOutput output;
    output.z = input.z;
    output.vz = input.vz;
    output.h0 = h0_;
    output.initialized = initialized_;

    if (!input.vio_valid || !std::isfinite(input.z) || !std::isfinite(input.vz)) {
        output.degraded = true;
        return output;
    }

    bool tof_accepted = false;
    const double dt = have_last_
        ? std::clamp(input.stamp_s - last_stamp_s_, 0.0, 0.5)
        : 0.0;
    last_stamp_s_ = input.stamp_s;
    have_last_ = true;

    const double tof_age = input.tof.valid
        ? std::max(0.0, input.stamp_s - input.tof.stamp_s)
        : std::numeric_limits<double>::infinity();
    output.tof_age_s = tof_age;

    if (input.tof.valid && tof_age <= config_.tof_timeout_s) {
        if (!initialized_) {
            if (init_count_ < 32) {
                // Store h0 candidates rather than raw heights so VIO motion
                // during the initialisation window does not bias the offset.
                init_samples_[init_count_].height_m = input.tof.height_m - input.z;
                ++init_count_;
            }
            if (init_count_ >= std::max(1, config_.init_samples)) {
                std::vector<double> candidates;
                candidates.reserve(static_cast<std::size_t>(init_count_));
                for (int i = 0; i < init_count_; ++i) {
                    candidates.push_back(init_samples_[i].height_m);
                }
                h0_ = median(candidates);
                initialized_ = true;
                filtered_error_ = 0.0;
                last_tof_stamp_s_ = input.tof.stamp_s;
                have_tof_ = true;
            }
            output.h0 = h0_;
            output.initialized = initialized_;
            output.degraded = true;
            return output;
        }

        double error = input.tof.height_m - (input.z + h0_);
        const double alpha = dt > 0.0
            ? 1.0 - std::exp(-2.0 * 3.14159265358979323846
                  * config_.error_lowpass_hz * dt)
            : 1.0;
        filtered_error_ += alpha * (error - filtered_error_);
        error = filtered_error_;

        const double gate = std::max(config_.gate_m,
            config_.gate_sigma * config_.measurement_sigma_m);
        if (std::fabs(error) > gate) {
            if (bad_error_since_s_ < 0.0) {
                bad_error_since_s_ = input.stamp_s;
            }
            if (input.stamp_s - bad_error_since_s_ > 1.0) {
                // The floor reference or the VIO height has jumped. Re-anchor
                // instead of holding a permanently rejected measurement.
                h0_ = input.tof.height_m - input.z;
                filtered_error_ = 0.0;
                bias_ = 0.0;
                bad_error_since_s_ = -1.0;
                last_z_offset_ = 0.0;
                last_vz_offset_ = 0.0;
            }
        } else {
            bad_error_since_s_ = -1.0;
            if (have_last_tof_height_
                && std::fabs(input.vz) < config_.h0_motion_gate_mps
                && std::fabs(input.tof.height_m - last_tof_height_)
                    < config_.h0_height_gate_m) {
                h0_ += config_.h0_gain_per_s * error * dt;
            }
            last_tof_height_ = input.tof.height_m;
            have_last_tof_height_ = true;
            last_z_offset_ = config_.kz * error;
            last_vz_offset_ = config_.kv * error + bias_;
            if (config_.bias_gain != 0.0) {
                bias_ += config_.bias_gain * error * dt;
                bias_ = std::clamp(bias_, -config_.bias_limit_mps,
                    config_.bias_limit_mps);
            }
            last_tof_stamp_s_ = input.tof.stamp_s;
            have_tof_ = true;
            tof_accepted = true;
        }
    }

    if (!initialized_) {
        output.h0 = h0_;
        output.initialized = false;
        output.degraded = true;
        return output;
    }

    const double age = have_tof_
        ? std::max(0.0, input.stamp_s - last_tof_stamp_s_)
        : std::numeric_limits<double>::infinity();
    output.tof_age_s = age;
    output.h0 = h0_;
    output.initialized = true;
    output.error_m = filtered_error_;

    if (age <= config_.tof_timeout_s) {
        output.z = input.z + last_z_offset_;
        output.vz = input.vz + last_vz_offset_;
        output.vertical_valid = true;
        output.degraded = !tof_accepted;
        return output;
    }

    if (age <= config_.invalid_timeout_s) {
        // Hold the last correction for the first timeout window, then fade it
        // out so the output returns smoothly to the raw VIO estimate.
        const double fade = age <= config_.tof_timeout_s
            ? 1.0
            : std::exp(-(age - config_.tof_timeout_s) / 0.8);
        output.z = input.z + last_z_offset_ * fade;
        output.vz = input.vz + last_vz_offset_ * fade;
        output.vertical_valid = true;
        output.degraded = true;
        return output;
    }

    output.vertical_valid = false;
    output.degraded = true;
    return output;
}

} // namespace flyrat::estimation
