// SPDX-License-Identifier: MIT
//
// Vertical height/velocity corrector layered on top of the VIO velocity. The
// horizontal state is left untouched; the down-facing ToF provides the only
// absolute height reference.
#pragma once

#include "flyrat/estimation/tof_height.hpp"

namespace flyrat::estimation {

struct VerticalCorrectorConfig {
    double kz = 0.25;
    double kv = 0.8;
    // Optional slow integral of the height error, in m/s per m. Zero disables
    // the bias state.
    double bias_gain = 0.0;
    double bias_limit_mps = 0.2;
    double error_lowpass_hz = 15.0;
    double measurement_sigma_m = 0.03;
    double gate_m = 0.15;
    double gate_sigma = 3.0;
    double tof_timeout_s = 0.2;
    double invalid_timeout_s = 2.0;
    // Slowly re-anchor the height offset when the vehicle is stationary. This
    // removes a bias captured during the initial ToF/VIO settling period.
    double h0_gain_per_s = 0.2;
    double h0_motion_gate_mps = 0.03;
    double h0_height_gate_m = 0.01;
    int init_samples = 10;
};

struct VerticalInput {
    double stamp_s = 0.0;
    double z = 0.0;
    double vz = 0.0;
    bool vio_valid = false;
    TofHeightSample tof;
};

struct VerticalOutput {
    double z = 0.0;
    double vz = 0.0;
    bool vertical_valid = false;
    bool degraded = false;
    double error_m = 0.0;
    double tof_age_s = 0.0;
    double h0 = 0.0;
    bool initialized = false;
};

class VerticalCorrector {
public:
    explicit VerticalCorrector(VerticalCorrectorConfig config = {});

    void reset();
    VerticalOutput update(const VerticalInput& input);

    const VerticalCorrectorConfig& config() const { return config_; }
    bool initialized() const { return initialized_; }

private:
    VerticalCorrectorConfig config_;
    bool initialized_ = false;
    bool have_last_ = false;
    bool have_tof_ = false;
    double h0_ = 0.0;
    double filtered_error_ = 0.0;
    double bias_ = 0.0;
    double last_stamp_s_ = 0.0;
    double last_tof_stamp_s_ = 0.0;
    double last_z_offset_ = 0.0;
    double last_vz_offset_ = 0.0;
    double last_tof_height_ = 0.0;
    bool have_last_tof_height_ = false;
    double bad_error_since_s_ = -1.0;
    int init_count_ = 0;
    TofHeightSample init_samples_[32] {};
};

} // namespace flyrat::estimation
