// SPDX-License-Identifier: MIT
//
// DEPRECATED for the pilot: superseded by VerticalKalmanFilter, which
// propagates velocity into height and therefore cannot fabricate a climb rate
// from a standing height offset. This class is kept only because the ROS
// odometry node still uses it for the pre-flight ToF correction; do not extend
// it and do not route new control paths through it.
//
// Vertical height/velocity corrector layered on top of the VIO velocity. The
// horizontal state is left untouched; the down-facing ToF provides the only
// absolute height reference.
#pragma once

#include "flyrat/estimation/tof_height.hpp"

namespace flyrat::estimation {

struct VerticalCorrectorConfig {
    double kz = 0.25;
    // `kv` turns the height innovation into a velocity correction. It has to
    // stay small: a standing height offset of a few centimetres times a large
    // kv is a fabricated climb rate of the same size as the drift we are trying
    // to control. On 2026-11-22 a 5 cm offset with kv 0.8 produced +0.04 m/s
    // while the aircraft was really sinking at 0.04 m/s, which hid the sink
    // from the throttle loop entirely.
    double kv = 0.2;
    // Slow integral of the height error, in m/s per m. Zero disables the
    // state. It is deliberately OFF: this corrector has no propagation model
    // (the fused height is never integrated from the fused velocity), so a
    // standing height offset winds the bias instead of being absorbed.
    // Replaying the 2026-11-22 flight with bias_gain 0.15 made the velocity
    // error worse (rms 0.136 -> 0.197 m/s, mean offset +0.139 m/s), and a
    // leaky variant only returned to the unbiased result. Enabling it needs
    // the corrector to propagate vz into z first.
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
