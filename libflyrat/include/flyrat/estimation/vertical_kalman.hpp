// SPDX-License-Identifier: MIT
//
// One-dimensional vertical Kalman filter.
//
// State: height above the floor and vertical velocity (world up positive).
// The prediction step propagates the velocity into the height, so the velocity
// is defined by what the height actually did; the ToF range updates both. This
// replaces the older proportional corrector, which added a fraction of the
// height innovation straight onto the velocity and therefore reported a climb
// rate whenever a standing height offset existed (2026-11-22: +0.04 m/s of
// fabricated climb while the aircraft sank at 0.04 m/s).
//
// No VIO vertical velocity is consumed on purpose: the VIO velocity was
// measured to under-report the sink by tens of percent, and with a proper
// ToF-only filter there is nothing for it to contribute except bias.
#pragma once

#include "flyrat/estimation/tof_height.hpp"

namespace flyrat::estimation {

struct VerticalKalmanConfig {
    // Acceleration process noise, m^2/s^3. Sets how fast the filter believes
    // the vertical acceleration can change: large values make it track real
    // acceleration with less lag at the cost of a noisier velocity.
    double accel_noise = 1.5;
    // Range measurement noise, m. The ToF quantises to about a centimetre and
    // the fixed floor adds a small offset error.
    double measurement_sigma_m = 0.02;
    // Extra velocity noise used to initialise the covariance, m/s.
    double initial_velocity_sigma = 0.3;
    // Reject a measurement whose innovation exceeds this many sigmas.
    double gate_sigma = 4.0;
    double gate_m = 0.12;
    // Re-anchor the height if the innovation stays rejected for this long.
    double reanchor_after_s = 1.0;
    // ToF older than this is not used; after the invalid timeout the output is
    // marked invalid and the caller must fall back to its own estimate.
    double tof_timeout_s = 0.2;
    double invalid_timeout_s = 2.0;
    // Number of samples in the initial median.
    int init_samples = 5;
};

struct VerticalKalmanInput {
    double stamp_s = 0.0;
    // Raw VIO height, only used to keep the reported height in the same frame
    // as the rest of the pose stream (output = h - h0 + z0).
    double vio_z = 0.0;
    bool vio_valid = false;
    // ToF sample; `new_measurement` is false when the same frame is passed
    // again on a cycle that had no new range.
    TofHeightSample tof;
    bool new_measurement = false;
};

struct VerticalKalmanOutput {
    double z = 0.0;                 // filtered height, VIO frame
    double vz = 0.0;                // filtered climb rate, m/s
    double height_m = 0.0;          // filtered height above the floor, m
    bool vertical_valid = false;
    bool degraded = false;
    bool initialized = false;
    double innovation_m = 0.0;
    double velocity_sigma = 0.0;
    double tof_age_s = 0.0;
};

class VerticalKalmanFilter {
public:
    explicit VerticalKalmanFilter(VerticalKalmanConfig config = {});

    void reset();
    VerticalKalmanOutput update(const VerticalKalmanInput& input);

    const VerticalKalmanConfig& config() const { return config_; }
    bool initialized() const { return initialized_; }

private:
    VerticalKalmanConfig config_;

    bool initialized_ = false;
    bool have_last_stamp_ = false;
    bool have_measurement_ = false;
    double last_stamp_s_ = 0.0;
    double last_measurement_stamp_s_ = 0.0;
    double rejected_since_s_ = -1.0;

    // State and covariance.
    double height_m_ = 0.0;
    double velocity_mps_ = 0.0;
    double p00_ = 0.0;
    double p01_ = 0.0;
    double p11_ = 0.0;

    // Frame mapping captured at initialisation.
    double height_ref_m_ = 0.0;
    double vio_ref_m_ = 0.0;
    bool have_ref_ = false;

    int init_count_ = 0;
    double init_height_[8] {};
    double init_vio_[8] {};
};

} // namespace flyrat::estimation
