// SPDX-License-Identifier: MIT
//
// One-dimensional IMU-aided vertical Kalman filter with separate floor offset.
//
// State: world vertical position `z` (VIO frame, up positive) and vertical
// velocity `vz`, plus an explicit tracked surface elevation `floor_z` beneath
// the downward ToF. The prediction step propagates 200 Hz IMU vertical
// acceleration (gravity-subtracted, bias-corrected) when available; when
// unavailable it falls back to a constant-velocity white-acceleration model.
//
// Separating `z` from `floor_z` fixes the obstacle overflight spike: if the
// drone hovers over a raised obstacle longer than `reanchor_after_s`, only
// `floor_z` shifts to match the new stable surface while `z` and `vz` remain
// completely continuous.
#pragma once

#include "flyrat/estimation/tof_height.hpp"

namespace flyrat::estimation {

struct VerticalKalmanConfig {
    // Acceleration process noise without IMU aiding, m^2/s^3.
    double accel_noise = 1.5;
    // Acceleration process noise when gravity-subtracted IMU accel_z is fed.
    double imu_accel_noise = 0.35;
    // Range measurement noise, m. The ToF quantises to about a centimetre and
    // the fixed floor adds a small offset error.
    double measurement_sigma_m = 0.02;
    // Extra velocity noise used to initialise the covariance, m/s.
    double initial_velocity_sigma = 0.3;
    // Reject a measurement whose innovation exceeds gate_sigma * sqrt(S),
    // clamped into [gate_m, max_gate_m] so covariance growth during rejection
    // never swallows a real obstacle step.
    double gate_sigma = 4.0;
    double gate_m = 0.12;
    double max_gate_m = 0.14;
    // Gentle VIO aiding bounds IMU bias runaway and floor_z drift during
    // multi-second obstacle overflights / ToF dropouts (150x weaker variance
    // than flat-floor ToF).
    double vio_z_sigma_m = 0.25;
    double vio_vz_sigma_mps = 0.30;
    // Step-vs-drift detector threshold on |delta(tof_h) - delta(vio_z)|.
    double tof_step_diff_m = 0.08;
    // Covariance upper bounds during long dropouts / rejections.
    double max_p00 = 0.25;
    double max_p11 = 1.0;
    // Stability window for confirming a new surface before shifting floor_z.
    double floor_step_stability_m = 0.08;
    // Re-anchor floor_z if the rejected ToF stays stable on a new surface for
    // this long.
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
    // Raw VIO height and vertical velocity; vio_vz_valid opts into gentle
    // VIO drift aiding during ToF rejections / obstacle overflights.
    double vio_z = 0.0;
    bool vio_valid = false;
    double vio_vz = 0.0;
    bool vio_vz_valid = false;
    // Optional gravity-subtracted, bias-corrected world vertical acceleration
    // (m/s^2, up positive).
    double accel_z = 0.0;
    bool accel_valid = false;
    // ToF sample; `new_measurement` is false when the same frame is passed
    // again on a cycle that had no new range.
    TofHeightSample tof;
    bool new_measurement = false;
};

struct VerticalKalmanOutput {
    double z = 0.0;                 // filtered world height, VIO frame
    double vz = 0.0;                // filtered climb rate, m/s
    double height_m = 0.0;          // filtered height above current surface, m
    double floor_z = 0.0;           // tracked world elevation of current surface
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
    bool have_rejected_tof_ = false;
    double last_stamp_s_ = 0.0;
    double last_measurement_stamp_s_ = 0.0;
    double rejected_since_s_ = -1.0;
    double last_rejected_tof_h_ = 0.0;
    bool have_prev_step_ = false;
    double prev_step_tof_h_ = 0.0;
    double prev_step_vio_z_ = 0.0;
    double prev_step_stamp_s_ = 0.0;

    // State (world z, world vz, tracked floor elevation) and covariance of (z, vz).
    double z_ = 0.0;
    double velocity_mps_ = 0.0;
    double floor_z_ = 0.0;
    double p00_ = 0.0;
    double p01_ = 0.0;
    double p11_ = 0.0;

    int init_count_ = 0;
    double init_height_[8] {};
    double init_vio_[8] {};
};

} // namespace flyrat::estimation
