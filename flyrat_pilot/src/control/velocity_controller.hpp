// SPDX-License-Identifier: MIT
//
// Companion velocity-hold controller for BETAFPV CUBE G4 + 6-DoF OpenVINS.
//
// Design:
// - The flight controller runs ANGLE mode with a linear rateprofile
//   (rc_rate == srate, expo == 0), so roll/pitch RC pulse maps 1:1 linearly
//   to target tilt angle up to `pulse_tilt_deg` (default 20 deg == angle_limit).
// - Horizontal velocity is closed in the heading frame (+x forward, +y right,
//   matching Betaflight pitch/roll signs) using a positional PI + filtered
//   D-on-measurement law with circular acceleration clamping and anti-windup.
// - Vertical state uses 6-DoF OpenVINS (z_odom, vz_world) as primary source so
//   brief obstacles under the ToF or aggressive banks never yank vertical
//   control. Downward ToF enforces minimum-height floor protection and serves
//   as the backup altitude reference during latched HOLD failsafe.
// - In kFull stage, returning the throttle stick to the center deadband brakes
//   vertical speed to rest and automatically locks altitude hold on z_odom;
//   moving the stick outside the deadband seamlessly resumes climb-rate control.
#pragma once

#include <array>
#include <cstdint>

#include <Eigen/Core>

namespace flyrat::pilot {

enum class ControlMode : int {
    kManual = 0,
    kWait = 1,
    kRamp = 2,
    kVelocity = 3,
    kHold = 4,
    kTakeoff = 5,
    kLand = 6,
};

const char* controlModeName(ControlMode mode);

enum class ControlStage : int {
    // Level the vehicle and hold z_odom altitude. Roll/pitch/throttle sticks
    // are ignored; yaw remains available.
    kAlt = 0,
    // Forward velocity from the pitch stick, zero lateral velocity, hold z_odom.
    kForward = 1,
    // Full heading-frame horizontal velocity + vertical climb rate with
    // automatic altitude lock inside the throttle center deadband.
    kFull = 2,
};

struct VelocityControllerConfig {
    ControlStage stage = ControlStage::kAlt;

    // Velocity & acceleration envelopes.
    double max_speed_mps = 1.0;
    double max_climb_mps = 0.8;
    double max_tilt_deg = 20.0;
    double max_accel_mps2 = 2.5;
    // Angle corresponding to full RC stick deflection (1000 / 2000 us).
    // With linear Betaflight rates (rc_rate == srate, expo == 0) this equals
    // the FC `angle_limit` (default 20 deg).
    double pulse_tilt_deg = 20.0;
    double min_height_m = 0.2;
    double hover_throttle = 0.35;

    // RC stick conditioning (SBUS receiver typical range ~1090..1910 us).
    double stick_deadband_us = 25.0;
    double stick_half_range_us = 410.0;
    // Gentle setpoint slew limits to avoid exciting inner attitude overshoot.
    double horizontal_slew_mps2 = 4.0;
    double vertical_slew_mps2 = 3.0;

    // Horizontal positional PI + filtered D-on-measurement gains.
    // Tuned for critically damped tracking (zero limit-cycle oscillation)
    // alongside 200 Hz IMU forward state prediction + IMU acceleration damping.
    double kp_horizontal = 1.50;
    double ki_horizontal = 0.55;
    double kd_horizontal = 0.12;
    double horizontal_d_lpf_s = 0.06;
    // Steady-state acceleration trim cap (m/s^2, ~4.7 deg) and per-step error
    // clamp (prevents rapid windup during large stick steps without freezing
    // steady-state bias rejection).
    double horizontal_trim_limit_mps2 = 0.8;
    double horizontal_int_error_clamp_mps = 0.30;

    // Vertical altitude P -> velocity PI + filtered D-on-measurement gains.
    double kp_height = 0.95;
    double kp_vertical = 0.14;
    double ki_vertical = 0.08;
    double kd_vertical = 0.010;
    double vertical_d_lpf_s = 0.14;
    double vertical_trim_limit = 0.20;
    double vertical_int_error_clamp_mps = 0.25;
    double height_vz_lpf_s = 0.12;

    // Auto-altitude-hold lock thresholds in kFull throttle deadband.
    bool full_auto_alt_hold = true;
    double alt_lock_vz_mps = 0.12;
    double alt_lock_timeout_s = 0.40;

    // Tilt thrust compensation (1 / (cos(roll)*cos(pitch))), battery voltage
    // feedforward, and bumpless entry.
    bool tilt_thrust_comp = true;
    bool vbat_comp = true;
    double vbat_ref_v = 11.4;
    double vbat_exponent = 1.0;
    double vbat_min_v = 8.5;
    double vbat_max_v = 13.5;
    double vbat_lpf_s = 1.0;
    double vbat_scale_min = 0.85;
    double vbat_scale_max = 1.25;
    bool bumpless_throttle = true;
    double bumpless_trim_cap = 0.12;

    double throttle_min = 0.1;
    double throttle_max = 0.9;

    double ramp_s = 0.8;
    double entry_s = 0.5;
    // Full-stage entry gate: require throttle stick at/above center (within
    // deadband slack below 1500 us) once after AUX4 goes high so takeover does
    // not immediately command a rapid descent. 0 disables the gate.
    double entry_throttle_deadband_us = 100.0;
    double vio_timeout_s = 0.2;
    double raw_timeout_s = 0.1;

    // Bench/HIL only: pretend the flight controller is armed. Props off.
    bool ignore_armed = false;
    bool invert_pitch = false;
    bool invert_roll = false;
};

struct VelocityControllerInput {
    double now_s = 0.0;
    double dt_s = 0.0;

    bool msp_active = false;
    bool msp_valid = false;
    bool armed = false;

    bool vio_valid = false;
    double vio_stamp_s = 0.0;
    double yaw_rad = 0.0;
    double position_z = 0.0;
    Eigen::Vector3d velocity_world = Eigen::Vector3d::Zero();
    // Optional direct 200 Hz IMU world acceleration (gravity-subtracted, FLU)
    // from ImuStatePredictor for low-lag, spike-free D-term damping.
    bool accel_valid = false;
    Eigen::Vector3d accel_world = Eigen::Vector3d::Zero();

    bool tof_valid = false;
    double tof_stamp_s = 0.0;
    double tof_height_m = 0.0;
    double corrected_vz = 0.0;
    bool vertical_valid = false;
    bool use_vertical_kalman = false;

    bool vbat_valid = false;
    double vbat_v = 0.0;

    // Receiver-order AETR1234, 1000..2000 us.
    std::array<std::uint16_t, 16> raw_rc {};
};

struct VelocityControllerOutput {
    ControlMode mode = ControlMode::kManual;
    bool send_rc = false;
    std::array<std::uint16_t, 16> channels {};

    // Diagnostics for the control CSV.
    double yaw_rad = 0.0;
    double position_z = 0.0;
    double hold_z = 0.0;
    double vx_world = 0.0;
    double vy_world = 0.0;
    double vx_heading = 0.0;
    double vy_heading = 0.0;
    double vx_desired = 0.0;
    double vy_desired = 0.0;
    double vz_desired = 0.0;
    double vz_measured = 0.0;
    double ax = 0.0;
    double ay = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double throttle = 0.0;
    double yaw_pulse = 1500.0;
    double vbat_v = 0.0;
    double vbat_scale = 1.0;
    bool tof_valid = false;
    bool hold_height = false;
};

class VelocityController {
public:
    explicit VelocityController(VelocityControllerConfig config = {});

    void reset();

    VelocityControllerOutput update(const VelocityControllerInput& input);

    ControlMode mode() const { return mode_; }
    bool latched() const { return latched_; }
    const VelocityControllerConfig& config() const { return config_; }

private:
    struct Command {
        double roll_pulse = 1500.0;
        double pitch_pulse = 1500.0;
        double throttle_pulse = 1500.0;
        double yaw_pulse = 1500.0;
        double position_z = 0.0;
        double hold_z = 0.0;
        double vx_world = 0.0;
        double vy_world = 0.0;
        double vx_heading = 0.0;
        double vy_heading = 0.0;
        double vx_desired = 0.0;
        double vy_desired = 0.0;
        double vz_desired = 0.0;
        double vz_measured = 0.0;
        double ax = 0.0;
        double ay = 0.0;
        double pitch_deg = 0.0;
        double roll_deg = 0.0;
        double throttle = 0.0;
        bool tof_valid = false;
        bool hold_height = false;
    };

    double conditionStick(std::uint16_t pulse) const;
    double verticalThrottle(double ez, double dvz_filt, double cos_tilt,
        bool integrate, double dt);
    Command normalCommand(const VelocityControllerInput& input, bool integrate);
    Command holdCommand(const VelocityControllerInput& input, bool integrate);
    void enterHold(const VelocityControllerInput& input);
    void enterManual();
    void updateTofVelocity(const VelocityControllerInput& input);
    void updateVbatScale(const VelocityControllerInput& input, double dt);
    void updateMeasurementDerivatives(const VelocityControllerInput& input,
        double vx_h, double vy_h, double vz_w);
    void resetHorizontalState();
    void resetVerticalState(bool keep_trim = false);
    std::array<std::uint16_t, 16> passthroughAux(
        const std::array<std::uint16_t, 16>& raw) const;

    VelocityControllerConfig config_;
    ControlMode mode_ = ControlMode::kManual;
    bool latched_ = false;
    bool have_entry_ = false;
    bool throttle_permit_ = false;
    double entry_start_s_ = 0.0;
    double ramp_start_s_ = 0.0;
    double last_raw_valid_s_ = -1.0;
    double last_vio_valid_s_ = -1.0;

    // Horizontal trim integrators (m/s^2) and slewed setpoints.
    double trim_x_ = 0.0;
    double trim_y_ = 0.0;
    double vx_des_slew_ = 0.0;
    double vy_des_slew_ = 0.0;
    bool have_h_slew_ = false;

    // Vertical trim integrator (throttle offset around hover_throttle) & slew.
    double trim_z_ = 0.0;
    double vz_des_slew_ = 0.0;
    bool have_v_slew_ = false;

    // Filtered measurement derivatives (updated only on fresh VIO frames).
    bool have_prev_v_ = false;
    double last_deriv_vio_stamp_s_ = -1.0;
    double prev_vx_h_ = 0.0;
    double prev_vy_h_ = 0.0;
    double prev_vz_w_ = 0.0;
    double dvx_filt_ = 0.0;
    double dvy_filt_ = 0.0;
    double dvz_filt_ = 0.0;

    // Primary z_odom altitude hold state.
    bool have_hold_z_ = false;
    double hold_z_m_ = 0.0;
    double vz_settle_s_ = 0.0;
    bool have_z_source_ = false;
    bool prev_z_source_kalman_ = false;
    double prev_position_z_ = 0.0;

    // Backup ToF altitude hold state (used only in latched kHold failsafe).
    bool have_hold_tof_ = false;
    double hold_tof_m_ = 0.0;
    bool have_last_tof_ = false;
    double last_tof_height_m_ = 0.0;
    double last_tof_stamp_s_ = -1.0;
    double tof_vz_ = 0.0;
    bool previous_tof_valid_ = false;

    // Bumpless hover throttle tracker during steady manual flight.
    bool learned_hover_valid_ = false;
    double learned_hover_throttle_ = 0.5;

    // Filtered battery voltage feedforward state.
    bool have_vbat_filt_ = false;
    double vbat_filt_v_ = 0.0;
    double vbat_scale_ = 1.0;

    bool have_last_raw_rc_ = false;
    std::array<std::uint16_t, 16> last_raw_rc_ { 1500, 1500, 1500, 1500,
        1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };
};

} // namespace flyrat::pilot
