// SPDX-License-Identifier: MIT
//
// Companion velocity-hold controller.
//
// The sticks select a horizontal velocity in a heading frame: the world frame
// rotated about z so that +x is the horizontal projection of the body +x axis.
// The controller turns the velocity error into a desired acceleration, then a
// desired tilt, and finally an ANGLE-mode roll/pitch stick. The vertical stick
// selects a world-z climb rate and the controller outputs throttle. It does not
// use body-frame velocity: body x/y are not horizontal while the vehicle is
// tilted.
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
};

const char* controlModeName(ControlMode mode);

enum class ControlStage : int {
    // Level the vehicle and hold the ToF height. Roll/pitch/throttle sticks
    // are ignored; yaw remains available.
    kAlt = 0,
    // Forward velocity from the pitch stick, level roll, hold ToF height.
    kForward = 1,
    // Full heading-frame horizontal velocity and world-z climb rate.
    kFull = 2,
};

struct VelocityControllerConfig {
    ControlStage stage = ControlStage::kAlt;

    double max_speed_mps = 1.0;
    double max_climb_mps = 0.8;
    double max_tilt_deg = 20.0;
    double max_accel_mps2 = 2.0;
    // Angle that maps to full RC stick. Decoupled from max_tilt_deg because
    // the flight controller's stick->angle mapping is strongly compressed at
    // small deflections: with max_tilt_deg = 20 a 5 deg command came out as a
    // 29 % stick, which the FC turned into about 1 deg of bank. Sending the
    // same 5 deg at a full stick gives about 8 deg of bank, so the pulse scale
    // is deliberately smaller than the angle limit.
    double pulse_tilt_deg = 8.0;
    double min_height_m = 0.2;
    double hover_throttle = 0.5;

    double kp_horizontal = 0.8;
    // Horizontal law. `horizontal_incremental` selects the velocity-form
    // (incremental) PID: the commanded acceleration is accumulated cycle by
    // cycle as `a += kp * de + ki * e * dt` and clamped to max_accel_mps2.
    // That removes the separate integral state and its windup/gate rules, and
    // it can null a constant lateral bias instead of settling at bias / kp.
    // Set it false for the older positional P(+I) law.
    bool horizontal_incremental = true;
    // ki_horizontal is an integral gain per second (m/s^2 per m/s per second).
    // 0.3 removes a ~0.35 m/s^2 lateral bias in about 1 s once engaged.
    double ki_horizontal = 0.3;
    // 0.15 instead of 0.25: the tethered flight of 2026-11-26 showed a
    // 1.5-2 Hz vertical mode (present in manual flight too, so it is the
    // airframe/tether, not the loop) that the rate term chased into +/-10 %
    // throttle. Scaling the rate gain down keeps the same low-frequency hold
    // (the integral still dominates below 0.1 Hz) while cutting the throttle
    // reaction at that frequency by 40 %.
    double kp_vertical = 0.15;
    // Vertical law. `vertical_incremental` accumulates a throttle offset with
    // the same velocity-form rule as the horizontal axes:
    //   t_cmd += kp*(e - e_prev) + ki*e*dt
    // which removes the steady-state sink (battery sag, slightly low hover
    // throttle) without a separate integrator state. Set it false for the
    // older positional law, where ki_vertical integrates into iz_.
    bool vertical_incremental = true;
    double ki_vertical = 0.12;
    double kp_height = 0.8;
    double height_vz_lpf_s = 0.12;

    double horizontal_integral_limit = 0.5;
    double vertical_integral_limit = 0.2;
    // Conditional integration: the horizontal integral only accumulates while
    // the velocity error is below this threshold. A full-stick step asks for
    // 1 m/s, and integrating that error would drive the integral to its limit
    // within a couple of seconds, leaving a `ki * limit` tilt that persists
    // after the stick returns to center.
    double horizontal_integral_error_mps = 0.25;
    double throttle_min = 0.1;
    double throttle_max = 0.9;

    double ramp_s = 0.8;
    double entry_s = 0.5;
    // Full-stage entry gate. The throttle stick is a climb-rate command in this
    // stage, so entering with the stick below center would command a descent the
    // instant hold engages. The aircraft may be overridden once the stick has
    // been at or above center at any point since AUX4 went high (allowing this
    // many microseconds of slack below 1500). The permission latches for as long
    // as the takeover stays on: a later dip below center or a lost VIO frame does
    // not take it back. 0 disables the gate.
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
    double yaw_rad = 0.0;
    Eigen::Vector3d velocity_world = Eigen::Vector3d::Zero();

    bool tof_valid = false;
    double tof_height_m = 0.0;
    double corrected_vz = 0.0;
    bool vertical_valid = false;

    // Receiver-order AETR1234, 1000..2000 us.
    std::array<std::uint16_t, 16> raw_rc {};
};

struct VelocityControllerOutput {
    ControlMode mode = ControlMode::kManual;
    bool send_rc = false;
    std::array<std::uint16_t, 16> channels {};

    // Diagnostics for the control CSV.
    double yaw_rad = 0.0;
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

    Command normalCommand(const VelocityControllerInput& input, bool integrate);
    // Shared vertical law: returns the throttle command for a climb-rate error.
    // `frozen` keeps the accumulated offset without integrating (no absolute
    // vertical reference available).
    double verticalThrottle(double ez, bool integrate, bool frozen, double dt);
    Command holdCommand(const VelocityControllerInput& input, bool integrate);
    void enterHold(const VelocityControllerInput& input);
    void enterManual();
    void updateTofVelocity(const VelocityControllerInput& input);
    void resetHorizontalIntegrators();
    void resetVerticalIntegrator();
    std::array<std::uint16_t, 16> passthroughAux(
        const std::array<std::uint16_t, 16>& raw) const;

    VelocityControllerConfig config_;
    ControlMode mode_ = ControlMode::kManual;
    bool latched_ = false;
    bool have_entry_ = false;
    // Latched once the throttle stick has been at/above center since AUX4 went
    // high; cleared only when the takeover ends (AUX4 low or disarmed).
    bool throttle_permit_ = false;
    double entry_start_s_ = 0.0;
    double ramp_start_s_ = 0.0;
    double last_raw_valid_s_ = -1.0;
    double last_vio_valid_s_ = -1.0;

    double ix_ = 0.0;
    double iy_ = 0.0;
    double iz_ = 0.0;

    // Incremental (velocity-form) horizontal PID state: the last commanded
    // acceleration and the last velocity error of each axis.
    double a_cmd_x_ = 0.0;
    double a_cmd_y_ = 0.0;
    double e_prev_x_ = 0.0;
    double e_prev_y_ = 0.0;

    // Incremental vertical state: throttle offset around hover_throttle and the
    // last climb-rate error.
    double t_cmd_z_ = 0.0;
    double e_prev_z_ = 0.0;

    bool have_hold_height_ = false;
    double hold_height_m_ = 0.0;

    bool have_last_tof_ = false;
    double last_tof_height_m_ = 0.0;
    double tof_vz_ = 0.0;
    bool previous_tof_valid_ = false;

    bool have_last_raw_rc_ = false;
    std::array<std::uint16_t, 16> last_raw_rc_ { 1500, 1500, 1500, 1500,
        1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };
};

} // namespace flyrat::pilot
