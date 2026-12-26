// SPDX-License-Identifier: MIT
//
// ACRO trajectory-tracking controller powered by On-Manifold MPC (Ommpc) as
// primary solver with nonlinear SE(3) geometric control (Se3GeometricController)
// as automatic zero-latency fallback.
//
// Key features:
//   - Bypasses Betaflight's lagged ANGLE PID inner loop: commands collective
//     thrust + FLU body angular rates directly over linear Betaflight ACRO
//     rates (rc_expo=0, super_rate=0, rc_rate matching full_stick_rate_dps).
//   - Shares the same AUX4 startup interlock, bumpless hover-throttle learning,
//     battery-voltage feedforward, and latched VIO-loss kHold safety contract
//     as VelocityController.
//   - Integrates SmoothTrajectory (C^2 quintic minimum-jerk), ESDF + forward
//     ToF SafetyShield, carrot time-freeze, and instant RC stick override.
#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "control/velocity_controller.hpp"
#include "flyrat/control/safety_shield.hpp"
#include "flyrat/control/se3_controller.hpp"
#include "flyrat/control/smooth_trajectory.hpp"
#include "flyrat/mapping/local_occupancy_grid.hpp"
#include "flyrat/ommpc.hpp"
#include "flyrat/rc_mapping.hpp"

namespace flyrat::pilot {

struct AcroControllerConfig {
    // Trajectory preset built on entering autonomous tracking.
    std::string trajectory_mode = "hover"; // hover, line, square
    double trajectory_span_m = 1.0;
    YawMode yaw_mode = YawMode::kHold;
    TrajectoryLimits traj_limits {};

    // Ommpc settings (tuned for indoor 3S quad, ~1 ms solve on host/A76).
    MpcParameters mpc {};
    Se3ControllerConfig se3 {};
    SafetyShieldConfig shield {};

    // Betaflight linear ACRO rate curve (degrees/s at full stick).
    double full_stick_rate_dps = 400.0;
    double max_rate_slew_rad_s2 = 20.0;
    double max_throttle_slew_per_s = 1.5;
    // Light first-order LPF on horizontal velocity fed to Ommpc to attenuate
    // 30 Hz VIO single-frame velocity steps without lagging closed-loop hold.
    double vel_xy_lpf_s = 0.045;

    // Hover thrust cold-start seed, voltage feedforward & physics-based online
    // thrust-to-accel (k_T) identification from bias-corrected IMU body-Z
    // specific force and actual FC throttle (MSP_RC[2] in manual, u_cmd in auto).
    double hover_throttle = 0.35;
    bool vbat_comp = true;
    double vbat_ref_v = 11.4;
    double vbat_exponent = 1.0;
    double vbat_min_v = 8.5;
    double vbat_max_v = 13.5;
    double vbat_lpf_s = 1.0;
    double vbat_scale_min = 0.85;
    double vbat_scale_max = 1.25;
    bool online_thrust_est = true;
    double thrust_est_min_hover = 0.22;
    double thrust_est_max_hover = 0.55;
    double thrust_est_motor_tau_s = 0.04;
    double thrust_est_manual_tau_s = 0.6;
    double thrust_est_auto_tau_s = 1.5;
    double ki_accel_z = 0.6;
    double accel_z_trim_limit = 2.5;

    // RC stick conditioning & override speeds.
    double stick_deadband_us = 25.0;
    double throttle_stick_deadband_us = 60.0;
    double stick_half_range_us = 410.0;
    double max_manual_speed_mps = 1.0;
    double max_manual_climb_mps = 0.6;
    double max_manual_yaw_rate_rad_s = 1.5;

    // Trajectory time-freeze, natural handover & pre-engage VIO health gate.
    double pause_error_m = 0.50;
    double min_height_m = 0.20;
    double ramp_s = 0.35;
    double entry_s = 0.20;
    double entry_throttle_deadband_us = 0.0; // 0: engage directly from natural hover stick
    double engage_max_z_m = 4.0;
    double engage_min_z_m = -0.5;
    double engage_max_speed_mps = 2.0;
    double engage_max_tof_mismatch_m = 1.2;
    double vio_timeout_s = 0.2;
    double raw_timeout_s = 0.1;

    // Ground auto-takeoff (triggered when AUX4 goes high while resting on floor).
    bool enable_auto_takeoff = true;
    double takeoff_height_m = 1.00;
    double takeoff_ground_max_z_m = 0.22;
    double takeoff_max_tilt_deg = 12.0;
    double takeoff_idle_throttle = 0.14;
    double takeoff_spool_rate_per_s = 0.28;
    double takeoff_liftoff_tof_m = 0.10;
    double takeoff_max_spool_throttle = 0.55;
    double takeoff_spool_timeout_s = 2.5;
    double takeoff_climb_mps = 0.45;
    double takeoff_climb_accel_mps2 = 0.60;

    // Auto-land (hold throttle stick low after unlocking in kVelocity).
    bool enable_auto_land = true;
    std::uint16_t land_trigger_pulse_us = 1080;
    double land_trigger_hold_s = 1.0;
    double land_descent_mps = 0.25;
    double land_touchdown_z_m = 0.09;
    double land_touchdown_vz_mps = 0.15;
    double land_touchdown_hold_s = 0.25;

    // Test hook: forces fallback to Se3GeometricController even if OSQP solves.
    bool force_se3_fallback = false;
    bool ignore_armed = false;
    bool invert_pitch = false;
    bool invert_roll = false;
    bool invert_yaw = true; // Betaflight yaw+ = CW, FLU +z = CCW.
};

struct AcroControllerInput {
    double now_s = 0.0;
    double dt_s = 0.0;

    bool msp_active = false;
    bool msp_valid = false;
    bool armed = false;

    bool vio_valid = false;
    bool use_vertical_kalman = false;
    Eigen::Vector3d position_world = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_world = Eigen::Vector3d::Zero();
    Eigen::Quaterniond attitude_world_body = Eigen::Quaterniond::Identity();
    Eigen::Vector3d body_rates_flu = Eigen::Vector3d::Zero();
    bool body_accel_z_valid = false;
    double body_accel_z = 0.0; // bias-corrected body FLU +z specific force (m/s^2)
    bool rc_throttle_valid = false;
    std::uint16_t rc_throttle_pulse = 1500; // live FC MSP_RC[3] (AERT order, 1000..2000 us)

    bool fc_attitude_valid = false;
    Eigen::Quaterniond fc_attitude_world_body = Eigen::Quaterniond::Identity();

    bool tof_valid = false;
    double tof_stamp_s = 0.0;
    double tof_height_m = 0.0;

    double front_tof_min_m = -1.0;
    const mapping::LocalOccupancyGrid* occ_grid = nullptr;

    bool vbat_valid = false;
    double vbat_v = 0.0;

    // Receiver-order AETR1234, 1000..2000 us.
    std::array<std::uint16_t, 16> raw_rc {};
};

struct AcroControllerOutput {
    ControlMode mode = ControlMode::kManual;
    bool send_rc = false;
    bool using_fallback = false;
    bool stick_override = false;
    bool shield_braking = false;
    bool engage_blocked_vio = false;
    bool throttle_stick_unlocked = true;
    bool takeoff_aborted = false;
    bool land_touched_down = false;
    std::array<std::uint16_t, 16> channels {};

    Eigen::Vector3d pos_ref = Eigen::Vector3d::Zero();
    Eigen::Vector3d vel_ref = Eigen::Vector3d::Zero();
    Eigen::Vector3d body_rates_cmd = Eigen::Vector3d::Zero();
    double thrust_accel = 0.0;
    double throttle = 0.0;
    double solve_time_ms = 0.0;
    double esdf_dist_m = 2.0;
    double vbat_v = 0.0;
    double vbat_scale = 1.0;
    double thrust_to_accel = 0.0;
};

class AcroTrajectoryController {
public:
    explicit AcroTrajectoryController(AcroControllerConfig config = {});

    void reset();
    void setTrajectory(const SmoothTrajectory& trajectory);

    AcroControllerOutput update(const AcroControllerInput& input);

    ControlMode mode() const { return mode_; }
    bool latched() const { return latched_; }
    const AcroControllerConfig& config() const { return config_; }

    static AcroControllerConfig defaultIndoorConfig();

private:
    double conditionStick(std::uint16_t pulse) const;
    double conditionThrottleStick(std::uint16_t pulse) const;
    bool vioHealthyForEngage(const AcroControllerInput& input) const;
    bool isOnGroundForTakeoff(const AcroControllerInput& input) const;
    bool groundTakeoffSafe(const AcroControllerInput& input) const;
    void startGroundTakeoff(const AcroControllerInput& input);
    void enterLand(const AcroControllerInput& input);
    void updateThrustModel(const AcroControllerInput& input, bool armed, double dt);
    void updateVbatScale(const AcroControllerInput& input, double dt);
    void updateTofVelocity(const AcroControllerInput& input);
    void enterManual();
    void enterHold(const AcroControllerInput& input);
    void anchorTrajectory(const AcroControllerInput& input,
        bool preserve_flight_state = false,
        const Eigen::Vector3d* override_anchor = nullptr,
        const double* override_yaw = nullptr);
    double effectiveHoverThrottle() const;
    std::array<std::uint16_t, 16> mapCommandToChannels(
        const std::array<std::uint16_t, 16>& raw,
        const MpcCommand& cmd, double dt, bool apply_slew);

    AcroControllerConfig config_;
    Ommpc mpc_;
    Se3GeometricController se3_;
    SafetyShield shield_;
    RcMapping rc_ {};

    ControlMode mode_ = ControlMode::kManual;
    bool latched_ = false;
    bool throttle_permit_ = false;
    double entry_start_s_ = 0.0;
    double ramp_start_s_ = 0.0;
    double last_raw_valid_s_ = -1.0;
    double last_vio_valid_s_ = -1.0;

    SmoothTrajectory trajectory_;
    double traj_t_ = 0.0;
    bool has_custom_traj_ = false;
    bool stick_override_ = false;
    bool carrot_locked_ = true;
    Eigen::Vector3d carrot_pos_ = Eigen::Vector3d::Zero();
    double carrot_yaw_ = 0.0;
    double settle_timer_s_ = 0.0;

    // Rate & throttle slew state (FLU rad/s, normalized throttle 0..1).
    Eigen::Vector3d last_rates_ = Eigen::Vector3d::Zero();
    double last_throttle_ = 0.35;
    bool have_last_throttle_ = false;
    bool have_vel_xy_filt_ = false;
    Eigen::Vector2d vel_xy_filt_ = Eigen::Vector2d::Zero();

    // Bumpless handoff across VerticalKalman <-> OpenVINS Z switches.
    bool have_z_source_ = false;
    bool prev_z_source_kalman_ = false;
    double prev_pos_z_ = 0.0;
    double z_source_offset_ = 0.0;

    // Vertical acceleration integral trim (m/s^2).
    double accel_z_trim_ = 0.0;

    // Battery voltage feedforward & physics-based online thrust-to-accel (k_T).
    bool have_vbat_filt_ = false;
    double vbat_filt_v_ = 0.0;
    double vbat_scale_ = 1.0;
    double thrust_to_accel_est_ = 9.80665 / 0.35; // voltage-normalized at vbat_ref_v
    double u_thr_lagged_ = 0.0;
    bool have_u_lag_ = false;
    double throttle_neutral_us_ = 1500.0;

    // Backup ToF altitude hold during latched VIO-loss kHold.
    bool have_hold_tof_ = false;
    double hold_tof_m_ = 0.0;
    bool have_last_tof_ = false;
    double last_tof_h_ = 0.0;
    double last_tof_stamp_s_ = -1.0;
    double tof_vz_ = 0.0;
    bool prev_tof_valid_ = false;

    bool have_last_raw_rc_ = false;
    std::array<std::uint16_t, 16> last_raw_rc_ { 1500, 1500, 1500, 1500,
        1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };

    enum class TakeoffPhase { kSpool, kClimb };
    TakeoffPhase takeoff_phase_ = TakeoffPhase::kSpool;
    double takeoff_start_s_ = 0.0;
    double takeoff_spool_thr_ = 0.0;
    Eigen::Vector3d takeoff_anchor_pos_ = Eigen::Vector3d::Zero();
    double takeoff_anchor_yaw_ = 0.0;
    SmoothTrajectory takeoff_traj_;
    double takeoff_traj_t_ = 0.0;
    double takeoff_climb_settle_s_ = 0.0;
    bool takeoff_aborted_ = false;
    bool throttle_stick_unlocked_ = true;

    double land_trigger_timer_s_ = 0.0;
    Eigen::Vector3d land_pos_ = Eigen::Vector3d::Zero();
    double land_yaw_ = 0.0;
    double land_touchdown_timer_s_ = 0.0;
    bool land_touched_down_ = false;
};

} // namespace flyrat::pilot
