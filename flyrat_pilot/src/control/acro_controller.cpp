// SPDX-License-Identifier: MIT
#include "control/acro_controller.hpp"

#include <algorithm>
#include <cmath>

namespace flyrat::pilot {
namespace {

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double a)
{
    while (a > kPi) {
        a -= 2.0 * kPi;
    }
    while (a < -kPi) {
        a += 2.0 * kPi;
    }
    return a;
}

double yawFromQuat(const Eigen::Quaterniond& q)
{
    const Eigen::Matrix3d R = q.normalized().toRotationMatrix();
    return std::atan2(R(1, 0), R(0, 0));
}

std::uint16_t sanitizePulse(std::uint16_t p)
{
    return static_cast<std::uint16_t>(std::clamp<int>(p, 1000, 2000));
}

std::array<std::uint16_t, 16> sanitizeChannels(
    const std::array<std::uint16_t, 16>& raw)
{
    std::array<std::uint16_t, 16> out {};
    for (std::size_t i = 0; i < 16; ++i) {
        out[i] = sanitizePulse(raw[i]);
    }
    return out;
}

double throttleFromPulse(std::uint16_t pulse)
{
    return std::clamp((static_cast<double>(sanitizePulse(pulse)) - 1000.0) / 1000.0, 0.0, 1.0);
}

std::uint16_t blendPulse(std::uint16_t from, std::uint16_t to, double alpha)
{
    const double a = std::clamp(alpha, 0.0, 1.0);
    const double v = static_cast<double>(from) + a * (static_cast<double>(to) - static_cast<double>(from));
    return sanitizePulse(static_cast<std::uint16_t>(std::llround(v)));
}

} // namespace

AcroControllerConfig AcroTrajectoryController::defaultIndoorConfig()
{
    AcroControllerConfig cfg;
    cfg.mpc.horizon = 15;
    cfg.mpc.step = 0.025;
    cfg.mpc.gravity = 9.80665;
    cfg.mpc.q_position_xy = 160.0;
    cfg.mpc.q_position_z = 200.0;
    cfg.mpc.q_velocity = 30.0;
    cfg.mpc.q_attitude_roll_pitch = 30.0;
    cfg.mpc.q_attitude_yaw = 25.0;
    cfg.mpc.r_thrust = 3.0;
    cfg.mpc.r_body_rate_xy = 9.0;
    cfg.mpc.r_body_rate_z = 1.5;
    cfg.mpc.weight_decay = 0.35;
    cfg.mpc.max_body_rate_xy = 3.0;
    cfg.mpc.max_body_rate_z = 2.0;
    cfg.mpc.min_thrust_accel = 5.5;
    cfg.mpc.max_thrust_accel = 18.0;
    cfg.mpc.max_iterations = 200;
    cfg.mpc.eps_abs = 1e-3;
    cfg.mpc.eps_rel = 1e-3;
    cfg.mpc.thrust_to_accel = 9.80665 / cfg.hover_throttle;
    cfg.se3.thrust_to_accel = 9.80665 / cfg.hover_throttle;
    return cfg;
}

AcroTrajectoryController::AcroTrajectoryController(AcroControllerConfig config)
    : config_(std::move(config))
    , mpc_(config_.mpc)
    , se3_(config_.se3)
    , shield_(config_.shield)
{
    rc_.full_stick_rate_dps = std::max(50.0, config_.full_stick_rate_dps);
    thrust_to_accel_est_ = config_.mpc.gravity
        / std::clamp(config_.hover_throttle,
            config_.thrust_est_min_hover, config_.thrust_est_max_hover);
}

void AcroTrajectoryController::reset()
{
    enterManual();
    last_raw_valid_s_ = -1.0;
    last_vio_valid_s_ = -1.0;
    have_vbat_filt_ = false;
    vbat_filt_v_ = 0.0;
    vbat_scale_ = 1.0;
    thrust_to_accel_est_ = config_.mpc.gravity
        / std::clamp(config_.hover_throttle,
            config_.thrust_est_min_hover, config_.thrust_est_max_hover);
    u_thr_lagged_ = 0.0;
    have_u_lag_ = false;
    throttle_neutral_us_ = 1500.0;
    takeoff_aborted_ = false;
    have_last_raw_rc_ = false;
}

void AcroTrajectoryController::setTrajectory(const SmoothTrajectory& trajectory)
{
    trajectory_ = trajectory;
    has_custom_traj_ = !trajectory_.empty();
    traj_t_ = 0.0;
    stick_override_ = false;
}

double AcroTrajectoryController::conditionStick(std::uint16_t pulse) const
{
    const double delta = static_cast<double>(sanitizePulse(pulse)) - 1500.0;
    const double abs_d = std::fabs(delta);
    if (abs_d <= config_.stick_deadband_us) {
        return 0.0;
    }
    const double span = std::max(50.0,
        config_.stick_half_range_us - config_.stick_deadband_us);
    const double mag = std::clamp((abs_d - config_.stick_deadband_us) / span, 0.0, 1.0);
    return delta > 0.0 ? mag : -mag;
}

double AcroTrajectoryController::conditionThrottleStick(std::uint16_t pulse) const
{
    const double delta = static_cast<double>(sanitizePulse(pulse)) - throttle_neutral_us_;
    const double abs_d = std::fabs(delta);
    if (abs_d <= config_.throttle_stick_deadband_us) {
        return 0.0;
    }
    const double span = std::max(50.0,
        config_.stick_half_range_us - config_.throttle_stick_deadband_us);
    const double mag = std::clamp((abs_d - config_.throttle_stick_deadband_us) / span, 0.0, 1.0);
    return delta > 0.0 ? mag : -mag;
}

bool AcroTrajectoryController::vioHealthyForEngage(const AcroControllerInput& input) const
{
    if (!input.vio_valid || !input.position_world.allFinite()
        || !input.velocity_world.allFinite()) {
        return false;
    }
    const double z = input.position_world.z();
    if (z < config_.engage_min_z_m || z > config_.engage_max_z_m) {
        return false;
    }
    if (input.velocity_world.norm() > config_.engage_max_speed_mps) {
        return false;
    }
    if (input.tof_valid
        && std::fabs(z - input.tof_height_m) > config_.engage_max_tof_mismatch_m) {
        return false;
    }
    return true;
}

bool AcroTrajectoryController::isOnGroundForTakeoff(
    const AcroControllerInput& input) const
{
    if (!config_.enable_auto_takeoff
        || config_.takeoff_height_m <= config_.takeoff_ground_max_z_m) {
        return false;
    }
    const double h_ref = input.tof_valid ? input.tof_height_m : input.position_world.z();
    return h_ref <= config_.takeoff_ground_max_z_m
        && input.position_world.z() <= config_.takeoff_ground_max_z_m + 0.10;
}

bool AcroTrajectoryController::groundTakeoffSafe(
    const AcroControllerInput& input) const
{
    if (!input.vio_valid || !input.position_world.allFinite()
        || !input.velocity_world.allFinite()
        || !input.attitude_world_body.coeffs().allFinite()) {
        return false;
    }
    if (input.velocity_world.norm() > 0.35) {
        return false;
    }
    const double cos_max_tilt
        = std::cos(config_.takeoff_max_tilt_deg * (kPi / 180.0));
    const Eigen::Matrix3d R = input.attitude_world_body.normalized().toRotationMatrix();
    return R(2, 2) >= cos_max_tilt;
}

void AcroTrajectoryController::startGroundTakeoff(const AcroControllerInput& input)
{
    mode_ = ControlMode::kTakeoff;
    takeoff_phase_ = TakeoffPhase::kSpool;
    takeoff_start_s_ = input.now_s;
    takeoff_spool_thr_ = config_.takeoff_idle_throttle;
    takeoff_anchor_pos_ = input.position_world;
    takeoff_anchor_yaw_ = yawFromQuat(input.attitude_world_body);
    takeoff_traj_t_ = 0.0;
    takeoff_climb_settle_s_ = 0.0;
    throttle_stick_unlocked_ = false;
    land_trigger_timer_s_ = 0.0;
    land_touchdown_timer_s_ = 0.0;
    land_touched_down_ = false;
    stick_override_ = false;
    carrot_locked_ = true;
    accel_z_trim_ = 0.0;
    last_throttle_ = config_.takeoff_idle_throttle;
    have_last_throttle_ = true;
    last_rates_.setZero();
    have_vel_xy_filt_ = false;
    vel_xy_filt_.setZero();
    have_z_source_ = false;
    prev_z_source_kalman_ = false;
    prev_pos_z_ = 0.0;
    z_source_offset_ = 0.0;
}

void AcroTrajectoryController::enterLand(const AcroControllerInput& input)
{
    mode_ = ControlMode::kLand;
    stick_override_ = false;
    land_pos_ = input.position_world;
    land_yaw_ = yawFromQuat(input.attitude_world_body);
    land_trigger_timer_s_ = 0.0;
    land_touchdown_timer_s_ = 0.0;
    land_touched_down_ = false;
}

void AcroTrajectoryController::updateThrustModel(
    const AcroControllerInput& input, bool armed, double dt)
{
    if (!armed) {
        thrust_to_accel_est_ = config_.mpc.gravity
            / std::clamp(config_.hover_throttle,
                config_.thrust_est_min_hover, config_.thrust_est_max_hover);
        have_u_lag_ = false;
        return;
    }
    if (!config_.online_thrust_est) {
        return;
    }

    double u_actual = 0.0;
    bool can_learn = false;
    if ((mode_ == ControlMode::kVelocity
            || (mode_ == ControlMode::kTakeoff
                && takeoff_phase_ == TakeoffPhase::kClimb))
        && have_last_throttle_) {
        u_actual = last_throttle_;
        can_learn = true;
    } else if (mode_ == ControlMode::kManual && !input.msp_active
        && input.rc_throttle_valid) {
        u_actual = throttleFromPulse(input.rc_throttle_pulse);
        can_learn = true;
    }
    if (!can_learn) {
        // Freeze k_T during kWait/kRamp/kSpool/kHold/kLand so transitions never bias it.
        have_u_lag_ = false;
        return;
    }

    const double tau_m = std::max(0.0, config_.thrust_est_motor_tau_s);
    if (!have_u_lag_) {
        u_thr_lagged_ = u_actual;
        have_u_lag_ = true;
    } else {
        const double alpha_m = tau_m > 0.0 ? dt / (tau_m + dt) : 1.0;
        u_thr_lagged_ += alpha_m * (u_actual - u_thr_lagged_);
    }

    const bool airborne = (input.tof_valid && input.tof_height_m >= config_.min_height_m)
        || (!input.tof_valid && input.vio_valid
            && std::fabs(input.position_world.z()) >= config_.min_height_m);
    if (!airborne || !input.body_accel_z_valid || !std::isfinite(input.body_accel_z)
        || input.body_accel_z < 5.0 || input.body_accel_z > 22.0
        || input.body_rates_flu.norm() > 2.0
        || u_thr_lagged_ < 0.18 || u_thr_lagged_ > 0.85
        || std::fabs(u_actual - u_thr_lagged_) > 0.08) {
        return;
    }

    const double k_min = config_.mpc.gravity / std::max(config_.thrust_est_max_hover, 0.20);
    const double k_max = config_.mpc.gravity / std::max(config_.thrust_est_min_hover, 0.10);
    const double u_eff = u_thr_lagged_ / std::max(vbat_scale_, 0.5);
    const double k_meas = std::clamp(input.body_accel_z / u_eff, k_min, k_max);
    const double tau = (mode_ == ControlMode::kManual)
        ? config_.thrust_est_manual_tau_s
        : config_.thrust_est_auto_tau_s;
    const double alpha = tau > 0.0 ? dt / (tau + dt) : 1.0;
    thrust_to_accel_est_ = std::clamp(
        thrust_to_accel_est_ + alpha * (k_meas - thrust_to_accel_est_), k_min, k_max);
}

void AcroTrajectoryController::updateVbatScale(
    const AcroControllerInput& input, double dt)
{
    if (!config_.vbat_comp || config_.vbat_ref_v <= 0.0) {
        vbat_scale_ = 1.0;
        return;
    }
    if (input.vbat_valid && std::isfinite(input.vbat_v)
        && input.vbat_v >= config_.vbat_min_v
        && input.vbat_v <= config_.vbat_max_v) {
        if (!have_vbat_filt_) {
            vbat_filt_v_ = input.vbat_v;
            have_vbat_filt_ = true;
        } else {
            const double tau = std::max(0.0, config_.vbat_lpf_s);
            const double alpha = tau > 0.0 ? dt / (tau + dt) : 1.0;
            vbat_filt_v_ += alpha * (input.vbat_v - vbat_filt_v_);
        }
        const double ratio = config_.vbat_ref_v / std::max(vbat_filt_v_, 1e-3);
        vbat_scale_ = std::clamp(
            std::pow(ratio, config_.vbat_exponent),
            config_.vbat_scale_min, config_.vbat_scale_max);
    }
}

void AcroTrajectoryController::updateTofVelocity(const AcroControllerInput& input)
{
    if (input.tof_valid) {
        if (!prev_tof_valid_) {
            have_hold_tof_ = false;
            have_last_tof_ = false;
            last_tof_stamp_s_ = -1.0;
            tof_vz_ = 0.0;
        }
        const bool has_stamp = input.tof_stamp_s > 0.0;
        const bool is_new = !has_stamp || !have_last_tof_
            || (input.tof_stamp_s > last_tof_stamp_s_ + 1e-4);
        if (is_new) {
            if (have_last_tof_) {
                const double dt_t = has_stamp
                    ? (input.tof_stamp_s - last_tof_stamp_s_)
                    : input.dt_s;
                if (dt_t > 1e-3 && dt_t < 0.25) {
                    const double raw_vz = std::clamp(
                        (input.tof_height_m - last_tof_h_) / dt_t, -2.0, 2.0);
                    const double alpha = dt_t / (0.12 + dt_t);
                    tof_vz_ += alpha * (raw_vz - tof_vz_);
                }
            }
            last_tof_h_ = input.tof_height_m;
            if (has_stamp) {
                last_tof_stamp_s_ = input.tof_stamp_s;
            }
            have_last_tof_ = true;
        }
    } else {
        have_last_tof_ = false;
        last_tof_stamp_s_ = -1.0;
        tof_vz_ = 0.0;
    }
    prev_tof_valid_ = input.tof_valid;
}

double AcroTrajectoryController::effectiveHoverThrottle() const
{
    return std::clamp(
        (config_.mpc.gravity / std::max(thrust_to_accel_est_, 1.0)) * vbat_scale_,
        0.18, 0.65);
}

void AcroTrajectoryController::enterManual()
{
    mode_ = ControlMode::kManual;
    latched_ = false;
    throttle_permit_ = false;
    stick_override_ = false;
    carrot_locked_ = true;
    traj_t_ = 0.0;
    settle_timer_s_ = 0.0;
    last_rates_.setZero();
    have_last_throttle_ = false;
    have_vel_xy_filt_ = false;
    vel_xy_filt_.setZero();
    have_u_lag_ = false;
    have_z_source_ = false;
    prev_z_source_kalman_ = false;
    prev_pos_z_ = 0.0;
    z_source_offset_ = 0.0;
    accel_z_trim_ = 0.0;
    have_hold_tof_ = false;
    have_last_tof_ = false;
    last_tof_stamp_s_ = -1.0;
    tof_vz_ = 0.0;
    prev_tof_valid_ = false;
    takeoff_phase_ = TakeoffPhase::kSpool;
    takeoff_start_s_ = 0.0;
    takeoff_spool_thr_ = 0.0;
    takeoff_traj_t_ = 0.0;
    takeoff_climb_settle_s_ = 0.0;
    throttle_stick_unlocked_ = true;
    land_trigger_timer_s_ = 0.0;
    land_touchdown_timer_s_ = 0.0;
    land_touched_down_ = false;
}

void AcroTrajectoryController::enterHold(const AcroControllerInput& input)
{
    mode_ = ControlMode::kHold;
    latched_ = true;
    stick_override_ = false;
    have_hold_tof_ = false;
    if (input.tof_valid) {
        have_hold_tof_ = true;
        hold_tof_m_ = std::max(input.tof_height_m, config_.min_height_m);
    }
}

void AcroTrajectoryController::anchorTrajectory(const AcroControllerInput& input,
    bool preserve_flight_state,
    const Eigen::Vector3d* override_anchor,
    const double* override_yaw)
{
    carrot_pos_ = override_anchor ? *override_anchor : input.position_world;
    carrot_yaw_ = override_yaw ? *override_yaw : yawFromQuat(input.attitude_world_body);
    traj_t_ = 0.0;
    stick_override_ = false;
    carrot_locked_ = true;
    settle_timer_s_ = 0.0;
    if (!preserve_flight_state) {
        last_rates_ = input.body_rates_flu;
        have_last_throttle_ = false;
        have_z_source_ = false;
        prev_z_source_kalman_ = false;
        prev_pos_z_ = 0.0;
        z_source_offset_ = 0.0;
    } else {
        // Callers passing a target_z already folded in z_source_offset_ can
        // continue bumplessly from the active Z source without jumps.
        z_source_offset_ = 0.0;
        have_z_source_ = true;
        prev_z_source_kalman_ = input.use_vertical_kalman;
        prev_pos_z_ = input.position_world.z();
    }

    if (has_custom_traj_) {
        return;
    }
    if (config_.trajectory_mode == "line") {
        const Eigen::Vector3d delta(
            std::cos(carrot_yaw_) * config_.trajectory_span_m,
            std::sin(carrot_yaw_) * config_.trajectory_span_m, 0.0);
        trajectory_ = SmoothTrajectory::makeLineShuttle(
            carrot_pos_, delta, carrot_yaw_, config_.traj_limits, config_.yaw_mode);
    } else if (config_.trajectory_mode == "square") {
        trajectory_ = SmoothTrajectory::makeSquare(
            carrot_pos_, config_.trajectory_span_m, carrot_yaw_,
            config_.traj_limits, config_.yaw_mode);
    } else {
        trajectory_ = SmoothTrajectory::makeHover(carrot_pos_, carrot_yaw_);
    }
}

std::array<std::uint16_t, 16> AcroTrajectoryController::mapCommandToChannels(
    const std::array<std::uint16_t, 16>& raw,
    const MpcCommand& cmd, double dt, bool apply_slew)
{
    Eigen::Vector3d rates = cmd.body_rates;
    if (apply_slew && config_.max_rate_slew_rad_s2 > 0.0 && dt > 0.0) {
        const double max_step = config_.max_rate_slew_rad_s2 * dt;
        for (int i = 0; i < 3; ++i) {
            rates[i] = std::clamp(rates[i],
                last_rates_[i] - max_step, last_rates_[i] + max_step);
        }
    }
    last_rates_ = rates;

    double thr = std::clamp(cmd.thrust, 0.0, 1.0);
    if (apply_slew && config_.max_throttle_slew_per_s > 0.0 && dt > 0.0
        && have_last_throttle_) {
        const double max_thr_step = config_.max_throttle_slew_per_s * dt;
        thr = std::clamp(thr,
            last_throttle_ - max_thr_step, last_throttle_ + max_thr_step);
    }
    last_throttle_ = thr;
    have_last_throttle_ = true;

    const double roll_rate = config_.invert_roll ? -rates.x() : rates.x();
    const double pitch_rate = config_.invert_pitch ? -rates.y() : rates.y();
    const double yaw_rate = config_.invert_yaw ? -rates.z() : rates.z();

    auto out = sanitizeChannels(raw);
    out[0] = sanitizePulse(static_cast<std::uint16_t>(
        std::llround(rc_.pulse_from_stick(rc_.stick_from_rate(roll_rate)))));
    out[1] = sanitizePulse(static_cast<std::uint16_t>(
        std::llround(rc_.pulse_from_stick(rc_.stick_from_rate(pitch_rate)))));
    out[2] = sanitizePulse(static_cast<std::uint16_t>(
        std::llround(rc_.pulse_from_throttle(thr))));
    out[3] = sanitizePulse(static_cast<std::uint16_t>(
        std::llround(rc_.pulse_from_stick(rc_.stick_from_rate(yaw_rate)))));
    return out;
}

AcroControllerOutput AcroTrajectoryController::update(
    const AcroControllerInput& input)
{
    AcroControllerOutput output;
    AcroControllerInput eff = input;
    if (input.msp_valid) {
        last_raw_rc_ = sanitizeChannels(input.raw_rc);
        have_last_raw_rc_ = true;
    } else if (have_last_raw_rc_) {
        eff.raw_rc = last_raw_rc_;
    }

    const double dt = std::clamp(input.dt_s, 0.001, 0.1);
    eff.dt_s = dt;
    updateVbatScale(eff, dt);
    updateTofVelocity(eff);

    const bool armed = input.armed || config_.ignore_armed;
    updateThrustModel(eff, armed, dt);

    const double hover_thr = effectiveHoverThrottle();
    const double t2a = config_.mpc.gravity / hover_thr;
    mpc_.set_thrust_to_accel(t2a);
    se3_.set_thrust_to_accel(t2a);

    output.vbat_v = have_vbat_filt_ ? vbat_filt_v_ : eff.vbat_v;
    output.vbat_scale = vbat_scale_;
    output.thrust_to_accel = t2a;

    if (input.msp_valid) {
        last_raw_valid_s_ = input.now_s;
    }
    if (input.vio_valid) {
        last_vio_valid_s_ = input.now_s;
    }

    if (!input.msp_active || !armed) {
        takeoff_aborted_ = false;
        enterManual();
        output.mode = mode_;
        output.send_rc = false;
        output.channels = sanitizeChannels(eff.raw_rc);
        return output;
    }

    if (takeoff_aborted_) {
        output.mode = ControlMode::kManual;
        output.send_rc = false;
        output.takeoff_aborted = true;
        output.channels = sanitizeChannels(eff.raw_rc);
        return output;
    }

    if (config_.entry_throttle_deadband_us > 0.0
        && static_cast<double>(eff.raw_rc[2])
            >= 1500.0 - config_.entry_throttle_deadband_us) {
        throttle_permit_ = true;
    }

    const bool raw_timed_out = last_raw_valid_s_ < 0.0
        || (input.now_s - last_raw_valid_s_) > config_.raw_timeout_s;
    const bool vio_timed_out = last_vio_valid_s_ < 0.0
        || (!input.vio_valid
            && (input.now_s - last_vio_valid_s_) > config_.vio_timeout_s);
    const bool on_ground = isOnGroundForTakeoff(eff);
    const bool vio_engage_ok = on_ground
        ? (vioHealthyForEngage(eff) && groundTakeoffSafe(eff))
        : vioHealthyForEngage(eff);

    switch (mode_) {
    case ControlMode::kManual:
        if (!raw_timed_out && !vio_timed_out && vio_engage_ok) {
            mode_ = ControlMode::kWait;
            entry_start_s_ = input.now_s;
        } else if (!vio_engage_ok) {
            output.engage_blocked_vio = true;
        }
        break;
    case ControlMode::kWait: {
        if (raw_timed_out || vio_timed_out || !vio_engage_ok) {
            if (!vio_engage_ok) {
                output.engage_blocked_vio = true;
            }
            mode_ = ControlMode::kManual;
            break;
        }
        const bool thr_ok = on_ground
            || config_.entry_throttle_deadband_us <= 0.0
            || throttle_permit_;
        if (thr_ok && input.now_s - entry_start_s_ >= config_.entry_s) {
            if (on_ground) {
                startGroundTakeoff(eff);
            } else {
                mode_ = ControlMode::kRamp;
                ramp_start_s_ = input.now_s;
                accel_z_trim_ = 0.0;
                throttle_neutral_us_ = std::clamp(
                    static_cast<double>(sanitizePulse(eff.raw_rc[2])), 1150.0, 1750.0);
                throttle_stick_unlocked_ = true;
                land_trigger_timer_s_ = 0.0;
                land_touched_down_ = false;
                anchorTrajectory(eff);
                last_throttle_ = effectiveHoverThrottle();
                have_last_throttle_ = true;
            }
        }
        break;
    }
    case ControlMode::kTakeoff:
        if (raw_timed_out || vio_timed_out) {
            if (takeoff_phase_ == TakeoffPhase::kSpool) {
                takeoff_aborted_ = true;
                enterManual();
                output.mode = ControlMode::kManual;
                output.send_rc = false;
                output.takeoff_aborted = true;
                output.channels = sanitizeChannels(eff.raw_rc);
                return output;
            }
            enterHold(eff);
        }
        break;
    case ControlMode::kRamp:
        if (raw_timed_out || vio_timed_out) {
            enterHold(eff);
        } else if (input.now_s - ramp_start_s_ >= config_.ramp_s) {
            mode_ = ControlMode::kVelocity;
        }
        break;
    case ControlMode::kVelocity:
        if (raw_timed_out || vio_timed_out) {
            enterHold(eff);
        }
        break;
    case ControlMode::kLand:
        if (!land_touched_down_ && (raw_timed_out || vio_timed_out)) {
            enterHold(eff);
        }
        break;
    case ControlMode::kHold:
        break;
    }

    output.mode = mode_;
    output.throttle_stick_unlocked = throttle_stick_unlocked_;
    output.takeoff_aborted = takeoff_aborted_;
    output.land_touched_down = land_touched_down_;
    if (mode_ == ControlMode::kManual || mode_ == ControlMode::kWait) {
        output.send_rc = false;
        output.channels = sanitizeChannels(eff.raw_rc);
        return output;
    }

    // Latched VIO-loss failsafe: level attitude using FC MSP_ATTITUDE + ToF Z.
    if (mode_ == ControlMode::kHold) {
        const Eigen::Quaterniond att = eff.fc_attitude_valid
            ? eff.fc_attitude_world_body
            : Eigen::Quaterniond::Identity();
        double vz_des = 0.0;
        if (eff.tof_valid) {
            if (!have_hold_tof_) {
                hold_tof_m_ = std::max(eff.tof_height_m, config_.min_height_m);
                have_hold_tof_ = true;
            }
            vz_des = std::clamp(1.0 * (hold_tof_m_ - eff.tof_height_m), -0.6, 0.6);
        }
        const MpcCommand lvl = se3_.levelCommand(att, vz_des, tof_vz_, t2a);
        output.channels = mapCommandToChannels(eff.raw_rc, lvl, dt, true);
        output.send_rc = true;
        output.using_fallback = true;
        output.body_rates_cmd = lvl.body_rates;
        output.thrust_accel = lvl.thrust_accel;
        output.throttle = lvl.thrust;
        return output;
    }

    // Ground auto-takeoff spool & smooth vertical climb.
    if (mode_ == ControlMode::kTakeoff) {
        if (takeoff_phase_ == TakeoffPhase::kSpool) {
            takeoff_spool_thr_ = std::min(
                takeoff_spool_thr_ + config_.takeoff_spool_rate_per_s * dt,
                config_.takeoff_max_spool_throttle);
            const bool liftoff
                = (eff.tof_valid && eff.tof_height_m >= config_.takeoff_liftoff_tof_m)
                || (!eff.tof_valid
                    && eff.position_world.z() >= config_.takeoff_liftoff_tof_m + 0.05);
            if (liftoff) {
                const Eigen::Vector3d start_p(
                    takeoff_anchor_pos_.x(), takeoff_anchor_pos_.y(),
                    eff.position_world.z());
                const double z_goal = std::max(
                    config_.takeoff_height_m, eff.position_world.z() + 0.15);
                const Eigen::Vector3d goal_p(
                    takeoff_anchor_pos_.x(), takeoff_anchor_pos_.y(), z_goal);
                TrajectoryLimits lim = config_.traj_limits;
                lim.max_climb_mps = config_.takeoff_climb_mps;
                lim.max_climb_accel_mps2 = config_.takeoff_climb_accel_mps2;
                const TrajectoryWaypoint wp0 { start_p, takeoff_anchor_yaw_, true };
                const TrajectoryWaypoint wp1 { goal_p, takeoff_anchor_yaw_, true };
                const Eigen::Vector3d v0(0.0, 0.0,
                    std::clamp(eff.velocity_world.z(), 0.0, config_.takeoff_climb_mps * 0.8));
                takeoff_traj_.build({ wp0, wp1 }, YawMode::kHold, takeoff_anchor_yaw_, lim, v0);
                takeoff_phase_ = TakeoffPhase::kClimb;
                takeoff_traj_t_ = 0.0;
                takeoff_climb_settle_s_ = 0.0;
                have_z_source_ = false;
                prev_z_source_kalman_ = eff.use_vertical_kalman;
                prev_pos_z_ = eff.position_world.z();
                z_source_offset_ = 0.0;
                last_throttle_ = takeoff_spool_thr_;
                have_last_throttle_ = true;
            } else if (takeoff_spool_thr_ >= config_.takeoff_max_spool_throttle - 1e-6
                || (input.now_s - takeoff_start_s_) >= config_.takeoff_spool_timeout_s) {
                takeoff_aborted_ = true;
                enterManual();
                output.mode = ControlMode::kManual;
                output.send_rc = false;
                output.takeoff_aborted = true;
                output.channels = sanitizeChannels(eff.raw_rc);
                return output;
            } else {
                const MpcCommand lvl = se3_.levelCommand(
                    eff.attitude_world_body, 0.0, 0.0, t2a);
                const double rate_scale = std::clamp(
                    (takeoff_spool_thr_ - config_.takeoff_idle_throttle) / 0.15,
                    0.0, 1.0);
                MpcCommand spool_cmd;
                spool_cmd.body_rates = (lvl.body_rates * rate_scale).cwiseMax(-1.5).cwiseMin(1.5);
                spool_cmd.thrust = takeoff_spool_thr_;
                spool_cmd.thrust_accel = takeoff_spool_thr_ * t2a;
                spool_cmd.solved = true;
                output.channels = mapCommandToChannels(eff.raw_rc, spool_cmd, dt, true);
                output.send_rc = true;
                output.pos_ref = takeoff_anchor_pos_;
                output.body_rates_cmd = last_rates_;
                output.thrust_accel = spool_cmd.thrust_accel;
                output.throttle = last_throttle_;
                output.throttle_stick_unlocked = false;
                return output;
            }
        }
    }

    // Auto-land latched idle & pilot cancel check.
    if (mode_ == ControlMode::kLand) {
        if (land_touched_down_) {
            auto ch = sanitizeChannels(eff.raw_rc);
            ch[0] = 1500;
            ch[1] = 1500;
            ch[2] = 1000;
            ch[3] = 1500;
            last_rates_.setZero();
            last_throttle_ = 0.0;
            have_last_throttle_ = true;
            output.channels = ch;
            output.send_rc = true;
            output.throttle = 0.0;
            output.thrust_accel = 0.0;
            output.land_touched_down = true;
            return output;
        }
        if (static_cast<double>(sanitizePulse(eff.raw_rc[2]))
            >= throttle_neutral_us_ - config_.throttle_stick_deadband_us) {
            mode_ = ControlMode::kVelocity;
            land_touchdown_timer_s_ = 0.0;
            land_trigger_timer_s_ = 0.0;
            anchorTrajectory(eff, true);
            output.mode = mode_;
        }
    }

    // Check RC stick override (Roll/Pitch/Throttle/Yaw). Only allow stick
    // override in kVelocity so residual handover sticks during kRamp/kTakeoff/
    // kLand cannot unlock the hover anchor prematurely.
    const bool allow_stick = (mode_ == ControlMode::kVelocity);
    if (allow_stick && !throttle_stick_unlocked_) {
        if (std::fabs(static_cast<double>(sanitizePulse(eff.raw_rc[2]))
                - throttle_neutral_us_)
            <= config_.throttle_stick_deadband_us) {
            throttle_stick_unlocked_ = true;
        }
    }
    output.throttle_stick_unlocked = throttle_stick_unlocked_;

    // Hold throttle stick at bottom after unlocking to trigger auto-land.
    if (allow_stick && throttle_stick_unlocked_ && config_.enable_auto_land) {
        if (sanitizePulse(eff.raw_rc[2]) <= config_.land_trigger_pulse_us) {
            land_trigger_timer_s_ += dt;
            if (land_trigger_timer_s_ >= config_.land_trigger_hold_s) {
                enterLand(eff);
                output.mode = mode_;
            }
        } else {
            land_trigger_timer_s_ = 0.0;
        }
    } else if (mode_ == ControlMode::kVelocity) {
        land_trigger_timer_s_ = 0.0;
    }

    const bool allow_stick_now = (mode_ == ControlMode::kVelocity);
    const double roll_stick = allow_stick_now ? conditionStick(eff.raw_rc[0]) : 0.0;
    const double pitch_stick = allow_stick_now ? conditionStick(eff.raw_rc[1]) : 0.0;
    const double thr_stick = (allow_stick_now && throttle_stick_unlocked_)
        ? conditionThrottleStick(eff.raw_rc[2])
        : 0.0;
    const double yaw_stick = allow_stick_now ? conditionStick(eff.raw_rc[3]) : 0.0;
    const bool any_xyz_stick = (roll_stick != 0.0 || pitch_stick != 0.0 || thr_stick != 0.0);

    const double yaw_now = yawFromQuat(eff.attitude_world_body);
    if (any_xyz_stick) {
        if (!stick_override_) {
            stick_override_ = true;
            carrot_pos_ = eff.position_world;
            carrot_yaw_ = yaw_now;
        }
        carrot_locked_ = false;
        settle_timer_s_ = 0.0;
    }

    // Bumpless Z-source handoff when switching between VerticalKalmanFilter
    // and raw OpenVINS Z (e.g., during downward ToF dropout).
    if (have_z_source_ && prev_z_source_kalman_ != eff.use_vertical_kalman) {
        const double dz_switch = eff.position_world.z() - prev_pos_z_;
        carrot_pos_.z() += dz_switch;
        land_pos_.z() += dz_switch;
        z_source_offset_ += dz_switch;
    }
    have_z_source_ = true;
    prev_z_source_kalman_ = eff.use_vertical_kalman;
    prev_pos_z_ = eff.position_world.z();

    if (!have_vel_xy_filt_ || config_.vel_xy_lpf_s <= 0.0) {
        vel_xy_filt_ = eff.velocity_world.head<2>();
        have_vel_xy_filt_ = true;
    } else {
        const double alpha_v = dt / (config_.vel_xy_lpf_s + dt);
        vel_xy_filt_ += alpha_v * (eff.velocity_world.head<2>() - vel_xy_filt_);
    }

    MpcState mpc_state;
    mpc_state.position = eff.position_world;
    mpc_state.velocity = eff.velocity_world;
    mpc_state.velocity.head<2>() = vel_xy_filt_;
    mpc_state.attitude = eff.attitude_world_body.normalized();
    mpc_state.body_rates = eff.body_rates_flu;

    std::vector<MpcReference> refs;
    bool shield_braking = false;
    double esdf_dist_m = 2.0;

    if (mode_ == ControlMode::kTakeoff) {
        auto cur_ref = takeoff_traj_.sample(takeoff_traj_t_);
        cur_ref.position.z() += z_source_offset_;
        const double pos_err = (cur_ref.position - eff.position_world).norm();
        if (pos_err <= config_.pause_error_m) {
            takeoff_traj_t_ = std::min(takeoff_traj_t_ + dt, takeoff_traj_.duration());
        }
        refs = takeoff_traj_.sampleHorizon(
            takeoff_traj_t_, config_.mpc.horizon, config_.mpc.step);
        for (auto& r : refs) {
            r.position.z() += z_source_offset_;
        }
        const double target_z
            = takeoff_traj_.sample(takeoff_traj_.duration()).position.z()
            + z_source_offset_;
        if (takeoff_traj_t_ >= takeoff_traj_.duration()) {
            takeoff_climb_settle_s_ += dt;
            if (std::fabs(eff.position_world.z() - target_z) <= 0.15
                || takeoff_climb_settle_s_ >= 0.6) {
                mode_ = ControlMode::kVelocity;
                output.mode = mode_;
                throttle_neutral_us_ = std::clamp(
                    rc_.pulse_from_throttle(effectiveHoverThrottle()), 1200.0, 1600.0);
                throttle_stick_unlocked_ = false;
                output.throttle_stick_unlocked = false;
                land_trigger_timer_s_ = 0.0;
                const Eigen::Vector3d anchor_pos(
                    takeoff_anchor_pos_.x(), takeoff_anchor_pos_.y(), target_z);
                anchorTrajectory(eff, true, &anchor_pos, &takeoff_anchor_yaw_);
            }
        }
    } else if (mode_ == ControlMode::kLand) {
        const double z_now = eff.tof_valid ? eff.tof_height_m : eff.position_world.z();
        const double v_desc = (z_now > 0.25)
            ? config_.land_descent_mps
            : std::min(config_.land_descent_mps, 0.15);
        land_pos_.z() = std::max(
            land_pos_.z() - v_desc * dt, eff.position_world.z() - 0.35);

        const bool low_alt
            = (eff.tof_valid && eff.tof_height_m <= config_.land_touchdown_z_m)
            || (!eff.tof_valid && eff.position_world.z() <= config_.land_touchdown_z_m);
        const bool slow_vz = std::fabs(eff.velocity_world.z()) <= config_.land_touchdown_vz_mps;
        if ((low_alt && slow_vz)
            || (land_pos_.z() <= eff.position_world.z() - 0.25 && slow_vz)) {
            land_touchdown_timer_s_ += dt;
        } else {
            land_touchdown_timer_s_ = 0.0;
        }
        if (land_touchdown_timer_s_ >= config_.land_touchdown_hold_s) {
            land_touched_down_ = true;
            auto ch = sanitizeChannels(eff.raw_rc);
            ch[0] = 1500;
            ch[1] = 1500;
            ch[2] = 1000;
            ch[3] = 1500;
            last_rates_.setZero();
            last_throttle_ = 0.0;
            have_last_throttle_ = true;
            output.channels = ch;
            output.send_rc = true;
            output.throttle = 0.0;
            output.thrust_accel = 0.0;
            output.land_touched_down = true;
            return output;
        }
        refs.reserve(static_cast<std::size_t>(config_.mpc.horizon));
        for (int k = 0; k < config_.mpc.horizon; ++k) {
            MpcReference r;
            r.position = Eigen::Vector3d(
                land_pos_.x(), land_pos_.y(),
                land_pos_.z() - static_cast<double>(k) * config_.mpc.step * v_desc);
            r.velocity = Eigen::Vector3d(0.0, 0.0, -v_desc);
            r.acceleration.setZero();
            r.yaw = land_yaw_;
            r.yaw_rate = 0.0;
            refs.push_back(r);
        }
    } else if (stick_override_) {
        const double c = std::cos(yaw_now);
        const double s = std::sin(yaw_now);
        // Pitch+ = forward (+x_body), Roll+ = right (-y_body in FLU).
        const double vx_h = pitch_stick * config_.max_manual_speed_mps;
        const double vy_h = -roll_stick * config_.max_manual_speed_mps;
        const Eigen::Vector3d v_cmd_w(
            c * vx_h - s * vy_h,
            s * vx_h + c * vy_h,
            thr_stick * config_.max_manual_climb_mps);

        const auto sh = shield_.filter(
            eff.position_world, v_cmd_w, yaw_now, eff.occ_grid, eff.front_tof_min_m);
        shield_braking = sh.braking;
        esdf_dist_m = sh.esdf_dist_m;

        if (any_xyz_stick) {
            carrot_pos_ += sh.velocity_world * dt;
            // Clamp carrot lead so the drone never chases a runaway point.
            const Eigen::Vector3d lead = carrot_pos_ - eff.position_world;
            if (lead.norm() > config_.pause_error_m) {
                carrot_pos_ = eff.position_world + lead.normalized() * config_.pause_error_m;
            }
        } else if (!carrot_locked_) {
            settle_timer_s_ += dt;
            if (eff.velocity_world.norm() <= 0.12 || settle_timer_s_ >= 0.40) {
                // Re-anchor 3D hover ONCE after settling; never re-anchor again
                // until the pilot moves a stick so drift cannot drag the target.
                carrot_pos_ = eff.position_world;
                carrot_locked_ = true;
                settle_timer_s_ = 0.0;
            }
        }

        if (yaw_stick != 0.0) {
            carrot_yaw_ = normalizeAngle(
                carrot_yaw_ - yaw_stick * config_.max_manual_yaw_rate_rad_s * dt);
        }

        MpcReference r;
        r.position = carrot_pos_;
        r.velocity = any_xyz_stick ? sh.velocity_world : Eigen::Vector3d::Zero();
        r.acceleration.setZero();
        r.yaw = carrot_yaw_;
        r.yaw_rate = (yaw_stick != 0.0) ? -yaw_stick * config_.max_manual_yaw_rate_rad_s : 0.0;
        refs.assign(static_cast<std::size_t>(config_.mpc.horizon), r);
    } else {
        // Autonomous SmoothTrajectory tracking with SafetyShield + time-freeze.
        auto cur_ref = trajectory_.sample(traj_t_);
        cur_ref.position.z() += z_source_offset_;
        const auto sh = shield_.filter(
            eff.position_world, cur_ref.velocity, yaw_now,
            eff.occ_grid, eff.front_tof_min_m);
        shield_braking = sh.braking;
        esdf_dist_m = sh.esdf_dist_m;

        const double pos_err = (cur_ref.position - eff.position_world).norm();
        if (mode_ == ControlMode::kVelocity && !shield_braking
            && pos_err <= config_.pause_error_m) {
            traj_t_ = std::min(traj_t_ + dt, trajectory_.duration());
        }

        if (yaw_stick != 0.0) {
            carrot_yaw_ = normalizeAngle(
                carrot_yaw_ - yaw_stick * config_.max_manual_yaw_rate_rad_s * dt);
        }

        refs = trajectory_.sampleHorizon(traj_t_, config_.mpc.horizon, config_.mpc.step);
        for (auto& r : refs) {
            r.position.z() += z_source_offset_;
        }
        if (shield_braking) {
            const Eigen::Vector3d safe_pos = eff.position_world
                + sh.velocity_world * config_.mpc.step;
            for (auto& r : refs) {
                r.position = safe_pos;
                r.velocity = sh.velocity_world;
                r.acceleration *= sh.accel_ff_scale;
            }
        }
        if (yaw_stick != 0.0) {
            for (auto& r : refs) {
                r.yaw = carrot_yaw_;
                r.yaw_rate = -yaw_stick * config_.max_manual_yaw_rate_rad_s;
            }
        }
    }

    // Slow vertical acceleration trim compensates residual thrust_to_accel error.
    if ((mode_ == ControlMode::kVelocity
            || (mode_ == ControlMode::kTakeoff
                && takeoff_phase_ == TakeoffPhase::kClimb
                && eff.position_world.z() >= config_.min_height_m))
        && config_.ki_accel_z > 0.0 && !shield_braking) {
        const double ez = std::clamp(refs[0].position.z() - eff.position_world.z(), -0.5, 0.5);
        accel_z_trim_ = std::clamp(
            accel_z_trim_ + config_.ki_accel_z * ez * dt,
            -config_.accel_z_trim_limit, config_.accel_z_trim_limit);
    }
    for (auto& r : refs) {
        r.acceleration.z() += accel_z_trim_;
    }

    MpcCommand cmd;
    bool using_fallback = false;
    if (!config_.force_se3_fallback) {
        cmd = mpc_.solve(mpc_state, refs);
    }
    if (!cmd.solved) {
        cmd = se3_.compute(mpc_state, refs[0]);
        using_fallback = true;
    }

    auto channels = mapCommandToChannels(eff.raw_rc, cmd, dt, true);
    Eigen::Vector3d out_rates = last_rates_;
    if (mode_ == ControlMode::kRamp) {
        const double alpha = config_.ramp_s > 0.0
            ? std::clamp((input.now_s - ramp_start_s_) / config_.ramp_s, 0.0, 1.0)
            : 1.0;
        const std::uint16_t hover_pulse = sanitizePulse(static_cast<std::uint16_t>(
            std::llround(rc_.pulse_from_throttle(effectiveHoverThrottle()))));
        channels[0] = blendPulse(1500, channels[0], alpha);
        channels[1] = blendPulse(1500, channels[1], alpha);
        channels[2] = blendPulse(hover_pulse, channels[2], alpha);
        channels[3] = blendPulse(1500, channels[3], alpha);
        out_rates = last_rates_ * alpha;
    }
    const double out_throttle = throttleFromPulse(channels[2]);

    output.send_rc = true;
    output.using_fallback = using_fallback;
    output.stick_override = stick_override_;
    output.shield_braking = shield_braking;
    output.channels = channels;
    output.pos_ref = refs[0].position;
    output.vel_ref = refs[0].velocity;
    output.body_rates_cmd = out_rates;
    output.thrust_accel = cmd.thrust_accel;
    output.throttle = out_throttle;
    output.solve_time_ms = cmd.solve_time_ms;
    output.esdf_dist_m = esdf_dist_m;
    return output;
}

} // namespace flyrat::pilot
