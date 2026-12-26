// SPDX-License-Identifier: MIT
#include "velocity_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace flyrat::pilot {
namespace {

constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;

double clampValue(double value, double low, double high)
{
    return std::max(low, std::min(high, value));
}

double slewTowards(double current, double target, double max_rate, double dt)
{
    if (max_rate <= 0.0 || dt <= 0.0) {
        return target;
    }
    const double max_step = max_rate * dt;
    return current + clampValue(target - current, -max_step, max_step);
}

std::uint16_t sanitizePulse(std::uint16_t pulse)
{
    if (pulse < 800 || pulse > 2200) {
        return 1500;
    }
    return pulse;
}

std::array<std::uint16_t, 16> sanitizeChannels(
    const std::array<std::uint16_t, 16>& channels)
{
    std::array<std::uint16_t, 16> out {};
    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i] = sanitizePulse(channels[i]);
    }
    return out;
}

std::uint16_t pulseFromThrottle(double throttle)
{
    return static_cast<std::uint16_t>(
        std::llround(1000.0 + 1000.0 * clampValue(throttle, 0.0, 1.0)));
}

double throttleFromPulse(std::uint16_t pulse)
{
    return clampValue((static_cast<double>(sanitizePulse(pulse)) - 1000.0) / 1000.0,
        0.0, 1.0);
}

std::uint16_t blendPulse(std::uint16_t from, std::uint16_t to, double alpha)
{
    const double value = static_cast<double>(from)
        + clampValue(alpha, 0.0, 1.0)
            * (static_cast<double>(to) - static_cast<double>(from));
    return static_cast<std::uint16_t>(std::llround(clampValue(value, 1000.0, 2000.0)));
}

} // namespace

const char* controlModeName(ControlMode mode)
{
    switch (mode) {
    case ControlMode::kManual:
        return "manual";
    case ControlMode::kWait:
        return "wait";
    case ControlMode::kRamp:
        return "ramp";
    case ControlMode::kVelocity:
        return "velocity";
    case ControlMode::kHold:
        return "hold";
    case ControlMode::kTakeoff:
        return "takeoff";
    case ControlMode::kLand:
        return "land";
    }
    return "unknown";
}

VelocityController::VelocityController(VelocityControllerConfig config)
    : config_(config)
    , learned_hover_throttle_(config.hover_throttle)
{
    if (config_.hover_throttle <= 0.0 || config_.hover_throttle >= 1.0) {
        throw std::invalid_argument("hover throttle must be in (0, 1)");
    }
    if (config_.max_speed_mps < 0.0 || config_.max_climb_mps < 0.0
        || config_.max_accel_mps2 <= 0.0 || config_.max_tilt_deg <= 0.0
        || config_.pulse_tilt_deg <= 0.0) {
        throw std::invalid_argument("invalid velocity controller limits");
    }
    if (config_.kp_horizontal < 0.0 || config_.ki_horizontal < 0.0
        || config_.kd_horizontal < 0.0 || config_.kp_vertical < 0.0
        || config_.ki_vertical < 0.0 || config_.kd_vertical < 0.0
        || config_.kp_height < 0.0) {
        throw std::invalid_argument("velocity controller gains must be non-negative");
    }
    if (config_.entry_throttle_deadband_us < 0.0
        || config_.stick_deadband_us < 0.0
        || config_.stick_half_range_us <= config_.stick_deadband_us) {
        throw std::invalid_argument("invalid stick deadband / range parameters");
    }
}

void VelocityController::reset()
{
    mode_ = ControlMode::kManual;
    latched_ = false;
    have_entry_ = false;
    throttle_permit_ = false;
    entry_start_s_ = 0.0;
    ramp_start_s_ = 0.0;
    last_raw_valid_s_ = -1.0;
    last_vio_valid_s_ = -1.0;

    resetHorizontalState();
    resetVerticalState(false);

    have_prev_v_ = false;
    last_deriv_vio_stamp_s_ = -1.0;
    prev_vx_h_ = 0.0;
    prev_vy_h_ = 0.0;
    prev_vz_w_ = 0.0;
    dvx_filt_ = 0.0;
    dvy_filt_ = 0.0;
    dvz_filt_ = 0.0;

    have_hold_tof_ = false;
    hold_tof_m_ = 0.0;
    have_last_tof_ = false;
    last_tof_height_m_ = 0.0;
    last_tof_stamp_s_ = -1.0;
    tof_vz_ = 0.0;
    previous_tof_valid_ = false;

    learned_hover_valid_ = false;
    learned_hover_throttle_ = config_.hover_throttle;

    have_vbat_filt_ = false;
    vbat_filt_v_ = 0.0;
    vbat_scale_ = 1.0;

    have_last_raw_rc_ = false;
    last_raw_rc_.fill(1500);
}

void VelocityController::resetHorizontalState()
{
    trim_x_ = 0.0;
    trim_y_ = 0.0;
    vx_des_slew_ = 0.0;
    vy_des_slew_ = 0.0;
    have_h_slew_ = false;
}

void VelocityController::resetVerticalState(bool keep_trim)
{
    if (!keep_trim) {
        trim_z_ = 0.0;
    }
    vz_des_slew_ = 0.0;
    have_v_slew_ = false;
    have_hold_z_ = false;
    hold_z_m_ = 0.0;
    vz_settle_s_ = 0.0;
    have_z_source_ = false;
    prev_z_source_kalman_ = false;
    prev_position_z_ = 0.0;
}

double VelocityController::conditionStick(std::uint16_t pulse) const
{
    const double delta = static_cast<double>(sanitizePulse(pulse)) - 1500.0;
    const double abs_delta = std::fabs(delta);
    if (abs_delta <= config_.stick_deadband_us) {
        return 0.0;
    }
    const double span = std::max(50.0,
        config_.stick_half_range_us - config_.stick_deadband_us);
    const double mag = clampValue((abs_delta - config_.stick_deadband_us) / span,
        0.0, 1.0);
    return delta > 0.0 ? mag : -mag;
}

std::array<std::uint16_t, 16> VelocityController::passthroughAux(
    const std::array<std::uint16_t, 16>& raw) const
{
    return sanitizeChannels(raw);
}

void VelocityController::updateTofVelocity(const VelocityControllerInput& input)
{
    if (input.tof_valid) {
        if (!previous_tof_valid_) {
            have_hold_tof_ = false;
            have_last_tof_ = false;
            last_tof_stamp_s_ = -1.0;
            tof_vz_ = 0.0;
        }
        const bool has_explicit_stamp = input.tof_stamp_s > 0.0;
        const bool is_new_sample = !has_explicit_stamp || !have_last_tof_
            || (input.tof_stamp_s > last_tof_stamp_s_ + 1e-4);
        if (is_new_sample) {
            if (have_last_tof_) {
                const double dt_tof = has_explicit_stamp
                    ? (input.tof_stamp_s - last_tof_stamp_s_)
                    : input.dt_s;
                if (dt_tof > 1e-3 && dt_tof < 0.25) {
                    const double raw_vz = clampValue(
                        (input.tof_height_m - last_tof_height_m_) / dt_tof,
                        -2.0, 2.0);
                    const double tau = std::max(0.0, config_.height_vz_lpf_s);
                    const double alpha = tau > 0.0
                        ? dt_tof / (tau + dt_tof)
                        : 1.0;
                    tof_vz_ += alpha * (raw_vz - tof_vz_);
                }
            }
            last_tof_height_m_ = input.tof_height_m;
            if (has_explicit_stamp) {
                last_tof_stamp_s_ = input.tof_stamp_s;
            }
            have_last_tof_ = true;
        }
    } else {
        have_last_tof_ = false;
        last_tof_stamp_s_ = -1.0;
        tof_vz_ = 0.0;
    }
    previous_tof_valid_ = input.tof_valid;
}

void VelocityController::updateVbatScale(
    const VelocityControllerInput& input, double dt)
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
        const double raw_scale = std::pow(ratio, config_.vbat_exponent);
        vbat_scale_ = clampValue(
            raw_scale, config_.vbat_scale_min, config_.vbat_scale_max);
    }
    // Hold the last valid vbat_scale_ across brief telemetry dropouts.
}

void VelocityController::updateMeasurementDerivatives(
    const VelocityControllerInput& input, double vx_h, double vy_h, double vz_w)
{
    if (!input.vio_valid) {
        have_prev_v_ = false;
        dvx_filt_ = 0.0;
        dvy_filt_ = 0.0;
        dvz_filt_ = 0.0;
        return;
    }

    // Prefer direct IMU-predicted world acceleration when available: eliminates
    // 25 Hz finite-difference phase lag and VIO EKF innovation derivative spikes.
    if (input.accel_valid && input.accel_world.allFinite() && input.dt_s > 1e-4) {
        const double c = std::cos(input.yaw_rad);
        const double s = std::sin(input.yaw_rad);
        const double raw_ax_h = clampValue(
            c * input.accel_world.x() + s * input.accel_world.y(), -10.0, 10.0);
        const double raw_ay_h = clampValue(
            s * input.accel_world.x() - c * input.accel_world.y(), -10.0, 10.0);
        const double raw_az_w = clampValue(input.accel_world.z(), -10.0, 10.0);

        const double dt = clampValue(input.dt_s, 0.001, 0.1);
        const double tau_h = std::max(0.0, config_.horizontal_d_lpf_s);
        const double alpha_h = tau_h > 0.0 ? dt / (tau_h + dt) : 1.0;
        dvx_filt_ += alpha_h * (raw_ax_h - dvx_filt_);
        dvy_filt_ += alpha_h * (raw_ay_h - dvy_filt_);

        const double tau_v = std::max(0.0, config_.vertical_d_lpf_s);
        const double alpha_v = tau_v > 0.0 ? dt / (tau_v + dt) : 1.0;
        dvz_filt_ += alpha_v * (raw_az_w - dvz_filt_);

        prev_vx_h_ = vx_h;
        prev_vy_h_ = vy_h;
        prev_vz_w_ = vz_w;
        if (input.vio_stamp_s > 0.0) {
            last_deriv_vio_stamp_s_ = input.vio_stamp_s;
        }
        have_prev_v_ = true;
        return;
    }

    const bool has_stamp = input.vio_stamp_s > 0.0;
    if (!have_prev_v_) {
        prev_vx_h_ = vx_h;
        prev_vy_h_ = vy_h;
        prev_vz_w_ = vz_w;
        last_deriv_vio_stamp_s_ = input.vio_stamp_s;
        have_prev_v_ = true;
        return;
    }
    if (has_stamp && input.vio_stamp_s <= last_deriv_vio_stamp_s_ + 1e-4) {
        // Same VIO frame repeated between 50 Hz control ticks: keep filtered
        // derivatives untouched instead of injecting zero-spike sawtooth noise.
        return;
    }
    const double dt_v = has_stamp
        ? (input.vio_stamp_s - last_deriv_vio_stamp_s_)
        : input.dt_s;
    if (dt_v > 1e-3 && dt_v < 0.25) {
        const double raw_dvx = clampValue((vx_h - prev_vx_h_) / dt_v, -10.0, 10.0);
        const double raw_dvy = clampValue((vy_h - prev_vy_h_) / dt_v, -10.0, 10.0);
        const double raw_dvz = clampValue((vz_w - prev_vz_w_) / dt_v, -10.0, 10.0);

        const double tau_h = std::max(0.0, config_.horizontal_d_lpf_s);
        const double alpha_h = tau_h > 0.0 ? dt_v / (tau_h + dt_v) : 1.0;
        dvx_filt_ += alpha_h * (raw_dvx - dvx_filt_);
        dvy_filt_ += alpha_h * (raw_dvy - dvy_filt_);

        const double tau_v = std::max(0.0, config_.vertical_d_lpf_s);
        const double alpha_v = tau_v > 0.0 ? dt_v / (tau_v + dt_v) : 1.0;
        dvz_filt_ += alpha_v * (raw_dvz - dvz_filt_);
    }
    prev_vx_h_ = vx_h;
    prev_vy_h_ = vy_h;
    prev_vz_w_ = vz_w;
    if (has_stamp) {
        last_deriv_vio_stamp_s_ = input.vio_stamp_s;
    }
}

double VelocityController::verticalThrottle(double ez, double dvz_filt,
    double cos_tilt, bool integrate, double dt)
{
    const double safe_cos = config_.tilt_thrust_comp
        ? clampValue(cos_tilt, 0.70, 1.0)
        : 1.0;
    const double effective_hover = config_.hover_throttle * vbat_scale_;
    const double pd = config_.kp_vertical * ez - config_.kd_vertical * dvz_filt;
    const double raw_before = (effective_hover + trim_z_) / safe_cos + pd;

    if (integrate && dt > 0.0 && config_.ki_vertical > 0.0) {
        const bool sat_high = raw_before >= config_.throttle_max && ez > 0.0;
        const bool sat_low = raw_before <= config_.throttle_min && ez < 0.0;
        if (!sat_high && !sat_low) {
            const double ez_i = config_.vertical_int_error_clamp_mps > 0.0
                ? clampValue(ez, -config_.vertical_int_error_clamp_mps,
                      config_.vertical_int_error_clamp_mps)
                : ez;
            trim_z_ += config_.ki_vertical * ez_i * dt;
            const double limit = std::max(0.0, config_.vertical_trim_limit);
            trim_z_ = clampValue(trim_z_, -limit, limit);
        }
    }

    const double base_thrust = clampValue(
        (effective_hover + trim_z_) / safe_cos,
        config_.throttle_min, config_.throttle_max);
    return clampValue(base_thrust + pd,
        config_.throttle_min, config_.throttle_max);
}

void VelocityController::enterManual()
{
    mode_ = ControlMode::kManual;
    latched_ = false;
    have_entry_ = false;
    throttle_permit_ = false;
    resetHorizontalState();
    resetVerticalState(false);
    have_hold_tof_ = false;
    have_last_tof_ = false;
    last_tof_stamp_s_ = -1.0;
    tof_vz_ = 0.0;
    previous_tof_valid_ = false;
}

void VelocityController::enterHold(const VelocityControllerInput& input)
{
    mode_ = ControlMode::kHold;
    latched_ = true;
    have_entry_ = false;
    resetHorizontalState();
    // Preserve vertical throttle trim across failsafe transition so a sagged
    // battery does not cause a sudden altitude drop on entering HOLD.
    resetVerticalState(true);
    have_hold_tof_ = false;
    if (input.tof_valid) {
        have_hold_tof_ = true;
        hold_tof_m_ = std::max(input.tof_height_m, config_.min_height_m);
    }
}

VelocityController::Command VelocityController::normalCommand(
    const VelocityControllerInput& input, bool integrate)
{
    Command command;
    const auto raw = sanitizeChannels(input.raw_rc);
    const double roll_stick = conditionStick(raw[0]);
    const double pitch_stick = conditionStick(raw[1]);
    const double throttle_stick = conditionStick(raw[2]);

    const double dt = clampValue(input.dt_s, 0.0, 0.1);
    command.position_z = input.position_z;
    command.vx_world = input.velocity_world.x();
    command.vy_world = input.velocity_world.y();
    command.tof_valid = input.tof_valid;

    const double c = std::cos(input.yaw_rad);
    const double s = std::sin(input.yaw_rad);
    command.vx_heading = c * input.velocity_world.x() + s * input.velocity_world.y();
    // +y of heading frame points to aircraft RIGHT, matching Betaflight roll+.
    command.vy_heading = s * input.velocity_world.x() - c * input.velocity_world.y();

    const double vz_meas = input.velocity_world.z();
    updateMeasurementDerivatives(input, command.vx_heading, command.vy_heading, vz_meas);

    double raw_vx_des = 0.0;
    double raw_vy_des = 0.0;
    switch (config_.stage) {
    case ControlStage::kAlt:
        break;
    case ControlStage::kForward:
        raw_vx_des = pitch_stick * config_.max_speed_mps;
        break;
    case ControlStage::kFull:
        raw_vx_des = pitch_stick * config_.max_speed_mps;
        raw_vy_des = roll_stick * config_.max_speed_mps;
        break;
    }

    if (!have_h_slew_) {
        vx_des_slew_ = raw_vx_des;
        vy_des_slew_ = raw_vy_des;
        have_h_slew_ = true;
    } else {
        vx_des_slew_ = slewTowards(vx_des_slew_, raw_vx_des,
            config_.horizontal_slew_mps2, dt);
        vy_des_slew_ = slewTowards(vy_des_slew_, raw_vy_des,
            config_.horizontal_slew_mps2, dt);
    }
    command.vx_desired = vx_des_slew_;
    command.vy_desired = vy_des_slew_;

    double ex = command.vx_desired - command.vx_heading;
    double ey = command.vy_desired - command.vy_heading;
    double dvx = dvx_filt_;
    double dvy = dvy_filt_;
    if (config_.stage == ControlStage::kAlt) {
        ex = 0.0;
        ey = 0.0;
        dvx = 0.0;
        dvy = 0.0;
        trim_x_ = 0.0;
        trim_y_ = 0.0;
    } else if (config_.stage == ControlStage::kForward) {
        ey = 0.0;
        dvy = 0.0;
        trim_y_ = 0.0;
    }

    const double a_pd_x = config_.kp_horizontal * ex - config_.kd_horizontal * dvx;
    const double a_pd_y = config_.kp_horizontal * ey - config_.kd_horizontal * dvy;
    const double a_raw_x = a_pd_x + trim_x_;
    const double a_raw_y = a_pd_y + trim_y_;
    const double a_raw_norm = std::hypot(a_raw_x, a_raw_y);
    const bool h_saturated = a_raw_norm > config_.max_accel_mps2;

    if (integrate && dt > 0.0 && config_.ki_horizontal > 0.0) {
        // Error-clamped conditional anti-windup: never freezes on large steady
        // disturbances, yet avoids fast windup during step acceleration.
        const double ex_i = config_.horizontal_int_error_clamp_mps > 0.0
            ? clampValue(ex, -config_.horizontal_int_error_clamp_mps,
                  config_.horizontal_int_error_clamp_mps)
            : ex;
        const double ey_i = config_.horizontal_int_error_clamp_mps > 0.0
            ? clampValue(ey, -config_.horizontal_int_error_clamp_mps,
                  config_.horizontal_int_error_clamp_mps)
            : ey;
        if (!h_saturated || (a_raw_x * ex < 0.0)) {
            trim_x_ += config_.ki_horizontal * ex_i * dt;
        }
        if (config_.stage == ControlStage::kFull
            && (!h_saturated || (a_raw_y * ey < 0.0))) {
            trim_y_ += config_.ki_horizontal * ey_i * dt;
        }
        const double trim_limit = std::max(0.0, config_.horizontal_trim_limit_mps2);
        const double trim_norm = std::hypot(trim_x_, trim_y_);
        if (trim_norm > trim_limit && trim_norm > 1e-9) {
            const double scale = trim_limit / trim_norm;
            trim_x_ *= scale;
            trim_y_ *= scale;
        }
    }

    double ax = a_pd_x + trim_x_;
    double ay = a_pd_y + trim_y_;
    const double a_norm = std::hypot(ax, ay);
    if (a_norm > config_.max_accel_mps2 && a_norm > 1e-9) {
        const double scale = config_.max_accel_mps2 / a_norm;
        ax *= scale;
        ay *= scale;
    }
    command.ax = ax;
    command.ay = ay;

    double pitch_angle = std::atan2(command.ax, kGravity);
    double roll_angle = std::atan2(command.ay, kGravity);
    if (config_.invert_pitch) {
        pitch_angle = -pitch_angle;
    }
    if (config_.invert_roll) {
        roll_angle = -roll_angle;
    }
    const double max_tilt = std::max(1.0, config_.max_tilt_deg) * kPi / 180.0;
    pitch_angle = clampValue(pitch_angle, -max_tilt, max_tilt);
    roll_angle = clampValue(roll_angle, -max_tilt, max_tilt);
    command.pitch_deg = pitch_angle * 180.0 / kPi;
    command.roll_deg = roll_angle * 180.0 / kPi;

    // Linear Betaflight ANGLE mapping: full stick deflection = pulse_tilt_deg
    // (equals FC `angle_limit` when rateprofile has rc_rate == srate, expo == 0).
    const double pulse_tilt
        = std::max(1.0, config_.pulse_tilt_deg) * kPi / 180.0;
    command.pitch_pulse = 1500.0
        + 500.0 * clampValue(pitch_angle / pulse_tilt, -1.0, 1.0);
    command.roll_pulse = 1500.0
        + 500.0 * clampValue(roll_angle / pulse_tilt, -1.0, 1.0);
    command.yaw_pulse = static_cast<double>(raw[3]);

    // Bumpless handoff when the vertical source switches between
    // VerticalKalmanFilter and OpenVINS Z fallback.
    if (have_z_source_ && prev_z_source_kalman_ != input.use_vertical_kalman
        && have_hold_z_) {
        hold_z_m_ += (input.position_z - prev_position_z_);
    }
    have_z_source_ = true;
    prev_z_source_kalman_ = input.use_vertical_kalman;
    prev_position_z_ = input.position_z;

    // Vertical control: VerticalKalmanFilter when healthy, else 6-DoF OpenVINS.
    command.vz_measured = vz_meas;
    const bool always_alt_hold = config_.stage != ControlStage::kFull;
    if (always_alt_hold) {
        if (!have_hold_z_) {
            hold_z_m_ = input.position_z;
            have_hold_z_ = true;
        }
        double vz_target = clampValue(
            config_.kp_height * (hold_z_m_ - input.position_z),
            -config_.max_climb_mps, config_.max_climb_mps);
        if (input.tof_valid && input.tof_height_m < config_.min_height_m) {
            const double floor_push = config_.kp_height
                * (config_.min_height_m - input.tof_height_m);
            vz_target = std::max(vz_target, std::min(floor_push, config_.max_climb_mps));
            if (hold_z_m_ < input.position_z + (config_.min_height_m - input.tof_height_m)) {
                hold_z_m_ = input.position_z + (config_.min_height_m - input.tof_height_m);
            }
        }
        command.vz_desired = vz_target;
        command.hold_height = true;
        command.hold_z = hold_z_m_;
    } else {
        // kFull stage: throttle stick outside deadband commands climb rate;
        // returning to center deadband brakes to rest then locks z_odom.
        if (throttle_stick != 0.0 || !config_.full_auto_alt_hold) {
            have_hold_z_ = false;
            vz_settle_s_ = 0.0;
            const double raw_vz_des = throttle_stick * config_.max_climb_mps;
            if (!have_v_slew_) {
                vz_des_slew_ = raw_vz_des;
                have_v_slew_ = true;
            } else {
                vz_des_slew_ = slewTowards(vz_des_slew_, raw_vz_des,
                    config_.vertical_slew_mps2, dt);
            }
            command.vz_desired = vz_des_slew_;
            command.hold_height = false;
            command.hold_z = input.position_z;
        } else {
            if (!have_hold_z_) {
                vz_des_slew_ = slewTowards(vz_des_slew_, 0.0,
                    config_.vertical_slew_mps2, dt);
                vz_settle_s_ += dt;
                if (std::fabs(vz_meas) <= config_.alt_lock_vz_mps
                    || vz_settle_s_ >= config_.alt_lock_timeout_s) {
                    hold_z_m_ = input.position_z;
                    have_hold_z_ = true;
                    vz_des_slew_ = 0.0;
                }
            }
            if (have_hold_z_) {
                command.vz_desired = clampValue(
                    config_.kp_height * (hold_z_m_ - input.position_z),
                    -config_.max_climb_mps, config_.max_climb_mps);
                command.hold_height = true;
                command.hold_z = hold_z_m_;
            } else {
                command.vz_desired = vz_des_slew_;
                command.hold_height = false;
                command.hold_z = input.position_z;
            }
        }

        if (input.tof_valid && input.tof_height_m < config_.min_height_m
            && command.vz_desired < 0.0) {
            command.vz_desired = 0.0;
        }
    }

    const double cos_tilt = std::cos(pitch_angle) * std::cos(roll_angle);
    const double ez = command.vz_desired - command.vz_measured;
    command.throttle = verticalThrottle(ez, dvz_filt_, cos_tilt, integrate, dt);
    return command;
}

VelocityController::Command VelocityController::holdCommand(
    const VelocityControllerInput& input, bool integrate)
{
    Command command;
    const auto raw = sanitizeChannels(input.raw_rc);
    command.roll_pulse = 1500.0;
    command.pitch_pulse = 1500.0;
    command.yaw_pulse = input.msp_valid ? static_cast<double>(raw[3]) : 1500.0;
    command.position_z = input.position_z;
    command.tof_valid = input.tof_valid;
    command.vx_world = input.velocity_world.x();
    command.vy_world = input.velocity_world.y();
    const double c = std::cos(input.yaw_rad);
    const double s = std::sin(input.yaw_rad);
    command.vx_heading = c * input.velocity_world.x() + s * input.velocity_world.y();
    command.vy_heading = s * input.velocity_world.x() - c * input.velocity_world.y();

    if (!input.tof_valid) {
        command.throttle = clampValue(
            config_.hover_throttle * vbat_scale_ + trim_z_,
            config_.throttle_min, config_.throttle_max);
        command.vz_desired = 0.0;
        command.vz_measured = 0.0;
        command.hold_height = false;
        command.hold_z = 0.0;
        return command;
    }

    if (!have_hold_tof_) {
        hold_tof_m_ = std::max(input.tof_height_m, config_.min_height_m);
        have_hold_tof_ = true;
    }
    command.vz_desired = clampValue(
        config_.kp_height * (hold_tof_m_ - input.tof_height_m),
        -config_.max_climb_mps, config_.max_climb_mps);
    command.vz_measured = tof_vz_;
    const double ez = command.vz_desired - command.vz_measured;
    const double dt = clampValue(input.dt_s, 0.0, 0.1);
    command.throttle = verticalThrottle(ez, 0.0, 1.0, integrate, dt);
    command.hold_height = true;
    command.hold_z = hold_tof_m_;
    return command;
}

VelocityControllerOutput VelocityController::update(
    const VelocityControllerInput& input)
{
    VelocityControllerOutput output;
    VelocityControllerInput effective = input;
    if (input.msp_valid) {
        last_raw_rc_ = sanitizeChannels(input.raw_rc);
        have_last_raw_rc_ = true;
    } else if (have_last_raw_rc_) {
        effective.raw_rc = last_raw_rc_;
    }

    const double dt = clampValue(input.dt_s, 0.001, 0.1);
    effective.dt_s = dt;
    updateVbatScale(effective, dt);
    output.vbat_v = have_vbat_filt_ ? vbat_filt_v_ : effective.vbat_v;
    output.vbat_scale = vbat_scale_;

    if (input.msp_valid) {
        last_raw_valid_s_ = input.now_s;
    }
    if (input.vio_valid) {
        last_vio_valid_s_ = input.now_s;
    }

    const bool armed = input.armed || config_.ignore_armed;
    if (!input.msp_active || !armed) {
        // Track steady airborne manual hover throttle for bumpless handoff.
        const bool airborne = (input.tof_valid && input.tof_height_m >= config_.min_height_m)
            || (!input.tof_valid && std::fabs(input.position_z) >= config_.min_height_m);
        if (config_.bumpless_throttle && armed && airborne && !input.msp_active
            && input.msp_valid && input.vio_valid
            && std::fabs(input.velocity_world.z()) < 0.20) {
            const double manual_thr = throttleFromPulse(effective.raw_rc[2]);
            if (manual_thr >= 0.30 && manual_thr <= 0.75) {
                if (!learned_hover_valid_) {
                    learned_hover_throttle_ = manual_thr;
                    learned_hover_valid_ = true;
                } else {
                    const double alpha = dt / (0.5 + dt);
                    learned_hover_throttle_
                        += alpha * (manual_thr - learned_hover_throttle_);
                }
            }
        } else if (!armed) {
            learned_hover_valid_ = false;
            learned_hover_throttle_ = config_.hover_throttle;
        }
        enterManual();
        output.mode = mode_;
        output.send_rc = false;
        output.channels = passthroughAux(effective.raw_rc);
        return output;
    }

    // Latch the full-stage throttle permission once the stick reaches center.
    if (config_.stage == ControlStage::kFull
        && config_.entry_throttle_deadband_us > 0.0
        && static_cast<double>(effective.raw_rc[2])
            >= 1500.0 - config_.entry_throttle_deadband_us) {
        throttle_permit_ = true;
    }

    const bool raw_timed_out = last_raw_valid_s_ < 0.0
        || (input.now_s - last_raw_valid_s_) > config_.raw_timeout_s;
    const bool vio_timed_out = last_vio_valid_s_ < 0.0
        || (!input.vio_valid
            && (input.now_s - last_vio_valid_s_) > config_.vio_timeout_s);

    updateTofVelocity(effective);

    switch (mode_) {
    case ControlMode::kManual:
        if (!raw_timed_out && !vio_timed_out) {
            mode_ = ControlMode::kWait;
            entry_start_s_ = input.now_s;
            have_entry_ = true;
            resetHorizontalState();
            resetVerticalState(false);
        }
        break;
    case ControlMode::kWait: {
        if (raw_timed_out || vio_timed_out) {
            mode_ = ControlMode::kManual;
            have_entry_ = false;
            break;
        }
        // During kWait the pilot is still flying manually (send_rc=false) while
        // MSP 243 is already active and valid — track steady airborne manual
        // throttle here for bumpless handoff into kRamp.
        const bool airborne_wait
            = (effective.tof_valid && effective.tof_height_m >= config_.min_height_m)
            || (!effective.tof_valid
                && std::fabs(effective.position_z) >= config_.min_height_m);
        if (config_.bumpless_throttle && airborne_wait && effective.msp_valid
            && effective.vio_valid
            && std::fabs(effective.velocity_world.z()) < 0.20) {
            const double manual_thr = throttleFromPulse(effective.raw_rc[2]);
            if (manual_thr >= 0.30 && manual_thr <= 0.75) {
                if (!learned_hover_valid_) {
                    learned_hover_throttle_ = manual_thr;
                    learned_hover_valid_ = true;
                } else {
                    const double alpha = dt / (0.25 + dt);
                    learned_hover_throttle_
                        += alpha * (manual_thr - learned_hover_throttle_);
                }
            }
        }
        const bool throttle_ok = config_.stage != ControlStage::kFull
            || config_.entry_throttle_deadband_us <= 0.0
            || throttle_permit_;
        if (throttle_ok && input.now_s - entry_start_s_ >= config_.entry_s) {
            mode_ = ControlMode::kRamp;
            ramp_start_s_ = input.now_s;
            have_entry_ = false;
            resetHorizontalState();
            resetVerticalState(false);
            if (config_.bumpless_throttle && learned_hover_valid_) {
                const double cap = std::max(0.0, config_.bumpless_trim_cap);
                trim_z_ = clampValue(
                    learned_hover_throttle_
                        - config_.hover_throttle * vbat_scale_,
                    -cap, cap);
            }
        }
        break;
    }
    case ControlMode::kRamp:
        if (raw_timed_out || vio_timed_out) {
            enterHold(effective);
        } else if (input.now_s - ramp_start_s_ >= config_.ramp_s) {
            mode_ = ControlMode::kVelocity;
        }
        break;
    case ControlMode::kVelocity:
        if (raw_timed_out || vio_timed_out) {
            enterHold(effective);
        }
        break;
    case ControlMode::kHold:
    case ControlMode::kTakeoff:
    case ControlMode::kLand:
        break;
    }

    output.mode = mode_;
    if (mode_ == ControlMode::kManual || mode_ == ControlMode::kWait) {
        output.send_rc = false;
        output.channels = passthroughAux(effective.raw_rc);
        return output;
    }

    auto fillOutput = [&](const Command& target) {
        output.yaw_rad = effective.yaw_rad;
        output.position_z = target.position_z;
        output.hold_z = target.hold_z;
        output.vx_world = target.vx_world;
        output.vy_world = target.vy_world;
        output.vx_heading = target.vx_heading;
        output.vy_heading = target.vy_heading;
        output.vx_desired = target.vx_desired;
        output.vy_desired = target.vy_desired;
        output.vz_desired = target.vz_desired;
        output.vz_measured = target.vz_measured;
        output.ax = target.ax;
        output.ay = target.ay;
        output.pitch_deg = target.pitch_deg;
        output.roll_deg = target.roll_deg;
        output.throttle = target.throttle;
        output.yaw_pulse = target.yaw_pulse;
        output.tof_valid = target.tof_valid;
        output.hold_height = target.hold_height;
    };

    if (mode_ == ControlMode::kRamp) {
        const auto target = normalCommand(effective, false);
        const double alpha = config_.ramp_s > 0.0
            ? clampValue((input.now_s - ramp_start_s_) / config_.ramp_s, 0.0, 1.0)
            : 1.0;
        output.channels = passthroughAux(effective.raw_rc);
        output.channels[0] = blendPulse(effective.raw_rc[0],
            static_cast<std::uint16_t>(std::llround(target.roll_pulse)), alpha);
        output.channels[1] = blendPulse(effective.raw_rc[1],
            static_cast<std::uint16_t>(std::llround(target.pitch_pulse)), alpha);
        output.channels[2] = blendPulse(effective.raw_rc[2],
            pulseFromThrottle(target.throttle), alpha);
        output.channels[3] = blendPulse(effective.raw_rc[3],
            static_cast<std::uint16_t>(std::llround(target.yaw_pulse)), alpha);
        output.send_rc = true;
        fillOutput(target);
        return output;
    }

    if (mode_ == ControlMode::kVelocity) {
        const auto target = normalCommand(effective, true);
        output.channels = passthroughAux(effective.raw_rc);
        output.channels[0] = static_cast<std::uint16_t>(
            std::llround(target.roll_pulse));
        output.channels[1] = static_cast<std::uint16_t>(
            std::llround(target.pitch_pulse));
        output.channels[2] = pulseFromThrottle(target.throttle);
        output.channels[3] = static_cast<std::uint16_t>(
            std::llround(target.yaw_pulse));
        output.send_rc = true;
        fillOutput(target);
        return output;
    }

    const auto target = holdCommand(effective, true);
    output.channels = passthroughAux(effective.raw_rc);
    output.channels[0] = 1500;
    output.channels[1] = 1500;
    output.channels[2] = pulseFromThrottle(target.throttle);
    output.channels[3] = static_cast<std::uint16_t>(std::llround(target.yaw_pulse));
    output.send_rc = true;
    fillOutput(target);
    return output;
}

} // namespace flyrat::pilot
