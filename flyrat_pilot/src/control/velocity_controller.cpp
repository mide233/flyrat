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

double stickFromPulse(std::uint16_t pulse)
{
    return clampValue((static_cast<double>(sanitizePulse(pulse)) - 1500.0) / 500.0,
        -1.0, 1.0);
}

std::uint16_t pulseFromThrottle(double throttle)
{
    return static_cast<std::uint16_t>(
        std::llround(1000.0 + 1000.0 * clampValue(throttle, 0.0, 1.0)));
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
    }
    return "unknown";
}

VelocityController::VelocityController(VelocityControllerConfig config)
    : config_(config)
{
    if (config_.hover_throttle <= 0.0 || config_.hover_throttle >= 1.0) {
        throw std::invalid_argument("hover throttle must be in (0, 1)");
    }
    if (config_.max_speed_mps < 0.0 || config_.max_climb_mps < 0.0
        || config_.max_accel_mps2 <= 0.0 || config_.max_tilt_deg <= 0.0) {
        throw std::invalid_argument("invalid velocity controller limits");
    }
    if (config_.kp_horizontal < 0.0 || config_.ki_horizontal < 0.0
        || config_.kp_vertical < 0.0 || config_.ki_vertical < 0.0
        || config_.kp_height < 0.0) {
        throw std::invalid_argument("velocity controller gains must be non-negative");
    }
    if (config_.entry_throttle_deadband_us < 0.0) {
        throw std::invalid_argument("entry throttle deadband must be non-negative");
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
    ix_ = 0.0;
    iy_ = 0.0;
    iz_ = 0.0;
    a_cmd_x_ = 0.0;
    a_cmd_y_ = 0.0;
    e_prev_x_ = 0.0;
    e_prev_y_ = 0.0;
    have_hold_height_ = false;
    hold_height_m_ = 0.0;
    have_last_tof_ = false;
    last_tof_height_m_ = 0.0;
    tof_vz_ = 0.0;
    previous_tof_valid_ = false;
    have_last_raw_rc_ = false;
    last_raw_rc_.fill(1500);
}

void VelocityController::resetHorizontalIntegrators()
{
    ix_ = 0.0;
    iy_ = 0.0;
    a_cmd_x_ = 0.0;
    a_cmd_y_ = 0.0;
    e_prev_x_ = 0.0;
    e_prev_y_ = 0.0;
}

void VelocityController::resetVerticalIntegrator()
{
    iz_ = 0.0;
    t_cmd_z_ = 0.0;
    e_prev_z_ = 0.0;
}

double VelocityController::verticalThrottle(double ez, bool integrate,
    bool frozen, double dt)
{
    const double low = config_.throttle_min - config_.hover_throttle;
    const double high = config_.throttle_max - config_.hover_throttle;
    if (config_.vertical_incremental) {
        if (integrate && dt > 0.0) {
            // `frozen` disables only the integral accumulation: without an
            // absolute vertical reference a steady error must not keep winding
            // the throttle, but the proportional response to a *change* in the
            // error still applies.
            t_cmd_z_ += config_.kp_vertical * (ez - e_prev_z_);
            if (!frozen) {
                t_cmd_z_ += config_.ki_vertical * ez * dt;
            }
            t_cmd_z_ = clampValue(t_cmd_z_, low, high);
        } else {
            // Wait/ramp: follow the proportional law so the engage transient is
            // continuous with the first integrating cycle.
            t_cmd_z_ = clampValue(config_.kp_vertical * ez, low, high);
        }
        e_prev_z_ = ez;
        return clampValue(config_.hover_throttle + t_cmd_z_,
            config_.throttle_min, config_.throttle_max);
    }

    if (integrate && !frozen && dt > 0.0 && config_.ki_vertical > 0.0) {
        iz_ += ez * dt;
        iz_ = clampValue(iz_, -config_.vertical_integral_limit,
            config_.vertical_integral_limit);
    }
    return clampValue(config_.hover_throttle + config_.kp_vertical * ez
            + config_.ki_vertical * iz_,
        config_.throttle_min, config_.throttle_max);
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
            // Re-capture the height after a ToF dropout instead of jumping back
            // to a stale target.
            have_hold_height_ = false;
            have_last_tof_ = false;
            tof_vz_ = 0.0;
        }
        if (have_last_tof_ && input.dt_s > 1e-4) {
            const double raw_vz = clampValue(
                (input.tof_height_m - last_tof_height_m_) / input.dt_s, -2.0, 2.0);
            const double tau = std::max(0.0, config_.height_vz_lpf_s);
            const double alpha = tau > 0.0 ? input.dt_s / (tau + input.dt_s) : 1.0;
            tof_vz_ += alpha * (raw_vz - tof_vz_);
        }
        last_tof_height_m_ = input.tof_height_m;
        have_last_tof_ = true;
    } else {
        have_last_tof_ = false;
        tof_vz_ = 0.0;
    }
    previous_tof_valid_ = input.tof_valid;
}

void VelocityController::enterManual()
{
    mode_ = ControlMode::kManual;
    latched_ = false;
    have_entry_ = false;
    // AUX4 went low (or the FC disarmed): the next takeover must earn the
    // throttle permission again.
    throttle_permit_ = false;
    resetHorizontalIntegrators();
    resetVerticalIntegrator();
    have_hold_height_ = false;
    have_last_tof_ = false;
    tof_vz_ = 0.0;
    previous_tof_valid_ = false;
}

void VelocityController::enterHold(const VelocityControllerInput& input)
{
    mode_ = ControlMode::kHold;
    latched_ = true;
    have_entry_ = false;
    // The takeover is still on: keep the throttle permission latched.
    resetHorizontalIntegrators();
    resetVerticalIntegrator();
    have_hold_height_ = false;
    have_last_tof_ = false;
    tof_vz_ = 0.0;
    if (input.tof_valid) {
        have_hold_height_ = true;
        hold_height_m_ = std::max(input.tof_height_m, config_.min_height_m);
    }
}

VelocityController::Command VelocityController::normalCommand(
    const VelocityControllerInput& input, bool integrate)
{
    Command command;
    const auto raw = sanitizeChannels(input.raw_rc);
    const double roll_stick = stickFromPulse(raw[0]);
    const double pitch_stick = stickFromPulse(raw[1]);
    const double throttle_stick = stickFromPulse(raw[2]);

    command.vx_world = input.velocity_world.x();
    command.vy_world = input.velocity_world.y();
    command.tof_valid = input.tof_valid;

    const double c = std::cos(input.yaw_rad);
    const double s = std::sin(input.yaw_rad);
    command.vx_heading = c * input.velocity_world.x() + s * input.velocity_world.y();
    // +y of the heading frame points to the aircraft's RIGHT, matching the
    // sign of a Betaflight roll command. With the opposite convention the
    // lateral loop closed with positive feedback and drove the drift instead
    // of correcting it.
    command.vy_heading = s * input.velocity_world.x() - c * input.velocity_world.y();

    switch (config_.stage) {
    case ControlStage::kAlt:
        command.vx_desired = 0.0;
        command.vy_desired = 0.0;
        break;
    case ControlStage::kForward:
        command.vx_desired = pitch_stick * config_.max_speed_mps;
        command.vy_desired = 0.0;
        break;
    case ControlStage::kFull:
        command.vx_desired = pitch_stick * config_.max_speed_mps;
        command.vy_desired = roll_stick * config_.max_speed_mps;
        break;
    }

    double ex = command.vx_desired - command.vx_heading;
    double ey = command.vy_desired - command.vy_heading;
    if (config_.stage == ControlStage::kAlt) {
        ex = 0.0;
        ey = 0.0;
        resetHorizontalIntegrators();
    } else if (config_.stage == ControlStage::kForward) {
        ey = 0.0;
        iy_ = 0.0;
    }

    const double dt = clampValue(input.dt_s, 0.0, 0.1);

    if (config_.horizontal_incremental) {
        // Velocity-form PID: accumulate the commanded acceleration instead of
        // a separate integral of the error. The clamp on a_cmd is the
        // anti-windup, and a constant bias is removed by the ki * e * dt term
        // without the conditional-integration gate that froze the positional
        // integrator whenever |e| exceeded 0.25 m/s.
        if (integrate && dt > 0.0) {
            a_cmd_x_ += config_.kp_horizontal * (ex - e_prev_x_) +
                        config_.ki_horizontal * ex * dt;
            a_cmd_y_ += config_.kp_horizontal * (ey - e_prev_y_) +
                        config_.ki_horizontal * ey * dt;
            a_cmd_x_ = clampValue(a_cmd_x_, -config_.max_accel_mps2,
                                  config_.max_accel_mps2);
            a_cmd_y_ = clampValue(a_cmd_y_, -config_.max_accel_mps2,
                                  config_.max_accel_mps2);
        } else {
            // Wait/ramp: follow the proportional law so the engage transient
            // is continuous with the first integrating cycle.
            a_cmd_x_ = clampValue(config_.kp_horizontal * ex,
                                  -config_.max_accel_mps2,
                                  config_.max_accel_mps2);
            a_cmd_y_ = clampValue(config_.kp_horizontal * ey,
                                  -config_.max_accel_mps2,
                                  config_.max_accel_mps2);
        }
        e_prev_x_ = ex;
        e_prev_y_ = ey;
        command.ax = a_cmd_x_;
        command.ay = a_cmd_y_;
    } else {
        if (integrate && dt > 0.0 && config_.ki_horizontal > 0.0) {
            // Conditional integration: skip large errors.
            if (std::fabs(ex) < config_.horizontal_integral_error_mps) {
                ix_ += ex * dt;
                ix_ = clampValue(ix_, -config_.horizontal_integral_limit,
                                 config_.horizontal_integral_limit);
            }
            if (std::fabs(ey) < config_.horizontal_integral_error_mps) {
                iy_ += ey * dt;
                iy_ = clampValue(iy_, -config_.horizontal_integral_limit,
                                 config_.horizontal_integral_limit);
            }
        }

        command.ax = config_.kp_horizontal * ex + config_.ki_horizontal * ix_;
        command.ay = config_.kp_horizontal * ey + config_.ki_horizontal * iy_;
        command.ax = clampValue(command.ax, -config_.max_accel_mps2,
                                config_.max_accel_mps2);
        command.ay = clampValue(command.ay, -config_.max_accel_mps2,
                                config_.max_accel_mps2);
    }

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
    // The pulse scale is its own parameter: sending `angle / pulse_tilt` of the
    // stick range multiplies the authority we actually get from the FC without
    // changing the angle the controller reasons about.
    const double pulse_tilt
        = std::max(1.0, config_.pulse_tilt_deg) * kPi / 180.0;
    command.pitch_pulse = 1500.0
        + 500.0 * clampValue(pitch_angle / pulse_tilt, -1.0, 1.0);
    command.roll_pulse = 1500.0
        + 500.0 * clampValue(roll_angle / pulse_tilt, -1.0, 1.0);
    command.yaw_pulse = static_cast<double>(raw[3]);

    const bool altitude_hold = config_.stage != ControlStage::kFull;
    if (altitude_hold) {
        if (!input.tof_valid) {
            // No absolute height: damp vertical velocity with VIO if it is
            // still fresh, otherwise fall back to a fixed hover throttle.
            command.vz_desired = 0.0;
            command.tof_valid = false;
            command.hold_height = false;
            if (input.vio_valid) {
                command.vz_measured = input.velocity_world.z();
                const double ez = command.vz_desired - command.vz_measured;
                command.throttle = verticalThrottle(ez, integrate, true, dt);
            } else {
                command.vz_measured = 0.0;
                command.throttle = config_.hover_throttle;
                resetVerticalIntegrator();
            }
        } else {
            if (!have_hold_height_) {
                hold_height_m_ = std::max(input.tof_height_m, config_.min_height_m);
                have_hold_height_ = true;
            }
            command.vz_desired = clampValue(
                config_.kp_height * (hold_height_m_ - input.tof_height_m),
                -config_.max_climb_mps, config_.max_climb_mps);
            command.vz_measured = input.vertical_valid ? input.corrected_vz : tof_vz_;
            const double ez = command.vz_desired - command.vz_measured;
            command.throttle = verticalThrottle(ez, integrate, false, dt);
            command.tof_valid = true;
            command.hold_height = true;
        }
    } else {
        command.vz_desired = throttle_stick * config_.max_climb_mps;
        if (input.tof_valid && input.tof_height_m < config_.min_height_m
            && command.vz_desired < 0.0) {
            command.vz_desired = 0.0;
        }
        if (input.tof_valid) {
            command.vz_measured = input.vertical_valid ? input.corrected_vz : tof_vz_;
        } else {
            command.vz_measured = input.velocity_world.z();
        }
        const double ez = command.vz_desired - command.vz_measured;
        // Freeze the vertical integrator without an absolute height reference,
        // so a VIO-only climb rate cannot wind the throttle up or down.
        command.throttle = verticalThrottle(ez, integrate, !input.tof_valid, dt);
        command.tof_valid = input.tof_valid;
        command.hold_height = false;
    }
    return command;
}

VelocityController::Command VelocityController::holdCommand(
    const VelocityControllerInput& input, bool integrate)
{
    Command command;
    command.roll_pulse = 1500.0;
    command.pitch_pulse = 1500.0;
    command.yaw_pulse = 1500.0;
    command.tof_valid = input.tof_valid;
    command.vx_world = input.velocity_world.x();
    command.vy_world = input.velocity_world.y();
    const double c = std::cos(input.yaw_rad);
    const double s = std::sin(input.yaw_rad);
    command.vx_heading = c * input.velocity_world.x() + s * input.velocity_world.y();
    command.vy_heading = s * input.velocity_world.x() - c * input.velocity_world.y();

    if (!input.tof_valid) {
        command.throttle = config_.hover_throttle;
        command.vz_desired = 0.0;
        command.vz_measured = 0.0;
        command.hold_height = false;
        resetVerticalIntegrator();
        return command;
    }

    if (!have_hold_height_) {
        hold_height_m_ = std::max(input.tof_height_m, config_.min_height_m);
        have_hold_height_ = true;
    }
    command.vz_desired = clampValue(
        config_.kp_height * (hold_height_m_ - input.tof_height_m),
        -config_.max_climb_mps, config_.max_climb_mps);
    command.vz_measured = tof_vz_;
    const double ez = command.vz_desired - command.vz_measured;
    const double dt = clampValue(input.dt_s, 0.0, 0.1);
    command.throttle = verticalThrottle(ez, integrate, false, dt);
    command.hold_height = true;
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

    if (input.msp_valid) {
        last_raw_valid_s_ = input.now_s;
    }
    if (input.vio_valid) {
        last_vio_valid_s_ = input.now_s;
    }

    const bool armed = input.armed || config_.ignore_armed;
    if (!input.msp_active || !armed) {
        enterManual();
        output.mode = mode_;
        output.send_rc = false;
        output.channels = passthroughAux(effective.raw_rc);
        return output;
    }

    // Latch the full-stage throttle permission as soon as the stick is seen at
    // or above center while the takeover is enabled. AUX4 high is required to
    // get here, and enterManual() clears it when AUX4 goes low or the FC
    // disarms, so the permission survives VIO dropouts and later stick dips.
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
        // Same freshness tolerance as velocity mode (raw_timeout_s /
        // vio_timeout_s) instead of demanding a valid frame on this very cycle.
        if (!raw_timed_out && !vio_timed_out) {
            mode_ = ControlMode::kWait;
            entry_start_s_ = input.now_s;
            have_entry_ = true;
            resetHorizontalIntegrators();
            resetVerticalIntegrator();
            have_hold_height_ = false;
        }
        break;
    case ControlMode::kWait: {
        // A single invalid frame must not abort the entry: in flight the VIO
        // drops 1-3 frames a few times per second, which used to bounce this
        // state back to manual over and over. Match velocity mode's tolerance.
        if (raw_timed_out || vio_timed_out) {
            mode_ = ControlMode::kManual;
            have_entry_ = false;
            break;
        }
        // In full mode the throttle stick is a climb-rate command, so the
        // aircraft must not be taken over while the stick has never been at or
        // above center. The permission is latched (see update()) and survives a
        // later dip or a lost VIO frame, so this only waits for the first time
        // the stick reaches center.
        const bool throttle_ok = config_.stage != ControlStage::kFull
            || config_.entry_throttle_deadband_us <= 0.0
            || throttle_permit_;
        if (throttle_ok && input.now_s - entry_start_s_ >= config_.entry_s) {
            mode_ = ControlMode::kRamp;
            ramp_start_s_ = input.now_s;
            have_entry_ = false;
            resetHorizontalIntegrators();
            resetVerticalIntegrator();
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
        // Latched until AUX4 is switched off or the flight controller disarms.
        break;
    }

    output.mode = mode_;
    if (mode_ == ControlMode::kManual || mode_ == ControlMode::kWait) {
        output.send_rc = false;
        output.channels = passthroughAux(effective.raw_rc);
        return output;
    }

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
        output.yaw_rad = effective.yaw_rad;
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
        output.yaw_rad = effective.yaw_rad;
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
        return output;
    }

    const auto target = holdCommand(effective, true);
    output.channels = passthroughAux(effective.raw_rc);
    output.channels[0] = 1500;
    output.channels[1] = 1500;
    output.channels[2] = pulseFromThrottle(target.throttle);
    output.channels[3] = 1500;
    output.send_rc = true;
    output.yaw_rad = effective.yaw_rad;
    output.vx_world = target.vx_world;
    output.vy_world = target.vy_world;
    output.vx_heading = target.vx_heading;
    output.vy_heading = target.vy_heading;
    output.vx_desired = 0.0;
    output.vy_desired = 0.0;
    output.vz_desired = target.vz_desired;
    output.vz_measured = target.vz_measured;
    output.ax = 0.0;
    output.ay = 0.0;
    output.pitch_deg = 0.0;
    output.roll_deg = 0.0;
    output.throttle = target.throttle;
    output.yaw_pulse = 1500.0;
    output.tof_valid = target.tof_valid;
    output.hold_height = target.hold_height;
    return output;
}

} // namespace flyrat::pilot
