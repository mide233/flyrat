// SPDX-License-Identifier: MIT
//
// Unit tests for the velocity hold controller. The controller is pure maths and
// does not touch MSP or hardware, so the tests drive it with synthetic inputs.

#include "control/velocity_controller.hpp"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

using flyrat::pilot::ControlMode;
using flyrat::pilot::ControlStage;
using flyrat::pilot::VelocityController;
using flyrat::pilot::VelocityControllerConfig;
using flyrat::pilot::VelocityControllerInput;
using flyrat::pilot::VelocityControllerOutput;

int g_failures = 0;

void check(bool condition, const char* message)
{
    if (!condition) {
        std::printf("FAIL: %s\n", message);
        ++g_failures;
    }
}

void approx(double actual, double expected, double tolerance, const char* message)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance) {
        std::printf("FAIL: %s (actual %.6f, expected %.6f +/- %.6f)\n",
            message, actual, expected, tolerance);
        ++g_failures;
    }
}

VelocityControllerConfig configFor(ControlStage stage)
{
    VelocityControllerConfig config;
    config.stage = stage;
    return config;
}

struct Rig {
    explicit Rig(VelocityControllerConfig config = {})
        : controller(config)
    {
        input.dt_s = 0.05;
        input.msp_active = true;
        input.msp_valid = true;
        input.armed = true;
        input.vio_valid = true;
        input.yaw_rad = 0.0;
        input.velocity_world.setZero();
        input.tof_valid = true;
        input.tof_height_m = 1.0;
        input.corrected_vz = 0.0;
        input.vertical_valid = true;
        input.raw_rc.fill(1500);
    }

    VelocityControllerOutput step()
    {
        input.now_s = now_s;
        last = controller.update(input);
        now_s += input.dt_s;
        return last;
    }

    VelocityControllerOutput run(double seconds)
    {
        const int steps = static_cast<int>(std::lround(seconds / input.dt_s));
        for (int i = 0; i < steps; ++i) {
            step();
        }
        return last;
    }

    VelocityController controller;
    VelocityControllerInput input;
    VelocityControllerOutput last;
    double now_s = 0.0;
};

// Drives the state machine through WAIT and RAMP into VELOCITY.
VelocityControllerOutput enterVelocity(Rig& rig)
{
    rig.run(0.6);
    return rig.run(0.9);
}

void testIncrementalVerticalRemovesHoverThrottleBias()
{
    // 2026-11-22 flight: the aircraft sank 2.25 m -> 0.31 m over 40 s while the
    // pilot asked for zero climb rate. Throttle-to-climb gain measured on that
    // flight is about 3.96 m/s per unit throttle, and the battery sag acted
    // like a hover throttle 0.04 too high. A pure P loop settles at
    // bias/(kp*plant) = 0.16 m/s; the incremental law must drive it to zero.
    const double plant_gain = 3.96;
    const double hover_true = 0.575; // config says 0.535: 0.04 of sag
    const double tau = 0.5;

    VelocityControllerConfig config = configFor(ControlStage::kFull);
    config.vertical_incremental = true;
    config.ki_vertical = 0.06;
    Rig rig(config);
    enterVelocity(rig);

    double vz = 0.0;
    const int steps = static_cast<int>(40.0 / rig.input.dt_s);
    for (int i = 0; i < steps; ++i) {
        rig.input.tof_valid = true;
        rig.input.vertical_valid = true;
        rig.input.corrected_vz = vz;
        rig.input.velocity_world.z() = vz;
        rig.input.raw_rc[2] = 1500;
        const auto out = rig.step();
        const double vz_eq = plant_gain * (out.throttle - hover_true);
        vz += (vz_eq - vz) * rig.input.dt_s / tau;
    }
    check(std::fabs(vz) < 0.02,
        "incremental vertical law removes a hover throttle bias");
}

void testPositionalVerticalKeepsSteadySink()
{
    const double plant_gain = 3.96;
    const double hover_true = 0.575;
    const double tau = 0.5;

    VelocityControllerConfig config = configFor(ControlStage::kFull);
    config.vertical_incremental = false;
    config.ki_vertical = 0.0;
    Rig rig(config);
    enterVelocity(rig);

    double vz = 0.0;
    const int steps = static_cast<int>(40.0 / rig.input.dt_s);
    for (int i = 0; i < steps; ++i) {
        rig.input.tof_valid = true;
        rig.input.vertical_valid = true;
        rig.input.corrected_vz = vz;
        rig.input.velocity_world.z() = vz;
        rig.input.raw_rc[2] = 1500;
        const auto out = rig.step();
        const double vz_eq = plant_gain * (out.throttle - hover_true);
        vz += (vz_eq - vz) * rig.input.dt_s / tau;
    }
    check(vz < -0.05,
        "positional vertical law keeps the steady sink it cannot integrate out");
}

void testVerticalIntegratorFreezesWithoutToF()
{
    // Without an absolute height reference the climb rate comes from VIO only,
    // so a steady error must not keep winding the throttle.
    VelocityControllerConfig config = configFor(ControlStage::kFull);
    config.vertical_incremental = true;
    config.ki_vertical = 0.06;
    Rig rig(config);
    enterVelocity(rig);

    rig.input.tof_valid = false;
    rig.input.velocity_world.z() = -0.3;
    auto out = rig.run(10.0);
    const double bounded = 0.5 + config.kp_vertical * 0.3 + 0.02;
    check(out.throttle > 0.5, "no ToF still damps a descent");
    check(out.throttle < bounded,
        "no ToF freezes the vertical integrator instead of winding it up");
}

void testVerticalRateStepScalesWithKp()
{
    // 2026-11-26 tethered flight: a 1.5-2 Hz airframe mode showed up in both
    // the ToF and the VIO vertical velocity, and the rate term turned it into
    // +/-10 % throttle. The reaction to a velocity step must stay proportional
    // to kp_vertical, so lowering kp is what quiets that mode.
    for (const double kp : { 0.15, 0.25 }) {
        VelocityControllerConfig config = configFor(ControlStage::kFull);
        config.vertical_incremental = true;
        config.kp_vertical = kp;
        config.ki_vertical = 0.0;
        Rig rig(config);
        enterVelocity(rig);

        rig.input.corrected_vz = 0.0;
        rig.run(0.5);
        const double before = rig.last.throttle;
        rig.input.corrected_vz = -0.2; // a 0.2 m/s sink appears
        const double after = rig.step().throttle;
        approx(after - before, kp * 0.2, 1e-6,
            "vertical throttle step follows kp_vertical");
    }
}

void testManualAndDisarmed()
{
    {
        Rig rig;
        rig.input.msp_active = false;
        auto out = rig.step();
        check(out.mode == ControlMode::kManual, "msp inactive stays manual");
        check(!out.send_rc, "manual does not send RC");
        check(out.channels[0] == 1500 && out.channels[3] == 1500,
            "manual passes through raw sticks");
    }
    {
        Rig rig;
        rig.input.armed = false;
        auto out = rig.step();
        check(out.mode == ControlMode::kManual, "disarmed stays manual");
        check(!out.send_rc, "disarmed does not send RC");
    }
}

void testEntrySequence()
{
    Rig rig;
    auto out = rig.step();
    check(out.mode == ControlMode::kWait, "entry starts in wait");
    check(!out.send_rc, "wait does not send RC");

    out = rig.run(0.6);
    check(out.mode == ControlMode::kRamp, "entry reaches ramp");
    check(out.send_rc, "ramp sends RC");

    out = rig.run(0.9);
    check(out.mode == ControlMode::kVelocity, "entry reaches velocity");
    check(out.send_rc, "velocity sends RC");
}

void testFullEntryRequiresThrottleAtOrAboveCenter()
{
    Rig rig(configFor(ControlStage::kFull));
    rig.input.raw_rc[2] = 1000;

    auto out = rig.run(4.0);
    check(out.mode == ControlMode::kWait,
        "full entry never accepts a throttle that was never at or above center");
    check(!out.send_rc,
        "full entry does not override RC with a low throttle stick");

    rig.input.raw_rc[2] = 1500;
    out = rig.step();
    check(out.mode == ControlMode::kRamp,
        "full entry starts as soon as the stick has been at center");
    check(out.send_rc, "full ramp sends RC after the throttle permit latches");
}

void testFullEntryAcceptsThrottleAboveCenter()
{
    Rig rig(configFor(ControlStage::kFull));
    rig.input.raw_rc[2] = 1600;

    auto out = rig.run(0.6);
    check(out.mode == ControlMode::kRamp,
        "above-center throttle grants the permit");
}

void testThrottlePermitSurvivesDip()
{
    Rig rig(configFor(ControlStage::kFull));

    // One cycle at center latches the permission.
    auto out = rig.step();
    check(out.mode == ControlMode::kWait, "permit test starts in wait");

    // Dropping well below center afterwards must not revoke it.
    rig.input.raw_rc[2] = 1300;
    out = rig.run(0.6);
    check(out.mode == ControlMode::kRamp,
        "a dip below center does not revoke a latched permit");
}

void testThrottlePermitSurvivesEntryBounce()
{
    Rig rig(configFor(ControlStage::kFull));

    auto out = rig.step();
    check(out.mode == ControlMode::kWait, "bounce test starts in wait");

    // A VIO dropout bounces WAIT back to MANUAL while AUX4 stays high, then the
    // controller re-enters WAIT on its own. The permit must still be latched.
    rig.input.vio_valid = false;
    out = rig.run(0.5);
    check(out.mode == ControlMode::kManual, "loss bounces the entry to manual");
    rig.input.raw_rc[2] = 1200; // stick is now low
    rig.input.vio_valid = true;
    out = rig.run(0.6);
    check(out.mode == ControlMode::kRamp,
        "permit survives the manual bounce while the stick is low");
}

void testThrottlePermitClearsOnAuxLow()
{
    Rig rig(configFor(ControlStage::kFull));

    auto out = rig.step();
    check(out.mode == ControlMode::kWait, "clear test starts in wait");

    rig.input.msp_active = false;
    out = rig.run(0.2);
    check(out.mode == ControlMode::kManual, "AUX4 low returns to manual");

    rig.input.msp_active = true;
    rig.input.raw_rc[2] = 1000;
    out = rig.run(2.0);
    check(out.mode == ControlMode::kWait,
        "permit is forgotten once AUX4 was lowered");
}

void testFullEntryGateCanBeDisabled()
{
    VelocityControllerConfig config = configFor(ControlStage::kFull);
    config.entry_throttle_deadband_us = 0.0;
    Rig rig(config);
    rig.input.raw_rc[2] = 1000;

    auto out = rig.run(0.6);
    check(out.mode == ControlMode::kRamp,
        "disabled throttle gate enters ramp with low throttle");
}

void testAltEntryIgnoresThrottle()
{
    Rig rig(configFor(ControlStage::kAlt));
    rig.input.raw_rc[2] = 1000;

    auto out = rig.run(0.6);
    check(out.mode == ControlMode::kRamp,
        "alt entry does not require a centered throttle");
}

void testWaitToleratesSingleFrameVioDropout()
{
    Rig rig(configFor(ControlStage::kFull));

    auto out = rig.step();
    check(out.mode == ControlMode::kWait, "dropout test starts in wait");

    // The VIO drops 1-3 frames a few times a second in flight. That must not
    // bounce WAIT back to MANUAL any more; the tolerance is vio_timeout_s.
    rig.input.vio_valid = false;
    out = rig.run(0.1);
    check(out.mode == ControlMode::kWait,
        "a 0.1 s VIO dropout keeps the entry alive");
    rig.input.vio_valid = true;

    out = rig.run(0.6);
    check(out.mode == ControlMode::kRamp,
        "entry still completes after a short VIO dropout");
}

void testWaitAbortsOnSustainedVioLoss()
{
    Rig rig(configFor(ControlStage::kFull));

    auto out = rig.run(0.3);
    check(out.mode == ControlMode::kWait, "sustained loss test starts in wait");

    rig.input.vio_valid = false;
    out = rig.run(0.5);
    check(out.mode == ControlMode::kManual,
        "a 0.5 s VIO loss drops the entry back to manual");
}

void testHeadingFrameRotation()
{
    Rig rig(configFor(ControlStage::kFull));
    enterVelocity(rig);

    rig.input.yaw_rad = M_PI / 2.0;
    rig.input.velocity_world = Eigen::Vector3d(0.0, 1.0, 0.0);
    rig.input.raw_rc[0] = 1500;
    rig.input.raw_rc[1] = 1500;
    auto out = rig.step();

    // World +y at yaw 90 deg is the current nose direction: heading +x.
    approx(out.vx_heading, 1.0, 1e-9, "world y maps to heading x at 90 deg");
    approx(out.vy_heading, 0.0, 1e-9, "world y has no heading lateral component");
    approx(out.vx_desired, 0.0, 1e-9, "neutral pitch asks for zero forward speed");
    check(out.ax < 0.0, "positive measured forward speed produces a braking command");
}

void testLateralSignMatchesRollDirection()
{
    // Heading frame +y must point to the aircraft's right, because a Betaflight
    // positive roll command rolls right. A leftward drift (world +y at yaw 0)
    // must produce a right (positive) roll command; the inverted convention
    // closed the loop with positive feedback in the 2026-11-22 flight.
    VelocityControllerConfig config = configFor(ControlStage::kFull);
    Rig rig(config);
    rig.input.yaw_rad = 0.0;
    enterVelocity(rig);

    rig.input.velocity_world = Eigen::Vector3d(0.0, 1.0, 0.0); // drifting left
    auto out = rig.step();
    check(out.vy_heading < 0.0,
        "leftward world velocity is negative in the heading frame");
    check(out.ay > 0.0, "leftward drift asks for rightward acceleration");
    check(out.roll_deg > 0.0, "leftward drift asks for a right roll");

    // A right stick must ask for rightward motion, matching the same convention.
    rig.input.velocity_world = Eigen::Vector3d(0.0, 0.0, 0.0);
    rig.input.raw_rc[0] = 2000;
    out = rig.step();
    check(out.vy_desired > 0.0, "roll stick right asks for rightward speed");
    rig.input.raw_rc[0] = 1000;
    rig.input.velocity_world = Eigen::Vector3d(0.0, 0.0, 0.0);
    out = rig.step();
    check(out.vy_desired < 0.0, "roll stick left asks for leftward speed");
}

void testForwardStage()
{
    Rig rig(configFor(ControlStage::kForward));
    enterVelocity(rig);

    rig.input.raw_rc[0] = 2000; // roll right, must be ignored
    rig.input.raw_rc[1] = 2000; // pitch forward
    auto out = rig.step();

    approx(out.vx_desired, 1.0, 1e-9, "forward stage maps pitch to forward speed");
    approx(out.vy_desired, 0.0, 1e-9, "forward stage ignores roll speed");
    approx(out.roll_deg, 0.0, 0.25, "forward stage keeps roll level");
    check(out.pitch_deg > 0.0, "forward speed error produces forward tilt");
}

void testIncrementalSaturatesOnLargeErrors()
{
    VelocityControllerConfig config = configFor(ControlStage::kForward);
    Rig rig(config);
    enterVelocity(rig);

    // Full stick with a stationary airframe holds a 1 m/s error. The
    // incremental law keeps adding kp * de + ki * e * dt until the commanded
    // acceleration hits its clamp, so the tilt saturates instead of an
    // unbounded integral winding up.
    rig.input.raw_rc[1] = 2000;
    auto out = rig.run(5.0);
    const double saturated_tilt
        = std::atan2(config.max_accel_mps2, 9.81) * 180.0 / M_PI;
    approx(out.pitch_deg, saturated_tilt, 0.05,
        "incremental law saturates at the acceleration clamp");

    rig.input.raw_rc[1] = 1500;
    out = rig.run(1.0);
    check(std::fabs(out.pitch_deg) <= saturated_tilt + 1e-6,
        "releasing the stick cannot push the command past the clamp");
}

void testIncrementalAddsIntegralAuthority()
{
    VelocityControllerConfig config = configFor(ControlStage::kForward);
    Rig rig(config);
    enterVelocity(rig);

    // 0.2 m/s command: the incremental law must add authority on top of the
    // proportional term so a small steady-state drag can be removed.
    rig.input.raw_rc[1] = 1600; // 0.2 m/s forward command
    auto out = rig.run(2.0);
    const double proportional_tilt
        = std::atan2(0.8 * 0.2, 9.81) * 180.0 / M_PI;
    check(out.pitch_deg > proportional_tilt + 0.05,
        "incremental law accumulates integral authority");
}

void testPositionalLawStillAvailable()
{
    VelocityControllerConfig config = configFor(ControlStage::kForward);
    config.horizontal_incremental = false;
    config.ki_horizontal = 0.0;
    Rig rig(config);
    enterVelocity(rig);

    // The older positional law is kept for A/B comparisons: at ki = 0 it is
    // pure proportional control.
    rig.input.raw_rc[1] = 2000;
    auto out = rig.run(5.0);
    const double proportional_tilt
        = std::atan2(0.8 * 1.0, 9.81) * 180.0 / M_PI;
    approx(out.pitch_deg, proportional_tilt, 0.1,
        "positional law is proportional only at ki = 0");

    rig.input.raw_rc[1] = 1500;
    out = rig.run(3.0);
    approx(out.pitch_deg, 0.0, 0.05,
        "positional law levels out after stick release");
}

void testIncrementalNullsConstantBias()
{
    // The 2026-11-22 full-stage flight showed a constant lateral
    // acceleration bias of ~0.35 m/s^2 (2 deg of tilt reference error). A
    // proportional loop settles at bias / kp = 0.44 m/s of drift; the
    // incremental law must drive the velocity back to zero instead.
    VelocityControllerConfig config = configFor(ControlStage::kFull);
    Rig rig(config);
    enterVelocity(rig);

    // Work in physical units: `right` is positive, which is also the heading
    // frame's +y. At yaw 0 the world +y axis points left, so a rightward
    // velocity is stored as a negative world y.
    const double bias = 0.35;   // constant rightward disturbance, m/s2
    double vf = 0.0;
    double right = 0.0;
    double peak = 0.0;
    const int steps = static_cast<int>(40.0 / rig.input.dt_s);
    for (int i = 0; i < steps; ++i) {
        rig.input.velocity_world = Eigen::Vector3d(vf, -right, 0.0);
        const auto out = rig.step();
        vf += out.ax * rig.input.dt_s;
        right += (out.ay + bias) * rig.input.dt_s;
        if (std::fabs(right) > peak) {
            peak = std::fabs(right);
        }
    }

    check(std::fabs(right) < 0.08,
        "incremental law removes a constant lateral bias");
    check(peak < 0.35,
        "bias transient stays below the old proportional steady-state error");
}

void testPulseScaleDrivesFlightControllerAuthority()
{
    // The flight controller maps small stick deflections to almost no angle,
    // so a 5 deg command sent as 5/20 of the stick range produced about 1 deg
    // of bank in flight. `pulse_tilt_deg` decouples the stick scale from the
    // angle limit: the same 5 deg command now uses most of the stick range.
    VelocityControllerConfig config = configFor(ControlStage::kForward);
    config.max_accel_mps2 = 1.0;
    config.ki_horizontal = 0.0;
    config.horizontal_incremental = false;
    config.pulse_tilt_deg = 8.0;
    Rig rig(config);
    enterVelocity(rig);

    rig.input.raw_rc[1] = 2000; // 1 m/s error -> atan2(0.8, 9.81) = 4.66 deg
    auto out = rig.step();
    const double angle_deg = std::atan2(config.kp_horizontal, 9.80665) * 180.0 / M_PI;
    const double expected = 500.0 * angle_deg / 8.0;
    approx(static_cast<double>(out.channels[1]), 1500.0 + expected, 2.0,
        "pulse uses pulse_tilt_deg as its full-stick scale");

    // Above pulse_tilt_deg the pulse saturates instead of exceeding full stick.
    config.pulse_tilt_deg = 2.0;
    Rig saturated(config);
    enterVelocity(saturated);
    saturated.input.raw_rc[1] = 2000;
    out = saturated.step();
    approx(static_cast<double>(out.channels[1]), 2000.0, 0.5,
        "pulse saturates at full stick when the angle exceeds pulse_tilt_deg");
}

void testDefaultConfigUsesIncrementalIntegral()
{
    VelocityControllerConfig config = configFor(ControlStage::kForward);
    check(config.horizontal_incremental,
        "defaults use the incremental horizontal law");
    check(config.ki_horizontal > 0.0,
        "defaults ship with horizontal integral authority");

    Rig rig(config);
    enterVelocity(rig);
    rig.input.raw_rc[1] = 1600; // 0.2 m/s forward command
    auto out = rig.run(4.0);
    const double proportional_tilt
        = std::atan2(0.8 * 0.2, 9.81) * 180.0 / M_PI;
    check(out.pitch_deg > proportional_tilt + 0.05,
        "default gains accumulate integral authority");
}

void testAltStage()
{
    Rig rig(configFor(ControlStage::kAlt));
    enterVelocity(rig);

    rig.input.raw_rc[0] = 2000;
    rig.input.raw_rc[1] = 2000;
    rig.input.raw_rc[2] = 2000;
    auto out = rig.step();

    approx(out.vx_desired, 0.0, 1e-9, "alt stage ignores pitch speed");
    approx(out.vy_desired, 0.0, 1e-9, "alt stage ignores roll speed");
    approx(out.roll_deg, 0.0, 0.25, "alt stage keeps roll level");
    approx(out.pitch_deg, 0.0, 0.25, "alt stage keeps pitch level");
    approx(out.throttle, 0.5, 0.02, "alt stage holds captured height");
}

void testFullStageVertical()
{
    Rig rig(configFor(ControlStage::kFull));
    enterVelocity(rig);

    rig.input.raw_rc[2] = 2000;
    auto out = rig.step();
    approx(out.vz_desired, 0.8, 1e-9, "full stage maps throttle to climb rate");
    check(out.throttle > 0.5, "positive climb rate adds throttle");

    rig.input.raw_rc[2] = 1000;
    out = rig.step();
    approx(out.vz_desired, -0.8, 1e-9, "full stage maps low throttle to descent");
    check(out.throttle < 0.5, "negative climb rate reduces throttle");
}

void testMinimumHeightBlocksDescent()
{
    Rig rig(configFor(ControlStage::kFull));
    enterVelocity(rig);

    rig.input.tof_height_m = 0.1;
    rig.input.corrected_vz = 0.0;
    rig.input.raw_rc[2] = 1000;
    auto out = rig.step();

    approx(out.vz_desired, 0.0, 1e-9, "descent is blocked below minimum height");
    approx(out.throttle, 0.5, 0.02, "blocked descent falls back to hover throttle");
}

void testTofInvalidUsesWorldVerticalVelocity()
{
    Rig rig(configFor(ControlStage::kFull));
    enterVelocity(rig);

    rig.input.tof_valid = false;
    rig.input.velocity_world.z() = -0.5;
    rig.input.raw_rc[2] = 1500;
    auto out = rig.step();

    approx(out.vz_measured, -0.5, 1e-9, "ToF invalid uses world z velocity");
    check(out.throttle > 0.5, "descending without ToF adds throttle");
}

void testAltWithoutTofUsesWorldVerticalVelocity()
{
    Rig rig(configFor(ControlStage::kAlt));
    enterVelocity(rig);

    rig.input.tof_valid = false;
    rig.input.velocity_world.z() = -0.5;
    auto out = rig.step();

    approx(out.vz_measured, -0.5, 1e-9, "alt stage without ToF uses world z velocity");
    check(out.throttle > 0.5, "alt stage damps descent without ToF");
}

void testVioTimeoutLatchesHold()
{
    Rig rig(configFor(ControlStage::kFull));
    enterVelocity(rig);

    rig.input.vio_valid = false;
    auto out = rig.step();
    for (int i = 0; i < 5; ++i) {
        out = rig.step();
    }

    check(out.mode == ControlMode::kHold, "VIO timeout enters hold");
    check(out.send_rc, "hold keeps overriding RC");
    check(rig.controller.latched(), "VIO timeout latches hold");
    check(out.channels[0] == 1500 && out.channels[1] == 1500,
        "hold levels roll and pitch");
    check(out.channels[3] == 1500, "hold commands zero yaw rate");
    approx(out.throttle, 0.5, 0.02, "hold keeps ToF height with hover throttle");

    rig.input.vio_valid = true;
    out = rig.step();
    check(out.mode == ControlMode::kHold, "VIO recovery does not clear latch");
    check(rig.controller.latched(), "latch survives VIO recovery");

    rig.input.msp_active = false;
    out = rig.step();
    check(out.mode == ControlMode::kManual, "switch off clears hold");
    check(!out.send_rc, "switch off stops override");
}

void testRawTimeoutLatchesHold()
{
    Rig rig(configFor(ControlStage::kFull));
    enterVelocity(rig);

    rig.input.msp_valid = false;
    auto out = rig.step();
    for (int i = 0; i < 3; ++i) {
        out = rig.step();
    }

    check(out.mode == ControlMode::kHold, "raw timeout enters hold");
    check(rig.controller.latched(), "raw timeout latches hold");
}

void testHoldWithoutTofUsesHover()
{
    Rig rig(configFor(ControlStage::kFull));
    enterVelocity(rig);

    rig.input.vio_valid = false;
    for (int i = 0; i < 5; ++i) {
        rig.step();
    }
    check(rig.controller.latched(), "hold is active before ToF loss");

    rig.input.tof_valid = false;
    auto out = rig.step();
    check(out.mode == ControlMode::kHold, "hold survives ToF loss");
    approx(out.throttle, 0.5, 0.02, "hold without ToF uses hover throttle");
    check(out.channels[2] == 1500, "hold without ToF sends hover throttle pulse");
}

void testAuxPassthrough()
{
    Rig rig(configFor(ControlStage::kFull));
    enterVelocity(rig);

    rig.input.raw_rc[4] = 2000;
    rig.input.raw_rc[14] = 1000;
    auto out = rig.step();
    check(out.channels[4] == 2000, "AUX1 is passed through");
    check(out.channels[14] == 1000, "AUX11 is passed through");
}

void testRampBlendsFromRaw()
{
    Rig rig(configFor(ControlStage::kFull));
    rig.input.raw_rc[1] = 2000; // user already commands forward

    auto out = rig.step();
    check(out.mode == ControlMode::kWait, "ramp test starts in wait");
    for (int i = 0; i < 60 && out.mode != ControlMode::kRamp; ++i) {
        out = rig.step();
    }
    check(out.mode == ControlMode::kRamp, "ramp test reaches ramp");
    check(out.channels[1] == 2000, "ramp starts from the raw stick");

    out = rig.run(0.3);
    check(out.mode == ControlMode::kRamp, "ramp is still active");
    check(out.channels[1] < 2000 && out.channels[1] > 1500,
        "ramp blends raw stick toward the controller command");
}

} // namespace

int main()
{
    testIncrementalVerticalRemovesHoverThrottleBias();
    testPositionalVerticalKeepsSteadySink();
    testVerticalIntegratorFreezesWithoutToF();
    testVerticalRateStepScalesWithKp();
    testManualAndDisarmed();
    testEntrySequence();
    testFullEntryRequiresThrottleAtOrAboveCenter();
    testFullEntryAcceptsThrottleAboveCenter();
    testThrottlePermitSurvivesDip();
    testThrottlePermitSurvivesEntryBounce();
    testThrottlePermitClearsOnAuxLow();
    testWaitToleratesSingleFrameVioDropout();
    testWaitAbortsOnSustainedVioLoss();
    testFullEntryGateCanBeDisabled();
    testAltEntryIgnoresThrottle();
    testHeadingFrameRotation();
    testLateralSignMatchesRollDirection();
    testForwardStage();
    testIncrementalSaturatesOnLargeErrors();
    testIncrementalAddsIntegralAuthority();
    testDefaultConfigUsesIncrementalIntegral();
    testIncrementalNullsConstantBias();
    testPulseScaleDrivesFlightControllerAuthority();
    testPositionalLawStillAvailable();
    testAltStage();
    testFullStageVertical();
    testMinimumHeightBlocksDescent();
    testTofInvalidUsesWorldVerticalVelocity();
    testAltWithoutTofUsesWorldVerticalVelocity();
    testVioTimeoutLatchesHold();
    testRawTimeoutLatchesHold();
    testHoldWithoutTofUsesHover();
    testAuxPassthrough();
    testRampBlendsFromRaw();

    if (g_failures == 0) {
        std::printf("velocity controller tests passed\n");
        return 0;
    }
    std::printf("%d velocity controller test(s) failed\n", g_failures);
    return 1;
}
