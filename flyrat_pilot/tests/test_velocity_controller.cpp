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

void testFullEntryRequiresCenteredThrottle()
{
    Rig rig(configFor(ControlStage::kFull));
    rig.input.raw_rc[2] = 1000;

    auto out = rig.run(1.2);
    check(out.mode == ControlMode::kWait,
        "full entry waits for a centered throttle stick");
    check(!out.send_rc,
        "full entry does not override RC with a low throttle stick");

    rig.input.raw_rc[2] = 1500;
    out = rig.run(0.5);
    check(out.mode == ControlMode::kRamp,
        "full entry starts after the throttle returns to center");
    check(out.send_rc, "full ramp sends RC after throttle centers");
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

void testHorizontalIntegralIgnoresLargeErrors()
{
    VelocityControllerConfig config = configFor(ControlStage::kForward);
    config.ki_horizontal = 0.3; // exercised explicitly; shipped default is 0
    Rig rig(config);
    enterVelocity(rig);

    // Full stick, airframe stationary: the error stays at 1 m/s, far above the
    // conditional-integration threshold. The proportional term alone must set
    // the tilt, with no integral wind-up.
    rig.input.raw_rc[1] = 2000;
    auto out = rig.run(5.0);
    const double proportional_tilt
        = std::atan2(0.8 * 1.0, 9.81) * 180.0 / M_PI;
    approx(out.pitch_deg, proportional_tilt, 0.1,
        "large velocity error is corrected by the proportional term only");

    // Release with the airframe still stationary: the error returns to zero and
    // the airframe must level out instead of holding a wound-up tilt.
    rig.input.raw_rc[1] = 1500;
    out = rig.run(3.0);
    approx(out.pitch_deg, 0.0, 0.05, "no residual tilt after stick release");
}

void testHorizontalIntegralCorrectsSmallErrors()
{
    VelocityControllerConfig config = configFor(ControlStage::kForward);
    config.ki_horizontal = 0.3; // exercised explicitly; shipped default is 0
    Rig rig(config);
    enterVelocity(rig);

    // 0.2 m/s below the threshold: the integral must keep accumulating so it
    // can remove a small steady-state drag error.
    rig.input.raw_rc[1] = 1600; // 0.2 m/s forward command
    auto out = rig.run(2.0);
    const double proportional_tilt
        = std::atan2(0.8 * 0.2, 9.81) * 180.0 / M_PI;
    check(out.pitch_deg > proportional_tilt + 0.05,
        "small velocity error accumulates integral authority");
}

void testDefaultConfigHasNoIntegral()
{
    VelocityControllerConfig config = configFor(ControlStage::kForward);
    check(config.ki_horizontal == 0.0 && config.ki_vertical == 0.0,
        "default gains ship without integral action");

    Rig rig(config);
    enterVelocity(rig);

    // A small command error would normally build integral authority; with the
    // shipped gains the tilt must stay exactly proportional no matter how long
    // the error persists.
    rig.input.raw_rc[1] = 1600; // 0.2 m/s forward command
    auto out = rig.run(4.0);
    const double proportional_tilt = std::atan2(0.8 * 0.2, 9.81) * 180.0 / M_PI;
    approx(out.pitch_deg, proportional_tilt, 0.02,
        "default gains apply no integral authority");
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
    for (int i = 0; i < 20 && out.mode != ControlMode::kRamp; ++i) {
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
    testManualAndDisarmed();
    testEntrySequence();
    testFullEntryRequiresCenteredThrottle();
    testFullEntryGateCanBeDisabled();
    testAltEntryIgnoresThrottle();
    testHeadingFrameRotation();
    testForwardStage();
    testHorizontalIntegralIgnoresLargeErrors();
    testHorizontalIntegralCorrectsSmallErrors();
    testDefaultConfigHasNoIntegral();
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
