// SPDX-License-Identifier: MIT
//
// Unit and closed-loop plant simulation tests for the refactored
// VelocityController (BETAFPV CUBE G4 linear ANGLE + 6-DoF OpenVINS).

#include "control/velocity_controller.hpp"
#include "flyrat/estimation/imu_predictor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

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
        input.dt_s = 0.02; // 50 Hz control loop
        input.msp_active = true;
        input.msp_valid = true;
        input.armed = true;
        input.vio_valid = true;
        input.vio_stamp_s = 0.0;
        input.yaw_rad = 0.0;
        input.position_z = 1.0;
        input.velocity_world.setZero();
        input.tof_valid = true;
        input.tof_stamp_s = 0.0;
        input.tof_height_m = 1.0;
        input.corrected_vz = 0.0;
        input.vertical_valid = true;
        input.raw_rc.fill(1500);
    }

    VelocityControllerOutput step()
    {
        input.now_s = now_s;
        if (auto_stamp_sensors) {
            input.vio_stamp_s = now_s;
            input.tof_stamp_s = now_s;
        }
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
    bool auto_stamp_sensors = true;
};

VelocityControllerOutput enterVelocity(Rig& rig)
{
    rig.run(0.55);
    return rig.run(0.85);
}

void testManualAndDisarmed()
{
    Rig rig(configFor(ControlStage::kFull));
    rig.input.msp_active = false;
    auto out = rig.step();
    check(out.mode == ControlMode::kManual, "AUX4 low stays in manual");
    check(!out.send_rc, "manual does not transmit RC");

    rig.input.msp_active = true;
    rig.input.armed = false;
    out = rig.step();
    check(out.mode == ControlMode::kManual, "disarmed stays in manual");
    check(!out.send_rc, "disarmed does not transmit RC");

    VelocityControllerConfig ignore_cfg = configFor(ControlStage::kAlt);
    ignore_cfg.ignore_armed = true;
    Rig bench(ignore_cfg);
    bench.input.armed = false;
    out = enterVelocity(bench);
    check(out.mode == ControlMode::kVelocity, "ignore_armed allows bench HIL");
}

void testEntrySequenceAndRamp()
{
    Rig rig(configFor(ControlStage::kAlt));
    rig.input.raw_rc[0] = 1700;
    rig.input.raw_rc[1] = 1300;
    rig.input.raw_rc[2] = 1600;
    rig.input.raw_rc[3] = 1620;

    auto out = rig.step();
    check(out.mode == ControlMode::kWait, "first valid tick enters WAIT");
    check(!out.send_rc, "WAIT does not transmit RC");

    out = rig.run(0.52);
    check(out.mode == ControlMode::kRamp, "after entry_s enters RAMP");
    check(out.send_rc, "RAMP transmits RC");
    check(out.channels[0] > 1500 && out.channels[0] < 1700,
        "RAMP blends roll from raw stick toward 1500");

    out = rig.run(0.85);
    check(out.mode == ControlMode::kVelocity, "after ramp_s enters VELOCITY");
    check(out.channels[0] == 1500 && out.channels[1] == 1500,
        "alt stage holds level roll/pitch");
    check(out.channels[3] == 1620, "yaw passes through in alt stage");
}

void testFullEntryThrottleGate()
{
    Rig rig(configFor(ControlStage::kFull));
    rig.input.raw_rc[2] = 1200; // below center - 100 us
    rig.run(1.0);
    check(rig.last.mode == ControlMode::kWait,
        "full stage waits until throttle reaches center band");

    rig.input.raw_rc[2] = 1450; // within 100 us of 1500 -> latched permit
    rig.run(0.06);
    check(rig.last.mode == ControlMode::kRamp,
        "throttle inside deadband latches permit and enters RAMP");

    rig.input.raw_rc[2] = 1200; // dip after latch must not revoke permit
    rig.run(0.85);
    check(rig.last.mode == ControlMode::kVelocity,
        "throttle permit survives later stick dip");

    rig.input.msp_active = false;
    rig.step();
    rig.input.msp_active = true;
    rig.input.raw_rc[2] = 1200;
    rig.run(1.0);
    check(rig.last.mode == ControlMode::kWait,
        "AUX4 low clears throttle permit");
}

void testStickDeadbandAndEndpoints()
{
    VelocityControllerConfig cfg = configFor(ControlStage::kFull);
    cfg.horizontal_slew_mps2 = 0.0; // disable slew to check exact mapping
    cfg.vertical_slew_mps2 = 0.0;
    cfg.full_auto_alt_hold = false;
    Rig rig(cfg);
    enterVelocity(rig);

    // Inside +/-25 us deadband -> exact zero
    rig.input.raw_rc[0] = 1522;
    rig.input.raw_rc[1] = 1478;
    rig.input.raw_rc[2] = 1520;
    auto out = rig.step();
    approx(out.vx_desired, 0.0, 1e-9, "pitch inside deadband gives 0 vx_desired");
    approx(out.vy_desired, 0.0, 1e-9, "roll inside deadband gives 0 vy_desired");
    approx(out.vz_desired, 0.0, 1e-9, "throttle inside deadband gives 0 vz_desired");

    // Full receiver throw (~1910 / 1090 us) reaches 100% max_speed / max_climb
    rig.input.raw_rc[0] = 1910;
    rig.input.raw_rc[1] = 1910;
    rig.input.raw_rc[2] = 1910;
    out = rig.step();
    approx(out.vx_desired, 1.0, 1e-3, "pitch 1910 us reaches full +max_speed");
    approx(out.vy_desired, 1.0, 1e-3, "roll 1910 us reaches full +max_speed");
    approx(out.vz_desired, 0.8, 1e-3, "throttle 1910 us reaches full +max_climb");
}

void testHeadingFrameAndLateralSign()
{
    constexpr double kPi = 3.14159265358979323846;
    VelocityControllerConfig cfg = configFor(ControlStage::kFull);
    cfg.kd_horizontal = 0.0;
    cfg.ki_horizontal = 0.0;
    Rig rig(cfg);
    enterVelocity(rig);

    // Yaw = +90 deg (facing world +Y). World velocity (0, 1, 0) is pure forward;
    // world velocity (1, 0, 0) is pure right (+y_heading).
    rig.input.yaw_rad = kPi / 2.0;
    rig.input.velocity_world = Eigen::Vector3d(0.4, 0.7, 0.0);
    auto out = rig.step();
    approx(out.vx_heading, 0.7, 1e-6, "heading +x aligns with rotated world +Y");
    approx(out.vy_heading, 0.4, 1e-6, "heading +y points to aircraft RIGHT");

    // Drifting right (+0.4 m/s) with centered stick must command roll LEFT (< 1500).
    check(out.ay < 0.0 && out.roll_deg < 0.0 && out.channels[0] < 1500,
        "rightward drift produces leftward (negative) roll correction");

    // Drifting left (world +Y at yaw=0 -> vy_heading = -0.5) must roll RIGHT (> 1500).
    rig.input.yaw_rad = 0.0;
    rig.input.velocity_world = Eigen::Vector3d(0.0, 0.5, 0.0);
    out = rig.step();
    approx(out.vy_heading, -0.5, 1e-6, "world +Y at yaw=0 is leftward (-y_heading)");
    check(out.ay > 0.0 && out.roll_deg > 0.0 && out.channels[0] > 1500,
        "leftward drift produces rightward (positive) roll correction");
}

void testLinearAngleMappingAndCircularClamp()
{
    VelocityControllerConfig cfg = configFor(ControlStage::kFull);
    cfg.horizontal_slew_mps2 = 0.0;
    cfg.ki_horizontal = 0.0;
    cfg.kd_horizontal = 0.0;
    cfg.kp_horizontal = 2.0;
    cfg.max_accel_mps2 = 2.5;
    cfg.max_tilt_deg = 20.0;
    cfg.pulse_tilt_deg = 20.0;
    Rig rig(cfg);
    enterVelocity(rig);

    // Single-axis command: ex = 1.0 -> ax = 2.0 m/s^2 -> atan2(2.0, g) = 11.527 deg
    // Linear mapping over 20 deg -> 1500 + 500*(11.527/20) = 1788 us
    rig.input.raw_rc[1] = 1910;
    auto out = rig.step();
    const double expected_deg = std::atan2(2.0, 9.80665) * 180.0 / 3.14159265358979323846;
    approx(out.pitch_deg, expected_deg, 0.05, "pitch_deg equals atan2(ax, g)");
    approx(static_cast<double>(out.channels[1]),
        1500.0 + 500.0 * (expected_deg / 20.0), 1.5,
        "linear ANGLE mapping scales pitch_deg over pulse_tilt_deg");

    // Diagonal full stick: raw (2.0, 2.0) has norm 2.828 > 2.5 -> circularly clamped
    rig.input.raw_rc[0] = 1910;
    rig.input.raw_rc[1] = 1910;
    out = rig.step();
    approx(std::hypot(out.ax, out.ay), 2.5, 1e-5,
        "diagonal acceleration is circularly clamped to max_accel_mps2");
}

void testAntiWindupNoPhantomBiasAfterSaturation()
{
    // Regression test for the old incremental-PID bug: holding a saturated
    // error and then releasing the stick to e=0 must NOT leave a phantom
    // proportional residual stuck in the output!
    VelocityControllerConfig cfg = configFor(ControlStage::kFull);
    cfg.horizontal_slew_mps2 = 0.0;
    cfg.kp_horizontal = 3.0;
    cfg.ki_horizontal = 0.5;
    cfg.kd_horizontal = 0.0;
    cfg.max_accel_mps2 = 2.0;
    cfg.horizontal_trim_limit_mps2 = 1.0;
    Rig rig(cfg);
    enterVelocity(rig);

    // Saturate P immediately (3.0 * 1.0 = 3.0 > 2.0) for 3 seconds:
    // anti-windup must prevent trim_x_ from winding up while saturated!
    rig.input.raw_rc[1] = 1910;
    rig.run(3.0);
    approx(rig.last.ax, 2.0, 1e-6, "saturated output clamped at max_accel");

    // Release stick to center with v = 0 -> e = 0: output must drop cleanly to 0!
    rig.input.raw_rc[1] = 1500;
    auto out = rig.step();
    approx(out.ax, 0.0, 1e-3,
        "releasing stick after saturation leaves zero phantom bias");
}

void testSixDofVerticalIgnoresBriefObstacleUnderToF()
{
    // Core architectural requirement: brief obstacles passing under the ToF
    // (or ToF dropouts) must NOT yank altitude hold in kAlt / kForward / kFull.
    Rig rig(configFor(ControlStage::kAlt));
    rig.input.position_z = 1.20;
    rig.input.tof_height_m = 1.20;
    enterVelocity(rig);
    const double baseline_thr = rig.last.throttle;

    // A 0.6 m table passes underneath ToF, then ToF drops out completely.
    rig.input.tof_height_m = 0.60;
    rig.run(0.4);
    approx(rig.last.vz_desired, 0.0, 1e-6,
        "table under ToF does not alter z_odom altitude hold target");
    approx(rig.last.throttle, baseline_thr, 1e-4,
        "table under ToF causes zero throttle yank");

    rig.input.tof_valid = false;
    rig.run(0.4);
    check(rig.last.hold_height, "altitude hold stays active during ToF dropout");
    approx(rig.last.throttle, baseline_thr, 1e-4,
        "ToF dropout causes zero throttle jump");
}

void testFullStageAutoAltHoldInDeadband()
{
    VelocityControllerConfig cfg = configFor(ControlStage::kFull);
    cfg.bumpless_throttle = false;
    Rig rig(cfg);
    rig.input.position_z = 1.0;
    enterVelocity(rig);

    // Climb at +0.6 m/s for 1 second (stick pushed up)
    rig.input.raw_rc[2] = 1800;
    rig.input.velocity_world.z() = 0.6;
    rig.input.position_z = 1.6;
    auto out = rig.run(0.4);
    check(!out.hold_height, "active throttle stick disables altitude lock");
    check(out.vz_desired > 0.4, "active throttle commands positive climb rate");

    // Release throttle stick to center while still climbing at 0.5 m/s:
    // must brake first (not lock while moving fast)
    rig.input.raw_rc[2] = 1500;
    rig.input.velocity_world.z() = 0.5;
    out = rig.run(0.10);
    check(!out.hold_height, "does not lock altitude while still climbing fast");
    check(out.throttle < cfg.hover_throttle, "actively brakes climb rate toward 0");

    // Once vertical speed settles below 0.12 m/s at z = 1.75 m, locks 1.75 m!
    rig.input.position_z = 1.75;
    rig.input.velocity_world.z() = 0.05;
    out = rig.step();
    check(out.hold_height, "locks altitude once settled in throttle deadband");
    approx(out.hold_z, 1.75, 1e-6, "locked hold_z matches settled position_z");

    // External sag to 1.55 m -> commands positive climb to return to 1.75 m
    rig.input.position_z = 1.55;
    rig.input.velocity_world.z() = 0.0;
    out = rig.step();
    approx(out.vz_desired, cfg.kp_height * 0.20, 1e-3,
        "holds locked z_odom against disturbance");
}

void testTiltThrustCompensationAndBumplessHandoff()
{
    // 1. Bumpless handoff via kWait (matching real Betaflight MSP 243, which
    //    only reports valid raw_rc once AUX4 goes high): hovering airborne at
    //    0.57 when config hover_throttle = 0.50 must hand off smoothly at 0.57.
    VelocityControllerConfig cfg = configFor(ControlStage::kAlt);
    cfg.hover_throttle = 0.50;
    Rig rig(cfg);
    rig.input.msp_active = false;
    rig.input.msp_valid = false;
    rig.input.armed = true;
    rig.input.tof_valid = true;
    rig.input.tof_height_m = 1.0; // airborne!
    rig.run(0.2);

    rig.input.msp_active = true;
    rig.input.msp_valid = true;
    rig.input.raw_rc[2] = 1570; // pilot manually hovering at 0.57 during kWait
    enterVelocity(rig);
    approx(rig.last.throttle, 0.57, 0.01,
        "bumpless handoff preserves airborne manual hover throttle from kWait");

    // 2. Ground guard: on ground (tof = 0.05 m), must NOT learn ground throttle!
    VelocityControllerConfig ground_cfg = cfg;
    ground_cfg.min_height_m = 0.2;
    Rig ground(ground_cfg);
    ground.input.msp_active = true;
    ground.input.msp_valid = true;
    ground.input.armed = true;
    ground.input.tof_height_m = 0.05;
    ground.input.position_z = 0.0;
    ground.input.raw_rc[2] = 1350;
    enterVelocity(ground);
    // Floor protection adds +0.03 above hover_throttle (0.50), NEVER 0.38!
    check(ground.last.throttle >= 0.49,
        "ground throttle is not learned into bumpless hover trim");

    // 3. Tilt thrust compensation increases throttle when banking
    VelocityControllerConfig tilt_cfg = configFor(ControlStage::kFull);
    tilt_cfg.horizontal_slew_mps2 = 0.0;
    tilt_cfg.kp_horizontal = 2.5;
    tilt_cfg.max_accel_mps2 = 2.5; // ~14.3 deg -> 1/cos(14.3) = 1.032 -> +0.016 thr
    tilt_cfg.kd_horizontal = 0.0;
    tilt_cfg.ki_horizontal = 0.0;
    tilt_cfg.ki_vertical = 0.0;
    tilt_cfg.bumpless_throttle = false;
    Rig bank(tilt_cfg);
    enterVelocity(bank);
    const double level_thr = bank.last.throttle;
    bank.input.raw_rc[1] = 1910; // pitch forward ~14.3 deg
    auto banked = bank.step();
    const double expected_boost
        = level_thr * (1.0 / std::cos(14.0 * 3.14159265358979323846 / 180.0) - 1.0);
    check(banked.throttle > level_thr + expected_boost * 0.85,
        "tilt thrust compensation boosts throttle while pitching forward");
}

void testResetClearsAllInternalState()
{
    VelocityControllerConfig cfg = configFor(ControlStage::kFull);
    cfg.bumpless_throttle = false;
    Rig rig(cfg);
    enterVelocity(rig);
    rig.input.raw_rc[1] = 1700;
    rig.input.raw_rc[2] = 1700;
    rig.run(2.0);

    rig.controller.reset();
    check(rig.controller.mode() == ControlMode::kManual, "reset returns to manual");
    check(!rig.controller.latched(), "reset clears latch");

    // Re-entering with zero error must produce exact hover_throttle (trim_z cleared!)
    rig.input.raw_rc.fill(1500);
    rig.input.position_z = 1.0;
    rig.input.velocity_world.setZero();
    rig.input.tof_height_m = 1.0;
    enterVelocity(rig);
    approx(rig.last.throttle, rig.controller.config().hover_throttle, 1e-4,
        "reset clears vertical trim_z and horizontal trims completely");
    approx(rig.last.ax, 0.0, 1e-4, "reset clears horizontal acceleration trim");
}

void testHoldFailsafePreservesTrimAndPassesYaw()
{
    VelocityControllerConfig cfg = configFor(ControlStage::kAlt);
    cfg.hover_throttle = 0.50;
    cfg.bumpless_throttle = false;
    Rig rig(cfg);
    enterVelocity(rig);

    // Simulate slight battery sag so trim_z learns upward trim
    rig.input.velocity_world.z() = -0.15;
    rig.run(3.0);
    const double pre_hold_thr = rig.last.throttle;
    check(pre_hold_thr > 0.53, "vertical trim adapts upward before failsafe");

    // VIO drops out -> latched HOLD after 0.2 s
    rig.input.vio_valid = false;
    rig.input.tof_valid = false;
    rig.input.raw_rc[3] = 1650;
    rig.run(0.30);
    check(rig.last.mode == ControlMode::kHold && rig.controller.latched(),
        "VIO timeout enters latched HOLD");
    check(rig.last.channels[0] == 1500 && rig.last.channels[1] == 1500,
        "HOLD levels roll and pitch");
    check(rig.last.channels[3] == 1650,
        "HOLD preserves manual yaw when RX is still valid");
    check(rig.last.throttle > 0.52,
        "HOLD preserves learned vertical trim instead of dropping to raw hover");
}

void testClosedLoopMultiRateQuadrotorSimulation()
{
    // High-fidelity multi-rate simulation:
    // - 50 Hz control loop consuming 25 Hz sample-and-hold VIO velocity & z_odom
    // - 80 ms inner Betaflight ANGLE attitude first-order lag (linear rates)
    // - Constant lateral CG disturbance (+0.35 m/s^2) and battery sag (+0.05 throttle)
    // - 0.6 m table passing under ToF mid-flight
    // - Forward 0.8 m/s step, diagonal flight, then brake to 0 and hold!
    VelocityControllerConfig cfg = configFor(ControlStage::kFull);
    cfg.hover_throttle = 0.50;
    cfg.bumpless_throttle = false;
    Rig rig(cfg);
    rig.auto_stamp_sensors = false;

    double px = 0.0, py = 0.0, pz = 1.0;
    double vx = 0.0, vy = 0.0, vz = 0.0;
    double pitch_act = 0.0, roll_act = 0.0; // radians
    const double tau_att = 0.08;
    const double tau_thr = 0.05;
    double thr_act = 0.55;
    const double hover_true = 0.55; // +0.05 sag vs config 0.50
    const double plant_vz_gain = 18.0; // m/s^2 per unit throttle above hover
    const double drag = 0.35;
    const double cg_bias_y = 0.35; // m/s^2 constant rightward disturbance
    constexpr double kG = 9.80665;
    constexpr double kPi = 3.14159265358979323846;

    // Sample-and-hold VIO state updated every 2nd tick (25 Hz)
    double vio_z = pz;
    Eigen::Vector3d vio_v(0.0, 0.0, 0.0);
    double vio_stamp = 0.0;

    // Enter VELOCITY
    for (int i = 0; i < 75; ++i) {
        if (i % 2 == 0) {
            vio_z = pz;
            vio_v = Eigen::Vector3d(vx, vy, vz);
            vio_stamp = rig.now_s;
        }
        rig.input.position_z = vio_z;
        rig.input.velocity_world = vio_v;
        rig.input.vio_stamp_s = vio_stamp;
        rig.input.tof_stamp_s = rig.now_s;
        rig.input.tof_height_m = pz;
        rig.step();
    }
    check(rig.last.mode == ControlMode::kVelocity, "sim reached VELOCITY");

    double max_alt_err_during_dash = 0.0;
    // Run 12 seconds:
    //  0..4 s : hover (cancel CG bias + battery sag)
    //  4..7 s : push pitch forward (~0.8 m/s) while table passes under ToF
    //  7..12s : release stick -> brake to zero velocity and hold altitude
    for (int k = 0; k < 600; ++k) {
        const double t = k * 0.02;
        if (t >= 4.0 && t < 7.0) {
            rig.input.raw_rc[1] = 1833; // 1500 + 25 + 0.8 * 385 = exact 0.80 m/s
        } else {
            rig.input.raw_rc[1] = 1500;
        }
        rig.input.raw_rc[0] = 1500;
        rig.input.raw_rc[2] = 1500;

        if (k % 2 == 0) {
            vio_z = pz;
            vio_v = Eigen::Vector3d(vx, vy, vz);
            vio_stamp = rig.now_s;
        }
        rig.input.position_z = vio_z;
        rig.input.velocity_world = vio_v;
        rig.input.vio_stamp_s = vio_stamp;
        rig.input.tof_stamp_s = rig.now_s;
        // Brief table obstacle under ToF during t in [5.0, 6.0]
        rig.input.tof_valid = (t < 5.5 || t > 6.0);
        rig.input.tof_height_m = (t >= 5.0 && t < 5.5) ? (pz - 0.55) : pz;

        const auto out = rig.step();

        // Linear Betaflight ANGLE plant: pulse -> target angle -> first-order lag
        const double pitch_cmd = ((static_cast<double>(out.channels[1]) - 1500.0) / 500.0)
            * (cfg.pulse_tilt_deg * kPi / 180.0);
        const double roll_cmd = ((static_cast<double>(out.channels[0]) - 1500.0) / 500.0)
            * (cfg.pulse_tilt_deg * kPi / 180.0);
        const double thr_cmd = (static_cast<double>(out.channels[2]) - 1000.0) / 1000.0;

        const double dt = 0.02;
        pitch_act += (dt / tau_att) * (pitch_cmd - pitch_act);
        roll_act += (dt / tau_att) * (roll_cmd - roll_act);
        thr_act += (dt / tau_thr) * (thr_cmd - thr_act);

        // Dynamics in FLU world (yaw = 0: +x forward, +y left -> roll right = -y world)
        const double ax_w = kG * std::tan(pitch_act) - drag * vx;
        const double ay_w = -(kG * std::tan(roll_act) + cg_bias_y) - drag * vy;
        const double az_w = (thr_act * std::cos(pitch_act) * std::cos(roll_act) - hover_true)
            * plant_vz_gain - 0.5 * vz;

        vx += ax_w * dt;
        vy += ay_w * dt;
        vz += az_w * dt;
        px += vx * dt;
        py += vy * dt;
        pz += vz * dt;

        if (t >= 4.0 && t < 7.0) {
            max_alt_err_during_dash = std::max(max_alt_err_during_dash, std::fabs(pz - 1.0));
        }
        if (k == 345) { // t = 6.9 s: steady forward cruise
            approx(vx, 0.80, 0.04, "closed-loop forward cruise tracks 0.80 m/s");
            approx(vy, 0.0, 0.04, "closed-loop lateral velocity stays near 0 during forward dash");
        }
    }

    check(max_alt_err_during_dash < 0.08,
        "altitude stays within 8 cm during forward dash + table under ToF");
    approx(vx, 0.0, 0.02, "brakes cleanly to 0 vx after releasing pitch stick");
    approx(vy, 0.0, 0.02, "nulls 0.35 m/s^2 CG bias to 0 vy");
    approx(pz, 1.0, 0.03, "holds 1.0 m altitude despite +0.05 battery sag & dash");
}

struct DelayedSimMetrics {
    double max_overshoot_vx = 0.0;
    double cruise_err_vx = 0.0;
    double hover_ptp_vx = 0.0;
};

DelayedSimMetrics runDelayedVioSim(
    const VelocityControllerConfig& cfg, bool use_imu_prediction)
{
    constexpr double kG = 9.80665;
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kImuDt = 0.005; // 200 Hz plant & IMU
    constexpr int kVioDelayTicks = 12; // 60 ms camera+OpenVINS pipeline latency
    constexpr int kMspDelayTicks = 4;  // 20 ms MSP serial + Betaflight RC smoothing lag
    constexpr int kVioPeriodTicks = 8; // 25 Hz VIO update rate
    constexpr int kCtrlPeriodTicks = 4; // 50 Hz control loop

    Rig rig(cfg);
    rig.auto_stamp_sensors = false;

    double px = 0.0, py = 0.0, pz = 1.0;
    double vx = 0.0, vy = 0.0, vz = 0.0;
    double pitch_act = 0.0, roll_act = 0.0;
    double pitch_cmd = 0.0, roll_cmd = 0.0;
    double thr_act = 0.43, thr_cmd = 0.43;
    std::deque<Eigen::Vector3d> cmd_delay(kMspDelayTicks, Eigen::Vector3d(0.0, 0.0, 0.43));
    const double hover_true = 0.43;
    const double plant_vz_gain = 22.8; // high-TWR G4 quad (g / 0.43)
    const double tau_att = 0.08;
    const double tau_thr = 0.04;
    const double drag = 0.25;
    const Eigen::Vector3d true_ba(0.18, -0.12, 0.22);
    const Eigen::Vector3d true_bg(0.004, -0.003, 0.002);

    struct TruthSnapshot {
        double t;
        Eigen::Vector3d p;
        Eigen::Vector3d v;
        Eigen::Quaterniond q;
    };
    std::deque<TruthSnapshot> truth_ring;
    std::deque<flyrat::estimation::ImuPredictorSample> imu_ring;
    flyrat::estimation::ImuAnchorState latest_vio;
    latest_vio.valid = true;
    latest_vio.position = Eigen::Vector3d(px, py, pz);
    latest_vio.bias_accel = true_ba;
    latest_vio.bias_gyro = true_bg;

    // Enter VELOCITY cleanly at hover
    for (int i = 0; i < 75; ++i) {
        rig.input.position_z = pz;
        rig.input.velocity_world.setZero();
        rig.input.vio_stamp_s = rig.now_s;
        rig.input.tof_stamp_s = rig.now_s;
        rig.input.tof_height_m = pz;
        rig.step();
    }

    DelayedSimMetrics m;
    double vx_max_step = 0.0;
    double vx_hover_min = 1e9;
    double vx_hover_max = -1e9;

    const double t0 = rig.now_s;
    const int total_imu_ticks = static_cast<int>(12.0 / kImuDt);
    for (int k = 0; k < total_imu_ticks; ++k) {
        const double t = t0 + k * kImuDt;

        // Attitude & thrust dynamics (200 Hz) with MSP command transport lag
        cmd_delay.push_back(Eigen::Vector3d(pitch_cmd, roll_cmd, thr_cmd));
        const Eigen::Vector3d eff_cmd = cmd_delay.front();
        cmd_delay.pop_front();

        const double prev_pitch = pitch_act;
        const double prev_roll = roll_act;
        pitch_act += (kImuDt / tau_att) * (eff_cmd.x() - pitch_act);
        roll_act += (kImuDt / tau_att) * (eff_cmd.y() - roll_act);
        thr_act += (kImuDt / tau_thr) * (eff_cmd.z() - thr_act);

        const double pitch_rate = (pitch_act - prev_pitch) / kImuDt;
        const double roll_rate = (roll_act - prev_roll) / kImuDt;

        const double ax_w = kG * std::tan(pitch_act) - drag * vx;
        const double ay_w = -kG * std::tan(roll_act) - drag * vy;
        const double az_w = (thr_act * std::cos(pitch_act) * std::cos(roll_act) - hover_true)
            * plant_vz_gain - 0.5 * vz;

        vx += ax_w * kImuDt;
        vy += ay_w * kImuDt;
        vz += az_w * kImuDt;
        px += vx * kImuDt;
        py += vy * kImuDt;
        pz += vz * kImuDt;

        // FLU body-to-world orientation (roll around +x, pitch around +y)
        const Eigen::Quaterniond q_wb
            = Eigen::AngleAxisd(pitch_act, Eigen::Vector3d::UnitY())
            * Eigen::AngleAxisd(roll_act, Eigen::Vector3d::UnitX());

        // Synthetic 200 Hz IMU measurement with realistic bias & 65 Hz prop ripple
        const double ripple = 0.65 * std::sin(2.0 * kPi * 65.0 * (t - t0));
        const Eigen::Vector3d specific_force_body
            = q_wb.inverse() * (Eigen::Vector3d(ax_w, ay_w, az_w + kG))
            + true_ba + Eigen::Vector3d(ripple, -ripple * 0.7, ripple * 0.9);
        const Eigen::Vector3d gyro_body
            = Eigen::Vector3d(roll_rate, pitch_rate, 0.0) + true_bg;

        imu_ring.push_back({ t, specific_force_body, gyro_body });
        while (imu_ring.size() > 100) {
            imu_ring.pop_front();
        }
        truth_ring.push_back({ t, Eigen::Vector3d(px, py, pz),
            Eigen::Vector3d(vx, vy, vz), q_wb });
        while (truth_ring.size() > 30) {
            truth_ring.pop_front();
        }

        // Delayed 25 Hz VIO update (60 ms old ground truth)
        if (k % kVioPeriodTicks == 0 && truth_ring.size() > kVioDelayTicks) {
            const auto& delayed = truth_ring[truth_ring.size() - 1 - kVioDelayTicks];
            latest_vio.timestamp = delayed.t;
            latest_vio.position = delayed.p;
            latest_vio.velocity = delayed.v;
            latest_vio.orientation = delayed.q;
            latest_vio.bias_accel = true_ba;
            latest_vio.bias_gyro = true_bg;
            latest_vio.valid = true;
        }

        // 50 Hz control step
        if (k % kCtrlPeriodTicks == 0) {
            const double rel_t = k * kImuDt;
            if (rel_t >= 1.0 && rel_t < 4.5) {
                rig.input.raw_rc[1] = 1833; // 0.80 m/s forward step
            } else {
                rig.input.raw_rc[1] = 1500;
            }
            rig.input.raw_rc[0] = 1500;
            rig.input.raw_rc[2] = 1500;

            if (use_imu_prediction && latest_vio.timestamp > 0.0) {
                std::vector<flyrat::estimation::ImuPredictorSample> samples(
                    imu_ring.begin(), imu_ring.end());
                const auto pred = flyrat::estimation::predict_state_from_imu(
                    latest_vio, samples);
                rig.input.position_z = pred.position.z();
                rig.input.velocity_world = pred.velocity;
                rig.input.accel_valid = pred.valid && pred.samples_used > 0;
                rig.input.accel_world = pred.world_accel;
                rig.input.yaw_rad = pred.yaw_rad;
                rig.input.vio_stamp_s = pred.timestamp;
            } else {
                rig.input.position_z = latest_vio.position.z();
                rig.input.velocity_world = latest_vio.velocity;
                rig.input.accel_valid = false;
                rig.input.accel_world.setZero();
                rig.input.yaw_rad = 0.0;
                rig.input.vio_stamp_s = latest_vio.timestamp;
            }
            rig.input.tof_stamp_s = t;
            rig.input.tof_height_m = pz;

            const auto out = rig.step();
            pitch_cmd = ((static_cast<double>(out.channels[1]) - 1500.0) / 500.0)
                * (cfg.pulse_tilt_deg * kPi / 180.0);
            roll_cmd = ((static_cast<double>(out.channels[0]) - 1500.0) / 500.0)
                * (cfg.pulse_tilt_deg * kPi / 180.0);
            thr_cmd = (static_cast<double>(out.channels[2]) - 1000.0) / 1000.0;
        }

        const double rel_t = k * kImuDt;
        if (rel_t >= 1.0 && rel_t < 4.5) {
            vx_max_step = std::max(vx_max_step, vx);
        }
        if (std::fabs(rel_t - 4.4) < 0.003) {
            m.cruise_err_vx = std::fabs(vx - 0.80);
        }
        if (rel_t >= 9.0) {
            vx_hover_min = std::min(vx_hover_min, vx);
            vx_hover_max = std::max(vx_hover_max, vx);
        }
    }

    m.max_overshoot_vx = std::max(0.0, vx_max_step - 0.80);
    m.hover_ptp_vx = vx_hover_max - vx_hover_min;
    return m;
}

void testDelayedVioWithImuForwardPrediction()
{
    VelocityControllerConfig old_aggressive = configFor(ControlStage::kFull);
    old_aggressive.hover_throttle = 0.43;
    old_aggressive.bumpless_throttle = false;
    old_aggressive.kp_horizontal = 1.8;
    old_aggressive.ki_horizontal = 0.8;
    old_aggressive.kd_horizontal = 0.12;

    VelocityControllerConfig tuned = configFor(ControlStage::kFull);
    tuned.hover_throttle = 0.43;
    tuned.bumpless_throttle = false;

    const auto baseline = runDelayedVioSim(old_aggressive, false);
    const auto predicted = runDelayedVioSim(tuned, true);

    std::printf("  delayed-VIO sim: baseline(no-pred, old gains) overshoot=%.3f m/s hover_ptp=%.4f m/s | "
                "predicted(200Hz IMU + tuned) overshoot=%.3f m/s hover_ptp=%.4f m/s cruise_err=%.4f m/s\n",
        baseline.max_overshoot_vx, baseline.hover_ptp_vx,
        predicted.max_overshoot_vx, predicted.hover_ptp_vx, predicted.cruise_err_vx);

    check(predicted.max_overshoot_vx < baseline.max_overshoot_vx,
        "200 Hz IMU forward prediction + tuned gains reduce step overshoot vs delayed ZOH");
    check(predicted.max_overshoot_vx < 0.10,
        "predicted step response stays critically damped (< 0.10 m/s overshoot)");
    check(predicted.cruise_err_vx < 0.03,
        "predicted cruise velocity tracks 0.80 m/s within 0.03 m/s");
    check(predicted.hover_ptp_vx < 0.02,
        "predicted hover eliminates limit-cycle oscillation (p2p < 0.02 m/s)");
}

void testVerticalSourceHandoffBumpless()
{
    Rig rig(configFor(ControlStage::kFull));
    rig.input.msp_valid = true;
    rig.input.msp_active = true;
    rig.input.armed = true;
    rig.input.vio_valid = true;
    rig.input.tof_valid = true;
    rig.input.tof_height_m = 0.90;
    rig.input.position_z = 0.80;
    rig.input.velocity_world.setZero();
    rig.input.use_vertical_kalman = true;

    enterVelocity(rig);
    rig.run(0.2);
    check(rig.last.hold_height, "alt hold locked on VerticalKalman Z");
    const double vz_before = rig.last.vz_desired;

    // Switch to OpenVINS fallback with a 0.30 m offset: hold_z must shift
    // bumplessly so vz_desired does not step.
    rig.input.position_z = 0.50;
    rig.input.use_vertical_kalman = false;
    const auto out_fallback = rig.step();
    approx(out_fallback.hold_z, 0.50, 1e-6,
        "hold_z shifts bumplessly on Kalman -> VIO fallback");
    approx(out_fallback.vz_desired, vz_before, 1e-6,
        "vz_desired has zero step on Kalman -> VIO fallback");

    // Switch back to VerticalKalman with the same +0.30 m offset.
    rig.input.position_z = 0.80;
    rig.input.use_vertical_kalman = true;
    const auto out_kalman = rig.step();
    approx(out_kalman.hold_z, 0.80, 1e-6,
        "hold_z shifts bumplessly on VIO -> Kalman return");
    approx(out_kalman.vz_desired, vz_before, 1e-6,
        "vz_desired has zero step on VIO -> Kalman return");
}

void testVbatFeedforwardAndBumplessInteraction()
{
    VelocityControllerConfig cfg = configFor(ControlStage::kFull);
    cfg.hover_throttle = 0.36;
    cfg.vbat_comp = true;
    cfg.vbat_ref_v = 11.4;
    cfg.bumpless_throttle = true;
    Rig rig(cfg);
    rig.input.msp_active = false;

    // 1. 0S USB bench voltage (5.0 V) is ignored -> vbat_scale stays 1.0.
    rig.input.vbat_valid = true;
    rig.input.vbat_v = 5.0;
    rig.run(0.5);
    approx(rig.last.vbat_scale, 1.0, 1e-6, "0S USB voltage ignored by vbat comp");

    // 2. Sag to 10.26 V (0.9x ref -> scale 1/0.9 = 1.1111) settles smoothly via LPF.
    rig.input.vbat_v = 10.26;
    const auto first = rig.step();
    approx(first.vbat_scale, 1.0 / 0.9, 1e-3,
        "first valid 3S sample seeds LPF without lag");

    // Single-tick transient sag spike to 9.0 V must be heavily smoothed by 1 s LPF.
    rig.input.vbat_v = 9.0;
    const auto spike = rig.step();
    check(spike.vbat_scale < 1.12, "1 s LPF prevents transient sag spike whip");

    // Settle back at 10.26 V and verify bumpless handoff subtracts scaled hover.
    rig.input.vbat_v = 10.26;
    rig.run(3.0);
    rig.input.armed = true;
    rig.input.tof_valid = true;
    rig.input.tof_height_m = 0.80;
    rig.input.position_z = 0.80;
    rig.input.velocity_world.setZero();
    // Manual hover throttle equals 0.36 * (11.4 / 10.26) = 0.400 -> 1400 us.
    rig.input.raw_rc[2] = 1400;
    rig.input.msp_active = true;
    rig.run(0.60); // kManual -> kWait -> kRamp
    check(rig.last.mode == ControlMode::kRamp, "entered kRamp with vbat comp");
    rig.input.raw_rc[2] = 1500; // center deadband once taken over
    rig.run(0.90); // settle into kVelocity at exact manual hover
    approx(rig.last.throttle, 0.400, 0.015,
        "vbat FF + bumpless handoff holds 0.400 without double-counting sag");
}

} // namespace

int main()
{
    testManualAndDisarmed();
    testEntrySequenceAndRamp();
    testFullEntryThrottleGate();
    testStickDeadbandAndEndpoints();
    testHeadingFrameAndLateralSign();
    testLinearAngleMappingAndCircularClamp();
    testAntiWindupNoPhantomBiasAfterSaturation();
    testSixDofVerticalIgnoresBriefObstacleUnderToF();
    testFullStageAutoAltHoldInDeadband();
    testTiltThrustCompensationAndBumplessHandoff();
    testResetClearsAllInternalState();
    testHoldFailsafePreservesTrimAndPassesYaw();
    testClosedLoopMultiRateQuadrotorSimulation();
    testDelayedVioWithImuForwardPrediction();
    testVerticalSourceHandoffBumpless();
    testVbatFeedforwardAndBumplessInteraction();

    if (g_failures > 0) {
        std::printf("%d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("All velocity controller tests passed (16/16).\n");
    return 0;
}
