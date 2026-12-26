// SPDX-License-Identifier: MIT
//
// Full nonlinear 6-DoF rigid-body closed-loop verification of
// AcroTrajectoryController (Ommpc primary + Se3GeometricController fallback +
// SmoothTrajectory + SafetyShield + vbat feedforward + AUX4/VIO failsafes).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <vector>

#include "control/acro_controller.hpp"
#include "flyrat/so3.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what)
{
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

struct QuadSim {
    Eigen::Vector3d pos = Eigen::Vector3d(0.0, 0.0, 1.0);
    Eigen::Vector3d vel = Eigen::Vector3d::Zero();
    Eigen::Quaterniond att = Eigen::Quaterniond::Identity();
    Eigen::Vector3d omega = Eigen::Vector3d::Zero();
    double thrust_accel = 9.80665;
    double vbat = 11.4;
    double hover_thr_true = 0.35; // at 11.4 V
    double g = 9.80665;

    void step(const Eigen::Vector3d& omega_cmd, double throttle_cmd, double dt)
    {
        // First-order inner Betaflight rate loop (tau = 0.025 s).
        const double alpha_w = dt / (0.025 + dt);
        omega += alpha_w * (omega_cmd - omega);

        // Battery sag scales true thrust linearly with voltage ratio.
        const double thr_eff = std::clamp(throttle_cmd, 0.0, 1.0) * (vbat / 11.4);
        const double target_a = thr_eff * (g / hover_thr_true);
        const double alpha_t = dt / (0.030 + dt);
        thrust_accel += alpha_t * (target_a - thrust_accel);

        const Eigen::Matrix3d R = att.toRotationMatrix();
        const Eigen::Vector3d acc = R.col(2) * thrust_accel - Eigen::Vector3d(0.0, 0.0, g);
        pos += vel * dt + 0.5 * acc * dt * dt;
        vel += acc * dt;
        att = (att * Eigen::Quaterniond(flyrat::so3::exp(omega * dt))).normalized();
    }
};

std::array<std::uint16_t, 16> makeRawRc(
    std::uint16_t r = 1500, std::uint16_t p = 1500,
    std::uint16_t t = 1500, std::uint16_t y = 1500)
{
    std::array<std::uint16_t, 16> rc {};
    rc.fill(1000);
    rc[0] = r; rc[1] = p; rc[2] = t; rc[3] = y;
    return rc;
}

void armAndEngage(flyrat::pilot::AcroTrajectoryController& ctrl, QuadSim& sim, double& now_s)
{
    constexpr double dt = 0.01;
    // Start with AUX4 low (manual), then engage through kWait (0.2 s) + kRamp (0.35 s).
    for (int i = 0; i < 80; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = (i >= 5);
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = sim.thrust_accel;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        const std::uint16_t hover_pulse = static_cast<std::uint16_t>(
            std::llround(1000.0 + 1000.0 * sim.hover_thr_true * (11.4 / sim.vbat)));
        in.rc_throttle_valid = true;
        in.rc_throttle_pulse = hover_pulse;
        in.raw_rc = makeRawRc(1500, 1500, hover_pulse, 1500);
        const auto out = ctrl.update(in);
        if (out.mode == flyrat::pilot::ControlMode::kVelocity) {
            sim.step(out.body_rates_cmd, out.throttle, dt);
        }
        now_s += dt;
    }
}

void testHoverAndBatterySag()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.trajectory_mode = "hover";
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);
    QuadSim sim;
    sim.vbat = 12.2;
    double now_s = 1.0;
    armAndEngage(ctrl, sim, now_s);

    constexpr double dt = 0.01;
    double max_z_err = 0.0;
    for (int i = 0; i < 800; ++i) {
        sim.vbat = 12.2 - 1.7 * (static_cast<double>(i) / 800.0); // 12.2 -> 10.5 V
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        const std::uint16_t hover_pulse = static_cast<std::uint16_t>(
            std::llround(1000.0 + 1000.0 * sim.hover_thr_true * (11.4 / 12.2)));
        in.raw_rc = makeRawRc(1500, 1500, hover_pulse, 1500);
        const auto out = ctrl.update(in);
        sim.step(out.body_rates_cmd, out.throttle, dt);
        max_z_err = std::max(max_z_err, std::fabs(sim.pos.z() - 1.0));
        now_s += dt;
    }
    std::printf("[hover+vbat-sag] max|z-1.0|=%.4f m\n", max_z_err);
    check(max_z_err < 0.06, "hover holds altitude within 6 cm under 12.2->10.5V sag");
}

void testSquareOmmpcTracking()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.trajectory_mode = "square";
    cfg.trajectory_span_m = 1.0;
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);
    QuadSim sim;
    double now_s = 1.0;
    armAndEngage(ctrl, sim, now_s);

    constexpr double dt = 0.01;
    double sq_err = 0.0;
    double solve_sum = 0.0;
    std::vector<double> solve_times;
    solve_times.reserve(1400);
    int n = 0;
    int fallbacks = 0;
    for (int i = 0; i < 1400; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        const auto out = ctrl.update(in);
        sim.step(out.body_rates_cmd, out.throttle, dt);
        if (out.using_fallback) {
            ++fallbacks;
        }
        const double e = (out.pos_ref - sim.pos).norm();
        sq_err += e * e;
        solve_sum += out.solve_time_ms;
        solve_times.push_back(out.solve_time_ms);
        ++n;
        now_s += dt;
    }
    std::sort(solve_times.begin(), solve_times.end());
    const auto pct = [&](double p) {
        const std::size_t idx = std::min(
            solve_times.size() - 1,
            static_cast<std::size_t>(std::llround(p * (solve_times.size() - 1))));
        return solve_times[idx];
    };
    const double rms = std::sqrt(sq_err / n);
    const double avg_ms = solve_sum / n;
    std::printf("[ommpc-square] RMS=%.4f m, solve_ms mean=%.3f p50=%.3f p95=%.3f max=%.3f, fallbacks=%d\n",
        rms, avg_ms, pct(0.50), pct(0.95), solve_times.back(), fallbacks);
    check(rms < 0.12, "Ommpc tracks 1.0 m square within 12 cm RMS in 6-DoF sim");
    check(avg_ms < 5.0, "Ommpc average solve time < 5 ms");
    check(fallbacks == 0, "Ommpc solved every step cleanly");
}

void testEsdfWallBraking()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.trajectory_mode = "hover";
    cfg.shield.d_slow_m = 1.00;
    cfg.shield.d_stop_m = 0.45;
    cfg.shield.d_repulse_m = 0.35;
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    flyrat::mapping::LocalOccupancyGrid grid;
    std::vector<Eigen::Vector3d> wall;
    for (int iy = -10; iy <= 10; ++iy) {
        for (int iz = -6; iz <= 6; ++iz) {
            wall.emplace_back(1.05, iy * 0.10 + 0.05, 1.05 + iz * 0.10);
        }
    }
    grid.integrateScan(Eigen::Vector3d(0.05, 0.05, 1.05), wall);
    grid.integrateScan(Eigen::Vector3d(0.05, 0.05, 1.05), wall);
    grid.updateEsdf();

    QuadSim sim;
    sim.pos = Eigen::Vector3d(-0.5, 0.05, 1.05);
    double now_s = 1.0;
    armAndEngage(ctrl, sim, now_s);

    constexpr double dt = 0.01;
    double max_x = sim.pos.x();
    bool saw_override = false;
    bool saw_brake = false;
    for (int i = 0; i < 600; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.occ_grid = &grid;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        // Full forward pitch stick driving straight into wall at x = 1.05 m!
        in.raw_rc = makeRawRc(1500, 1900, 1350, 1500);
        const auto out = ctrl.update(in);
        sim.step(out.body_rates_cmd, out.throttle, dt);
        max_x = std::max(max_x, sim.pos.x());
        saw_override |= out.stick_override;
        saw_brake |= out.shield_braking;
        now_s += dt;
    }
    std::printf("[esdf-brake] max_x=%.3f m (wall at 1.05 m), override=%d brake=%d\n",
        max_x, saw_override ? 1 : 0, saw_brake ? 1 : 0);
    check(saw_override && saw_brake, "stick override and ESDF braking both engaged");
    check(max_x < 0.80, "ESDF shield stops quad safely before wall at 1.05 m");
}

void testFallbackAndVioLossLeveling()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.force_se3_fallback = true;
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);
    QuadSim sim;
    double now_s = 1.0;
    armAndEngage(ctrl, sim, now_s);

    flyrat::pilot::AcroControllerInput in;
    in.now_s = now_s;
    in.dt_s = 0.01;
    in.msp_active = true;
    in.msp_valid = true;
    in.armed = true;
    in.vio_valid = true;
    in.position_world = sim.pos;
    in.velocity_world = sim.vel;
    in.attitude_world_body = sim.att;
    in.raw_rc = makeRawRc();
    const auto fb_out = ctrl.update(in);
    check(fb_out.using_fallback && fb_out.send_rc, "SE3 fallback activates cleanly");

    // Simulate VIO loss while banked 25 deg -> enters latched kHold and levels.
    in.vio_valid = false;
    in.fc_attitude_valid = true;
    in.fc_attitude_world_body = Eigen::Quaterniond(
        Eigen::AngleAxisd(25.0 * 3.141592653589793 / 180.0, Eigen::Vector3d::UnitX()));
    in.tof_valid = true;
    in.tof_height_m = 1.0;
    for (int i = 0; i < 30; ++i) {
        in.now_s += 0.01;
        const auto h_out = ctrl.update(in);
        if (i == 29) {
            check(h_out.mode == flyrat::pilot::ControlMode::kHold && ctrl.latched(),
                "VIO loss enters latched kHold");
            check(h_out.body_rates_cmd.x() < -0.5,
                "kHold drives negative roll rate to level 25 deg bank");
        }
    }
}

void testRampBumplessNoThrottleSurge()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.trajectory_mode = "hover";
    cfg.hover_throttle = 0.35;
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    QuadSim sim;
    sim.vbat = 11.4;
    sim.hover_thr_true = 0.35;

    flyrat::RcMapping rc;
    rc.full_stick_rate_dps = cfg.full_stick_rate_dps;
    auto rateFromPulse = [&](std::uint16_t pulse) {
        const double stick = std::clamp(
            (static_cast<double>(pulse) - 1500.0) / 500.0, -1.0, 1.0);
        return stick * (rc.full_stick_rate_dps * 3.14159265358979323846 / 180.0);
    };

    constexpr double dt = 0.01;
    double now_s = 1.0;

    // Phase 1: 20 manual ticks hovering at 1350 us (0.35) with true body accel.
    for (int i = 0; i < 20; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = false;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = sim.thrust_accel;
        in.rc_throttle_valid = true;
        in.rc_throttle_pulse = 1350;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        (void)ctrl.update(in);
        now_s += dt;
    }

    // Check 1: initial kRamp tick with off-center roll/pitch/yaw sticks and
    // centered 1500 us throttle must blend from 1500 us (zero rate) and hover
    // throttle (~1350 us), with zero spin/throttle shock.
    {
        flyrat::pilot::AcroTrajectoryController ctrl_init(cfg);
        double t = 1.0;
        for (int i = 0; i < 20; ++i) {
            flyrat::pilot::AcroControllerInput in;
            in.now_s = t;
            in.dt_s = dt;
            in.msp_active = false;
            in.msp_valid = true;
            in.armed = true;
            in.vio_valid = true;
            in.position_world = sim.pos;
            in.velocity_world = sim.vel;
            in.attitude_world_body = sim.att;
            in.body_rates_flu = sim.omega;
            in.body_accel_z_valid = true;
            in.body_accel_z = sim.thrust_accel;
            in.rc_throttle_valid = true;
            in.rc_throttle_pulse = 1350;
            in.vbat_valid = true;
            in.vbat_v = sim.vbat;
            in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
            (void)ctrl_init.update(in);
            t += dt;
        }
        bool saw_ramp_first = false;
        for (int i = 0; i < 80; ++i) {
            flyrat::pilot::AcroControllerInput in;
            in.now_s = t;
            in.dt_s = dt;
            in.msp_active = true;
            in.msp_valid = true;
            in.armed = true;
            in.vio_valid = true;
            in.position_world = sim.pos;
            in.velocity_world = sim.vel;
            in.attitude_world_body = sim.att;
            in.body_rates_flu = sim.omega;
            in.body_accel_z_valid = true;
            in.body_accel_z = sim.thrust_accel;
            in.rc_throttle_valid = true;
            in.rc_throttle_pulse = 1350;
            in.vbat_valid = true;
            in.vbat_v = sim.vbat;
            in.raw_rc = makeRawRc(1580, 1420, 1500, 1560);
            const auto out = ctrl_init.update(in);
            if (out.mode == flyrat::pilot::ControlMode::kRamp) {
                saw_ramp_first = true;
                check(out.channels[0] == 1500 && out.channels[1] == 1500
                        && out.channels[3] == 1500,
                    "kRamp initial tick blends roll/pitch/yaw from 1500 us (zero rate)");
                check(out.channels[2] <= 1400,
                    "kRamp initial tick blends throttle from hover pulse, not 1500 us");
                break;
            }
            t += dt;
        }
        check(saw_ramp_first, "reached kRamp initial tick check");
    }

    // Phase 2: closed-loop kWait + kRamp + 200 ticks kVelocity with throttle
    // staying naturally at hover (1350 us) — zero jump, zero stick override!
    std::uint16_t max_ramp_thr_pulse = 0;
    double max_z_err = 0.0;
    int ramp_ticks = 0;
    int vel_ticks = 0;
    while (vel_ticks < 200 && (ramp_ticks + vel_ticks) < 400) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = sim.thrust_accel;
        in.rc_throttle_valid = true;
        in.rc_throttle_pulse = 1350;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        const auto out = ctrl.update(in);
        if (out.mode == flyrat::pilot::ControlMode::kRamp
            || out.mode == flyrat::pilot::ControlMode::kVelocity) {
            if (out.mode == flyrat::pilot::ControlMode::kRamp) {
                ++ramp_ticks;
                max_ramp_thr_pulse = std::max(max_ramp_thr_pulse, out.channels[2]);
            } else {
                ++vel_ticks;
            }
            const Eigen::Vector3d omega_cmd(
                rateFromPulse(out.channels[0]),
                rateFromPulse(out.channels[1]),
                -rateFromPulse(out.channels[3]));
            const double thr_cmd
                = std::clamp((static_cast<double>(out.channels[2]) - 1000.0) / 1000.0, 0.0, 1.0);
            sim.step(omega_cmd, thr_cmd, dt);
            max_z_err = std::max(max_z_err, std::fabs(sim.pos.z() - 1.0));
        }
        now_s += dt;
    }
    std::printf("[ramp-bumpless] max_ramp_thr=%u us, max|z-1.0|=%.4f m (ramp=%d vel=%d)\n",
        static_cast<unsigned>(max_ramp_thr_pulse), max_z_err, ramp_ticks, vel_ticks);
    check(ramp_ticks > 0 && vel_ticks == 200, "completed kRamp and 200 kVelocity ticks");
    check(max_ramp_thr_pulse <= 1420, "kRamp throttle pulse stays <= 1420 us (no 1500 us surge)");
    check(max_z_err < 0.06, "kRamp + kVelocity holds z within 6 cm without throttle surge");
}

void testStickOverrideLocksOnceAndDelayedHover()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.trajectory_mode = "hover";
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    QuadSim sim;
    sim.pos = Eigen::Vector3d(0.0, 0.0, 1.0);
    double now_s = 1.0;
    constexpr double dt = 0.01;
    const Eigen::Vector3d anchor = sim.pos;

    // 1) Deflected pitch stick during kRamp must NOT trigger stick_override_.
    int wait_ticks = 0;
    int ramp_ticks = 0;
    for (int i = 0; i < 140; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = (i >= 5);
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        if (i < 58) {
            in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        } else if (ramp_ticks < 10) {
            in.raw_rc = makeRawRc(1500, 1680, 1350, 1500);
        } else {
            in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        }
        const auto out = ctrl.update(in);
        if (out.mode == flyrat::pilot::ControlMode::kWait) {
            ++wait_ticks;
        } else if (out.mode == flyrat::pilot::ControlMode::kRamp) {
            ++ramp_ticks;
            check(!out.stick_override, "kRamp ignores pitch stick deflection");
            check((out.pos_ref - anchor).norm() < 1e-6, "kRamp keeps anchor fixed");
        }
        now_s += dt;
        if (out.mode == flyrat::pilot::ControlMode::kVelocity) {
            break;
        }
    }
    check(wait_ticks > 0 && ramp_ticks > 0, "transitioned through kWait and kRamp");

    // 2) In kVelocity, deflect pitch stick to enter stick_override_, then release
    //    until settled, then perturb position -> locked carrot must NEVER move!
    bool saw_override = false;
    Eigen::Vector3d locked_ref = Eigen::Vector3d::Zero();
    for (int i = 0; i < 80; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = (i < 30)
            ? makeRawRc(1500, 1700, 1350, 1500)
            : makeRawRc(1500, 1500, 1350, 1500);
        const auto out = ctrl.update(in);
        saw_override |= out.stick_override;
        locked_ref = out.pos_ref;
        now_s += dt;
    }
    check(saw_override, "kVelocity pitch stick enters stick_override");

    bool ref_moved_after_lock = false;
    for (int i = 0; i < 100; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = locked_ref + Eigen::Vector3d(0.15, -0.10, 0.12);
        in.velocity_world = Eigen::Vector3d::Zero();
        in.attitude_world_body = Eigen::Quaterniond::Identity();
        in.body_rates_flu = Eigen::Vector3d::Zero();
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        const auto out = ctrl.update(in);
        if ((out.pos_ref - locked_ref).norm() >= 1e-6) {
            ref_moved_after_lock = true;
        }
        now_s += dt;
    }
    check(!ref_moved_after_lock, "carrot_pos stays locked once after stick release");

    // 2b) Bumpless Z-source switch: toggling use_vertical_kalman with a +0.20 m
    //     step in measured Z shifts pos_ref.z by +0.20 m so error stays continuous.
    {
        flyrat::pilot::AcroControllerInput sw;
        sw.now_s = now_s;
        sw.dt_s = dt;
        sw.msp_active = true;
        sw.msp_valid = true;
        sw.armed = true;
        sw.vio_valid = true;
        sw.use_vertical_kalman = true;
        sw.position_world = locked_ref;
        sw.velocity_world = Eigen::Vector3d::Zero();
        sw.attitude_world_body = Eigen::Quaterniond::Identity();
        sw.body_rates_flu = Eigen::Vector3d::Zero();
        sw.vbat_valid = true;
        sw.vbat_v = sim.vbat;
        sw.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        // Set baseline while use_vertical_kalman=true (first switch from default false).
        const auto out_kal = ctrl.update(sw);
        const double err_before = out_kal.pos_ref.z() - sw.position_world.z();

        sw.now_s += dt;
        sw.use_vertical_kalman = false;
        sw.position_world.z() += 0.20;
        const auto out_raw = ctrl.update(sw);
        const double err_after = out_raw.pos_ref.z() - sw.position_world.z();
        check(std::fabs(err_after - err_before) < 1e-6,
            "Z-source switch shifts pos_ref.z bumplessly with zero Z error step");
        now_s = sw.now_s + dt;
    }

    // 3) 60 ms delayed-loop hover stability with slower motor lag (tau_t = 0.045 s).
    flyrat::pilot::AcroTrajectoryController dctrl(cfg);
    QuadSim dsim;
    dsim.pos = Eigen::Vector3d(0.0, 0.0, 1.0);
    double dnow = 1.0;
    armAndEngage(dctrl, dsim, dnow);

    // Inject 15 cm offset in X and Z after anchor is locked at (0, 0, 1.0).
    dsim.pos = Eigen::Vector3d(0.15, 0.0, 1.15);
    struct StateSnap {
        Eigen::Vector3d pos;
        Eigen::Vector3d vel;
        Eigen::Quaterniond att;
        Eigen::Vector3d omega;
    };
    std::deque<StateSnap> delay_q;
    for (int k = 0; k < 6; ++k) {
        delay_q.push_back(StateSnap { dsim.pos, dsim.vel, dsim.att, dsim.omega });
    }

    double tail_vz_sq = 0.0;
    double tail_om_sq = 0.0;
    int tail_n = 0;
    std::uint16_t min_thr_pulse = 2000;
    for (int i = 0; i < 400; ++i) {
        const auto& snap = delay_q.front();
        flyrat::pilot::AcroControllerInput in;
        in.now_s = dnow;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = snap.pos;
        in.velocity_world = snap.vel;
        in.attitude_world_body = snap.att;
        in.body_rates_flu = snap.omega;
        in.vbat_valid = true;
        in.vbat_v = dsim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        const auto out = dctrl.update(in);
        min_thr_pulse = std::min(min_thr_pulse, out.channels[2]);

        // Step plant with slower thrust lag (tau_t = 0.045 s) matching real motors.
        const double alpha_w = dt / (0.025 + dt);
        dsim.omega += alpha_w * (out.body_rates_cmd - dsim.omega);
        const double thr_eff = std::clamp(out.throttle, 0.0, 1.0) * (dsim.vbat / 11.4);
        const double target_a = thr_eff * (dsim.g / dsim.hover_thr_true);
        const double alpha_t = dt / (0.045 + dt);
        dsim.thrust_accel += alpha_t * (target_a - dsim.thrust_accel);
        const Eigen::Matrix3d R = dsim.att.toRotationMatrix();
        const Eigen::Vector3d acc = R.col(2) * dsim.thrust_accel - Eigen::Vector3d(0.0, 0.0, dsim.g);
        dsim.pos += dsim.vel * dt + 0.5 * acc * dt * dt;
        dsim.vel += acc * dt;
        dsim.att = (dsim.att * Eigen::Quaterniond(flyrat::so3::exp(dsim.omega * dt))).normalized();

        delay_q.pop_front();
        delay_q.push_back(StateSnap { dsim.pos, dsim.vel, dsim.att, dsim.omega });

        if (i >= 200) {
            tail_vz_sq += dsim.vel.z() * dsim.vel.z();
            tail_om_sq += dsim.omega.x() * dsim.omega.x() + dsim.omega.y() * dsim.omega.y();
            ++tail_n;
        }
        dnow += dt;
    }
    const double tail_vz_rms = std::sqrt(tail_vz_sq / tail_n);
    const double tail_om_rms = std::sqrt(tail_om_sq / (2.0 * tail_n));
    const double final_pos_err = (dsim.pos - Eigen::Vector3d(0.0, 0.0, 1.0)).norm();
    std::printf("[stick-lock+60ms-delay] tail_vz_rms=%.4f m/s, tail_om_rms=%.4f rad/s, final_err=%.4f m, min_thr=%u us\n",
        tail_vz_rms, tail_om_rms, final_pos_err, static_cast<unsigned>(min_thr_pulse));
    check(tail_vz_rms < 0.08, "60 ms delayed hover tail vz_rms < 0.08 m/s");
    check(tail_om_rms < 0.15, "60 ms delayed hover tail omega_rms < 0.15 rad/s");
    check(final_pos_err < 0.05, "60 ms delayed hover converges within 5 cm");
    check(min_thr_pulse >= 1180, "60 ms delayed hover never cuts throttle near idle");
}

void testPreEngageVioHealthInterlock()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    flyrat::pilot::AcroControllerInput in;
    in.now_s = 1.0;
    in.dt_s = 0.01;
    in.msp_active = true;
    in.msp_valid = true;
    in.armed = true;
    in.vio_valid = true;
    in.tof_valid = true;
    in.tof_height_m = 1.3;
    in.position_world = Eigen::Vector3d(0.0, 0.0, -10.0); // Flight 5 diverged z
    in.velocity_world = Eigen::Vector3d::Zero();
    in.vbat_valid = true;
    in.vbat_v = 11.4;
    in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);

    auto out = ctrl.update(in);
    check(out.mode == flyrat::pilot::ControlMode::kManual && !out.send_rc
            && out.engage_blocked_vio,
        "interlock blocks diverged z=-10 m vs tof=1.3 m");

    in.now_s += 0.01;
    in.position_world = Eigen::Vector3d(0.0, 0.0, 1.2);
    in.velocity_world = Eigen::Vector3d(3.0, 0.0, 0.0); // excessive speed
    out = ctrl.update(in);
    check(out.mode == flyrat::pilot::ControlMode::kManual && !out.send_rc
            && out.engage_blocked_vio,
        "interlock blocks excessive VIO speed > 2 m/s");

    in.velocity_world.setZero();
    for (int i = 0; i < 65; ++i) {
        in.now_s += 0.01;
        out = ctrl.update(in);
    }
    check(out.mode == flyrat::pilot::ControlMode::kVelocity && out.send_rc
            && !out.engage_blocked_vio,
        "healthy VIO passes interlock and enters kVelocity");
}

void testOnlinePhysicsThrustEstimation()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.hover_throttle = 0.35; // deliberately wrong cold-start seed
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    QuadSim sim;
    sim.hover_thr_true = 0.46; // heavy quad (true k_T = 9.80665 / 0.46 = 21.32)
    sim.vbat = 11.4;
    const double kt_true = sim.g / sim.hover_thr_true;

    constexpr double dt = 0.01;
    double now_s = 1.0;
    double kt_pre_wait = 0.0;

    // 2.0 s manual climbing (0.8 s @ 1520 us) + hovering (1.2 s @ 1460 us)
    // using FC MSP_RC[2] + IMU body-Z specific force.
    for (int i = 0; i < 200; ++i) {
        const std::uint16_t thr_p = (i < 80) ? 1520 : 1460;
        sim.step(Eigen::Vector3d::Zero(), (static_cast<double>(thr_p) - 1000.0) / 1000.0, dt);

        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = false;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = Eigen::Vector3d(0.0, 0.0, 0.8);
        in.velocity_world = Eigen::Vector3d::Zero();
        in.attitude_world_body = Eigen::Quaterniond::Identity();
        in.body_rates_flu = Eigen::Vector3d::Zero();
        in.body_accel_z_valid = true;
        in.body_accel_z = sim.thrust_accel;
        in.rc_throttle_valid = true;
        in.rc_throttle_pulse = thr_p;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, thr_p, 1500);
        const auto out = ctrl.update(in);
        kt_pre_wait = out.thrust_to_accel;
        now_s += dt;
    }
    const double rel_err = std::fabs(kt_pre_wait - kt_true) / kt_true;
    std::printf("[physics-kT] est=%.2f true=%.2f (rel_err=%.1f%%, hover_est=%.3f)\n",
        kt_pre_wait, kt_true, rel_err * 100.0, sim.g / kt_pre_wait);
    check(rel_err < 0.05, "physics k_T converges within 5% even during manual climb");

    // Deliberately shove raw_rc[2] up to 1500 us during kWait (Flight 5 trigger)
    // and confirm k_T stays frozen (no stick corruption).
    double kt_after_wait = kt_pre_wait;
    for (int i = 0; i < 18; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = Eigen::Vector3d(0.0, 0.0, 0.8);
        in.velocity_world = Eigen::Vector3d::Zero();
        in.attitude_world_body = Eigen::Quaterniond::Identity();
        in.body_rates_flu = Eigen::Vector3d::Zero();
        in.body_accel_z_valid = true;
        in.body_accel_z = 16.0; // extreme outlier must be ignored during kWait
        in.rc_throttle_valid = true;
        in.rc_throttle_pulse = 1500;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1500, 1500);
        const auto out = ctrl.update(in);
        kt_after_wait = out.thrust_to_accel;
        now_s += dt;
    }
    check(std::fabs(kt_after_wait - kt_pre_wait) / kt_pre_wait < 0.01,
        "k_T stays completely frozen during kWait stick transition");
}

void testNaturalHoverStickEngage()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.trajectory_mode = "hover";
    cfg.hover_throttle = 0.35;
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    QuadSim sim;
    sim.hover_thr_true = 0.35;
    sim.vbat = 11.4;
    constexpr double dt = 0.01;
    double now_s = 1.0;

    std::uint16_t max_ramp_thr = 0;
    double max_z_err = 0.0;
    bool saw_override_hover = false;
    bool saw_vel = false;

    // Hold throttle naturally at 1350 us throughout manual -> kWait -> kRamp -> 2s hover!
    for (int i = 0; i < 280; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = (i >= 10);
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = sim.thrust_accel;
        in.rc_throttle_valid = true;
        in.rc_throttle_pulse = 1350;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        const auto out = ctrl.update(in);
        if (out.mode == flyrat::pilot::ControlMode::kRamp) {
            max_ramp_thr = std::max(max_ramp_thr, out.channels[2]);
            sim.step(out.body_rates_cmd, out.throttle, dt);
            max_z_err = std::max(max_z_err, std::fabs(sim.pos.z() - 1.0));
        } else if (out.mode == flyrat::pilot::ControlMode::kVelocity) {
            saw_vel = true;
            saw_override_hover |= out.stick_override;
            sim.step(out.body_rates_cmd, out.throttle, dt);
            max_z_err = std::max(max_z_err, std::fabs(sim.pos.z() - 1.0));
        }
        now_s += dt;
    }
    std::printf("[natural-hover] max_ramp_thr=%u us, max|z-1.0|=%.4f m, override=%d\n",
        static_cast<unsigned>(max_ramp_thr), max_z_err, saw_override_hover ? 1 : 0);
    check(saw_vel && !saw_override_hover, "natural 1350 us engages cleanly without stick override");
    check(max_ramp_thr <= 1400, "natural engage keeps ramp throttle <= 1400 us");
    check(max_z_err < 0.05, "natural engage holds z within 5 cm");

    // Now push throttle up to 1500 us (+150 us above captured 1350 neutral) -> climbs!
    bool saw_climb_override = false;
    for (int i = 0; i < 120; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = sim.thrust_accel;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1500, 1500);
        const auto out = ctrl.update(in);
        saw_climb_override |= out.stick_override;
        sim.step(out.body_rates_cmd, out.throttle, dt);
        now_s += dt;
    }
    std::printf("[natural-climb] final_z=%.3f m, override=%d\n",
        sim.pos.z(), saw_climb_override ? 1 : 0);
    check(saw_climb_override && sim.pos.z() > 1.08,
        "raising throttle from 1350 to 1500 us climbs cleanly");
}

void stepGroundSim(QuadSim& sim, const Eigen::Vector3d& omega_cmd,
    double throttle_cmd, double dt)
{
    sim.step(omega_cmd, throttle_cmd, dt);
    if (sim.pos.z() < 0.0) {
        sim.pos.z() = 0.0;
        if (sim.vel.z() < 0.0) {
            sim.vel.z() = 0.0;
        }
        sim.vel.x() = 0.0;
        sim.vel.y() = 0.0;
        sim.att = Eigen::Quaterniond::Identity();
        sim.omega.setZero();
    }
}

void testGroundAutoTakeoffAndStickUnlock()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.trajectory_mode = "hover";
    cfg.enable_auto_takeoff = true;
    cfg.takeoff_height_m = 0.80;
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    QuadSim sim;
    sim.pos = Eigen::Vector3d(0.0, 0.0, 0.0);
    sim.vel.setZero();
    sim.att = Eigen::Quaterniond::Identity();
    sim.omega.setZero();
    sim.thrust_accel = 0.0;
    sim.hover_thr_true = 0.35;
    sim.vbat = 11.4;

    constexpr double dt = 0.01;
    double now_s = 1.0;
    bool saw_takeoff = false;
    bool saw_velocity = false;
    bool saw_unlocked_early = false;
    double max_z_after_vel = 0.0;
    double min_z_after_vel = 10.0;
    int vel_ticks = 0;

    // 1) Rest on floor with throttle at bottom (1000 us); flip AUX4 high at tick 5.
    // Keep throttle at 1000 us for 3 s after reaching kVelocity to verify bottom-stick lockout.
    for (int i = 0; i < 800; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = (i >= 5);
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = std::max(sim.thrust_accel, 9.80665 * (sim.pos.z() <= 0.001));
        in.tof_valid = (sim.pos.z() > 0.06);
        in.tof_height_m = sim.pos.z();
        in.tof_stamp_s = now_s;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1000, 1500);
        const auto out = ctrl.update(in);
        if (out.mode == flyrat::pilot::ControlMode::kTakeoff) {
            saw_takeoff = true;
        }
        if (out.mode == flyrat::pilot::ControlMode::kVelocity) {
            saw_velocity = true;
            if (out.throttle_stick_unlocked) {
                saw_unlocked_early = true;
            }
            max_z_after_vel = std::max(max_z_after_vel, sim.pos.z());
            min_z_after_vel = std::min(min_z_after_vel, sim.pos.z());
            ++vel_ticks;
        }
        if (out.send_rc) {
            stepGroundSim(sim, out.body_rates_cmd, out.throttle, dt);
        }
        now_s += dt;
        if (vel_ticks >= 300) {
            break;
        }
    }
    std::printf("[auto-takeoff] saw_takeoff=%d saw_vel=%d vel_ticks=%d z=[%.3f, %.3f] unlocked_early=%d\n",
        saw_takeoff ? 1 : 0, saw_velocity ? 1 : 0, vel_ticks,
        min_z_after_vel, max_z_after_vel, saw_unlocked_early ? 1 : 0);
    check(saw_takeoff, "ground AUX4 enters kTakeoff");
    check(saw_velocity && vel_ticks >= 300, "auto-takeoff transitions cleanly to kVelocity");
    check(!saw_unlocked_early, "bottom throttle 1000 us stays locked in kVelocity");
    check(std::fabs(max_z_after_vel - 0.80) < 0.08
            && std::fabs(min_z_after_vel - 0.80) < 0.08,
        "hover at 0.80 m holds within 8 cm despite bottom throttle stick");

    // 2) Move throttle stick into hover band (1350 us) -> unlocks cleanly!
    bool unlocked = false;
    for (int i = 0; i < 20; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = sim.thrust_accel;
        in.tof_valid = true;
        in.tof_height_m = sim.pos.z();
        in.tof_stamp_s = now_s;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1350, 1500);
        const auto out = ctrl.update(in);
        unlocked |= out.throttle_stick_unlocked;
        stepGroundSim(sim, out.body_rates_cmd, out.throttle, dt);
        now_s += dt;
    }
    check(unlocked, "throttle stick unlocks when moved into hover band (~1350 us)");

    // 3) Push throttle up to 1550 us -> climbs above 0.88 m!
    for (int i = 0; i < 120; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = sim.thrust_accel;
        in.tof_valid = true;
        in.tof_height_m = sim.pos.z();
        in.tof_stamp_s = now_s;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, 1550, 1500);
        const auto out = ctrl.update(in);
        stepGroundSim(sim, out.body_rates_cmd, out.throttle, dt);
        now_s += dt;
    }
    std::printf("[auto-takeoff-climb] final_z=%.3f m\n", sim.pos.z());
    check(sim.pos.z() > 0.88, "unlocked throttle stick climbs cleanly above 0.88 m");
}

void testGroundTakeoffAbortAndTiltGate()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.enable_auto_takeoff = true;
    cfg.takeoff_height_m = 0.80;
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    constexpr double dt = 0.01;
    double now_s = 1.0;

    // (a) Tilted 20 deg on floor -> blocked from entering kWait/kTakeoff.
    const Eigen::Quaterniond tilted(
        Eigen::AngleAxisd(20.0 * 3.14159265358979323846 / 180.0, Eigen::Vector3d::UnitX()));
    bool blocked = false;
    bool stayed_manual = true;
    for (int i = 0; i < 40; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = Eigen::Vector3d::Zero();
        in.velocity_world = Eigen::Vector3d::Zero();
        in.attitude_world_body = tilted;
        in.tof_valid = false;
        in.vbat_valid = true;
        in.vbat_v = 11.4;
        in.raw_rc = makeRawRc(1500, 1500, 1000, 1500);
        const auto out = ctrl.update(in);
        blocked |= out.engage_blocked_vio;
        stayed_manual &= (out.mode == flyrat::pilot::ControlMode::kManual);
        now_s += dt;
    }
    check(blocked && stayed_manual, "20 deg ground tilt blocks auto-takeoff");

    // (b) Held down on floor (never lifts off) -> aborts at max spool throttle and latches!
    bool saw_abort = false;
    bool stayed_latched = true;
    bool abort_send_rc = false;
    for (int i = 0; i < 250; ++i) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = true;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = Eigen::Vector3d::Zero();
        in.velocity_world = Eigen::Vector3d::Zero();
        in.attitude_world_body = Eigen::Quaterniond::Identity();
        in.tof_valid = false;
        in.vbat_valid = true;
        in.vbat_v = 11.4;
        in.raw_rc = makeRawRc(1500, 1500, 1000, 1500);
        const auto out = ctrl.update(in);
        if (out.takeoff_aborted) {
            saw_abort = true;
            stayed_latched &= (out.mode == flyrat::pilot::ControlMode::kManual);
            abort_send_rc |= out.send_rc;
        }
        now_s += dt;
    }
    check(saw_abort && stayed_latched && !abort_send_rc,
        "held-down spool aborts safely and stays latched in kManual");

    // (c) Dropping AUX4 low clears the abort latch!
    flyrat::pilot::AcroControllerInput low;
    low.now_s = now_s;
    low.dt_s = dt;
    low.msp_active = false;
    low.msp_valid = true;
    low.armed = true;
    low.vio_valid = true;
    low.raw_rc = makeRawRc(1500, 1500, 1000, 1500);
    const auto out_low = ctrl.update(low);
    check(!out_low.takeoff_aborted, "AUX4 low clears takeoff abort latch");
}

void testAutoLandAndCancel()
{
    auto cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
    cfg.trajectory_mode = "hover";
    cfg.enable_auto_takeoff = true;
    cfg.enable_auto_land = true;
    cfg.takeoff_height_m = 0.80;
    flyrat::pilot::AcroTrajectoryController ctrl(cfg);

    QuadSim sim;
    sim.pos = Eigen::Vector3d(0.0, 0.0, 0.0);
    sim.vel.setZero();
    sim.att = Eigen::Quaterniond::Identity();
    sim.omega.setZero();
    sim.thrust_accel = 0.0;
    sim.hover_thr_true = 0.35;
    sim.vbat = 11.4;

    constexpr double dt = 0.01;
    double now_s = 1.0;

    auto tick = [&](bool msp_active, std::uint16_t thr_us) {
        flyrat::pilot::AcroControllerInput in;
        in.now_s = now_s;
        in.dt_s = dt;
        in.msp_active = msp_active;
        in.msp_valid = true;
        in.armed = true;
        in.vio_valid = true;
        in.position_world = sim.pos;
        in.velocity_world = sim.vel;
        in.attitude_world_body = sim.att;
        in.body_rates_flu = sim.omega;
        in.body_accel_z_valid = true;
        in.body_accel_z = std::max(sim.thrust_accel, 9.80665 * (sim.pos.z() <= 0.001));
        in.tof_valid = (sim.pos.z() > 0.06);
        in.tof_height_m = sim.pos.z();
        in.tof_stamp_s = now_s;
        in.vbat_valid = true;
        in.vbat_v = sim.vbat;
        in.raw_rc = makeRawRc(1500, 1500, thr_us, 1500);
        const auto out = ctrl.update(in);
        if (out.send_rc) {
            stepGroundSim(sim, out.body_rates_cmd, out.throttle, dt);
        }
        now_s += dt;
        return out;
    };

    // Take off to 0.80 m
    for (int i = 0; i < 600; ++i) {
        const auto out = tick(i >= 5, 1000);
        if (out.mode == flyrat::pilot::ControlMode::kVelocity && i > 200) {
            break;
        }
    }
    // Unlock throttle stick in hover band (1350 us)
    for (int i = 0; i < 30; ++i) {
        tick(true, 1350);
    }
    // Hold low throttle (1050 us) for 1.2 s -> enter kLand
    bool entered_land = false;
    for (int i = 0; i < 150; ++i) {
        const auto out = tick(true, 1050);
        if (out.mode == flyrat::pilot::ControlMode::kLand) {
            entered_land = true;
            break;
        }
    }
    check(entered_land, "holding throttle low after unlock triggers kLand");

    // Cancel landing mid-descent by pushing throttle back to hover (1350 us)
    bool cancelled = false;
    for (int i = 0; i < 30; ++i) {
        const auto out = tick(true, 1350);
        if (out.mode == flyrat::pilot::ControlMode::kVelocity) {
            cancelled = true;
            break;
        }
    }
    check(cancelled, "pushing throttle to hover cancels kLand back to kVelocity");

    // Trigger kLand again and let it descend smoothly to touchdown
    bool touched_down = false;
    std::uint16_t td_pulse = 1500;
    double td_thr = 1.0;
    for (int i = 0; i < 800; ++i) {
        const auto out = tick(true, 1050);
        if (out.land_touched_down) {
            touched_down = true;
            td_pulse = out.channels[2];
            td_thr = out.throttle;
            break;
        }
    }
    // Verify latched idle stays at 1000 us while AUX4 remains high
    const auto out_after = tick(true, 1350);
    std::printf("[auto-land] touched_down=%d final_z=%.3f td_pulse=%u after_pulse=%u\n",
        touched_down ? 1 : 0, sim.pos.z(),
        static_cast<unsigned>(td_pulse), static_cast<unsigned>(out_after.channels[2]));
    check(touched_down && td_pulse == 1000 && td_thr == 0.0,
        "auto-land touches down smoothly and cuts throttle to idle 1000 us");
    check(out_after.land_touched_down && out_after.channels[2] == 1000,
        "auto-land stays latched at idle while AUX4 remains high");
}

} // namespace

int main()
{
    testHoverAndBatterySag();
    testRampBumplessNoThrottleSurge();
    testPreEngageVioHealthInterlock();
    testOnlinePhysicsThrustEstimation();
    testNaturalHoverStickEngage();
    testGroundAutoTakeoffAndStickUnlock();
    testGroundTakeoffAbortAndTiltGate();
    testAutoLandAndCancel();
    testStickOverrideLocksOnceAndDelayedHover();
    testSquareOmmpcTracking();
    testEsdfWallBraking();
    testFallbackAndVioLossLeveling();
    if (g_failures != 0) {
        std::printf("%d acro controller check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("acro controller 6-DoF tests passed\n");
    return 0;
}
