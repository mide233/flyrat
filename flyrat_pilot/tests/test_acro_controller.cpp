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
    // Start with AUX4 low (interlock clear), then engage through kWait + kRamp.
    for (int i = 0; i < 160; ++i) {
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
        // During manual kWait pass the true hover throttle pulse (1350 us at
        // 11.4 V, scaled for current vbat) so bumpless learning sees the
        // aircraft's real hover throttle rather than a fake 0.50 climb stick.
        const std::uint16_t hover_pulse = static_cast<std::uint16_t>(
            std::llround(1000.0 + 1000.0 * sim.hover_thr_true * (11.4 / sim.vbat)));
        in.raw_rc = makeRawRc(1500, 1500, i < 60 ? hover_pulse : 1500, 1500);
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
        in.raw_rc = makeRawRc();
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
        in.raw_rc = makeRawRc();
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
        in.raw_rc = makeRawRc(1500, 1900, 1500, 1500);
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

    // Phase 1: 20 manual ticks hovering at 1350 us (0.35) so bumpless learns it.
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
            in.vbat_valid = true;
            in.vbat_v = sim.vbat;
            in.raw_rc = (i < 51)
                ? makeRawRc(1500, 1500, 1350, 1500)
                : makeRawRc(1580, 1420, 1500, 1560);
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

    // Phase 2: closed-loop kWait + kRamp + 200 ticks kVelocity with centered
    // throttle stick (1500 us = 0.50), stepping QuadSim from decoded RC pulses.
    std::uint16_t max_ramp_thr_pulse = 0;
    double max_z_err = 0.0;
    int wait_ticks = 0;
    int ramp_ticks = 0;
    int vel_ticks = 0;
    while (vel_ticks < 200 && (wait_ticks + ramp_ticks + vel_ticks) < 400) {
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
        // Pilot holds manual hover throttle (1350 us) during kWait, then
        // centers throttle stick to 1500 us (0.50) upon entering kRamp/kVelocity.
        in.raw_rc = (wait_ticks < 51)
            ? makeRawRc(1500, 1500, 1350, 1500)
            : makeRawRc(1500, 1500, 1500, 1500);
        const auto out = ctrl.update(in);
        if (out.mode == flyrat::pilot::ControlMode::kManual
            || out.mode == flyrat::pilot::ControlMode::kWait) {
            ++wait_ticks;
        }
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
            in.raw_rc = makeRawRc(1500, 1680, 1500, 1500);
        } else {
            in.raw_rc = makeRawRc(1500, 1500, 1500, 1500);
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
            ? makeRawRc(1500, 1700, 1500, 1500)
            : makeRawRc(1500, 1500, 1500, 1500);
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
        in.raw_rc = makeRawRc(1500, 1500, 1500, 1500);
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
        sw.raw_rc = makeRawRc(1500, 1500, 1500, 1500);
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
        in.raw_rc = makeRawRc(1500, 1500, 1500, 1500);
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

} // namespace

int main()
{
    testHoverAndBatterySag();
    testRampBumplessNoThrottleSurge();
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
