// SPDX-License-Identifier: MIT
//
// Full nonlinear 6-DoF rigid-body closed-loop verification of
// AcroTrajectoryController (Ommpc primary + Se3GeometricController fallback +
// SmoothTrajectory + SafetyShield + vbat feedforward + AUX4/VIO failsafes).
#include <cmath>
#include <cstdio>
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
        ++n;
        now_s += dt;
    }
    const double rms = std::sqrt(sq_err / n);
    const double avg_ms = solve_sum / n;
    std::printf("[ommpc-square] RMS=%.4f m, avg_solve=%.3f ms, fallbacks=%d\n",
        rms, avg_ms, fallbacks);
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

} // namespace

int main()
{
    testHoverAndBatterySag();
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
