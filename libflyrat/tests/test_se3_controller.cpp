// SPDX-License-Identifier: MIT
#include <cmath>
#include <cstdio>

#include "flyrat/control/se3_controller.hpp"
#include "flyrat/control/smooth_trajectory.hpp"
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

} // namespace

int main()
{
    using namespace flyrat;

    Se3ControllerConfig cfg;
    Se3GeometricController ctrl(cfg);

    // 1) Equilibrium hover check.
    MpcState st;
    st.position = Eigen::Vector3d(0.0, 0.0, 1.0);
    MpcReference ref;
    ref.position = st.position;
    const auto cmd_eq = ctrl.compute(st, ref);
    check(cmd_eq.solved, "SE3 equilibrium solved");
    check(cmd_eq.body_rates.norm() < 1e-6, "SE3 hover body rates zero");
    check(std::fabs(cmd_eq.thrust - 0.35) < 1e-3, "SE3 hover thrust equals 0.35");

    // 2) Closed-loop 6-DoF rigid-body square trajectory tracking check.
    TrajectoryLimits lim;
    lim.max_speed_mps = 0.8;
    lim.max_accel_mps2 = 1.2;
    const auto traj = SmoothTrajectory::makeSquare(
        Eigen::Vector3d(0.0, 0.0, 1.0), 1.0, 0.0, lim, YawMode::kHold);

    constexpr double dt = 0.01;
    const double g = cfg.gravity;
    double err_sq_sum = 0.0;
    int steps = 0;
    const double total_t = traj.duration() + 0.5;
    for (double t = 0.0; t <= total_t; t += dt) {
        const auto r = traj.sample(t);
        const auto cmd = ctrl.compute(st, r);

        // First-order inner rate loop lag (tau = 0.02 s) and thrust propagation.
        const Eigen::Vector3d omega_actual = cmd.body_rates;
        const Eigen::Matrix3d R = st.attitude.toRotationMatrix();
        const Eigen::Vector3d acc = R.col(2) * cmd.thrust_accel - Eigen::Vector3d(0.0, 0.0, g);
        st.position += st.velocity * dt + 0.5 * acc * dt * dt;
        st.velocity += acc * dt;
        st.attitude = (st.attitude * Eigen::Quaterniond(so3::exp(omega_actual * dt))).normalized();
        st.body_rates = omega_actual;

        const double e = (r.position - st.position).norm();
        err_sq_sum += e * e;
        ++steps;
    }
    const double rms = std::sqrt(err_sq_sum / std::max(1, steps));
    check(rms < 0.06, "SE3 6-DoF square tracking RMS < 6 cm");

    // 3) Leveling fallback check from 25 deg roll tilt.
    const Eigen::Quaterniond tilted(
        Eigen::AngleAxisd(25.0 * 3.141592653589793 / 180.0, Eigen::Vector3d::UnitX()));
    const auto lvl = ctrl.levelCommand(tilted, 0.0, 0.0, cfg.thrust_to_accel);
    check(lvl.body_rates.x() < -1.0 && std::fabs(lvl.body_rates.y()) < 1e-6,
        "levelCommand drives negative roll rate to recover +25 deg roll");

    if (g_failures != 0) {
        std::printf("%d SE3 controller check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("SE3 controller tests passed (square RMS=%.3f m)\n", rms);
    return 0;
}
