// SPDX-License-Identifier: MIT
#include <cmath>
#include <cstdio>

#include "flyrat/control/smooth_trajectory.hpp"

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

    const auto hover = SmoothTrajectory::makeHover(Eigen::Vector3d(1.0, -0.5, 1.2), 0.3);
    check(!hover.empty(), "hover trajectory non-empty");
    const auto h_ref = hover.sample(5.0);
    check((h_ref.position - Eigen::Vector3d(1.0, -0.5, 1.2)).norm() < 1e-9,
        "hover position exact");
    check(h_ref.velocity.norm() < 1e-9 && h_ref.acceleration.norm() < 1e-9,
        "hover vel and accel zero");

    TrajectoryLimits lim;
    lim.max_speed_mps = 0.8;
    lim.max_accel_mps2 = 1.2;
    const auto sq = SmoothTrajectory::makeSquare(
        Eigen::Vector3d(0.0, 0.0, 1.2), 1.0, 0.0, lim, YawMode::kHold);
    check(sq.segmentCount() == 4 && sq.duration() > 4.0, "square has 4 segments");

    double max_v = 0.0;
    double max_a = 0.0;
    Eigen::Vector3d prev_p = sq.sample(0.0).position;
    Eigen::Vector3d prev_v = sq.sample(0.0).velocity;
    bool cont_ok = true;
    const double dt = 0.01;
    for (double t = 0.0; t <= sq.duration() + 1e-6; t += dt) {
        const auto r = sq.sample(t);
        max_v = std::max(max_v, r.velocity.head<2>().norm());
        max_a = std::max(max_a, r.acceleration.head<2>().norm());
        if (t > 0.0) {
            if ((r.position - prev_p).norm() > 0.05 || (r.velocity - prev_v).norm() > 0.05) {
                cont_ok = false;
            }
        }
        prev_p = r.position;
        prev_v = r.velocity;
    }
    check(cont_ok, "position and velocity C1/C2 continuous");
    check(max_v <= lim.max_speed_mps * 1.05, "square respects max speed");
    check(max_a <= lim.max_accel_mps2 * 1.05, "square respects max accel");
    check((sq.sample(sq.duration()).position - Eigen::Vector3d(0.0, 0.0, 1.2)).norm() < 1e-6,
        "square returns cleanly to start");

    const auto horizon = sq.sampleHorizon(1.0, 15, 0.02);
    check(horizon.size() == 15, "sampleHorizon returns exact horizon length");

    // Yaw follow mode turns along velocity direction.
    const auto follow = SmoothTrajectory::makeLineShuttle(
        Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d(0.0, 1.5, 0.0),
        0.0, lim, YawMode::kFollowVelocity);
    const double yaw_mid = follow.sample(0.25 * follow.duration()).yaw;
    check(std::fabs(yaw_mid - 1.5707963) < 0.2, "kFollowVelocity aligns yaw toward +y");

    if (g_failures != 0) {
        std::printf("%d smooth trajectory check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("smooth trajectory tests passed (sq dur=%.2fs max_v=%.2f max_a=%.2f)\n",
        sq.duration(), max_v, max_a);
    return 0;
}
