// SPDX-License-Identifier: MIT
#include <cmath>
#include <cstdio>
#include <vector>

#include "flyrat/control/safety_shield.hpp"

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

    mapping::LocalOccupancyGrid grid;
    const Eigen::Vector3d origin(0.05, 0.05, 1.05);
    std::vector<Eigen::Vector3d> wall;
    for (int iy = -10; iy <= 10; ++iy) {
        for (int iz = -6; iz <= 6; ++iz) {
            wall.emplace_back(1.05, iy * 0.10 + 0.05, 1.05 + iz * 0.10);
        }
    }
    grid.integrateScan(origin, wall);
    grid.integrateScan(origin, wall);
    grid.updateEsdf();

    SafetyShieldConfig cfg;
    cfg.d_slow_m = 1.00;
    cfg.d_stop_m = 0.45;
    cfg.d_repulse_m = 0.35;
    cfg.lookahead_m = 0.0;
    SafetyShield shield(cfg);

    // 1) Far from wall (x = -0.25 -> dist ~1.30 m): unimpeded.
    const auto far_out = shield.filter(
        Eigen::Vector3d(-0.25, 0.05, 1.05), Eigen::Vector3d(0.8, 0.0, 0.0), 0.0, &grid);
    check(!far_out.braking && std::fabs(far_out.velocity_world.x() - 0.8) < 1e-6,
        "far from wall leaves velocity unimpeded");

    // 2) Inside slowdown band (x = 0.35 -> dist ~0.70 m): attenuated, tangential free.
    const auto slow_out = shield.filter(
        Eigen::Vector3d(0.35, 0.05, 1.05), Eigen::Vector3d(0.8, 0.5, 0.0), 0.0, &grid);
    check(slow_out.braking && slow_out.velocity_world.x() > 0.0 && slow_out.velocity_world.x() < 0.6,
        "slowdown band attenuates inward velocity");
    check(std::fabs(slow_out.velocity_world.y() - 0.5) < 0.05,
        "tangential velocity remains unimpeded");

    // 3) At stop distance (x = 0.60 -> dist ~0.45 m): inward stops, retreat unimpeded.
    const auto stop_out = shield.filter(
        Eigen::Vector3d(0.60, 0.05, 1.05), Eigen::Vector3d(0.8, 0.0, 0.0), 0.0, &grid);
    check(stop_out.velocity_world.x() <= 0.02 && stop_out.accel_ff_scale < 0.05,
        "stop distance blocks inward velocity and accel feedforward");
    const auto retreat_out = shield.filter(
        Eigen::Vector3d(0.60, 0.05, 1.05), Eigen::Vector3d(-0.6, 0.0, 0.0), 0.0, &grid);
    check(std::fabs(retreat_out.velocity_world.x() - (-0.6)) < 1e-6,
        "retreat away from wall is unimpeded");

    // 4) Inside repulsion band (x = 0.80 -> dist ~0.25 m): positive push away (-x).
    const auto rep_out = shield.filter(
        Eigen::Vector3d(0.80, 0.05, 1.05), Eigen::Vector3d(0.2, 0.0, 0.0), 0.0, &grid);
    check(rep_out.velocity_world.x() < -0.05, "repulsion pushes away from wall");

    // 5) Raw forward ToF guard without occupancy grid.
    const auto tof_out = shield.filter(
        Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d(0.8, 0.0, 0.0), 0.0, nullptr, 0.40);
    check(tof_out.braking && tof_out.velocity_world.x() <= 1e-6,
        "raw forward ToF guard stops forward velocity at 0.40 m");

    // 6) Floor-dominated ESDF normal must not trigger braking during low hover.
    mapping::LocalOccupancyGrid floor_grid;
    const Eigen::Vector3d f_origin(0.05, 0.05, 0.55);
    std::vector<Eigen::Vector3d> floor_pts;
    for (int ix = -10; ix <= 10; ++ix) {
        for (int iy = -10; iy <= 10; ++iy) {
            floor_pts.emplace_back(ix * 0.10 + 0.05, iy * 0.10 + 0.05, 0.05);
        }
    }
    floor_grid.integrateScan(f_origin, floor_pts);
    floor_grid.integrateScan(f_origin, floor_pts);
    floor_grid.updateEsdf();

    const auto hover_floor = shield.filter(
        Eigen::Vector3d(0.05, 0.05, 0.30), Eigen::Vector3d::Zero(), 0.0, &floor_grid);
    check(!hover_floor.braking,
        "low hover above flat floor does not trigger ESDF braking");
    const auto horiz_floor = shield.filter(
        Eigen::Vector3d(0.05, 0.05, 0.30), Eigen::Vector3d(0.6, 0.0, 0.0), 0.0, &floor_grid);
    check(!horiz_floor.braking && std::fabs(horiz_floor.velocity_world.x() - 0.6) < 1e-6,
        "horizontal flight above flat floor is unimpeded");

    if (g_failures != 0) {
        std::printf("%d safety shield check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("safety shield tests passed\n");
    return 0;
}
