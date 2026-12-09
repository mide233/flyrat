// SPDX-License-Identifier: MIT
#include <cmath>
#include <cstdlib>
#include <iostream>

#include "flyrat/estimation/tof_height.hpp"

namespace {

void check(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        std::exit(1);
    }
}

bool near(double a, double b, double tol = 1e-6)
{
    return std::fabs(a - b) <= tol;
}

} // namespace

int main()
{
    flyrat::hardware::TofFrame frame;
    frame.resolution = 4;
    for (auto& zone : frame.zones) {
        zone.distance_mm = 1000;
        zone.target_status = 5;
        zone.nb_target = 1;
    }

    flyrat::estimation::TofHeightConfig config;
    const Eigen::Quaterniond upright = Eigen::Quaterniond::Identity();

    auto sample = flyrat::estimation::extract_downward_height(frame, upright, 10.0, config);
    check(sample.valid, "flat floor is valid");
    check(near(sample.height_m, 1.0), "flat floor height");
    check(sample.valid_zones == 16, "all zones valid");

    config.lever_arm_z = -0.05;
    sample = flyrat::estimation::extract_downward_height(frame, upright, 10.0, config);
    check(near(sample.height_m, 1.05), "lever arm compensation");
    config.lever_arm_z = 0.0;

    // Realistic horizontal floor at h = 1.0 m viewed from a 20-deg tilted drone:
    // each ray hits the floor at z_tof = h / (-optic_ray_world.z).
    const Eigen::Quaterniond tilted20(
        Eigen::AngleAxisd(20.0 * 3.14159265358979323846 / 180.0,
            Eigen::Vector3d::UnitY()));
    {
        flyrat::hardware::TofFrame flat_tilted;
        flat_tilted.resolution = 4;
        const Eigen::Matrix3d R_w_tof = tilted20.toRotationMatrix() * config.R_body_tof;
        const double half_tan = std::tan(0.5 * config.fov_deg * 3.14159265358979323846 / 180.0);
        for (int i = 0; i < 16; ++i) {
            const int row = i / 4;
            const int col = i % 4;
            const double nx = (col + 0.5) / 4.0 * 2.0 - 1.0;
            const double ny = (row + 0.5) / 4.0 * 2.0 - 1.0;
            const Eigen::Vector3d ray_w = R_w_tof * Eigen::Vector3d(nx * half_tan, ny * half_tan, 1.0);
            const double z_tof = 1.0 / (-ray_w.z());
            flat_tilted.zones[i].distance_mm = static_cast<std::int16_t>(std::lround(z_tof * 1000.0));
            flat_tilted.zones[i].target_status = 5;
            flat_tilted.zones[i].nb_target = 1;
        }
        sample = flyrat::estimation::extract_downward_height(flat_tilted, tilted20, 10.0, config);
        check(sample.valid, "20 deg tilt over flat floor is valid");
        check(sample.planar, "20 deg tilt over flat floor is planar");
        check(near(sample.height_m, 1.0, 2e-3), "20 deg per-zone tilt projection recovers 1.0 m");
        check(sample.spread_m < 0.01, "flat floor has near-zero projected spread");
    }

    // Excessive bank (> 25 deg) or inverted roll/flip must disable ToF aiding.
    const Eigen::Quaterniond tilted35(
        Eigen::AngleAxisd(35.0 * 3.14159265358979323846 / 180.0,
            Eigen::Vector3d::UnitX()));
    sample = flyrat::estimation::extract_downward_height(frame, tilted35, 10.0, config);
    check(!sample.valid, "35 deg roll exceeds max_tilt_deg");

    const Eigen::Quaterniond inverted(
        Eigen::AngleAxisd(3.14159265358979323846, Eigen::Vector3d::UnitX()));
    sample = flyrat::estimation::extract_downward_height(frame, inverted, 10.0, config);
    check(!sample.valid, "inverted flip is rejected");

    // Table edge / box partially underneath (half zones at 0.5 m, half at 1.0 m).
    auto step_edge = frame;
    for (int i = 0; i < 8; ++i) {
        step_edge.zones[i].distance_mm = 500;
    }
    sample = flyrat::estimation::extract_downward_height(step_edge, upright, 10.0, config);
    check(!sample.planar && !sample.valid, "non-planar step edge is rejected");

    auto few = frame;
    for (std::size_t i = 5; i < few.zones.size(); ++i) {
        few.zones[i].target_status = 0;
    }
    sample = flyrat::estimation::extract_downward_height(few, upright, 10.0, config);
    check(!sample.valid, "too few valid zones");

    std::cout << "tof height tests passed\n";
    return 0;
}
