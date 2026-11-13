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

    const Eigen::Quaterniond tilted(
        Eigen::AngleAxisd(30.0 * 3.14159265358979323846 / 180.0,
            Eigen::Vector3d::UnitY()));
    sample = flyrat::estimation::extract_downward_height(frame, tilted, 10.0, config);
    check(sample.valid, "30 degree tilt is valid");
    check(near(sample.height_m, std::cos(30.0 * 3.14159265358979323846 / 180.0), 1e-6),
        "tilt compensation");

    auto few = frame;
    for (std::size_t i = 3; i < few.zones.size(); ++i) {
        few.zones[i].target_status = 0;
    }
    sample = flyrat::estimation::extract_downward_height(few, upright, 10.0, config);
    check(!sample.valid, "too few valid zones");

    std::cout << "tof height tests passed\n";
    return 0;
}
