// SPDX-License-Identifier: MIT
//
// Compile-time/runtime smoke test for the hardware public headers. It does not
// touch I2C or GPIO.
#include <cmath>
#include <cstdio>
#include <string>

#include "flyrat/hardware/imu.hpp"
#include "flyrat/hardware/tof.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const std::string& what)
{
    if (!condition) {
        std::printf("FAIL: %s\n", what.c_str());
        ++g_failures;
    }
}

} // namespace

int main()
{
    flyrat::hardware::TofZone zone;
    zone.target_status = 5;
    check(zone.valid(), "status 5 is valid");
    zone.target_status = 9;
    check(zone.valid(), "status 9 is valid");
    zone.target_status = 0;
    check(!zone.valid(), "status 0 is invalid");

    flyrat::hardware::TofFrame frame;
    frame.sensor = 2;
    frame.resolution = 4;
    frame.zones[0].distance_mm = 1234;
    check(frame.sensor == 2 && frame.resolution == 4 && frame.zones[0].distance_mm == 1234,
        "frame fields");

    flyrat::hardware::TofConfig config;
    check(config.sensor_count == 1, "one downward sensor by default");
    check(config.i2c_device == "/dev/i2c-7", "default ToF I2C device is /dev/i2c-7");
    check(config.gpio_chip == "/dev/gpiochip0", "default ToF GPIO chip is /dev/gpiochip0");
    check(config.lpn_gpio[0] == 39 && config.lpn_gpio[1] == 40,
        "Cubie A7Z default LPn lines");
    check(flyrat::hardware::kTofAddresses[0] == 0x60 &&
              flyrat::hardware::kTofAddresses[3] == 0x66,
        "hardcoded ToF addresses");
    check(flyrat::hardware::kTofDefaultAddress == 0x52, "ToF default address");

    flyrat::hardware::TofFrame proj_frame;
    proj_frame.resolution = 4;
    for (int i = 0; i < 16; ++i) {
        proj_frame.zones[static_cast<std::size_t>(i)].distance_mm = 1000;
        proj_frame.zones[static_cast<std::size_t>(i)].target_status = 5;
        proj_frame.zones[static_cast<std::size_t>(i)].nb_target = 1;
    }
    const auto pts = flyrat::hardware::project_tof_points(proj_frame, 45.0);
    check(pts.size() == 16, "project_tof_points returns all 16 valid zones");
    check(pts[0].x < 0.0f && pts[0].y < 0.0f && std::fabs(pts[0].z - 1.0f) < 1e-4f,
        "top-left ToF zone uses planar Z-depth projection");

    proj_frame.zones[0].distance_mm = 20;
    const auto pts_masked = flyrat::hardware::project_tof_points(proj_frame, 45.0);
    check(pts_masked.size() == 15,
        "project_tof_points default min_range_m skips 20mm tray occlusion");

    if (g_failures != 0) {
        std::printf("%d hardware header check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("hardware header tests passed\n");
    return 0;
}
