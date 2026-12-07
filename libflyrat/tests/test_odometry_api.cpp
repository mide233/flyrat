// SPDX-License-Identifier: MIT
//
// Contract checks for the monocular-inertial + ToF odometry API.
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "flyrat/odometry/odometry.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what)
{
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

template <typename Fn>
bool throws_odometry_error(Fn&& fn)
{
    try {
        fn();
        return false;
    } catch (const flyrat::odometry::OdometryError&) {
        return true;
    }
}

} // namespace

int main()
{
    using namespace flyrat::odometry;

    check(throws_odometry_error([] {
        Options opts;
        Odometry odom(opts);
    }), "reject empty config path");

    check(throws_odometry_error([] {
        Options opts;
        opts.camera_config_path = "/nonexistent/ov9281.yaml";
        Odometry odom(opts);
    }), "reject missing config file");

    Options opts;
    opts.mode = Mode::kImuMono;
    opts.camera_config_path = FLYRAT_TEST_CAMERA_CONFIG;
    Odometry odom(opts);

    check(throws_odometry_error([&] {
        ImageView empty;
        (void)odom.track(empty, 1.0, {});
    }), "reject empty image");

    std::vector<std::uint8_t> buf(640 * 400, 128);
    ImageView view { 640, 400, 640, buf.data() };
    const Result r = odom.track(view, 1.0, {});
    check(r.state == State::kNotInitialized, "uninitialized without IMU history");

    odom.reset();
    odom.shutdown();
    odom.shutdown(); // idempotent

    check(throws_odometry_error([&] {
        (void)odom.track(view, 2.0, {});
    }), "reject track after shutdown");

    if (g_failures != 0) {
        std::printf("%d odometry API check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("odometry API checks passed\n");
    return 0;
}
