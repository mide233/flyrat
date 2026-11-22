// SPDX-License-Identifier: MIT
#include <cmath>
#include <cstdlib>
#include <iostream>

#include "flyrat/estimation/vertical_kalman.hpp"

namespace {

void check(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        std::exit(1);
    }
}

bool near(double a, double b, double tol)
{
    return std::fabs(a - b) <= tol;
}

flyrat::estimation::VerticalKalmanInput makeInput(double stamp, double vio_z,
    bool tof_valid, double tof_height, double tof_stamp, bool new_measurement)
{
    flyrat::estimation::VerticalKalmanInput input;
    input.stamp_s = stamp;
    input.vio_z = vio_z;
    input.vio_valid = true;
    input.tof.valid = tof_valid;
    input.tof.height_m = tof_height;
    input.tof.stamp_s = tof_stamp;
    input.new_measurement = new_measurement;
    return input;
}

} // namespace

int main()
{
    const double dt = 0.04; // 25 Hz ToF and pipeline rate

    // 1. Initialisation and a static height.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        flyrat::estimation::VerticalKalmanOutput out;
        double t = 0.0;
        for (int i = 0; i < 10; ++i, t += dt) {
            out = filter.update(makeInput(t, 0.5, true, 1.25, t, true));
        }
        check(filter.initialized(), "initialised after the init samples");
        check(out.vertical_valid, "valid while the range is fresh");
        check(!out.degraded, "not degraded while the range is fresh");
        check(near(out.height_m, 1.25, 0.01), "height matches the range");
        check(near(out.vz, 0.0, 0.02), "static height gives zero velocity");
        // The reported height stays in the VIO frame.
        check(near(out.z, 0.5 + (1.25 - 1.25), 0.02),
            "reported height keeps the VIO frame offset");
    }

    // 2. A constant sink must be tracked without a bias. This is the case the
    //    old proportional corrector failed: it reported ~0 while sinking.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        double h = 1.2;
        const double sink = -0.05;
        flyrat::estimation::VerticalKalmanOutput out;
        for (int i = 0; i < 750; ++i, t += dt) { // 30 s
            out = filter.update(makeInput(t, 0.0, true, h, t, true));
            h += sink * dt;
        }
        check(near(out.vz, sink, 0.015), "constant sink is tracked");
        check(near(out.height_m, h, 0.03), "height follows the range");
    }

    // 3. A step in climb rate is picked up with bounded lag.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        double h = 1.0;
        flyrat::estimation::VerticalKalmanOutput out;
        for (int i = 0; i < 50; ++i, t += dt) {
            out = filter.update(makeInput(t, 0.0, true, h, t, true));
        }
        const double climb = 0.5;
        for (int i = 0; i < 50; ++i, t += dt) { // 2 s at 0.5 m/s
            out = filter.update(makeInput(t, 0.0, true, h, t, true));
            h += climb * dt;
        }
        check(out.vz > 0.35, "a 0.5 m/s climb is picked up within 2 s");
    }

    // 4. A single outlier is rejected instead of dragging the estimate.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        flyrat::estimation::VerticalKalmanOutput out;
        for (int i = 0; i < 30; ++i, t += dt) {
            out = filter.update(makeInput(t, 0.0, true, 1.0, t, true));
        }
        out = filter.update(makeInput(t, 0.0, true, 1.8, t, true)); // 0.8 m jump
        check(near(out.height_m, 1.0, 0.05), "outlier is gated out");
        t += dt;
        out = filter.update(makeInput(t, 0.0, true, 1.0, t, true));
        check(near(out.height_m, 1.0, 0.05), "estimate recovers after the outlier");
    }

    // 5. A long dropout free-runs the velocity, is marked degraded, then
    //    invalid so the controller falls back to VIO.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        double h = 1.0;
        flyrat::estimation::VerticalKalmanOutput out;
        for (int i = 0; i < 100; ++i, t += dt) {
            out = filter.update(makeInput(t, 0.0, true, h, t, true));
            h -= 0.02 * dt;
        }
        const double vz_before = out.vz;
        for (int i = 0; i < 13; ++i, t += dt) { // 0.5 s, past the 0.2 s timeout
            out = filter.update(makeInput(t, 0.0, false, 0.0, 0.0, false));
        }
        check(out.degraded, "dropout past the timeout is marked degraded");
        check(out.vertical_valid, "short dropout stays valid");
        check(near(out.vz, vz_before, 0.01), "velocity free-runs through a dropout");
        for (int i = 0; i < 50; ++i, t += dt) { // 2 more seconds
            out = filter.update(makeInput(t, 0.0, false, 0.0, 0.0, false));
        }
        check(!out.vertical_valid, "long dropout becomes invalid");
    }

    // 6. Re-anchoring: a floor reference jump is accepted after 1 s instead of
    //    being rejected forever.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        flyrat::estimation::VerticalKalmanOutput out;
        for (int i = 0; i < 30; ++i, t += dt) {
            out = filter.update(makeInput(t, 0.0, true, 1.0, t, true));
        }
        for (int i = 0; i < 40; ++i, t += dt) { // 1.6 s of the new reference
            out = filter.update(makeInput(t, 0.0, true, 1.0 + 0.6, t, true));
        }
        check(near(out.height_m, 1.6, 0.08),
            "a persistent reference jump is re-anchored");
    }

    std::cout << "vertical kalman tests passed\n";
    return 0;
}
