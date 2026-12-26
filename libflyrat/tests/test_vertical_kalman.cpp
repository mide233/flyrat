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

    // 7. Obstacle overflight (reproducing r0005 t=165.8-167.2 s): flying over
    //    a 0.65 m obstacle for 1.4 s and returning to the floor shifts only
    //    floor_z while world z and vz stay continuous with zero spike.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        flyrat::estimation::VerticalKalmanOutput out;
        auto makeImuInput = [&](double stamp, double tof_h, double az) {
            auto in = makeInput(stamp, 1.75, true, tof_h, stamp, true);
            in.accel_valid = true;
            in.accel_z = az;
            return in;
        };
        for (int i = 0; i < 25; ++i, t += dt) {
            out = filter.update(makeImuInput(t, 1.75, 0.0));
        }
        check(near(out.z, 1.75, 0.02), "hover anchored at 1.75 m");
        check(near(out.floor_z, 0.0, 0.02), "initial floor_z is 0.0 m");

        // Fly onto 0.65 m obstacle (tof drops to 1.10 m) for 1.4 s.
        for (int i = 0; i < 35; ++i, t += dt) {
            out = filter.update(makeImuInput(t, 1.10, 0.0));
            check(std::fabs(out.vz) < 0.10,
                "obstacle step-on emits no vz spike");
            check(near(out.z, 1.75, 0.05),
                "obstacle step-on causes no world z drop");
        }
        check(near(out.floor_z, 0.65, 0.05),
            "floor_z shifts seamlessly to +0.65 m obstacle top");

        // Leave obstacle back to floor (tof rises back to 1.75 m) for 1.4 s.
        for (int i = 0; i < 35; ++i, t += dt) {
            out = filter.update(makeImuInput(t, 1.75, 0.0));
            check(std::fabs(out.vz) < 0.10,
                "obstacle step-off emits no vz spike");
            check(near(out.z, 1.75, 0.05),
                "obstacle step-off causes no world z jump");
        }
        check(near(out.floor_z, 0.0, 0.05),
            "floor_z returns seamlessly to 0.0 m floor");
    }

    // 8. IMU-aided vertical acceleration tracking responds tightly to a +1 m/s^2 step.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        double z = 1.0;
        double vz = 0.0;
        flyrat::estimation::VerticalKalmanOutput out;
        for (int i = 0; i < 20; ++i, t += dt) {
            auto in = makeInput(t, z, true, z, t, true);
            in.accel_valid = true;
            in.accel_z = 0.0;
            out = filter.update(in);
        }
        const double az = 1.0;
        for (int i = 0; i < 13; ++i, t += dt) { // 0.52 s
            z += vz * dt + 0.5 * az * dt * dt;
            vz += az * dt;
            auto in = makeInput(t, z, true, z, t, true);
            in.accel_valid = true;
            in.accel_z = az;
            out = filter.update(in);
        }
        check(near(out.vz, vz, 0.06),
            "IMU-aided filter tracks +1 m/s^2 acceleration with low lag");
        check(near(out.z, z, 0.04),
            "IMU-aided filter tracks position accurately");
    }

    // 9. Biased IMU + 2.5 s unstable obstacle edge (reproducing r0005
    //    t=174-178 s): gentle VIO aiding must prevent quadratic runaway and
    //    keep world z within 0.12 m of VIO with zero +1.0 m lock-in.
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        flyrat::estimation::VerticalKalmanOutput out;
        auto makeVioImu = [&](double stamp, double tof_h) {
            auto in = makeInput(stamp, 1.60, true, tof_h, stamp, true);
            in.vio_vz = 0.0;
            in.vio_vz_valid = true;
            in.accel_valid = true;
            in.accel_z = 0.25; // persistent residual accel bias
            return in;
        };
        for (int i = 0; i < 25; ++i, t += dt) {
            out = filter.update(makeVioImu(t, 1.60));
        }
        // Unstable obstacle ramp 0.90 -> 1.50 m over 2.5 s. Gentle VIO aiding
        // prevents quadratic IMU bias runaway even if floor_z re-anchors on
        // the slowly rising ramp; world z stays bounded and vz has zero spike.
        for (int i = 0; i < 63; ++i, t += dt) {
            const double tof_ramp = 0.90 + 0.60 * (static_cast<double>(i) / 62.0);
            out = filter.update(makeVioImu(t, tof_ramp));
            check(near(out.z, 1.60, 0.15),
                "gentle VIO aiding prevents IMU bias runaway over obstacle edge");
            check(std::fabs(out.vz) < 0.20,
                "gentle VIO aiding bounds vz during obstacle rejection");
        }
        // Return to flat floor at 1.60 m
        for (int i = 0; i < 25; ++i, t += dt) {
            out = filter.update(makeVioImu(t, 1.60));
            check(near(out.z, 1.60, 0.12),
                "world z returns cleanly without +1.0 m lock-in");
        }
    }

    // 10. Low-altitude ground liftoff anchors floor_z = 0.0 and single
    //     non-planar ToF frames report finite tof_age_s (not inf).
    {
        flyrat::estimation::VerticalKalmanFilter filter;
        double t = 0.0;
        flyrat::estimation::VerticalKalmanOutput out;
        for (int i = 0; i < 8; ++i, t += dt) {
            out = filter.update(makeInput(t, -0.05, true, 0.09, t, true));
        }
        check(filter.initialized(), "ground liftoff initialized");
        check(near(out.floor_z, 0.0, 1e-6), "ground liftoff anchors floor_z = 0.0");
        check(near(out.z, 0.09, 0.01), "ground liftoff z tracks true AGL height_m");
        // Single non-planar frame (tof.valid = false) must report finite age ≈ dt.
        out = filter.update(makeInput(t, 0.09, false, 0.0, t, false));
        check(out.vertical_valid, "single non-planar frame stays valid");
        check(std::isfinite(out.tof_age_s) && near(out.tof_age_s, dt, 0.01),
            "single non-planar frame reports finite tof_age_s");
    }

    std::cout << "vertical kalman tests passed\n";
    return 0;
}
