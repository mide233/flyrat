// SPDX-License-Identifier: MIT
// Unit tests for 200 Hz IMU forward state propagation.

#include "flyrat/estimation/imu_predictor.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

namespace {

using flyrat::estimation::ImuAnchorState;
using flyrat::estimation::ImuPredictorConfig;
using flyrat::estimation::ImuPredictorSample;
using flyrat::estimation::predict_state_from_imu;

int g_failures = 0;

void check(bool cond, const char* msg)
{
    if (!cond) {
        std::printf("FAIL: %s\n", msg);
        ++g_failures;
    }
}

void approx(double actual, double expected, double tol, const char* msg)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tol) {
        std::printf("FAIL: %s (actual %.6f, expected %.6f +/- %.6f)\n",
            msg, actual, expected, tol);
        ++g_failures;
    }
}

void testStaticWithBiasStaysZero()
{
    ImuAnchorState anchor;
    anchor.valid = true;
    anchor.timestamp = 10.0;
    anchor.position = Eigen::Vector3d(1.0, -2.0, 1.5);
    anchor.velocity = Eigen::Vector3d::Zero();
    anchor.orientation = Eigen::Quaterniond::Identity();
    anchor.bias_accel = Eigen::Vector3d(0.15, -0.20, 0.30);
    anchor.bias_gyro = Eigen::Vector3d(0.01, -0.02, 0.03);

    std::vector<ImuPredictorSample> samples;
    for (int i = 0; i <= 20; ++i) {
        ImuPredictorSample s;
        s.timestamp = 10.0 + i * 0.005;
        s.accel = Eigen::Vector3d(0.0, 0.0, 9.80665) + anchor.bias_accel;
        s.gyro = anchor.bias_gyro;
        samples.push_back(s);
    }

    const auto pred = predict_state_from_imu(anchor, samples);
    check(pred.valid, "static prediction valid");
    approx(pred.horizon_s, 0.10, 1e-6, "propagates full 100 ms horizon");
    approx((pred.position - anchor.position).norm(), 0.0, 1e-6, "static position unchanged");
    approx(pred.velocity.norm(), 0.0, 1e-6, "static velocity stays zero");
    approx(pred.world_accel.norm(), 0.0, 1e-6, "static world accel is zero");
}

void testTiltedForwardAccelerationAndYawRotation()
{
    // Quad pitched nose-down 15 deg around body +Y (in FLU, +Y is left, so
    // +15 deg around +Y tilts body +Z forward into +X world), with thrust
    // balancing gravity (a_body_z = g / cos(15 deg)) -> world ax = g * tan(15 deg).
    constexpr double kG = 9.80665;
    constexpr double kPi = 3.14159265358979323846;
    const double pitch = 15.0 * kPi / 180.0;
    const double ax_true = kG * std::tan(pitch);

    ImuAnchorState anchor;
    anchor.valid = true;
    anchor.timestamp = 5.0;
    anchor.position = Eigen::Vector3d(0.0, 0.0, 1.0);
    anchor.velocity = Eigen::Vector3d(0.2, 0.0, 0.0);
    anchor.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));

    std::vector<ImuPredictorSample> samples;
    const double T = 0.06; // 60 ms latency compensation
    for (int i = 0; i <= 12; ++i) {
        ImuPredictorSample s;
        s.timestamp = 5.0 + i * 0.005;
        s.accel = Eigen::Vector3d(0.0, 0.0, kG / std::cos(pitch));
        s.gyro = Eigen::Vector3d::Zero();
        samples.push_back(s);
    }

    const auto pred = predict_state_from_imu(anchor, samples);
    check(pred.valid && pred.samples_used == 12, "tilted accel prediction valid");
    approx(pred.velocity.x(), 0.2 + ax_true * T, 1e-4, "vx integrates g*tan(pitch)*T");
    approx(pred.velocity.y(), 0.0, 1e-5, "vy stays zero");
    approx(pred.velocity.z(), 0.0, 1e-5, "vz stays zero (gravity balanced)");
    approx(pred.position.x(), 0.2 * T + 0.5 * ax_true * T * T, 1e-4,
        "px integrates 0.5*a*T^2");
    approx(pred.world_accel.x(), ax_true, 1e-4, "world_accel.x matches g*tan(pitch)");
}

void testHorizonCapShockRejectionAndGapStop()
{
    ImuAnchorState anchor;
    anchor.valid = true;
    anchor.timestamp = 1.0;

    std::vector<ImuPredictorSample> samples;
    // Normal samples up to +50 ms, one shock spike at +25 ms, then a 100 ms gap.
    for (int i = 1; i <= 10; ++i) {
        ImuPredictorSample s;
        s.timestamp = 1.0 + i * 0.005;
        s.accel = Eigen::Vector3d(0.0, 0.0, 9.80665);
        if (i == 5) {
            s.accel = Eigen::Vector3d(80.0, 0.0, 9.80665); // shock spike!
        }
        samples.push_back(s);
    }
    // Sample after 0.08 s gap (> max_step_s = 0.05)
    ImuPredictorSample after_gap;
    after_gap.timestamp = 1.13;
    after_gap.accel = Eigen::Vector3d(5.0, 0.0, 9.80665);
    samples.push_back(after_gap);

    const auto pred = predict_state_from_imu(anchor, samples);
    check(pred.valid, "shock & gap handling returns valid state");
    approx(pred.velocity.norm(), 0.0, 1e-6, "shock spike skipped cleanly");
    approx(pred.horizon_s, 0.05, 1e-6, "stops propagation before large IMU gap");
}

} // namespace

int main()
{
    testStaticWithBiasStaysZero();
    testTiltedForwardAccelerationAndYawRotation();
    testHorizonCapShockRejectionAndGapStop();
    if (g_failures > 0) {
        std::printf("%d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("All IMU state predictor tests passed (3/3).\n");
    return 0;
}
