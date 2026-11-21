// SPDX-License-Identifier: MIT
//
// Stereo / stereo-inertial odometry interface.
//
// The current backend is SchurVINS (stereo-inertial). A build without
// FLYRAT_WITH_SCHURVINS keeps a stub that validates the calibration and
// reports NOT_INITIALIZED so the ROS node, TF tree and sensor pipeline can
// still be exercised. The interface below is what the rest of the flight
// stack consumes.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace flyrat::odometry {

class OdometryError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

enum class Mode {
    kStereo,
    kImuStereo,
};

enum class State {
    kNotInitialized,
    kTracking,
    kRecentlyLost,
    kLost,
};

// A non-owning 8-bit grayscale image. The data pointer must stay valid for the
// duration of track(); row stride is in bytes.
struct ImageView {
    int width = 0;
    int height = 0;
    int stride = 0;
    const std::uint8_t* data = nullptr;

    bool empty() const
    {
        return width <= 0 || height <= 0 || stride <= 0 || data == nullptr;
    }
    std::size_t size() const
    {
        return static_cast<std::size_t>(stride) * static_cast<std::size_t>(height);
    }
};

static_assert(sizeof(ImageView) == 24, "ImageView layout changed");
static_assert(offsetof(ImageView, width) == 0, "ImageView.width offset changed");
static_assert(offsetof(ImageView, height) == 4, "ImageView.height offset changed");
static_assert(offsetof(ImageView, stride) == 8, "ImageView.stride offset changed");
static_assert(offsetof(ImageView, data) == 16, "ImageView.data offset changed");

struct ImuSample {
    double timestamp = 0.0;
    Eigen::Vector3d accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// Pose of the left camera in the world frame (T_world_camera). The world frame
// is defined by the estimator; the ROS node rebases it to the initial body
// frame when it needs a FLU map.
struct Pose {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    bool valid = false;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// World-frame and body-frame velocity from the estimator. The world frame is
// gravity-aligned with an arbitrary yaw; body is FLU.
struct Velocity {
    Eigen::Vector3d world = Eigen::Vector3d::Zero();
    Eigen::Vector3d body = Eigen::Vector3d::Zero();
    bool valid = false;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct Result {
    State state = State::kNotInitialized;
    Pose pose;
    Velocity velocity;
    double timestamp = 0.0;
};

// Runtime tuning of the estimator. The defaults match the calibrated flight
// configuration except for acc_walk_scale and acc_noise_scale, which are
// raised so the accelerometer bias stays observable under the
// throttle-dependent vibration of this airframe (see the comments below).
// Every other field is a knob for offline experiments and field diagnostics,
// not something the flight stack normally changes.
struct Tuning {
    // Applied to every IMU sample before it reaches the estimator:
    // accel = accel * acc_scale + acc_bias, same for the gyro.
    double acc_scale = 1.0;
    Eigen::Vector3d acc_bias = Eigen::Vector3d::Zero();
    double gyro_scale = 1.0;
    Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
    // Additional camera-to-IMU time shift, in seconds. Positive values move
    // the camera timestamp back in time (same convention as
    // ImuCalibration::delay_imu_cam).
    double imu_delay_s = 0.0;
    // Visual observation standard deviation in pixels (SVO obs_dev_).
    double obs_stddev = 2.0;
    // How many tracked features a frame may lose relative to the previous one
    // before SVO declares tracking insufficient and the pose is dropped
    // (BaseOptions::quality_max_fts_drop). The frame still tracks when this
    // fires, so a value that is too small throws away usable visual updates.
    //
    // On the 2026-11-22 flight the SVO default of 60 rejected 8% of frames in
    // replay and 27% on the board, and every rejected frame still tracked
    // ~240 features (median) - only ~70 had drifted, ~25% of them. The 30
    // feature floor never fired. Frames rejected here are exactly the blurry,
    // high-vibration ones, so the extra visual update is slightly biased:
    // relaxing 60 -> 100 cut invalid 554 -> 125 (flight phase 31% -> 8%) and
    // improved horizontal residual 0.29 -> 0.28 m, at the cost of ~5 cm more
    // vertical error after landing. 120/150 keep shrinking invalid but lose
    // another 5-9 cm vertically, and the 504 s flight is unchanged either way
    // (xy_max 8.19 -> 8.35 m at 100), so 100 is the knee of the curve.
    int quality_max_fts_drop = 100;
    // Multipliers for the IMU noise densities given to the estimator. Values
    // above 1 make the filter trust the IMU less and the vision more.
    //
    // The calibrated accel noise density (2.99e-3 m/s^2/sqrt(Hz)) describes a
    // quiet sensor, but prop-wash vibration adds ~1.4 m/s^2 RMS of broadband
    // acceleration, so the effective noise is much larger for whole intervals
    // of a flight. Default 10 is the middle of the plateau that keeps height
    // during motor-on hover on the 2026-11-22 repro bag (5, 10 and 20 behave
    // identically) and is equal or better on every other recording: 504 s
    // flight 10.4 -> 8.2 m horizontal, 76 s flight zmax 2.52 -> 1.04 m.
    // 5 is too close to the unstable edge when combined with the calibrated
    // bias walk, hence 10.
    double acc_noise_scale = 10.0;
    double gyro_noise_scale = 1.0;
    // Multipliers for the IMU bias random-walk sigmas. The accelerometer bias
    // is not constant in flight: prop wash rectifies into a magnitude offset
    // that changes with throttle (measured -3.0% shortly after spin-up on the
    // 2026-11-21 hover test, -1.0% at rest). The calibrated 1.54e-4 m/s^2/sqrt(s)
    // walk is far too slow to follow that step, so the default raises it 100x;
    // without it every recorded flight drifts out of bounds (see
    // docs/agent/odometry/imu_vio_input_eval.md and the divergence report).
    double acc_walk_scale = 100.0;
    double gyro_walk_scale = 1.0;
    // Zero-velocity pseudo-measurement sigma in m/s; <= 0 disables the update.
    double zupt_sigma = 0.0;
    // Stationarity thresholds for the zero-velocity update: maximum per-axis
    // accelerometer standard deviation (m/s^2) and maximum mean gyro rate
    // (deg/s) over the ZUPT window.
    double zupt_accel_std = 0.3;
    double zupt_gyro_max_dps = 5.0;
};

struct Options {
    Mode mode = Mode::kImuStereo;
    // Camera/IMU calibration in the neutral YAML schema stored under
    // libflyrat/configs/camera/.
    std::string camera_config_path;
    // When non-empty, the backend writes per-stage timings to
    // <trace_dir>/trace_frontend.csv. Leaving it empty disables tracing.
    std::string trace_dir;
    Tuning tuning;
};

class Odometry {
public:
    explicit Odometry(Options options);
    ~Odometry();

    Odometry(const Odometry&) = delete;
    Odometry& operator=(const Odometry&) = delete;

    Result track(const ImageView& left, const ImageView& right, double timestamp);
    Result track(const ImageView& left, const ImageView& right, double timestamp,
        const std::vector<ImuSample>& imu);

    void reset();
    void shutdown();

    // Writes a TUM trajectory (one pose per tracked frame). With SchurVINS
    // disabled this throws OdometryError.
    void saveTrajectory(const std::string& path) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flyrat::odometry
