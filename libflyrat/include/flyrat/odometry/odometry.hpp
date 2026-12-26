// SPDX-License-Identifier: MIT
//
// Monocular visual-inertial + downward ToF odometry interface.
//
// The default backend is OpenVINS (MSCKF + SLAM features) extended with a
// tightly-coupled 1-DoF downward ToF height EKF update (chi-squared gated).
// A build with FLYRAT_WITH_OPENVINS=OFF keeps a stub that validates the
// calibration and reports kNotInitialized so the sensor pipeline can still be
// built and tested without OpenCV/Ceres.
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
    kImuMono,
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

// Optional downward ToF body height observation (metres above floor, already
// tilt- and lever-arm-compensated via flyrat::estimation::extract_downward_height).
struct TofDepthHint {
    double height_m = 0.0;
    double sigma_m = 0.03;
    double timestamp = 0.0;
    bool valid = false;

    // Optional full VL53L5CX depth grid (4x4 or 8x8) in the ToF optical frame,
    // allowing direct depth updates on projected 3D SLAM landmarks.
    bool has_grid = false;
    int grid_resolution = 0; // 4 or 8
    double grid_fov_deg = 45.0;
    double grid_min_range_m = 0.06;
    double grid_max_range_m = 3.5;
    Eigen::Isometry3d T_body_tof = Eigen::Isometry3d::Identity();
    float grid_depth_m[64] {};
    std::uint8_t grid_valid[64] {};
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// 3D landmark in the odometry world frame (for downstream mapping/visualization).
struct MapPoint3d {
    std::uint64_t id = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// Pose of the vehicle body (IMU frame, FLU) in the gravity-aligned odometry
// world frame (T_odom_body).
struct Pose {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    bool valid = false;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// World-frame and body-frame velocity from the estimator. World is gravity-
// aligned with arbitrary yaw; body is FLU.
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
    // Online-estimated IMU biases in body FLU (accel m/s^2, gyro rad/s),
    // used by high-rate IMU forward state propagation in the control loop.
    Eigen::Vector3d bias_accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_gyro = Eigen::Vector3d::Zero();
    bool bias_valid = false;
    // Online-estimated camera-to-IMU time offset (seconds).
    double time_offset_s = 0.0;
    // True when the estimator recommends promoting this frame to a mapping /
    // loop-closure keyframe.
    bool is_keyframe = false;
    // True when the downward ToF EKF height update was accepted on this frame.
    bool tof_update_accepted = false;
    // Active 3D landmarks (SLAM + triangulated MSCKF) in the odometry frame.
    std::vector<MapPoint3d> map_points;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// Runtime tuning knobs for the OpenVINS mono-inertial + ToF estimator.
// Defaults are sized for RK3566 (4x Cortex-A55) with downward OV9281 640x400.
struct Tuning {
    // Optional pre-filter IMU adjustments.
    double acc_scale = 1.0;
    Eigen::Vector3d acc_bias = Eigen::Vector3d::Zero();
    double gyro_scale = 1.0;
    Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
    double imu_delay_s = 0.0;

    // Noise multipliers on top of the calibration YAML values.
    double acc_noise_scale = 3.5;
    double gyro_noise_scale = 1.0;
    double acc_walk_scale = 1.0;
    double gyro_walk_scale = 1.0;

    // Frontend & MSCKF budgets (tuned for Cortex-A55 @ 1.8 GHz performance).
    int num_pts = 180;
    int max_clones = 11;
    int max_slam_features = 15;
    int max_msckf_in_update = 15;
    int fast_threshold = 8;
    int grid_x = 5;
    int grid_y = 4;
    int min_px_dist = 12;
    int num_opencv_threads = 2;

    // Online calibration & robustness.
    bool calib_cam_timeoffset = true;
    bool calib_cam_extrinsics = false;
    bool calib_cam_intrinsics = false;
    bool use_zupt = true;
    double zupt_max_velocity = 0.50;
    double zupt_noise_multiplier = 1.0;
    double zupt_max_disparity = 0.8;

    // Initialization (pure-IMU static init: works on the ground even when the
    // downward camera is 2 cm from the surface with zero visual features).
    double init_window_time = 0.75;
    double init_imu_thresh = 1.0;
    double init_max_disparity = -1.0;
    bool init_dyn_use = false;

    // Downward ToF height EKF update (gentle aiding sensor only: 6-DoF OpenVINS
    // remains primary Z/Vz so brief objects underneath and 360-deg rolls never
    // corrupt vertical state).
    bool enable_tof_fusion = true;
    double tof_sigma_m = 0.035;
    // Direct 4x4/8x8 ToF depth EKF update on projected GLOBAL_3D SLAM landmarks.
    bool enable_tof_landmark_depth = true;
    double tof_landmark_sigma_m = 0.05;
    // Chi-squared gate (1 DoF: 3.841 = 95%, 6.635 = 99%). Rejects step jumps
    // over tables/chairs/hands without corrupting the filter.
    double tof_chi2_threshold = 6.635;
    // Maximum allowed |delta(h_tof) - delta(z_vio)| between consecutive ToF ticks.
    double tof_max_step_diff_m = 0.08;
    // Skip ToF aiding when body angular rate exceeds this threshold (rolls/flips).
    double tof_max_gyro_rad_s = 1.5;
    // Consecutive consistent (~10 Hz) samples over a new flat surface required
    // before silently re-anchoring tof_ground_ref_z with zero step jump.
    int tof_reanchor_confirm_count = 15;

    // Keyframe recommendation thresholds for downstream loop closure & mapping.
    double kf_min_translation_m = 0.15;
    double kf_min_rotation_deg = 12.0;
    double kf_min_interval_s = 0.35;
};

struct Options {
    Mode mode = Mode::kImuMono;
    std::string camera_config_path;
    std::string trace_dir;
    Tuning tuning;
};

class Odometry {
public:
    explicit Odometry(Options options);
    ~Odometry();

    Odometry(const Odometry&) = delete;
    Odometry& operator=(const Odometry&) = delete;

    Result track(ImageView image, double timestamp,
        const std::vector<ImuSample>& imu,
        const TofDepthHint* tof = nullptr);

    void reset();
    void shutdown();

    // Writes a TUM trajectory (timestamp tx ty tz qx qy qz qw) in T_odom_body.
    void saveTrajectory(const std::string& path) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flyrat::odometry
