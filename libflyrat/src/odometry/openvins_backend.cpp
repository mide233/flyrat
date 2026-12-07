// SPDX-License-Identifier: MIT
//
// OpenVINS (GPL-3.0) monocular-inertial + downward ToF backend adapter.
//
// Reads flyrat's algorithm-neutral YAML calibration (ov9281_640x400.yaml),
// drives ov_msckf::VioManager in monocular-inertial mode, applies a tightly-
// coupled chi-squared gated 1-DoF downward ToF height EKF update via
// ov_msckf::StateHelper::EKFUpdate(), and emits T_odom_body poses, velocities,
// active 3D map landmarks and keyframe triggers for downstream mapping.
#include "openvins_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>

#include "cam/CamBase.h"
#include "cam/CamEqui.h"
#include "cam/CamRadtan.h"
#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "utils/print.h"
#include "utils/quat_ops.h"
#include "utils/sensor_data.h"

namespace flyrat::odometry {
namespace {

struct MonoCalibration {
    int width = 0;
    int height = 0;
    double fps = 30.0;
    std::string distortion_model = "radtan";
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double d0 = 0.0; // k1
    double d1 = 0.0; // k2
    double d2 = 0.0; // p1 or k3
    double d3 = 0.0; // p2 or k4
    double time_offset = 0.0;

    Eigen::Isometry3d T_body_camera = Eigen::Isometry3d::Identity();
    double imu_rate = 200.0;
    double gyro_noise = 1.5e-3;
    double acc_noise = 2.0e-2;
    double gyro_walk = 2.0e-5;
    double acc_walk = 3.0e-3;
};

double read_double(const cv::FileNode& node, const std::string& key)
{
    const cv::FileNode value = node[key];
    if (value.empty() || (!value.isReal() && !value.isInt())) {
        throw OdometryError("camera calibration is missing '" + key + "'");
    }
    return static_cast<double>(value);
}

double read_double_or(const cv::FileNode& node, const std::string& key, double fallback)
{
    const cv::FileNode value = node[key];
    if (value.empty() || (!value.isReal() && !value.isInt())) {
        return fallback;
    }
    return static_cast<double>(value);
}

Eigen::Isometry3d read_isometry(const cv::FileNode& node, const std::string& key)
{
    cv::Mat matrix;
    node >> matrix;
    if (node.empty() || matrix.rows != 4 || matrix.cols != 4) {
        throw OdometryError(key + " must be a 4x4 matrix");
    }
    cv::Mat matrix64;
    matrix.convertTo(matrix64, CV_64F);
    Eigen::Matrix4d raw = Eigen::Matrix4d::Identity();
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            raw(r, c) = matrix64.at<double>(r, c);
        }
    }
    const Eigen::Matrix3d rot = raw.block<3, 3>(0, 0);
    if (!raw.allFinite()
        || (rot.transpose() * rot - Eigen::Matrix3d::Identity()).norm() > 1e-3
        || std::abs(rot.determinant() - 1.0) > 1e-3) {
        throw OdometryError(key + " rotation is not orthonormal");
    }
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.linear() = rot;
    out.translation() = raw.block<3, 1>(0, 3);
    return out;
}

MonoCalibration load_calibration(const std::string& path)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw OdometryError("cannot open camera configuration: " + path);
    }
    const cv::FileNode cam = fs["camera"];
    const cv::FileNode imu = fs["imu"];
    if (cam.empty() || imu.empty()) {
        throw OdometryError("camera configuration needs 'camera' and 'imu' sections");
    }

    MonoCalibration out;
    out.width = static_cast<int>(read_double(cam, "width"));
    out.height = static_cast<int>(read_double(cam, "height"));
    out.fps = read_double_or(cam, "fps", 30.0);
    if (!cam["distortion_model"].empty() && cam["distortion_model"].isString()) {
        out.distortion_model = static_cast<std::string>(cam["distortion_model"]);
    }
    out.fx = read_double(cam, "fx");
    out.fy = read_double(cam, "fy");
    out.cx = read_double(cam, "cx");
    out.cy = read_double(cam, "cy");
    out.d0 = read_double_or(cam, "k1", 0.0);
    out.d1 = read_double_or(cam, "k2", 0.0);
    if (out.distortion_model == "equidistant") {
        out.d2 = read_double_or(cam, "k3", read_double_or(cam, "p1", 0.0));
        out.d3 = read_double_or(cam, "k4", read_double_or(cam, "p2", 0.0));
    } else {
        out.d2 = read_double_or(cam, "p1", 0.0);
        out.d3 = read_double_or(cam, "p2", 0.0);
    }
    out.time_offset = read_double_or(cam, "time_offset", 0.0);
    if (out.width <= 0 || out.height <= 0 || out.fx <= 0.0 || out.fy <= 0.0) {
        throw OdometryError("invalid monocular camera intrinsics");
    }

    out.T_body_camera = read_isometry(imu["T_body_camera"], "imu.T_body_camera");
    out.imu_rate = read_double(imu, "frequency");
    out.gyro_noise = read_double(imu, "noise_gyro");
    out.acc_noise = read_double(imu, "noise_acc");
    out.gyro_walk = read_double(imu, "gyro_walk");
    out.acc_walk = read_double(imu, "acc_walk");
    if (out.imu_rate <= 0.0) {
        throw OdometryError("imu.frequency must be positive");
    }
    return out;
}

struct TrajectorySample {
    double timestamp = 0.0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace

struct OpenvinsBackend::Impl {
    Impl(const std::string& path, const std::string& trace, const Tuning& tuning_in)
        : camera_config_path(path)
        , trace_dir(trace)
        , tuning(tuning_in)
        , calib(load_calibration(path))
    {
        ov_core::Printer::setPrintLevel(ov_core::Printer::PrintLevel::WARNING);
        build();
    }

    void build()
    {
        ov_msckf::VioManagerOptions params;

        // Single downward monochrome camera + IMU.
        params.state_options.num_cameras = 1;
        params.state_options.do_fej = true;
        params.state_options.do_calib_camera_pose = tuning.calib_cam_extrinsics;
        params.state_options.do_calib_camera_intrinsics = tuning.calib_cam_intrinsics;
        params.state_options.do_calib_camera_timeoffset = tuning.calib_cam_timeoffset;
        params.state_options.do_calib_imu_intrinsics = false;
        params.state_options.do_calib_imu_g_sensitivity = false;
        params.state_options.max_clone_size = std::max(5, tuning.max_clones);
        params.state_options.max_slam_features = std::max(0, tuning.max_slam_features);
        params.state_options.max_slam_in_update = std::max(10, tuning.max_slam_features);
        params.state_options.max_msckf_in_update = std::max(10, tuning.max_msckf_in_update);
        params.state_options.max_aruco_features = 0;

        // Visual frontend (KLT optical flow).
        params.use_stereo = false;
        params.use_klt = true;
        params.use_aruco = false;
        params.downsample_cameras = false;
        params.num_opencv_threads = std::max(1, tuning.num_opencv_threads);
        params.use_multi_threading_pubs = false;
        params.use_multi_threading_subs = false;
        params.num_pts = std::max(40, tuning.num_pts);
        params.fast_threshold = std::max(5, tuning.fast_threshold);
        params.grid_x = std::max(2, tuning.grid_x);
        params.grid_y = std::max(2, tuning.grid_y);
        params.min_px_dist = std::max(5, tuning.min_px_dist);
        params.histogram_method = ov_core::TrackBase::HistogramMethod::NONE;
        params.track_frequency = calib.fps;

        // ZUPT (zero-velocity update when stationary on bench/ground).
        params.try_zupt = tuning.use_zupt;
        params.zupt_max_velocity = tuning.zupt_max_velocity;
        params.zupt_noise_multiplier = tuning.zupt_noise_multiplier;
        params.zupt_max_disparity = tuning.zupt_max_disparity;
        params.zupt_only_at_beginning = false;
        params.dt_slam_delay = 1.0;

        // IMU noise densities (with runtime scaling for airframe vibration).
        const double sigma_w = calib.gyro_noise * tuning.gyro_noise_scale;
        const double sigma_wb = calib.gyro_walk * tuning.gyro_walk_scale;
        const double sigma_a = calib.acc_noise * tuning.acc_noise_scale;
        const double sigma_ab = calib.acc_walk * tuning.acc_walk_scale;
        params.imu_noises.sigma_w = sigma_w;
        params.imu_noises.sigma_w_2 = sigma_w * sigma_w;
        params.imu_noises.sigma_wb = sigma_wb;
        params.imu_noises.sigma_wb_2 = sigma_wb * sigma_wb;
        params.imu_noises.sigma_a = sigma_a;
        params.imu_noises.sigma_a_2 = sigma_a * sigma_a;
        params.imu_noises.sigma_ab = sigma_ab;
        params.imu_noises.sigma_ab_2 = sigma_ab * sigma_ab;
        params.gravity_mag = 9.80665;
        params.calib_camimu_dt = calib.time_offset + tuning.imu_delay_s;

        // OpenVINS VioManagerOptions leaves IMU intrinsic vectors uninitialized
        // unless loaded via its own parser; explicitly set them to identity!
        params.vec_dw << 1.0, 0.0, 0.0, 1.0, 0.0, 1.0;
        params.vec_da << 1.0, 0.0, 0.0, 1.0, 0.0, 1.0;
        params.vec_tg.setZero();
        params.q_ACCtoIMU << 0.0, 0.0, 0.0, 1.0;
        params.q_GYROtoIMU << 0.0, 0.0, 0.0, 1.0;

        params.msckf_options.sigma_pix = 1.5;
        params.msckf_options.sigma_pix_sq = 1.5 * 1.5;
        params.msckf_options.chi2_multipler = 1.0;
        params.slam_options.sigma_pix = 1.5;
        params.slam_options.sigma_pix_sq = 1.5 * 1.5;
        params.slam_options.chi2_multipler = 1.0;
        params.zupt_options.chi2_multipler = 1.0;

        // Camera intrinsics & extrinsics.
        // OpenVINS expects camera_extrinsics[0] = [q_ItoC (JPL), p_IinC].
        // Since T_body_camera maps p_body = R_CtoI * p_cam + p_CinI:
        //   R_ItoC = R_CtoI^T,  p_IinC = -R_CtoI^T * p_CinI.
        Eigen::Matrix<double, 8, 1> cam_calib;
        cam_calib << calib.fx, calib.fy, calib.cx, calib.cy,
            calib.d0, calib.d1, calib.d2, calib.d3;
        std::shared_ptr<ov_core::CamBase> cam_model;
        if (calib.distortion_model == "equidistant") {
            cam_model = std::make_shared<ov_core::CamEqui>(calib.width, calib.height);
        } else {
            cam_model = std::make_shared<ov_core::CamRadtan>(calib.width, calib.height);
        }
        cam_model->set_value(cam_calib);

        const Eigen::Matrix3d R_CtoI = calib.T_body_camera.linear();
        const Eigen::Vector3d p_CinI = calib.T_body_camera.translation();
        Eigen::Matrix<double, 7, 1> cam_ext;
        cam_ext.block<4, 1>(0, 0) = ov_core::rot_2_quat(R_CtoI.transpose());
        cam_ext.block<3, 1>(4, 0) = -R_CtoI.transpose() * p_CinI;

        params.camera_intrinsics[0] = cam_model;
        params.camera_extrinsics[0] = cam_ext;

        // Initializer options (both static & dynamic enabled for indoor flight).
        params.init_options.num_cameras = 1;
        params.init_options.use_stereo = false;
        params.init_options.downsample_cameras = false;
        params.init_options.gravity_mag = params.gravity_mag;
        params.init_options.calib_camimu_dt = params.calib_camimu_dt;
        params.init_options.init_window_time = tuning.init_window_time;
        params.init_options.init_imu_thresh = tuning.init_imu_thresh;
        params.init_options.init_max_disparity = tuning.init_max_disparity;
        params.init_options.init_max_features = std::min(80, params.num_pts);
        params.init_options.init_dyn_use = tuning.init_dyn_use;
        params.init_options.init_dyn_mle_max_threads = 2;
        params.init_options.init_dyn_mle_max_iter = 15;
        params.init_options.init_dyn_mle_max_time = 0.05;
        params.init_options.sigma_w = sigma_w;
        params.init_options.sigma_wb = sigma_wb;
        params.init_options.sigma_a = sigma_a;
        params.init_options.sigma_ab = sigma_ab;
        params.init_options.camera_intrinsics = params.camera_intrinsics;
        params.init_options.camera_extrinsics = params.camera_extrinsics;

        // Near-field indoor triangulation bounds (0.15 m .. 20 m).
        params.featinit_options.min_dist = 0.15;
        params.featinit_options.max_dist = 20.0;
        params.featinit_options.max_baseline = 20.0;

        if (!trace_dir.empty()) {
            params.record_timing_information = true;
            params.record_timing_filepath = trace_dir + "/trace_openvins.csv";
        }

        vio = std::make_unique<ov_msckf::VioManager>(params);
        last_imu_ts = -std::numeric_limits<double>::infinity();
        last_frame_ts = -std::numeric_limits<double>::infinity();
        tof_ground_anchored = false;
        tof_ground_ref_z = 0.0;
        tof_consecutive_rejects = 0;
        have_last_kf = false;
        last_kf_ts = -std::numeric_limits<double>::infinity();
        last_kf_pos.setZero();
        last_kf_rot.setIdentity();
        trajectory.clear();
    }

    bool apply_tof_update(const TofDepthHint& tof)
    {
        if (!tuning.enable_tof_fusion || !tof.valid || !vio || !vio->initialized()) {
            return false;
        }
        if (!std::isfinite(tof.height_m) || tof.height_m <= 0.01) {
            return false;
        }
        auto state = vio->get_state();
        if (!state || !state->_imu) {
            return false;
        }

        const double est_z = state->_imu->pos()(2);
        if (!tof_ground_anchored) {
            // Anchor floor plane z_ground so that est_z - z_ground == tof.height_m
            // without introducing an artificial step on the first ToF sample.
            tof_ground_ref_z = est_z - tof.height_m;
            tof_ground_anchored = true;
            tof_consecutive_rejects = 0;
            return true;
        }

        const double measured_z = tof_ground_ref_z + tof.height_m;
        const double sigma = (tof.sigma_m > 1e-4) ? tof.sigma_m : tuning.tof_sigma_m;

        std::vector<std::shared_ptr<ov_type::Type>> H_order;
        H_order.push_back(state->_imu->p());

        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 3);
        H(0, 2) = 1.0;

        Eigen::VectorXd res(1);
        res(0) = measured_z - est_z;

        Eigen::MatrixXd R(1, 1);
        R(0, 0) = sigma * sigma;

        const Eigen::MatrixXd P_marg = ov_msckf::StateHelper::get_marginal_covariance(state, H_order);
        const double S = (H * P_marg * H.transpose())(0, 0) + R(0, 0);
        if (!std::isfinite(S) || S <= 1e-12) {
            return false;
        }
        const double chi2 = (res(0) * res(0)) / S;
        if (chi2 > tuning.tof_chi2_threshold) {
            // Likely flying over a table/obstacle step edge: reject rather than
            // corrupting the filter state.
            ++tof_consecutive_rejects;
            return false;
        }

        ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
        tof_consecutive_rejects = 0;
        return true;
    }

    Result track(ImageView image, double timestamp,
        const std::vector<ImuSample>& imu, const TofDepthHint* tof)
    {
        Result out;
        out.timestamp = timestamp;

        if (!vio) {
            return out;
        }
        if (image.width != calib.width || image.height != calib.height) {
            throw OdometryError("image size does not match camera calibration ("
                + std::to_string(image.width) + "x" + std::to_string(image.height)
                + " vs " + std::to_string(calib.width) + "x" + std::to_string(calib.height) + ")");
        }

        // Feed monotonic IMU samples into OpenVINS propagator & initializer.
        // Before initialization completes, hold back post-frame lookahead samples
        // so StaticInitializer's timestamp never jumps ahead of the image frame.
        const bool was_init = vio->initialized();
        std::vector<ov_core::ImuData> post_frame_imu;
        for (const auto& s : imu) {
            if (!std::isfinite(s.timestamp) || s.timestamp <= last_imu_ts) {
                continue;
            }
            ov_core::ImuData msg;
            msg.timestamp = s.timestamp;
            msg.wm = s.gyro * tuning.gyro_scale + tuning.gyro_bias;
            msg.am = s.accel * tuning.acc_scale + tuning.acc_bias;
            if (!was_init && s.timestamp > timestamp) {
                post_frame_imu.push_back(msg);
                continue;
            }
            vio->feed_measurement_imu(msg);
            last_imu_ts = s.timestamp;
        }

        if (timestamp <= last_frame_ts) {
            out.state = vio->initialized() ? State::kRecentlyLost : State::kNotInitialized;
            return out;
        }
        last_frame_ts = timestamp;

        // Copy into contiguous CV_8UC1 Mat (OpenVINS retains recent frames for KLT).
        cv::Mat gray(image.height, image.width, CV_8UC1);
        for (int r = 0; r < image.height; ++r) {
            std::memcpy(gray.ptr<std::uint8_t>(r),
                image.data + static_cast<std::size_t>(r) * static_cast<std::size_t>(image.stride),
                static_cast<std::size_t>(image.width));
        }

        ov_core::CameraData cam_msg;
        cam_msg.timestamp = timestamp;
        cam_msg.sensor_ids.push_back(0);
        cam_msg.images.push_back(gray);
        cam_msg.masks.push_back(cv::Mat::zeros(gray.size(), CV_8UC1));

        vio->feed_measurement_camera(cam_msg);

        // Flush any held post-frame IMU samples now that the frame has been processed.
        for (const auto& msg : post_frame_imu) {
            if (msg.timestamp > last_imu_ts) {
                vio->feed_measurement_imu(msg);
                last_imu_ts = msg.timestamp;
            }
        }

        if (!vio->initialized()) {
            out.state = State::kNotInitialized;
            return out;
        }

        // Optional tightly-coupled downward ToF height update.
        if (tof != nullptr && tof->valid) {
            out.tof_update_accepted = apply_tof_update(*tof);
        }

        auto state = vio->get_state();
        if (!state || !state->_imu) {
            out.state = State::kRecentlyLost;
            return out;
        }

        // Convert OpenVINS JPL (R_GtoI, p_IinG, v_IinG) to standard FLU T_odom_body.
        const Eigen::Matrix3d R_GtoI = state->_imu->Rot();
        const Eigen::Matrix3d R_ItoG = R_GtoI.transpose();
        const Eigen::Vector3d p_IinG = state->_imu->pos();
        const Eigen::Vector3d v_IinG = state->_imu->vel();
        if (!R_ItoG.allFinite() || !p_IinG.allFinite() || !v_IinG.allFinite()) {
            out.state = State::kLost;
            return out;
        }

        Eigen::Quaterniond q_ItoG(R_ItoG);
        q_ItoG.normalize();

        out.state = State::kTracking;
        out.pose.position = p_IinG;
        out.pose.orientation = q_ItoG;
        out.pose.valid = true;
        out.velocity.world = v_IinG;
        out.velocity.body = R_GtoI * v_IinG;
        out.velocity.valid = true;
        if (state->_calib_dt_CAMtoIMU) {
            out.time_offset_s = state->_calib_dt_CAMtoIMU->value()(0);
        }

        // Collect active 3D visual landmarks (SLAM + triangulated MSCKF).
        const auto slam_pts = vio->get_features_SLAM();
        const auto msckf_pts = vio->get_good_features_MSCKF();
        out.map_points.reserve(slam_pts.size() + msckf_pts.size());
        std::uint64_t next_id = 1;
        for (const auto& pt : slam_pts) {
            if (pt.allFinite()) {
                out.map_points.push_back({ next_id++, pt });
            }
        }
        for (const auto& pt : msckf_pts) {
            if (pt.allFinite()) {
                out.map_points.push_back({ next_id++, pt });
            }
        }

        // Keyframe promotion logic for downstream loop closure & 2.5D mapping.
        constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
        if (!have_last_kf) {
            out.is_keyframe = true;
        } else if (timestamp - last_kf_ts >= tuning.kf_min_interval_s) {
            const double dist = (p_IinG - last_kf_pos).norm();
            const double angle_deg = Eigen::AngleAxisd(last_kf_rot.transpose() * R_ItoG).angle() * kRadToDeg;
            if (dist >= tuning.kf_min_translation_m || angle_deg >= tuning.kf_min_rotation_deg) {
                out.is_keyframe = true;
            }
        }
        if (out.is_keyframe) {
            have_last_kf = true;
            last_kf_ts = timestamp;
            last_kf_pos = p_IinG;
            last_kf_rot = R_ItoG;
        }

        trajectory.push_back({ timestamp, p_IinG, q_ItoG });
        return out;
    }

    void saveTrajectory(const std::string& path) const
    {
        std::ofstream out(path);
        if (!out) {
            throw OdometryError("cannot open trajectory file for writing: " + path);
        }
        out << std::fixed << std::setprecision(9);
        for (const auto& s : trajectory) {
            out << s.timestamp << ' '
                << s.position.x() << ' ' << s.position.y() << ' ' << s.position.z() << ' '
                << s.orientation.x() << ' ' << s.orientation.y() << ' '
                << s.orientation.z() << ' ' << s.orientation.w() << '\n';
        }
    }

    std::string camera_config_path;
    std::string trace_dir;
    Tuning tuning;
    MonoCalibration calib;
    std::unique_ptr<ov_msckf::VioManager> vio;

    double last_imu_ts = -std::numeric_limits<double>::infinity();
    double last_frame_ts = -std::numeric_limits<double>::infinity();
    bool tof_ground_anchored = false;
    double tof_ground_ref_z = 0.0;
    int tof_consecutive_rejects = 0;

    bool have_last_kf = false;
    double last_kf_ts = -std::numeric_limits<double>::infinity();
    Eigen::Vector3d last_kf_pos = Eigen::Vector3d::Zero();
    Eigen::Matrix3d last_kf_rot = Eigen::Matrix3d::Identity();

    std::vector<TrajectorySample> trajectory;
};

OpenvinsBackend::OpenvinsBackend(const std::string& camera_config_path,
    const std::string& trace_dir, const Tuning& tuning)
    : impl_(std::make_unique<Impl>(camera_config_path, trace_dir, tuning))
{
}

OpenvinsBackend::~OpenvinsBackend() = default;

Result OpenvinsBackend::track(ImageView image, double timestamp,
    const std::vector<ImuSample>& imu, const TofDepthHint* tof)
{
    return impl_->track(image, timestamp, imu, tof);
}

void OpenvinsBackend::reset() { impl_->build(); }

void OpenvinsBackend::saveTrajectory(const std::string& path) const
{
    impl_->saveTrajectory(path);
}

} // namespace flyrat::odometry
