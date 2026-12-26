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
#include <deque>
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
#include "feat/Feature.h"
#include "feat/FeatureDatabase.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/Landmark.h"
#include "types/LandmarkRepresentation.h"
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
        params.init_options.init_max_features = std::min(40, params.num_pts);
        params.init_options.init_dyn_use = tuning.init_dyn_use;
        params.init_options.init_dyn_min_deg = 12.0;
        params.init_options.init_dyn_mle_max_threads = 2;
        params.init_options.init_dyn_mle_max_iter = 15;
        params.init_options.init_dyn_mle_max_time = 0.05;
        params.init_options.sigma_w = sigma_w;
        params.init_options.sigma_wb = sigma_wb;
        params.init_options.sigma_a = sigma_a;
        params.init_options.sigma_ab = sigma_ab;
        params.init_options.camera_intrinsics = params.camera_intrinsics;
        params.init_options.camera_extrinsics = params.camera_extrinsics;

        // Near-field indoor triangulation bounds (0.10 m .. 20 m, OpenVINS default
        // baseline ratio 40 so gentle hover & vertical takeoff still triangulate).
        params.featinit_options.min_dist = 0.10;
        params.featinit_options.max_dist = 20.0;
        params.featinit_options.max_baseline = 40.0;

        if (!trace_dir.empty()) {
            params.record_timing_information = true;
            params.record_timing_filepath = trace_dir + "/trace_openvins.csv";
        }

        vio = std::make_unique<ov_msckf::VioManager>(params);
        last_imu_ts = -std::numeric_limits<double>::infinity();
        last_frame_ts = -std::numeric_limits<double>::infinity();
        recent_imu.clear();
        consecutive_blind_frames = 0;
        tof_ground_anchored = false;
        tof_ground_ref_z = 0.0;
        tof_saw_step_jump = false;
        tof_consecutive_rejects = 0;
        tof_new_plane_confirm = 0;
        tof_rejected_anchor_h = 0.0;
        tof_have_rejected_anchor = false;
        last_tof_update_ts = -std::numeric_limits<double>::infinity();
        last_tof_lm_update_ts = -std::numeric_limits<double>::infinity();
        have_prev_tof = false;
        prev_tof_ts = -std::numeric_limits<double>::infinity();
        prev_tof_h = 0.0;
        prev_tof_est_z = 0.0;
        have_prev_tof_vz = false;
        prev_tof_vz_ts = -std::numeric_limits<double>::infinity();
        prev_tof_vz_h = 0.0;
        have_prev_flow = false;
        prev_flow_ts = -std::numeric_limits<double>::infinity();
        prev_flow_R_GtoI.setIdentity();
        blind_flow_frames = 0;
        post_shock_frames = 0;
        have_last_imu_accel = false;
        last_imu_accel.setZero();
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

        // Disable ToF aiding during fast rolls/flips/banks even if briefly upright.
        if (!recent_imu.empty()) {
            const Eigen::Vector3d bg = state->_imu->bias_g();
            if ((recent_imu.back().gyro - bg).norm() > tuning.tof_max_gyro_rad_s) {
                tof_new_plane_confirm = 0;
                tof_have_rejected_anchor = false;
                have_prev_tof = false;
                return false;
            }
        }

        const double est_z = state->_imu->pos()(2);
        if (!tof_ground_anchored) {
            // On low-altitude ground takeoff, anchor the floor plane at z = 0
            // so vio_z equals true AGL height_m with zero systematic offset.
            // Mid-air / hand-held initialization preserves current z offset.
            if (tof.height_m < 0.25 && std::abs(est_z) < 0.15) {
                tof_ground_ref_z = 0.0;
            } else {
                tof_ground_ref_z = est_z - tof.height_m;
            }
            tof_ground_anchored = true;
            tof_saw_step_jump = false;
            tof_consecutive_rejects = 0;
            tof_new_plane_confirm = 0;
            last_tof_update_ts = tof.timestamp;
            have_prev_tof = true;
            prev_tof_ts = tof.timestamp;
            prev_tof_h = tof.height_m;
            prev_tof_est_z = est_z;
            return true;
        }

        // Throttle ToF checks/updates to ~30 Hz (camera rate) now that 4x4
        // SLAM landmark depths agree with the ToF floor plane.
        if (tof.timestamp - prev_tof_ts < 0.030) {
            return false;
        }

        // Step-vs-drift check: compare ToF height delta against VIO Z delta.
        double dh_tof = 0.0;
        double step_diff = 0.0;
        const bool have_step = have_prev_tof && (tof.timestamp - prev_tof_ts < 0.5);
        if (have_step) {
            dh_tof = tof.height_m - prev_tof_h;
            const double dz_vio = est_z - prev_tof_est_z;
            step_diff = std::abs(dh_tof - dz_vio);
        }
        have_prev_tof = true;
        prev_tof_ts = tof.timestamp;
        prev_tof_h = tof.height_m;
        prev_tof_est_z = est_z;

        const double measured_z = tof_ground_ref_z + tof.height_m;
        const double sigma = (tof.sigma_m > 1e-4) ? tof.sigma_m : tuning.tof_sigma_m;

        // If we returned to the original floor height, clear prior step latch.
        if (tof_saw_step_jump && std::abs(measured_z - est_z) < 0.12) {
            tof_saw_step_jump = false;
            tof_new_plane_confirm = 0;
            tof_have_rejected_anchor = false;
        }

        // Only classify as an obstacle step when ToF itself jumped sharply,
        // not when VIO scale lagged during a smooth climb or post-bounce plunge.
        if (have_step && std::abs(dh_tof) > 0.12
            && step_diff > tuning.tof_max_step_diff_m) {
            // Sharp step underneath (hand, chair, table edge): reject immediately.
            tof_saw_step_jump = true;
            ++tof_consecutive_rejects;
            tof_new_plane_confirm = 0;
            tof_rejected_anchor_h = tof.height_m;
            tof_have_rejected_anchor = true;
            return false;
        }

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
            // Only silently re-anchor the floor plane after observing a real
            // step discontinuity underneath followed by a stable flat surface.
            // Smooth drift/scale compression over the SAME flat floor must NOT
            // shift tof_ground_ref_z; instead apply a gentle inflated-sigma
            // (Huber-like) pull toward the anchored floor plane.
            ++tof_consecutive_rejects;
            if (!have_step && !tof_saw_step_jump) {
                // First valid planar ToF returning after a blackout (> 0.5 s):
                // gently pull est_z back toward the anchored floor plane.
                const double sigma_eff = std::max(sigma, std::abs(res(0)) * 0.75);
                R(0, 0) = sigma_eff * sigma_eff;
                ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
                tof_consecutive_rejects = 0;
                tof_new_plane_confirm = 0;
                tof_have_rejected_anchor = false;
                last_tof_update_ts = tof.timestamp;
                return true;
            }
            if (have_step && step_diff < 0.04) {
                if (tof_saw_step_jump) {
                    // Anchor rejection stability check against the height at
                    // the start of the rejection window so a ramping obstacle
                    // edge cannot masquerade as a stable new floor plane.
                    if (!tof_have_rejected_anchor
                        || std::abs(tof.height_m - tof_rejected_anchor_h) > 0.08) {
                        tof_rejected_anchor_h = tof.height_m;
                        tof_have_rejected_anchor = true;
                        tof_new_plane_confirm = 1;
                    } else {
                        ++tof_new_plane_confirm;
                    }
                    if (tof_new_plane_confirm >= tuning.tof_reanchor_confirm_count) {
                        tof_ground_ref_z = est_z - tof.height_m;
                        tof_saw_step_jump = false;
                        tof_new_plane_confirm = 0;
                        tof_consecutive_rejects = 0;
                        tof_have_rejected_anchor = false;
                    }
                    return false;
                }
                const double sigma_eff = std::max(sigma, std::abs(res(0)) / 2.0);
                R(0, 0) = sigma_eff * sigma_eff;
                ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
                tof_consecutive_rejects = 0;
                tof_new_plane_confirm = 0;
                tof_have_rejected_anchor = false;
                last_tof_update_ts = tof.timestamp;
                return true;
            }
            tof_new_plane_confirm = 0;
            tof_have_rejected_anchor = false;
            return false;
        }

        const double sigma_eff = std::max(sigma, 0.45 * std::abs(res(0)));
        R(0, 0) = sigma_eff * sigma_eff;
        ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
        tof_saw_step_jump = false;
        tof_consecutive_rejects = 0;
        tof_new_plane_confirm = 0;
        tof_have_rejected_anchor = false;
        last_tof_update_ts = tof.timestamp;
        return true;
    }

    // 1-DoF downward ToF vertical-velocity update using consecutive planar
    // height ticks. Runs independently of the 10 Hz position-update throttle.
    void apply_tof_vz_update(const TofDepthHint& tof)
    {
        if (!tuning.enable_tof_fusion || !tof.valid || !vio || !vio->initialized()) {
            return;
        }
        if (!std::isfinite(tof.height_m) || tof.height_m < 0.06
            || tof.height_m > 3.5) {
            have_prev_tof_vz = false;
            return;
        }
        auto state = vio->get_state();
        if (!state || !state->_imu) {
            return;
        }
        if (!recent_imu.empty()) {
            const Eigen::Vector3d bg = state->_imu->bias_g();
            if ((recent_imu.back().gyro - bg).norm() > tuning.tof_max_gyro_rad_s) {
                have_prev_tof_vz = false;
                return;
            }
        }
        const Eigen::Matrix3d R_ItoG = state->_imu->Rot().transpose();
        if (R_ItoG(2, 2) <= 0.906) { // body tilt >= 25 deg
            have_prev_tof_vz = false;
            return;
        }

        if (!have_prev_tof_vz) {
            have_prev_tof_vz = true;
            prev_tof_vz_ts = tof.timestamp;
            prev_tof_vz_h = tof.height_m;
            return;
        }
        const double dt = tof.timestamp - prev_tof_vz_ts;
        if (dt <= 0.020) {
            return;
        }
        const double dh_tof = tof.height_m - prev_tof_vz_h;
        prev_tof_vz_ts = tof.timestamp;
        prev_tof_vz_h = tof.height_m;

        if (dt < 0.025 || dt > 0.15 || std::abs(dh_tof) >= 0.12
            || tof_saw_step_jump) {
            return;
        }
        const double vz_tof = dh_tof / dt;
        if (!std::isfinite(vz_tof) || std::abs(vz_tof) >= 3.0) {
            return;
        }

        const double vz_est = state->_imu->vel()(2);
        const double r_val = vz_tof - vz_est;
        const double sigma_vz = (post_shock_frames > 0 || std::abs(r_val) > 0.8)
            ? std::max(0.10, 0.25 * std::abs(r_val))
            : std::max(0.14, 0.30 * std::abs(r_val));

        std::vector<std::shared_ptr<ov_type::Type>> H_order;
        H_order.push_back(state->_imu->v());
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 3);
        H(0, 2) = 1.0;
        Eigen::VectorXd res(1);
        res(0) = r_val;
        Eigen::MatrixXd R(1, 1);
        R(0, 0) = sigma_vz * sigma_vz;
        ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
    }

    // Direct 4x4/8x8 VL53L5CX ToF depth EKF update on projected GLOBAL_3D
    // SLAM landmarks. Constrains monocular scale at its source while rejecting
    // obstacle/table edges via 4-neighbor patch smoothness.
    void apply_tof_landmark_depth_update(const TofDepthHint& tof)
    {
        if (!tuning.enable_tof_fusion || !tuning.enable_tof_landmark_depth
            || !tof.has_grid || !vio || !vio->initialized()) {
            return;
        }
        const int res = tof.grid_resolution;
        if (res < 1 || res > 8 || tof.grid_fov_deg <= 1.0) {
            return;
        }
        if (tof.timestamp - last_tof_lm_update_ts < 0.065) {
            return;
        }
        auto state = vio->get_state();
        if (!state || !state->_imu || state->_features_SLAM.empty()) {
            return;
        }
        if (!recent_imu.empty()) {
            const Eigen::Vector3d bg = state->_imu->bias_g();
            if ((recent_imu.back().gyro - bg).norm() > tuning.tof_max_gyro_rad_s) {
                return;
            }
        }

        constexpr double kPi = 3.14159265358979323846;
        const double half_tan = std::tan(0.5 * tof.grid_fov_deg * kPi / 180.0);
        if (half_tan <= 1e-4) {
            return;
        }

        const Eigen::Matrix3d R_Tof_I = tof.T_body_tof.linear().transpose();
        const Eigen::Vector3d p_TofinI = tof.T_body_tof.translation();
        const Eigen::RowVector3d u_I = R_Tof_I.row(2);

        const Eigen::Matrix3d R_GtoI = state->_imu->Rot();
        const Eigen::Vector3d p_IinG = state->_imu->pos();
        const bool use_fej = state->_options.do_fej;
        const Eigen::Matrix3d R_GtoI_jac = use_fej ? state->_imu->Rot_fej() : R_GtoI;
        const Eigen::Vector3d p_IinG_jac = use_fej ? state->_imu->pos_fej() : p_IinG;

        const double sigma_base = std::max(0.02, tuning.tof_landmark_sigma_m);

        struct Obs {
            std::shared_ptr<ov_type::Landmark> lm;
            Eigen::RowVector3d H_q;
            Eigen::RowVector3d H_pI;
            Eigen::RowVector3d H_pF;
            double r;
            EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        };
        std::vector<Obs> obs;
        obs.reserve(state->_features_SLAM.size());

        for (const auto& entry : state->_features_SLAM) {
            const auto& lm = entry.second;
            if (!lm
                || lm->_feat_representation
                    != ov_type::LandmarkRepresentation::Representation::GLOBAL_3D
                || lm->size() != 3 || lm->should_marg) {
                continue;
            }
            const Eigen::Vector3d p_FinG = lm->get_xyz(false);
            if (!p_FinG.allFinite()) {
                continue;
            }
            const Eigen::Vector3d p_FinI = R_GtoI * (p_FinG - p_IinG);
            const Eigen::Vector3d p_FinTof = R_Tof_I * (p_FinI - p_TofinI);
            const double z_pred = p_FinTof.z();
            if (!std::isfinite(z_pred) || z_pred <= 0.12 || z_pred >= 3.5) {
                continue;
            }
            const double un = p_FinTof.x() / (z_pred * half_tan);
            const double vn = p_FinTof.y() / (z_pred * half_tan);
            if (std::abs(un) >= 0.92 || std::abs(vn) >= 0.92) {
                continue;
            }
            const int col = std::clamp(
                static_cast<int>(std::floor((un + 1.0) * 0.5 * static_cast<double>(res))),
                0, res - 1);
            const int row = std::clamp(
                static_cast<int>(std::floor((vn + 1.0) * 0.5 * static_cast<double>(res))),
                0, res - 1);
            const int idx = row * res + col;
            if (!tof.grid_valid[idx]) {
                continue;
            }
            const double d_meas = static_cast<double>(tof.grid_depth_m[idx]);
            if (!std::isfinite(d_meas) || d_meas < 0.12 || d_meas > 3.0) {
                continue;
            }

            // 4-connected local patch smoothness check to reject obstacle edges.
            int valid_nb = 0;
            bool smooth = true;
            constexpr int dr[4] = { -1, 1, 0, 0 };
            constexpr int dc[4] = { 0, 0, -1, 1 };
            for (int k = 0; k < 4; ++k) {
                const int nr = row + dr[k];
                const int nc = col + dc[k];
                if (nr < 0 || nr >= res || nc < 0 || nc >= res) {
                    continue;
                }
                const int nidx = nr * res + nc;
                if (!tof.grid_valid[nidx]) {
                    continue;
                }
                ++valid_nb;
                if (std::abs(static_cast<double>(tof.grid_depth_m[nidx]) - d_meas) > 0.12) {
                    smooth = false;
                    break;
                }
            }
            if (valid_nb < 1 || !smooth) {
                continue;
            }

            const double r_val = d_meas - z_pred;
            if (std::abs(r_val) > 0.80) {
                continue;
            }

            const Eigen::Vector3d p_FinG_jac = use_fej ? lm->get_xyz(true) : p_FinG;
            const Eigen::Vector3d p_FinI_jac = R_GtoI_jac * (p_FinG_jac - p_IinG_jac);
            const Eigen::RowVector3d u_G = u_I * R_GtoI_jac;
            const Eigen::RowVector3d H_q = u_I * ov_core::skew_x(p_FinI_jac);
            const Eigen::RowVector3d H_pI = -u_G;
            const Eigen::RowVector3d H_pF = u_G;

            // Per-landmark 1-DoF Mahalanobis gate.
            std::vector<std::shared_ptr<ov_type::Type>> ord_i;
            ord_i.reserve(3);
            ord_i.push_back(state->_imu->q());
            ord_i.push_back(state->_imu->p());
            ord_i.push_back(lm);
            Eigen::Matrix<double, 1, 9> Hi;
            Hi.block<1, 3>(0, 0) = H_q;
            Hi.block<1, 3>(0, 3) = H_pI;
            Hi.block<1, 3>(0, 6) = H_pF;
            const Eigen::MatrixXd P_i
                = ov_msckf::StateHelper::get_marginal_covariance(state, ord_i);
            const double S_i
                = (Hi * P_i * Hi.transpose())(0, 0) + sigma_base * sigma_base;
            if (!std::isfinite(S_i) || S_i <= 1e-12) {
                continue;
            }
            const double chi2_i = (r_val * r_val) / S_i;
            if (post_shock_frames == 0 && chi2_i > 9.0) {
                continue;
            }

            obs.push_back({ lm, H_q, H_pI, H_pF, r_val });
        }

        if (obs.empty()) {
            return;
        }
        if (obs.size() > 15) {
            std::partial_sort(obs.begin(), obs.begin() + 15, obs.end(),
                [](const Obs& a, const Obs& b) {
                    return std::abs(a.r) < std::abs(b.r);
                });
            obs.resize(15);
        }

        const std::size_t K = obs.size();
        const int rows = static_cast<int>(K);
        const int cols = 6 + 3 * rows;
        std::vector<std::shared_ptr<ov_type::Type>> H_order;
        H_order.reserve(2 + K);
        H_order.push_back(state->_imu->q());
        H_order.push_back(state->_imu->p());

        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(rows, cols);
        Eigen::VectorXd res_vec = Eigen::VectorXd::Zero(rows);
        Eigen::MatrixXd R = Eigen::MatrixXd::Zero(rows, rows);
        const double sigma_frame = sigma_base * std::sqrt(static_cast<double>(K));

        for (std::size_t i = 0; i < K; ++i) {
            const int ri = static_cast<int>(i);
            H_order.push_back(obs[i].lm);
            H.block<1, 3>(ri, 0) = obs[i].H_q;
            H.block<1, 3>(ri, 3) = obs[i].H_pI;
            H.block<1, 3>(ri, 6 + 3 * ri) = obs[i].H_pF;
            res_vec(ri) = obs[i].r;
            const double sigma_i = std::max(sigma_frame, 0.5 * std::abs(obs[i].r));
            R(ri, ri) = sigma_i * sigma_i;
        }

        ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res_vec, R);
        last_tof_lm_update_ts = tof.timestamp;
    }

    // Prevent open-loop IMU fly-away when the downward camera is blind/resting
    // on the ground (0 visual features) after landing or hard drop impact.
    void apply_ground_rest_zupt(const TofDepthHint* tof)
    {
        if (!tuning.use_zupt || !vio || !vio->initialized() || recent_imu.size() < 20) {
            return;
        }
        auto state = vio->get_state();
        if (!state || !state->_imu) {
            return;
        }
        if (state->_imu->vel().norm() <= 0.05) {
            return;
        }
        const bool blind = vio->get_features_SLAM().empty()
            && vio->get_good_features_MSCKF().empty();
        if (blind) {
            ++consecutive_blind_frames;
        } else {
            consecutive_blind_frames = 0;
        }
        const bool on_ground = (tof != nullptr && tof->valid && tof->height_m < 0.08);
        const int min_blind = (post_shock_frames > 0) ? 2 : 5;
        if (consecutive_blind_frames < min_blind && !on_ground) {
            return;
        }

        // Inspect only the most recent 0.12 s tail (>= 20 samples) so a hard
        // landing impact spike clears within 120 ms instead of 400 ms.
        const double t_tail = recent_imu.back().timestamp - 0.12;
        const Eigen::Vector3d bg = state->_imu->bias_g();
        Eigen::Vector3d a_mean = Eigen::Vector3d::Zero();
        double max_gyro = 0.0;
        size_t tail_count = 0;
        size_t start_idx = recent_imu.size();
        for (size_t i = recent_imu.size(); i-- > 0;) {
            if (recent_imu[i].timestamp < t_tail && tail_count >= 20) {
                break;
            }
            start_idx = i;
            ++tail_count;
            a_mean += recent_imu[i].accel;
            max_gyro = std::max(max_gyro, (recent_imu[i].gyro - bg).norm());
        }
        if (tail_count < 20) {
            return;
        }
        const double gyro_limit = (post_shock_frames > 0) ? 0.06 : 0.04;
        a_mean /= static_cast<double>(tail_count);
        const double a_resid = std::abs(a_mean.norm() - 9.80665);
        double a_var = 0.0;
        for (size_t i = start_idx; i < recent_imu.size(); ++i) {
            a_var += (recent_imu[i].accel - a_mean).squaredNorm();
        }
        const double a_std = std::sqrt(a_var / static_cast<double>(tail_count - 1));
        const double std_limit = (post_shock_frames > 0) ? 0.08 : 0.05;

        const bool tight_rest
            = (max_gyro <= gyro_limit) && (a_resid <= 0.30) && (a_std <= std_limit);
        const bool idle_prop_rest = (consecutive_blind_frames >= 5 || on_ground)
            && (max_gyro < 0.30) && (a_resid < 0.35) && (a_std < 0.50);
        if (!tight_rest && !idle_prop_rest) {
            return;
        }

        const double v_norm = state->_imu->vel().norm();
        // Right after a detected shock, P_vv was freshly inflated without P_pv,
        // so a tight sigma_v kills clipped impact velocity immediately with
        // minimal retroactive position pull.
        const double sigma_v = tight_rest
            ? ((post_shock_frames > 0) ? 0.05 : std::max(0.05, 0.5 * v_norm))
            : std::max(0.10, 0.40 * v_norm);
        std::vector<std::shared_ptr<ov_type::Type>> H_order;
        H_order.push_back(state->_imu->v());
        Eigen::MatrixXd H = Eigen::MatrixXd::Identity(3, 3);
        Eigen::VectorXd res = -state->_imu->vel();
        Eigen::MatrixXd R = (sigma_v * sigma_v) * Eigen::MatrixXd::Identity(3, 3);
        ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
    }

    // Gyro-derotated visual velocity aiding using OpenVINS's own KLT tracks:
    //  1) Hover / pure-rotation ZUPT (any attitude, including 90-deg tilt):
    //     when median gyro-derotated flow < 0.35 px over >= 15 tracks, the
    //     camera center is not translating, preventing open-loop IMU velocity
    //     drift and subsequent negative-depth triangulation deadlocks.
    //  2) Downward optical-flow + ToF metric XY velocity (only when upright
    //     < 25 deg over a flat, non-stepped floor): provides continuous metric
    //     horizontal velocity during low-parallax hover and breaks any post-
    //     flip velocity deadlock immediately upon leveling out.
    void apply_visual_velocity_aiding(double timestamp, const TofDepthHint* tof)
    {
        if (!vio || !vio->initialized() || !have_prev_flow) {
            return;
        }
        const double dt = timestamp - prev_flow_ts;
        if (dt < 0.015 || dt > 0.12) {
            return;
        }
        auto state = vio->get_state();
        auto db = vio->get_feature_database();
        if (!state || !state->_imu || !db || state->_calib_IMUtoCAM.find(0) == state->_calib_IMUtoCAM.end()) {
            return;
        }

        const Eigen::Matrix3d R_GtoI1 = state->_imu->Rot();
        const Eigen::Matrix3d R_ItoG1 = R_GtoI1.transpose();
        const Eigen::Matrix3d R_ItoC = state->_calib_IMUtoCAM.at(0)->Rot();
        const Eigen::Vector3d p_IinC = state->_calib_IMUtoCAM.at(0)->pos();
        const Eigen::Vector3d p_CinI = -R_ItoC.transpose() * p_IinC;

        const Eigen::Matrix3d R_GtoC0 = R_ItoC * prev_flow_R_GtoI;
        const Eigen::Matrix3d R_GtoC1 = R_ItoC * R_GtoI1;
        const Eigen::Matrix3d R_C0_to_C1 = R_GtoC1 * R_GtoC0.transpose();
        const Eigen::Matrix3d R_C1_to_G = R_GtoC1.transpose();

        const double f_avg = 0.5 * (calib.fx + calib.fy);
        Eigen::Vector3d omega_I = Eigen::Vector3d::Zero();
        if (!recent_imu.empty()) {
            omega_I = recent_imu.back().gyro - state->_imu->bias_g();
        }

        const bool can_use_tof_flow = tuning.enable_tof_fusion
            && tof != nullptr && tof->valid
            && std::isfinite(tof->height_m)
            && tof->height_m >= 0.10 && tof->height_m <= 3.0
            && omega_I.norm() <= tuning.tof_max_gyro_rad_s
            && R_ItoG1(2, 2) > 0.906; // body tilt < 25 deg

        const double h_cam = can_use_tof_flow
            ? std::max(0.08, tof->height_m + (R_ItoG1 * p_CinI).z())
            : 0.0;

        auto feats = db->features_containing(timestamp, false, false);
        std::vector<double> err_px;
        std::vector<double> dux_px;
        std::vector<double> duy_px;
        std::vector<double> vcx_samples;
        std::vector<double> vcy_samples;
        err_px.reserve(feats.size());
        dux_px.reserve(feats.size());
        duy_px.reserve(feats.size());
        if (can_use_tof_flow) {
            vcx_samples.reserve(feats.size());
            vcy_samples.reserve(feats.size());
        }

        for (const auto& feat : feats) {
            auto it_ts = feat->timestamps.find(0);
            auto it_uvn = feat->uvs_norm.find(0);
            if (it_ts == feat->timestamps.end() || it_uvn == feat->uvs_norm.end()) {
                continue;
            }
            const auto& ts_vec = it_ts->second;
            const auto& uvn_vec = it_uvn->second;
            if (ts_vec.size() < 2 || ts_vec.size() != uvn_vec.size()) {
                continue;
            }
            // Locate prev_flow_ts and timestamp (normally the last two entries).
            int idx0 = -1;
            int idx1 = -1;
            for (int k = static_cast<int>(ts_vec.size()) - 1; k >= 0; --k) {
                if (idx1 < 0 && std::abs(ts_vec[k] - timestamp) < 1e-6) {
                    idx1 = k;
                } else if (idx0 < 0 && std::abs(ts_vec[k] - prev_flow_ts) < 1e-6) {
                    idx0 = k;
                    break;
                }
            }
            if (idx0 < 0 || idx1 < 0) {
                continue;
            }

            const Eigen::Vector2d u0 = uvn_vec[idx0].cast<double>();
            const Eigen::Vector2d u1 = uvn_vec[idx1].cast<double>();
            const Eigen::Vector3d r1 = R_C0_to_C1 * Eigen::Vector3d(u0.x(), u0.y(), 1.0);
            if (r1.z() <= 0.1) {
                continue;
            }
            const double dux = u1.x() - r1.x() / r1.z();
            const double duy = u1.y() - r1.y() / r1.z();
            dux_px.push_back(f_avg * dux);
            duy_px.push_back(f_avg * duy);
            err_px.push_back(f_avg * std::hypot(dux, duy));

            if (can_use_tof_flow) {
                const Eigen::Vector3d ray_G = R_C1_to_G * Eigen::Vector3d(u1.x(), u1.y(), 1.0);
                const double neg_z = -ray_G.z();
                if (neg_z > 0.25) {
                    const double depth = h_cam / neg_z;
                    vcx_samples.push_back(-(dux / dt) * depth);
                    vcy_samples.push_back(-(duy / dt) * depth);
                }
            }
        }

        if (err_px.size() < 6) {
            ++blind_flow_frames;
            // Blind-hover safety guard: when the downward camera is staring at
            // a featureless / out-of-focus surface (< 6 tracked features for
            // >= 0.4 s) and the IMU shows non-accelerating hover, gently damp
            // velocity so open-loop XY does not run away or build huge P_pv.
            if (tuning.use_zupt && blind_flow_frames >= 10 && recent_imu.size() >= 40
                && vio->get_features_SLAM().empty() && vio->get_good_features_MSCKF().empty()) {
                const Eigen::Vector3d bg = state->_imu->bias_g();
                const Eigen::Vector3d ba = state->_imu->bias_a();
                Eigen::Vector3d a_mean = Eigen::Vector3d::Zero();
                double max_gyro = 0.0;
                for (const auto& s : recent_imu) {
                    a_mean += s.accel;
                    max_gyro = std::max(max_gyro, (s.gyro - bg).norm());
                }
                a_mean /= static_cast<double>(recent_imu.size());
                double a_var = 0.0;
                for (const auto& s : recent_imu) {
                    a_var += (s.accel - a_mean).squaredNorm();
                }
                const double a_std = std::sqrt(a_var / static_cast<double>(recent_imu.size() - 1));
                const Eigen::Vector3d g_in_I = R_GtoI1 * Eigen::Vector3d(0.0, 0.0, 9.80665);
                const double a_resid = (a_mean - ba - g_in_I).norm();
                if (max_gyro < 0.25 && a_std < 0.20 && a_resid < 0.40) {
                    const double v_norm = state->_imu->vel().norm();
                    const double sigma_v = std::max(0.15, 0.40 * v_norm);
                    std::vector<std::shared_ptr<ov_type::Type>> H_order;
                    H_order.push_back(state->_imu->v());
                    Eigen::MatrixXd H = Eigen::MatrixXd::Identity(3, 3);
                    Eigen::VectorXd res = -state->_imu->vel();
                    Eigen::MatrixXd R = (sigma_v * sigma_v) * Eigen::MatrixXd::Identity(3, 3);
                    ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
                    return;
                }
            }
            // Sustained blind dead-reckoning guard: damp runaway velocity
            // during multi-second featureless hand-carry / post-crash states.
            if (tuning.use_zupt && blind_flow_frames >= 15
                && (tof == nullptr || !tof->valid)
                && state->_imu->vel().norm() > 0.15) {
                const double v_norm = state->_imu->vel().norm();
                const double sigma_v = std::max(0.20, 0.35 * v_norm);
                std::vector<std::shared_ptr<ov_type::Type>> H_order;
                H_order.push_back(state->_imu->v());
                Eigen::MatrixXd H = Eigen::MatrixXd::Identity(3, 3);
                Eigen::VectorXd res = -state->_imu->vel();
                Eigen::MatrixXd R = (sigma_v * sigma_v) * Eigen::MatrixXd::Identity(3, 3);
                ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
            }
            return;
        }
        blind_flow_frames = 0;

        auto quantile_of = [](std::vector<double>& v, double q) -> double {
            const size_t idx = std::min(v.size() - 1, static_cast<size_t>(q * static_cast<double>(v.size())));
            std::nth_element(v.begin(), v.begin() + idx, v.end());
            return v[idx];
        };
        const double derot_med = quantile_of(err_px, 0.5);
        const double vec_med = std::hypot(quantile_of(dux_px, 0.5), quantile_of(duy_px, 0.5));

        // Branch 1: Pure in-place rotation / hover (camera center stationary).
        // Using the signed median flow vector norm cancels symmetric 1D aperture
        // drift on straight ceiling-tile / wall seams during upside-down flips.
        if (tuning.use_zupt && vec_med < 0.42 && derot_med < 0.55) {
            const Eigen::Vector3d v_meas = -R_ItoG1 * omega_I.cross(p_CinI);
            const Eigen::Vector3d res = v_meas - state->_imu->vel();
            const double sigma_v = (post_shock_frames > 0)
                ? std::max(0.06, 0.12 * (vec_med / 0.42))
                : std::max({ 0.05, 0.12 * (vec_med / 0.42), 0.30 * res.norm() });
            std::vector<std::shared_ptr<ov_type::Type>> H_order;
            H_order.push_back(state->_imu->v());
            Eigen::MatrixXd H = Eigen::MatrixXd::Identity(3, 3);
            Eigen::MatrixXd R = (sigma_v * sigma_v) * Eigen::MatrixXd::Identity(3, 3);
            ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
            return;
        }

        // Branch 2: Downward optical-flow + ToF metric horizontal velocity.
        if (can_use_tof_flow && vcx_samples.size() >= 8) {
            const double vcx_med = quantile_of(vcx_samples, 0.5);
            const double vcy_med = quantile_of(vcy_samples, 0.5);
            std::vector<double> dx_abs(vcx_samples.size()), dy_abs(vcy_samples.size());
            for (size_t i = 0; i < vcx_samples.size(); ++i) {
                dx_abs[i] = std::abs(vcx_samples[i] - vcx_med);
                dy_abs[i] = std::abs(vcy_samples[i] - vcy_med);
            }
            const double mad = std::hypot(quantile_of(dx_abs, 0.5), quantile_of(dy_abs, 0.5));
            const double v_flow_norm = std::hypot(vcx_med, vcy_med);
            if (v_flow_norm > 4.0 || mad > std::max(0.12, 0.40 * v_flow_norm)) {
                return;
            }

            const Eigen::Vector3d v_I_est = R_GtoI1 * state->_imu->vel();
            const Eigen::Vector3d v_C_est = R_ItoC * (v_I_est + omega_I.cross(p_CinI));
            const Eigen::Vector3d v_C_meas(vcx_med, vcy_med, v_C_est.z());
            const Eigen::Vector3d v_G_meas = R_ItoG1 * (R_ItoC.transpose() * v_C_meas - omega_I.cross(p_CinI));

            Eigen::VectorXd res(2);
            res(0) = v_G_meas.x() - state->_imu->vel().x();
            res(1) = v_G_meas.y() - state->_imu->vel().y();
            const double sigma_xy = (post_shock_frames > 0)
                ? std::max(0.08, 0.15 * v_flow_norm)
                : std::max({ 0.08, 0.15 * v_flow_norm, 0.30 * res.norm() });

            std::vector<std::shared_ptr<ov_type::Type>> H_order;
            H_order.push_back(state->_imu->v());
            Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 3);
            H(0, 0) = 1.0;
            H(1, 1) = 1.0;
            Eigen::MatrixXd R = (sigma_xy * sigma_xy) * Eigen::MatrixXd::Identity(2, 2);
            ov_msckf::StateHelper::EKFUpdate(state, H_order, H, res, R);
        }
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
        bool shock_detected = false;
        bool imu_gap_lost = false;
        std::vector<ov_core::ImuData> post_frame_imu;
        for (const auto& s : imu) {
            if (!std::isfinite(s.timestamp) || s.timestamp <= last_imu_ts) {
                continue;
            }
            if (was_init && std::isfinite(last_imu_ts) && (s.timestamp - last_imu_ts) > 0.35) {
                imu_gap_lost = true;
                break;
            }
            if (s.accel.norm() > 24.0) {
                shock_detected = true;
            }
            if (have_last_imu_accel && (s.accel - last_imu_accel).norm() > 15.0) {
                shock_detected = true;
            }
            last_imu_accel = s.accel;
            have_last_imu_accel = true;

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
            recent_imu.push_back(s);
        }
        if (was_init && std::isfinite(last_imu_ts) && (timestamp - last_imu_ts) > 0.35) {
            imu_gap_lost = true;
        }
        if (imu_gap_lost) {
            // An MSP/IMU blackout > 0.35 s makes open-loop propagation diverge
            // rapidly. Report kLost immediately (tripping flight controller HOLD)
            // and reset the filter so it cleanly re-initializes once IMU resumes.
            build();
            out.state = State::kLost;
            return out;
        }
        while (!recent_imu.empty() && recent_imu.back().timestamp - recent_imu.front().timestamp > 0.40) {
            recent_imu.pop_front();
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

        // Physical impact/shock resilience: rigid-body collisions clip/alias
        // the 200 Hz IMU deceleration impulse, corrupting EKF velocity. Inflate
        // ONLY P_vv (not P_pv) so visual flow / ZUPT / ToF immediately re-lock
        // velocity without yanking position or twisting attitude.
        if (shock_detected) {
            auto st = vio->get_state();
            if (st && st->_imu) {
                std::vector<std::shared_ptr<ov_type::Type>> v_order { st->_imu->v() };
                const Eigen::Matrix3d Phi = Eigen::Matrix3d::Identity();
                const Eigen::Matrix3d Q_v = (0.6 * 0.6) * Eigen::Matrix3d::Identity();
                ov_msckf::StateHelper::EKFPropagation(st, v_order, v_order, Phi, Q_v);
            }
            post_shock_frames = 20;
        } else if (post_shock_frames > 0) {
            --post_shock_frames;
        }

        // Ground-rest / blind-camera zero-velocity safety net.
        apply_ground_rest_zupt(tof);

        // Optional tightly-coupled downward ToF height + vz + landmark depth updates.
        if (tof != nullptr && tof->valid) {
            out.tof_update_accepted = apply_tof_update(*tof);
            apply_tof_vz_update(*tof);
        }
        if (tof != nullptr && tof->has_grid) {
            apply_tof_landmark_depth_update(*tof);
        }

        // Gyro-derotated visual hover ZUPT + downward optical-flow/ToF XY velocity.
        apply_visual_velocity_aiding(timestamp, tof);

        auto state = vio->get_state();
        if (!state || !state->_imu) {
            out.state = State::kRecentlyLost;
            return out;
        }

        // Convert OpenVINS JPL (R_GtoI, p_IinG, v_IinG) to standard FLU T_odom_body.
        const Eigen::Matrix3d R_GtoI = state->_imu->Rot();
        prev_flow_ts = timestamp;
        prev_flow_R_GtoI = R_GtoI;
        have_prev_flow = true;
        const Eigen::Matrix3d R_ItoG = R_GtoI.transpose();
        const Eigen::Vector3d p_IinG = state->_imu->pos();
        const Eigen::Vector3d v_IinG = state->_imu->vel();
        const bool tof_absent = (tof == nullptr || !tof->valid);
        const bool alt_diverged = tof_absent && (p_IinG.z() < -2.5 || p_IinG.z() > 8.0);
        if (!R_ItoG.allFinite() || !p_IinG.allFinite() || !v_IinG.allFinite()
            || v_IinG.norm() > 6.5 || alt_diverged) {
            // Guard against catastrophic EKF divergence (e.g. post-impact gravity
            // corruption): never publish runaway velocities or altitudes as kTracking.
            build();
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
        const Eigen::Vector3d ba = state->_imu->bias_a();
        const Eigen::Vector3d bg = state->_imu->bias_g();
        if (ba.allFinite() && bg.allFinite()) {
            out.bias_accel = ba;
            out.bias_gyro = bg;
            out.bias_valid = true;
        }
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
    std::deque<ImuSample> recent_imu;
    int consecutive_blind_frames = 0;
    bool tof_ground_anchored = false;
    double tof_ground_ref_z = 0.0;
    bool tof_saw_step_jump = false;
    int tof_consecutive_rejects = 0;
    int tof_new_plane_confirm = 0;
    double tof_rejected_anchor_h = 0.0;
    bool tof_have_rejected_anchor = false;
    double last_tof_update_ts = -std::numeric_limits<double>::infinity();
    double last_tof_lm_update_ts = -std::numeric_limits<double>::infinity();
    bool have_prev_tof = false;
    double prev_tof_ts = -std::numeric_limits<double>::infinity();
    double prev_tof_h = 0.0;
    double prev_tof_est_z = 0.0;
    bool have_prev_tof_vz = false;
    double prev_tof_vz_ts = -std::numeric_limits<double>::infinity();
    double prev_tof_vz_h = 0.0;

    bool have_prev_flow = false;
    double prev_flow_ts = -std::numeric_limits<double>::infinity();
    Eigen::Matrix3d prev_flow_R_GtoI = Eigen::Matrix3d::Identity();
    int blind_flow_frames = 0;
    int post_shock_frames = 0;
    bool have_last_imu_accel = false;
    Eigen::Vector3d last_imu_accel = Eigen::Vector3d::Zero();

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
