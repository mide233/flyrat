// SPDX-License-Identifier: MIT
//
// End-to-end integration test for OpenVINS monocular-inertial + downward ToF
// height fusion on a synthetic textured floor sequence (stationary gravity
// alignment -> smooth lateral/vertical motion with ToF height observations).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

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

// Render a rich synthetic textured floor seen by a downward pinhole camera at
// height z_cam and horizontal offset (x_cam, y_cam) in world frame.
cv::Mat make_floor_texture()
{
    cv::Mat tex(2048, 2048, CV_8UC1, cv::Scalar(120));
    cv::RNG rng(42);
    for (int i = 0; i < 600; ++i) {
        const int x = rng.uniform(40, 2008);
        const int y = rng.uniform(40, 2008);
        const int r = rng.uniform(6, 26);
        const int val = rng.uniform(0, 2) ? rng.uniform(20, 75) : rng.uniform(180, 245);
        if (i % 2 == 0) {
            cv::rectangle(tex, cv::Rect(x - r, y - r, 2 * r, 2 * r), cv::Scalar(val), -1);
        } else {
            cv::circle(tex, cv::Point(x, y), r, cv::Scalar(val), -1);
        }
    }
    cv::GaussianBlur(tex, tex, cv::Size(3, 3), 0.7);
    return tex;
}

struct CameraRig {
    int width = 640;
    int height = 400;
    double fx = 755.0;
    double fy = 756.0;
    double cx = 320.0;
    double cy = 200.0;
    Eigen::Matrix3d R_body_cam = Eigen::Matrix3d::Identity();
    Eigen::Vector3d p_body_cam = Eigen::Vector3d::Zero();
};

CameraRig load_camera_rig(const std::string& path)
{
    CameraRig rig;
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        return rig;
    }
    const cv::FileNode cam = fs["camera"];
    if (!cam.empty()) {
        rig.width = static_cast<int>(cam["width"]);
        rig.height = static_cast<int>(cam["height"]);
        rig.fx = static_cast<double>(cam["fx"]);
        rig.fy = static_cast<double>(cam["fy"]);
        rig.cx = static_cast<double>(cam["cx"]);
        rig.cy = static_cast<double>(cam["cy"]);
    }
    const cv::FileNode imu = fs["imu"];
    cv::Mat T_cv;
    if (!imu.empty() && !imu["T_body_camera"].empty()) {
        imu["T_body_camera"] >> T_cv;
        if (T_cv.rows == 4 && T_cv.cols == 4) {
            T_cv.convertTo(T_cv, CV_64F);
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    rig.R_body_cam(r, c) = T_cv.at<double>(r, c);
                }
                rig.p_body_cam(r) = T_cv.at<double>(r, 3);
            }
        }
    }
    return rig;
}

cv::Mat render_downward_view(const cv::Mat& floor_tex, const CameraRig& rig,
    double x_m, double y_m, double z_m)
{
    // Project each pixel ray through the exact calibrated T_body_camera onto z = 0 floor.
    const double px_per_m = 400.0;
    const Eigen::Vector3d p_cam = Eigen::Vector3d(x_m, y_m, z_m) + rig.p_body_cam;
    cv::Mat out(rig.height, rig.width, CV_8UC1);
    cv::Mat map_x(rig.height, rig.width, CV_32FC1);
    cv::Mat map_y(rig.height, rig.width, CV_32FC1);
    for (int v = 0; v < rig.height; ++v) {
        const double yn = (static_cast<double>(v) - rig.cy) / rig.fy;
        float* mx = map_x.ptr<float>(v);
        float* my = map_y.ptr<float>(v);
        for (int u = 0; u < rig.width; ++u) {
            const double xn = (static_cast<double>(u) - rig.cx) / rig.fx;
            const Eigen::Vector3d ray_w = rig.R_body_cam * Eigen::Vector3d(xn, yn, 1.0);
            const double t = -p_cam.z() / ray_w.z();
            const double wx = p_cam.x() + t * ray_w.x();
            const double wy = p_cam.y() + t * ray_w.y();
            mx[u] = static_cast<float>(1024.0 + wx * px_per_m);
            my[u] = static_cast<float>(1024.0 + wy * px_per_m);
        }
    }
    cv::remap(floor_tex, out, map_x, map_y, cv::INTER_LINEAR, cv::BORDER_REFLECT);
    return out;
}

} // namespace

int main()
{
    using namespace flyrat::odometry;

    Options opts;
    opts.mode = Mode::kImuMono;
    opts.camera_config_path = FLYRAT_TEST_CAMERA_CONFIG;
    opts.tuning.init_window_time = 0.5;
    opts.tuning.init_imu_thresh = 0.25;
    // Synthetic noiseless IMU + camera starts moving smoothly at ~0.3 px/frame.
    opts.tuning.acc_noise_scale = 0.5;
    opts.tuning.zupt_max_disparity = 0.25;
    opts.tuning.enable_tof_fusion = true;
    opts.tuning.tof_sigma_m = 0.02;

    Odometry odom(opts);
    const CameraRig rig = load_camera_rig(opts.camera_config_path);
    const cv::Mat floor_tex = make_floor_texture();

    constexpr double kG = 9.80665;
    constexpr double kCamDt = 1.0 / 25.0; // 25 Hz camera
    constexpr double kImuDt = 1.0 / 200.0; // 200 Hz IMU

    int tracking_frames = 0;
    int tof_accepted = 0;
    int keyframes = 0;
    double last_imu_t = 0.0;
    double last_z = 0.0;
    bool initialized = false;

    // 0.0..1.0 s: stationary hover at z = 1.0 m (triggers static init)
    // 1.0..6.0 s: gentle figure-of-eight motion with sinusoidal climb
    constexpr double kLookahead = 0.015; // 15 ms IMU lookahead (matches real pipeline)
    for (int f = 1; f <= 150; ++f) {
        const double t_frame = f * kCamDt;
        std::vector<ImuSample> imus;
        for (double t = last_imu_t + kImuDt; t <= t_frame + kLookahead + 1e-6; t += kImuDt) {
            ImuSample s;
            s.timestamp = t;
            if (t <= 1.0) {
                s.accel = Eigen::Vector3d(0.0, 0.0, kG);
                s.gyro = Eigen::Vector3d::Zero();
            } else {
                const double tau = t - 1.0;
                const double w = 1.2;
                // x(tau) = 0.35 * (1 - cos(w*tau)), ax = 0.35*w^2*cos(w*tau)
                // y(tau) = 0.20 * sin(w*tau) - 0.20*w*tau -> smooth zero-vel start:
                // y(tau) = 0.25 * (1 - cos(0.8*tau))
                // z(tau) = 1.0 + 0.15 * (1 - cos(w*tau))
                const double ax = 0.35 * w * w * std::cos(w * tau);
                const double ay = 0.25 * 0.64 * std::cos(0.8 * tau);
                const double az = 0.15 * w * w * std::cos(w * tau);
                s.accel = Eigen::Vector3d(ax, ay, kG + az);
                s.gyro = Eigen::Vector3d::Zero();
            }
            imus.push_back(s);
            last_imu_t = t;
        }

        double x = 0.0, y = 0.0, z = 1.0;
        if (t_frame > 1.0) {
            const double tau = t_frame - 1.0;
            const double w = 1.2;
            x = 0.35 * (1.0 - std::cos(w * tau));
            y = 0.25 * (1.0 - std::cos(0.8 * tau));
            z = 1.0 + 0.15 * (1.0 - std::cos(w * tau));
        }

        const cv::Mat img = render_downward_view(floor_tex, rig, x, y, z);
        ImageView view { img.cols, img.rows, static_cast<int>(img.step), img.data };

        TofDepthHint tof;
        tof.height_m = z;
        tof.sigma_m = 0.02;
        tof.timestamp = t_frame;
        tof.valid = true;

        const Result res = odom.track(view, t_frame, imus, &tof);
        if (res.state == State::kTracking && res.pose.valid) {
            initialized = true;
            ++tracking_frames;
            if (res.tof_update_accepted) {
                ++tof_accepted;
            }
            if (res.is_keyframe) {
                ++keyframes;
            }
            last_z = res.pose.position.z();
            check(res.pose.position.allFinite(), "pose position finite");
            check(std::abs(res.pose.orientation.norm() - 1.0) < 1e-3, "unit quaternion");
        }
    }

    std::printf("OpenVINS mono+ToF test: initialized=%d tracking=%d/100 tof_accepted=%d kf=%d last_z=%.3f\n",
        initialized ? 1 : 0, tracking_frames, tof_accepted, keyframes, last_z);
    check(initialized, "OpenVINS initialized on downward mono+IMU+ToF sequence");
    check(tracking_frames >= 50, "tracked at least 50 frames");
    check(tof_accepted >= 15, "ToF EKF height updates accepted");
    check(keyframes >= 3, "keyframe promotion triggered");

    const std::string traj_path = "/tmp/test_openvins_traj.tum";
    odom.saveTrajectory(traj_path);
    std::ifstream in(traj_path);
    int lines = 0;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty()) {
            ++lines;
        }
    }
    std::filesystem::remove(traj_path);
    check(lines == tracking_frames, "TUM trajectory line count matches tracking frames");

    // 1. Finite-difference Jacobian verification for the 4x4 ToF landmark depth model.
    {
        auto skew = [](const Eigen::Vector3d& v) {
            Eigen::Matrix3d S;
            S << 0.0, -v.z(), v.y(),
                v.z(), 0.0, -v.x(),
                -v.y(), v.x(), 0.0;
            return S;
        };
        const Eigen::AngleAxisd aa_GtoI(0.37, Eigen::Vector3d(0.4, -0.7, 0.5).normalized());
        const Eigen::Matrix3d R_GtoI = aa_GtoI.toRotationMatrix();
        const Eigen::Vector3d p_IinG(0.3, -0.2, 1.15);
        const Eigen::Vector3d p_FinG(0.45, -0.05, 0.12);
        const Eigen::Matrix3d R_body_tof
            = (Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY())
                * Eigen::AngleAxisd(3.14159265358979323846, Eigen::Vector3d::UnitX()))
                  .toRotationMatrix();
        const Eigen::Matrix3d R_Tof_I = R_body_tof.transpose();
        const Eigen::Vector3d p_TofinI(-0.026, -0.005, -0.010);
        const Eigen::RowVector3d u_I = R_Tof_I.row(2);

        auto depth_fn = [&](const Eigen::Matrix3d& R, const Eigen::Vector3d& pI,
                            const Eigen::Vector3d& pF) {
            return (R_Tof_I * (R * (pF - pI) - p_TofinI)).z();
        };

        const Eigen::Vector3d p_FinI = R_GtoI * (p_FinG - p_IinG);
        const Eigen::RowVector3d u_G = u_I * R_GtoI;
        const Eigen::RowVector3d H_q = u_I * skew(p_FinI);
        const Eigen::RowVector3d H_pI = -u_G;
        const Eigen::RowVector3d H_pF = u_G;

        constexpr double kEps = 1e-6;
        double max_err = 0.0;
        for (int i = 0; i < 3; ++i) {
            Eigen::Vector3d d = Eigen::Vector3d::Zero();
            d(i) = kEps;
            // OpenVINS JPL left-multiplicative error: R_GtoI = exp(-dtheta) * R_hat
            const Eigen::Matrix3d R_p = Eigen::AngleAxisd(-kEps, Eigen::Vector3d::Unit(i)).toRotationMatrix() * R_GtoI;
            const Eigen::Matrix3d R_m = Eigen::AngleAxisd(+kEps, Eigen::Vector3d::Unit(i)).toRotationMatrix() * R_GtoI;
            const double fd_q = (depth_fn(R_p, p_IinG, p_FinG) - depth_fn(R_m, p_IinG, p_FinG)) / (2.0 * kEps);
            const double fd_pI = (depth_fn(R_GtoI, p_IinG + d, p_FinG) - depth_fn(R_GtoI, p_IinG - d, p_FinG)) / (2.0 * kEps);
            const double fd_pF = (depth_fn(R_GtoI, p_IinG, p_FinG + d) - depth_fn(R_GtoI, p_IinG, p_FinG - d)) / (2.0 * kEps);
            max_err = std::max(max_err, std::abs(fd_q - H_q(i)));
            max_err = std::max(max_err, std::abs(fd_pI - H_pI(i)));
            max_err = std::max(max_err, std::abs(fd_pF - H_pF(i)));
        }
        std::printf("ToF landmark Jacobian finite-diff max_err=%.3e\n", max_err);
        check(max_err < 1e-6, "ToF landmark depth Jacobian matches finite differences");
    }

    // 2. Synthetic downward flight with 4x4 ToF depth grid + stepped obstacle.
    {
        Options gopts;
        gopts.mode = Mode::kImuMono;
        gopts.camera_config_path = FLYRAT_TEST_CAMERA_CONFIG;
        gopts.tuning.init_window_time = 0.5;
        gopts.tuning.init_imu_thresh = 0.25;
        gopts.tuning.acc_noise_scale = 0.5;
        gopts.tuning.zupt_max_disparity = 0.25;
        gopts.tuning.enable_tof_fusion = true;
        gopts.tuning.enable_tof_landmark_depth = true;
        gopts.tuning.tof_sigma_m = 0.02;
        gopts.tuning.tof_landmark_sigma_m = 0.06;

        Odometry odom_grid(gopts);
        Eigen::Isometry3d T_body_tof = Eigen::Isometry3d::Identity();
        T_body_tof.linear() << 0.0, -1.0, 0.0,
            -1.0, 0.0, 0.0,
            0.0, 0.0, -1.0;
        T_body_tof.translation() = Eigen::Vector3d(-0.026, -0.005, -0.010);

        double prev_imu_t = 0.0;
        double max_z_err = 0.0;
        double max_xy_err = 0.0;
        int grid_tracking = 0;
        double z_offset = 0.0;
        bool have_z_offset = false;
        double x_offset = 0.0, y_offset = 0.0;
        Eigen::Matrix3d R_gt_est = Eigen::Matrix3d::Identity();
        for (int f = 1; f <= 160; ++f) {
            const double t_frame = f * kCamDt;
            std::vector<ImuSample> imus;
            for (double t = prev_imu_t + kImuDt; t <= t_frame + kLookahead + 1e-6; t += kImuDt) {
                ImuSample s;
                s.timestamp = t;
                if (t <= 1.0) {
                    s.accel = Eigen::Vector3d(0.0, 0.0, kG);
                } else {
                    const double tau = t - 1.0;
                    const double w = 1.2;
                    s.accel = Eigen::Vector3d(
                        0.35 * w * w * std::cos(w * tau),
                        0.25 * 0.64 * std::cos(0.8 * tau),
                        kG + 0.15 * w * w * std::cos(w * tau));
                }
                imus.push_back(s);
                prev_imu_t = t;
            }
            double x = 0.0, y = 0.0, z = 1.0;
            if (t_frame > 1.0) {
                const double tau = t_frame - 1.0;
                const double w = 1.2;
                x = 0.35 * (1.0 - std::cos(w * tau));
                y = 0.25 * (1.0 - std::cos(0.8 * tau));
                z = 1.0 + 0.15 * (1.0 - std::cos(w * tau));
            }
            const cv::Mat img = render_downward_view(floor_tex, rig, x, y, z);
            ImageView view { img.cols, img.rows, static_cast<int>(img.step), img.data };

            // During frames 100..125, simulate a box edge across col 0..1 so global
            // planar height is rejected (valid=false), while col 2..3 stay smooth on floor.
            const bool obstacle_window = (f >= 100 && f <= 125);
            TofDepthHint tof;
            tof.timestamp = t_frame;
            tof.sigma_m = 0.02;
            tof.height_m = z;
            tof.valid = !obstacle_window;
            tof.has_grid = true;
            tof.grid_resolution = 4;
            tof.grid_fov_deg = 45.0;
            tof.T_body_tof = T_body_tof;
            for (int r = 0; r < 4; ++r) {
                for (int c = 0; c < 4; ++c) {
                    const int idx = r * 4 + c;
                    tof.grid_valid[idx] = 1;
                    tof.grid_depth_m[idx] = static_cast<float>(
                        (obstacle_window && c < 2) ? std::max(0.25, z - 0.35) : z);
                }
            }

            const Result res = odom_grid.track(view, t_frame, imus, &tof);
            if (res.state == State::kTracking && res.pose.valid) {
                ++grid_tracking;
                if (!have_z_offset) {
                    have_z_offset = true;
                    // Align OpenVINS arbitrary initial yaw frame to the GT world frame.
                    R_gt_est = res.pose.orientation.toRotationMatrix().transpose();
                    const Eigen::Vector3d p_aligned = R_gt_est * res.pose.position;
                    x_offset = x - p_aligned.x();
                    y_offset = y - p_aligned.y();
                    z_offset = z - p_aligned.z();
                }
                check(res.pose.position.allFinite(), "grid pose finite");
                const Eigen::Vector3d p_aligned = R_gt_est * res.pose.position;
                max_z_err = std::max(max_z_err, std::abs((p_aligned.z() + z_offset) - z));
                max_xy_err = std::max(max_xy_err,
                    std::hypot((p_aligned.x() + x_offset) - x,
                        (p_aligned.y() + y_offset) - y));
            }
        }
        std::printf("OpenVINS 4x4 ToF grid+obstacle test: tracking=%d max_z_err=%.3f m max_xy_err=%.3f m\n",
            grid_tracking, max_z_err, max_xy_err);
        check(grid_tracking >= 80, "grid test tracked at least 80 frames");
        check(max_z_err < 0.25, "grid test Z error bounded under obstacle step");
        check(max_xy_err < 0.35, "grid test XY error bounded under obstacle step");
    }

    if (g_failures != 0) {
        std::printf("%d OpenVINS integration check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("OpenVINS integration checks passed\n");
    return 0;
}
