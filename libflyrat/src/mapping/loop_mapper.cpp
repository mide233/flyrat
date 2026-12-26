// SPDX-License-Identifier: MIT
//
// Implementation of flyrat::mapping::LoopMapper:
//   - Place recognition: DBoW2 BRIEF (from VINS-Fusion) with ORB fallback
//   - Geometric verification: downward-ToF planar metric 3D-2D PnP RANSAC
//   - 4-DoF pose-graph optimization: Ceres (x, y, z, yaw) + Huber loss
//   - Loop-consistent 2.5D elevation grid & sparse 3D map reprojection
#include "flyrat/mapping/loop_mapper.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <ceres/ceres.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

#include "DBoW/DBoW2.h"
#include "DVision/DVision.h"
#include "flyrat/thread_name.hpp"

namespace flyrat::mapping {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

template <typename T>
T normalize_angle(T angle)
{
    while (angle >= T(kPi)) {
        angle -= T(2.0 * kPi);
    }
    while (angle < T(-kPi)) {
        angle += T(2.0 * kPi);
    }
    return angle;
}

// Decompose rotation R = Rz(yaw) * Ry(pitch) * Rx(roll) (ZYX Euler, matching
// gravity-aligned world frame where roll & pitch are observed by the IMU).
void rot_to_ypr(const Eigen::Matrix3d& R, double& yaw, double& pitch, double& roll)
{
    yaw = std::atan2(R(1, 0), R(0, 0));
    const double sp = std::clamp(-R(2, 0), -1.0, 1.0);
    pitch = std::asin(sp);
    roll = std::atan2(R(2, 1), R(2, 2));
}

Eigen::Matrix3d ypr_to_rot(double yaw, double pitch, double roll)
{
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())
        * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())
        * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

// Ceres 4-DoF pose-graph residual between keyframe i and keyframe j.
// Optimizes (tx_i, ty_i, tz_i, yaw_i) and (tx_j, ty_j, tz_j, yaw_j) while
// keeping IMU-measured roll_i, pitch_i fixed (exact VINS-Mono 4-DoF model).
struct FourDofError {
    FourDofError(double dx, double dy, double dz, double dyaw,
        double pitch_i, double roll_i, double weight_xy, double weight_z, double weight_yaw)
        : dx_(dx)
        , dy_(dy)
        , dz_(dz)
        , dyaw_(dyaw)
        , pitch_i_(pitch_i)
        , roll_i_(roll_i)
        , wxy_(weight_xy)
        , wz_(weight_z)
        , wy_(weight_yaw)
    {
    }

    template <typename T>
    bool operator()(const T* const yaw_i, const T* const t_i,
        const T* const yaw_j, const T* const t_j, T* residuals) const
    {
        // Rotate world translation difference into keyframe i's full body frame.
        const T dt_x = t_j[0] - t_i[0];
        const T dt_y = t_j[1] - t_i[1];
        const T dt_z = t_j[2] - t_i[2];

        const T cy = ceres::cos(yaw_i[0]);
        const T sy = ceres::sin(yaw_i[0]);
        const T cp = T(std::cos(pitch_i_));
        const T sp = T(std::sin(pitch_i_));
        const T cr = T(std::cos(roll_i_));
        const T sr = T(std::sin(roll_i_));

        // R_i = Rz(yaw_i) * Ry(pitch_i) * Rx(roll_i); apply R_i^T * dt.
        const T r00 = cy * cp;
        const T r01 = cy * sp * sr - sy * cr;
        const T r02 = cy * sp * cr + sy * sr;
        const T r10 = sy * cp;
        const T r11 = sy * sp * sr + cy * cr;
        const T r12 = sy * sp * cr - cy * sr;
        const T r20 = -sp;
        const T r21 = cp * sr;
        const T r22 = cp * cr;

        const T rel_x = r00 * dt_x + r10 * dt_y + r20 * dt_z;
        const T rel_y = r01 * dt_x + r11 * dt_y + r21 * dt_z;
        const T rel_z = r02 * dt_x + r12 * dt_y + r22 * dt_z;

        residuals[0] = T(wxy_) * (rel_x - T(dx_));
        residuals[1] = T(wxy_) * (rel_y - T(dy_));
        residuals[2] = T(wz_) * (rel_z - T(dz_));
        residuals[3] = T(wy_) * normalize_angle((yaw_j[0] - yaw_i[0]) - T(dyaw_));
        return true;
    }

    static ceres::CostFunction* Create(double dx, double dy, double dz, double dyaw,
        double pitch_i, double roll_i, double weight_xy, double weight_z, double weight_yaw)
    {
        return new ceres::AutoDiffCostFunction<FourDofError, 4, 1, 3, 1, 3>(
            new FourDofError(dx, dy, dz, dyaw, pitch_i, roll_i, weight_xy, weight_z, weight_yaw));
    }

    double dx_, dy_, dz_, dyaw_;
    double pitch_i_, roll_i_;
    double wxy_, wz_, wy_;
};

// Grid-distributed FAST corner detector for uniform BRIEF coverage.
std::vector<cv::KeyPoint> detect_uniform_fast(const cv::Mat& gray, int max_features)
{
    std::vector<cv::KeyPoint> all_kps;
    cv::FAST(gray, all_kps, 18, true);
    if (all_kps.empty()) {
        cv::FAST(gray, all_kps, 10, true);
    }
    std::sort(all_kps.begin(), all_kps.end(),
        [](const cv::KeyPoint& a, const cv::KeyPoint& b) {
            return a.response > b.response;
        });

    const int border = 26; // keep inside BRIEF 48x48 patch
    const int cell = 20;
    const int gx_n = (gray.cols + cell - 1) / cell;
    const int gy_n = (gray.rows + cell - 1) / cell;
    std::vector<std::uint8_t> occ(static_cast<std::size_t>(gx_n * gy_n), 0);

    std::vector<cv::KeyPoint> selected;
    selected.reserve(static_cast<std::size_t>(max_features));
    for (const auto& kp : all_kps) {
        const int x = static_cast<int>(kp.pt.x);
        const int y = static_cast<int>(kp.pt.y);
        if (x < border || y < border || x >= gray.cols - border || y >= gray.rows - border) {
            continue;
        }
        const int idx = (y / cell) * gx_n + (x / cell);
        if (occ[static_cast<std::size_t>(idx)] >= 2) {
            continue;
        }
        occ[static_cast<std::size_t>(idx)]++;
        selected.push_back(kp);
        if (static_cast<int>(selected.size()) >= max_features) {
            break;
        }
    }
    return selected;
}

int bitset_hamming(const DVision::BRIEF::bitset& a, const DVision::BRIEF::bitset& b)
{
    return static_cast<int>((a ^ b).count());
}

int orb_hamming(const std::uint8_t* a, const std::uint8_t* b)
{
    int dist = 0;
    for (int i = 0; i < 32; ++i) {
        dist += __builtin_popcount(static_cast<unsigned>(a[i] ^ b[i]));
    }
    return dist;
}

struct GridKey {
    std::int32_t gx = 0;
    std::int32_t gy = 0;
    bool operator==(const GridKey& o) const { return gx == o.gx && gy == o.gy; }
};

struct GridKeyHash {
    std::size_t operator()(const GridKey& k) const noexcept
    {
        const std::uint64_t a = static_cast<std::uint32_t>(k.gx);
        const std::uint64_t b = static_cast<std::uint32_t>(k.gy);
        return std::hash<std::uint64_t> {}((a << 32) ^ b);
    }
};

struct ElevationCell {
    double z_sum = 0.0;
    float z_max = -1e9f;
    float z_min = 1e9f;
    std::uint32_t count = 0;
};

struct KeyframeNode {
    std::uint32_t id = 0;
    double timestamp = 0.0;

    // Original odometry pose & optimized map pose.
    Eigen::Isometry3d T_odom_body = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
    double yaw_odom = 0.0;
    double pitch_imu = 0.0;
    double roll_imu = 0.0;
    double yaw_map = 0.0;

    // Features for place recognition & PnP.
    std::vector<cv::KeyPoint> keypoints;
    std::vector<DVision::BRIEF::bitset> brief_descriptors;
    cv::Mat orb_descriptors;

    // Downward ToF height + local 3D clouds in FLU body frame.
    double tof_height_m = 0.0;
    bool tof_valid = false;
    std::vector<Eigen::Vector3f> tof_points_body;
    std::vector<Eigen::Vector3f> visual_points_body;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct LoopEdge {
    std::uint32_t from_idx = 0; // newer keyframe index
    std::uint32_t to_idx = 0;   // older matched keyframe index
    // Relative pose of `from` in `to`'s body frame: T_to_from
    double dx = 0.0;
    double dy = 0.0;
    double dz = 0.0;
    double dyaw = 0.0;
};

} // namespace

struct LoopMapper::Impl {
    explicit Impl(LoopMapperConfig cfg)
        : config(std::move(cfg))
    {
        K = (cv::Mat_<double>(3, 3) << config.fx, 0.0, config.cx,
            0.0, config.fy, config.cy,
            0.0, 0.0, 1.0);
        orb = cv::ORB::create(config.max_features, 1.2f, 4, 15, 0, 2, cv::ORB::FAST_SCORE, 15, 15);

        // Try loading DBoW2 BRIEF vocabulary + pattern if provided.
        if (!config.vocab_path.empty() && !config.brief_pattern_path.empty()) {
            try {
                cv::FileStorage fs(config.brief_pattern_path, cv::FileStorage::READ);
                if (fs.isOpened()) {
                    std::vector<int> x1, y1, x2, y2;
                    fs["x1"] >> x1;
                    fs["y1"] >> y1;
                    fs["x2"] >> x2;
                    fs["y2"] >> y2;
                    if (!x1.empty() && x1.size() == y1.size() && x1.size() == x2.size()
                        && x1.size() == y2.size()) {
                        std::ifstream vocab_check(config.vocab_path, std::ios::binary);
                        if (vocab_check.good()) {
                            vocab_check.close();
                            brief_extractor = std::make_unique<DVision::BRIEF>(
                                static_cast<int>(x1.size()), 48, DVision::BRIEF::RANDOM_CLOSE);
                            brief_extractor->importPairs(x1, y1, x2, y2);
                            brief_vocab = std::make_unique<BriefVocabulary>(config.vocab_path);
                            if (brief_vocab->size() > 0) {
                                brief_db = std::make_unique<BriefDatabase>();
                                brief_db->setVocabulary(*brief_vocab, false, 0);
                                using_bow = true;
                            }
                        }
                    }
                }
            } catch (const std::exception& e) {
                std::fprintf(stderr, "loop_mapper: DBoW2 load failed (%s), falling back to ORB\n",
                    e.what());
                using_bow = false;
                brief_db.reset();
                brief_vocab.reset();
                brief_extractor.reset();
            }
        }

        if (config.async_worker) {
            running = true;
            worker = std::thread([this] { worker_loop(); });
        }
    }

    ~Impl() { shutdown(); }

    void shutdown()
    {
        if (running.exchange(false)) {
            queue_cv.notify_all();
            if (worker.joinable()) {
                worker.join();
            }
        }
    }

    void reset()
    {
        {
            std::lock_guard<std::mutex> qlock(queue_mu);
            pending_queue.clear();
        }
        std::lock_guard<std::mutex> lock(state_mu);
        keyframes.clear();
        loop_edges.clear();
        elevation_grid.clear();
        T_map_odom = Eigen::Isometry3d::Identity();
        if (using_bow && brief_vocab) {
            brief_db = std::make_unique<BriefDatabase>();
            brief_db->setVocabulary(*brief_vocab, false, 0);
        }
        last_process_ms = 0.0;
        last_pgo_ms = 0.0;
    }

    void addKeyframe(KeyframeInput kf)
    {
        if (!config.async_worker) {
            process_keyframe(std::move(kf));
            return;
        }
        {
            std::lock_guard<std::mutex> lock(queue_mu);
            if (pending_queue.size() >= 6) {
                pending_queue.pop_front();
            }
            pending_queue.push_back(std::move(kf));
        }
        queue_cv.notify_one();
    }

    void worker_loop()
    {
        setThreadName("loop-mapper");
        pinThreadForRole(ThreadRole::kLoopMapper);
        while (running.load()) {
            KeyframeInput kf;
            {
                std::unique_lock<std::mutex> lock(queue_mu);
                queue_cv.wait_for(lock, std::chrono::milliseconds(100), [this] {
                    return !running.load() || !pending_queue.empty();
                });
                if (!running.load()) {
                    break;
                }
                if (pending_queue.empty()) {
                    continue;
                }
                kf = std::move(pending_queue.front());
                pending_queue.pop_front();
            }
            process_keyframe(std::move(kf));
        }
    }

    void integrate_keyframe_elevation_locked(const KeyframeNode& node)
    {
        const double inv_res = 1.0 / std::max(1e-3, config.grid_resolution_m);
        for (const auto& pt_b : node.tof_points_body) {
            const Eigen::Vector3d pw = node.T_map_body * pt_b.cast<double>();
            if (!pw.allFinite()) {
                continue;
            }
            const GridKey key {
                static_cast<std::int32_t>(std::floor(pw.x() * inv_res)),
                static_cast<std::int32_t>(std::floor(pw.y() * inv_res))
            };
            auto& cell = elevation_grid[key];
            cell.z_sum += pw.z();
            cell.z_max = std::max(cell.z_max, static_cast<float>(pw.z()));
            cell.z_min = std::min(cell.z_min, static_cast<float>(pw.z()));
            cell.count += 1;
        }
    }

    void rebuild_elevation_grid_locked()
    {
        elevation_grid.clear();
        for (const auto& node : keyframes) {
            integrate_keyframe_elevation_locked(node);
        }
    }

    // Given a candidate match (cur -> old), run descriptor matching and
    // downward-ToF planar metric 3D-2D PnP RANSAC to recover T_old_cur (body).
    bool verify_loop_candidate(const KeyframeNode& cur, const KeyframeNode& old,
        LoopEdge& edge_out) const
    {
        // Fast physical pre-checks before descriptor matching.
        const double tilt_diff = std::hypot(cur.roll_imu - old.roll_imu,
                                     cur.pitch_imu - old.pitch_imu)
            * kRadToDeg;
        if (tilt_diff > config.max_tilt_diff_deg) {
            return false;
        }
        if (cur.tof_valid && old.tof_valid) {
            if (std::abs(cur.tof_height_m - old.tof_height_m) > config.max_height_diff_m) {
                return false;
            }
        }
        const double odom_dist = (cur.T_map_body.translation() - old.T_map_body.translation()).norm();
        if (odom_dist > config.max_loop_dist_m) {
            return false;
        }

        // Match features (BRIEF or ORB) with ratio / threshold test.
        std::vector<std::pair<int, int>> matches;
        const int max_dist = static_cast<int>(config.max_hamming_dist);
        if (using_bow && !cur.brief_descriptors.empty() && !old.brief_descriptors.empty()) {
            matches.reserve(cur.brief_descriptors.size());
            for (std::size_t i = 0; i < cur.brief_descriptors.size(); ++i) {
                int best_d = 256, second_d = 256;
                int best_j = -1;
                for (std::size_t j = 0; j < old.brief_descriptors.size(); ++j) {
                    const int d = bitset_hamming(cur.brief_descriptors[i], old.brief_descriptors[j]);
                    if (d < best_d) {
                        second_d = best_d;
                        best_d = d;
                        best_j = static_cast<int>(j);
                    } else if (d < second_d) {
                        second_d = d;
                    }
                }
                if (best_j >= 0 && best_d <= max_dist && best_d * 10 <= second_d * 8) {
                    matches.emplace_back(static_cast<int>(i), best_j);
                }
            }
        } else if (!cur.orb_descriptors.empty() && !old.orb_descriptors.empty()) {
            matches.reserve(static_cast<std::size_t>(cur.orb_descriptors.rows));
            for (int i = 0; i < cur.orb_descriptors.rows; ++i) {
                const std::uint8_t* di = cur.orb_descriptors.ptr<std::uint8_t>(i);
                int best_d = 256, second_d = 256;
                int best_j = -1;
                for (int j = 0; j < old.orb_descriptors.rows; ++j) {
                    const int d = orb_hamming(di, old.orb_descriptors.ptr<std::uint8_t>(j));
                    if (d < best_d) {
                        second_d = best_d;
                        best_d = d;
                        best_j = j;
                    } else if (d < second_d) {
                        second_d = d;
                    }
                }
                if (best_j >= 0 && best_d <= max_dist && best_d * 10 <= second_d * 8) {
                    matches.emplace_back(i, best_j);
                }
            }
        }

        if (static_cast<int>(matches.size()) < config.min_inliers) {
            return false;
        }

        // Back-project old keyframe's matched pixels onto the floor plane using
        // old's downward ToF height (falling back to VIO z altitude when ToF is
        // invalid or out of range, e.g. > 3.5 m) in old's camera frame, then
        // solve metric 3D-2D PnP RANSAC for T_cur_old_cam.
        const Eigen::Matrix3d R_b_c = config.T_body_camera.linear();
        const Eigen::Vector3d p_b_c = config.T_body_camera.translation();
        const Eigen::Matrix3d R_w_b_old = ypr_to_rot(0.0, old.pitch_imu, old.roll_imu);
        const Eigen::Matrix3d R_w_c_old = R_w_b_old * R_b_c;
        const Eigen::Vector3d p_c_in_b_z = R_w_b_old * p_b_c;
        double body_height_old = 0.0;
        if (old.tof_valid && old.tof_height_m >= 0.25) {
            body_height_old = old.tof_height_m;
        } else if (!old.tof_valid) {
            // Only fall back to VIO altitude for high-altitude flight beyond
            // VL53L5CX range; never project low-altitude desk/clutter onto a
            // fake 1.0 m plane.
            const double z_vio = old.T_map_body.translation().z();
            if (std::isfinite(z_vio) && z_vio >= 2.0) {
                body_height_old = std::clamp(z_vio, 2.0, 12.0);
            } else {
                return false;
            }
        } else {
            return false;
        }
        const double cam_height_old = std::max(0.08, body_height_old + p_c_in_b_z.z());
        const double max_depth = std::max(8.0, cam_height_old * 2.5);

        std::vector<cv::Point3f> pts3d_old_cam;
        std::vector<cv::Point2f> pts2d_cur;
        pts3d_old_cam.reserve(matches.size());
        pts2d_cur.reserve(matches.size());

        for (const auto& [idx_cur, idx_old] : matches) {
            const cv::Point2f& p_old = old.keypoints[static_cast<std::size_t>(idx_old)].pt;
            const cv::Point2f& p_cur = cur.keypoints[static_cast<std::size_t>(idx_cur)].pt;
            const Eigen::Vector3d ray_cam(
                (p_old.x - config.cx) / config.fx,
                (p_old.y - config.cy) / config.fy,
                1.0);
            const Eigen::Vector3d ray_world = R_w_c_old * ray_cam;
            if (ray_world.z() >= -0.15) {
                continue; // ray does not hit downward floor plane cleanly
            }
            // Floor plane is at z = -cam_height_old relative to old camera optical center.
            const double depth = -cam_height_old / ray_world.z();
            if (depth < 0.08 || depth > max_depth) {
                continue;
            }
            const Eigen::Vector3d p3 = ray_cam * depth;
            pts3d_old_cam.emplace_back(
                static_cast<float>(p3.x()),
                static_cast<float>(p3.y()),
                static_cast<float>(p3.z()));
            pts2d_cur.push_back(p_cur);
        }

        if (static_cast<int>(pts3d_old_cam.size()) < config.min_inliers) {
            return false;
        }

        cv::Mat rvec, tvec, inliers;
        const bool pnp_ok = cv::solvePnPRansac(
            pts3d_old_cam, pts2d_cur, K, cv::Mat(), rvec, tvec, false,
            120, 3.0, 0.99, inliers, cv::SOLVEPNP_EPNP);
        if (!pnp_ok || inliers.rows < config.min_inliers
            || inliers.rows * 100 < static_cast<int>(pts3d_old_cam.size()) * 35) {
            return false;
        }

        cv::Mat R_cv;
        cv::Rodrigues(rvec, R_cv);
        Eigen::Isometry3d T_cur_old_cam = Eigen::Isometry3d::Identity();
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                T_cur_old_cam.linear()(r, c) = R_cv.at<double>(r, c);
            }
            T_cur_old_cam.translation()(r) = tvec.at<double>(r);
        }
        if (!T_cur_old_cam.matrix().allFinite()) {
            return false;
        }

        // Convert camera relative pose T_cur_old_cam -> body relative pose T_old_cur_body:
        //   p_cam_cur = T_cur_old_cam * p_cam_old
        //   T_old_cur_cam = T_cur_old_cam^{-1}
        //   T_old_cur_body = T_body_cam * T_old_cur_cam * T_body_cam^{-1}
        const Eigen::Isometry3d T_old_cur_body =
            config.T_body_camera * T_cur_old_cam.inverse() * config.T_body_camera.inverse();

        // Sanity checks against gravity-aligned IMU roll/pitch and translation norm.
        if (T_old_cur_body.translation().norm() > config.max_loop_dist_m) {
            return false;
        }
        double rel_yaw = 0.0, rel_pitch = 0.0, rel_roll = 0.0;
        rot_to_ypr(T_old_cur_body.linear(), rel_yaw, rel_pitch, rel_roll);
        if (std::abs(rel_pitch) * kRadToDeg > 12.0 || std::abs(rel_roll) * kRadToDeg > 12.0) {
            return false;
        }

        // Cross-check PnP relative pose against current odometry estimate so
        // repetitive floor textures or bad depth hypotheses cannot poison PGO.
        const Eigen::Isometry3d T_old_cur_odom = old.T_map_body.inverse() * cur.T_map_body;
        const Eigen::Vector3d d_trans = T_old_cur_body.translation() - T_old_cur_odom.translation();
        const double odom_rel_yaw = normalize_angle(cur.yaw_map - old.yaw_map);
        const double d_yaw_deg = std::abs(normalize_angle(rel_yaw - odom_rel_yaw)) * kRadToDeg;
        if (std::abs(d_trans.z()) > 0.35
            || std::hypot(d_trans.x(), d_trans.y()) > 1.5
            || d_yaw_deg > 25.0) {
            return false;
        }

        edge_out.from_idx = cur.id;
        edge_out.to_idx = old.id;
        edge_out.dx = T_old_cur_body.translation().x();
        edge_out.dy = T_old_cur_body.translation().y();
        edge_out.dz = T_old_cur_body.translation().z();
        edge_out.dyaw = normalize_angle(rel_yaw);
        return true;
    }

    void optimize_pose_graph_locked()
    {
        const auto t0 = std::chrono::steady_clock::now();
        const std::size_t n = keyframes.size();
        if (n < 2 || loop_edges.empty()) {
            return;
        }

        std::vector<double> yaws(n);
        std::vector<std::array<double, 3>> trans(n);
        for (std::size_t i = 0; i < n; ++i) {
            yaws[i] = keyframes[i].yaw_map;
            const Eigen::Vector3d p = keyframes[i].T_map_body.translation();
            trans[i] = { p.x(), p.y(), p.z() };
        }

        ceres::Problem problem;
        for (std::size_t i = 0; i < n; ++i) {
            problem.AddParameterBlock(&yaws[i], 1);
            problem.AddParameterBlock(trans[i].data(), 3);
        }
        // Fix the first keyframe as gauge anchor.
        problem.SetParameterBlockConstant(&yaws[0]);
        problem.SetParameterBlockConstant(trans[0].data());

        // Sequential odometry edges (weight 1.0).
        for (std::size_t i = 1; i < n; ++i) {
            const auto& prev = keyframes[i - 1];
            const auto& curr = keyframes[i];
            const Eigen::Isometry3d T_prev_curr = prev.T_odom_body.inverse() * curr.T_odom_body;
            const Eigen::Vector3d rel_t = T_prev_curr.translation();
            const double rel_yaw = normalize_angle(curr.yaw_odom - prev.yaw_odom);
            ceres::CostFunction* cost = FourDofError::Create(
                rel_t.x(), rel_t.y(), rel_t.z(), rel_yaw,
                prev.pitch_imu, prev.roll_imu, 1.0, 2.0, 1.0);
            problem.AddResidualBlock(cost, nullptr,
                &yaws[i - 1], trans[i - 1].data(), &yaws[i], trans[i].data());
        }

        // Loop closure edges (stronger weight with Huber loss for outlier safety).
        for (const auto& edge : loop_edges) {
            if (edge.to_idx >= n || edge.from_idx >= n) {
                continue;
            }
            const auto& old_kf = keyframes[edge.to_idx];
            ceres::CostFunction* cost = FourDofError::Create(
                edge.dx, edge.dy, edge.dz, edge.dyaw,
                old_kf.pitch_imu, old_kf.roll_imu, 2.0, 0.5, 2.0);
            problem.AddResidualBlock(cost, new ceres::HuberLoss(0.2),
                &yaws[edge.to_idx], trans[edge.to_idx].data(),
                &yaws[edge.from_idx], trans[edge.from_idx].data());
        }

        ceres::Solver::Options solver_opts;
        solver_opts.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
        solver_opts.max_num_iterations = 25;
        solver_opts.num_threads = 1;
        solver_opts.minimizer_progress_to_stdout = false;

        ceres::Solver::Summary summary;
        ceres::Solve(solver_opts, &problem, &summary);

        // Write back optimized 4-DoF poses (preserving IMU roll & pitch).
        for (std::size_t i = 0; i < n; ++i) {
            keyframes[i].yaw_map = normalize_angle(yaws[i]);
            keyframes[i].T_map_body.linear() = ypr_to_rot(
                keyframes[i].yaw_map, keyframes[i].pitch_imu, keyframes[i].roll_imu);
            keyframes[i].T_map_body.translation() = Eigen::Vector3d(
                trans[i][0], trans[i][1], trans[i][2]);
        }

        // Update global correction transform T_map_odom from the latest keyframe.
        const auto& last = keyframes.back();
        T_map_odom = last.T_map_body * last.T_odom_body.inverse();

        // Rebuild 2.5D elevation grid so the entire map reflects the closed loop.
        rebuild_elevation_grid_locked();

        const auto t1 = std::chrono::steady_clock::now();
        last_pgo_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    }

    void process_keyframe(KeyframeInput kf)
    {
        const auto t0 = std::chrono::steady_clock::now();

        KeyframeNode node;
        node.timestamp = kf.timestamp;
        node.T_odom_body = kf.T_odom_body;
        rot_to_ypr(kf.T_odom_body.linear(), node.yaw_odom, node.pitch_imu, node.roll_imu);
        node.tof_height_m = kf.tof_height_m;
        node.tof_valid = kf.tof_valid;
        node.tof_points_body = std::move(kf.tof_points_body);
        node.visual_points_body = std::move(kf.visual_points_body);

        // Extract descriptors outside the state lock so mapToOdom() never stalls.
        if (kf.width > 0 && kf.height > 0
            && kf.gray_image.size() >= static_cast<std::size_t>(kf.width * kf.height)) {
            cv::Mat gray(kf.height, kf.width, CV_8UC1, kf.gray_image.data());
            if (using_bow && brief_extractor) {
                node.keypoints = detect_uniform_fast(gray, config.max_features);
                if (!node.keypoints.empty()) {
                    brief_extractor->compute(gray, node.keypoints, node.brief_descriptors);
                }
            } else {
                orb->detectAndCompute(gray, cv::noArray(), node.keypoints, node.orb_descriptors);
            }
        }

        std::lock_guard<std::mutex> lock(state_mu);
        if (static_cast<int>(keyframes.size()) >= config.max_keyframes) {
            return;
        }
        node.id = static_cast<std::uint32_t>(keyframes.size());
        node.T_map_body = T_map_odom * node.T_odom_body;
        double unused_p = 0.0, unused_r = 0.0;
        rot_to_ypr(node.T_map_body.linear(), node.yaw_map, unused_p, unused_r);

        // Find loop candidates before inserting the current keyframe into the DB.
        std::vector<std::uint32_t> candidates;
        if (static_cast<int>(keyframes.size()) > config.min_kf_gap) {
            const std::uint32_t max_old_id =
                static_cast<std::uint32_t>(keyframes.size() - static_cast<std::size_t>(config.min_kf_gap));
            if (using_bow && brief_db && !node.brief_descriptors.empty()) {
                DBoW2::QueryResults ret;
                brief_db->query(node.brief_descriptors, ret, 4, static_cast<int>(max_old_id));
                for (const auto& r : ret) {
                    if (r.Score >= config.min_bow_score && r.Id < max_old_id) {
                        candidates.push_back(static_cast<std::uint32_t>(r.Id));
                    }
                }
            } else if (!node.orb_descriptors.empty()) {
                // Spatial proximity shortlist for fast ORB fallback on Cortex-A55.
                std::vector<std::pair<double, std::uint32_t>> nearby;
                for (std::uint32_t id = 0; id < max_old_id; ++id) {
                    const double d = (node.T_map_body.translation()
                        - keyframes[id].T_map_body.translation()).norm();
                    if (d <= config.max_loop_dist_m) {
                        nearby.emplace_back(d, id);
                    }
                }
                std::sort(nearby.begin(), nearby.end());
                for (std::size_t k = 0; k < std::min<std::size_t>(nearby.size(), 4); ++k) {
                    candidates.push_back(nearby[k].second);
                }
            }
        }

        // Insert into DBoW2 database.
        if (using_bow && brief_db) {
            brief_db->add(node.brief_descriptors);
        }

        // Verify candidates in score/proximity order; accept first valid loop.
        bool loop_found = false;
        LoopEdge accepted_edge;
        for (const std::uint32_t cand_id : candidates) {
            if (verify_loop_candidate(node, keyframes[cand_id], accepted_edge)) {
                loop_found = true;
                break;
            }
        }

        keyframes.push_back(std::move(node));
        if (loop_found) {
            loop_edges.push_back(accepted_edge);
            optimize_pose_graph_locked();
        } else {
            integrate_keyframe_elevation_locked(keyframes.back());
        }

        const auto t1 = std::chrono::steady_clock::now();
        last_process_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    }

    MapSnapshot snapshot() const
    {
        std::lock_guard<std::mutex> lock(state_mu);
        MapSnapshot out;

        const Eigen::Vector3d t = T_map_odom.translation();
        const Eigen::Quaterniond q(T_map_odom.linear());
        out.map_transform.position = { t.x(), t.y(), t.z() };
        out.map_transform.orientation = { q.x(), q.y(), q.z(), q.w() };
        out.map_transform.loop_count = static_cast<std::uint32_t>(loop_edges.size());
        out.map_transform.keyframe_count = static_cast<std::uint32_t>(keyframes.size());

        out.loop_graph.keyframes.reserve(keyframes.size());
        for (const auto& kf : keyframes) {
            const Eigen::Vector3d p = kf.T_map_body.translation();
            out.loop_graph.keyframes.push_back({
                kf.id, static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())
            });
        }
        out.loop_graph.edges.reserve(loop_edges.size());
        for (const auto& e : loop_edges) {
            out.loop_graph.edges.push_back({ e.from_idx, e.to_idx });
        }

        out.elevation_grid.resolution_m = static_cast<float>(config.grid_resolution_m);
        out.elevation_grid.cells.reserve(elevation_grid.size());
        for (const auto& [key, cell] : elevation_grid) {
            if (cell.count == 0) {
                continue;
            }
            out.elevation_grid.cells.push_back({
                key.gx,
                key.gy,
                static_cast<float>(cell.z_sum / static_cast<double>(cell.count)),
                cell.z_max,
                static_cast<std::uint16_t>(std::min<std::uint32_t>(cell.count, 65535U))
            });
        }

        // Export subsampled loop-closed ToF + sparse visual 3D points.
        std::size_t total_pts = 0;
        for (const auto& kf : keyframes) {
            total_pts += kf.tof_points_body.size() + kf.visual_points_body.size();
        }
        const std::size_t stride = (config.max_export_points > 0
            && total_pts > static_cast<std::size_t>(config.max_export_points))
            ? (total_pts / static_cast<std::size_t>(config.max_export_points)) + 1U
            : 1U;
        out.map_points.reserve(std::min<std::size_t>(total_pts,
            static_cast<std::size_t>(std::max(1, config.max_export_points))));
        std::size_t seen = 0;
        for (const auto& kf : keyframes) {
            for (const auto& pt : kf.tof_points_body) {
                if ((seen++ % stride) == 0) {
                    const Eigen::Vector3d pw = kf.T_map_body * pt.cast<double>();
                    out.map_points.push_back({
                        static_cast<float>(pw.x()), static_cast<float>(pw.y()),
                        static_cast<float>(pw.z()), 1
                    });
                }
            }
            for (const auto& pt : kf.visual_points_body) {
                if ((seen++ % stride) == 0) {
                    const Eigen::Vector3d pw = kf.T_map_body * pt.cast<double>();
                    out.map_points.push_back({
                        static_cast<float>(pw.x()), static_cast<float>(pw.y()),
                        static_cast<float>(pw.z()), 0
                    });
                }
            }
        }

        return out;
    }

    LoopMapperConfig config;
    cv::Mat K;
    cv::Ptr<cv::ORB> orb;
    std::unique_ptr<DVision::BRIEF> brief_extractor;
    std::unique_ptr<BriefVocabulary> brief_vocab;
    std::unique_ptr<BriefDatabase> brief_db;
    bool using_bow = false;

    mutable std::mutex state_mu;
    std::vector<KeyframeNode> keyframes;
    std::vector<LoopEdge> loop_edges;
    std::unordered_map<GridKey, ElevationCell, GridKeyHash> elevation_grid;
    Eigen::Isometry3d T_map_odom = Eigen::Isometry3d::Identity();
    double last_process_ms = 0.0;
    double last_pgo_ms = 0.0;

    mutable std::mutex queue_mu;
    std::condition_variable queue_cv;
    std::deque<KeyframeInput> pending_queue;
    std::atomic<bool> running { false };
    std::thread worker;
};

LoopMapper::LoopMapper(LoopMapperConfig config)
    : impl_(std::make_unique<Impl>(std::move(config)))
{
}

LoopMapper::~LoopMapper() = default;

void LoopMapper::addKeyframe(KeyframeInput kf) { impl_->addKeyframe(std::move(kf)); }

Eigen::Isometry3d LoopMapper::mapToOdom() const
{
    std::lock_guard<std::mutex> lock(impl_->state_mu);
    return impl_->T_map_odom;
}

MappingStats LoopMapper::stats() const
{
    MappingStats out;
    {
        std::lock_guard<std::mutex> lock(impl_->state_mu);
        out.keyframes = static_cast<std::uint32_t>(impl_->keyframes.size());
        out.loop_closures = static_cast<std::uint32_t>(impl_->loop_edges.size());
        out.elevation_cells = static_cast<std::uint32_t>(impl_->elevation_grid.size());
        out.last_process_ms = impl_->last_process_ms;
        out.last_pgo_ms = impl_->last_pgo_ms;
        out.using_bow = impl_->using_bow;
    }
    {
        std::lock_guard<std::mutex> qlock(impl_->queue_mu);
        out.pending_keyframes = static_cast<std::uint32_t>(impl_->pending_queue.size());
    }
    return out;
}

MapSnapshot LoopMapper::snapshot() const { return impl_->snapshot(); }

void LoopMapper::saveTrajectory(const std::string& path) const
{
    std::lock_guard<std::mutex> lock(impl_->state_mu);
    std::ofstream out(path);
    if (!out) {
        return;
    }
    out << std::fixed << std::setprecision(9);
    for (const auto& kf : impl_->keyframes) {
        const Eigen::Vector3d p = kf.T_map_body.translation();
        const Eigen::Quaterniond q(kf.T_map_body.linear());
        out << kf.timestamp << ' '
            << p.x() << ' ' << p.y() << ' ' << p.z() << ' '
            << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    }
}

void LoopMapper::reset() { impl_->reset(); }
void LoopMapper::shutdown() { impl_->shutdown(); }

} // namespace flyrat::mapping
