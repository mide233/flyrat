// SPDX-License-Identifier: MIT
//
// End-to-end test for flyrat::mapping::LoopMapper:
//   Simulates an indoor downward-facing quadrotor flying a closed 2m x 2m
//   square loop over a textured floor with a raised 0.40 m table obstacle and
//   0.35 m accumulated odometry drift + 8 deg yaw drift. Verifies:
//   1. Loop closure is detected & geometrically verified via downward ToF PnP.
//   2. 4-DoF Ceres pose-graph optimization pulls the end pose back to the start.
//   3. Loop-consistent 2.5D elevation grid rebuilds both floor (0 m) and table
//      (0.40 m) cleanly after PGO.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "flyrat/mapping/loop_mapper.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what)
{
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

cv::Mat make_floor_texture()
{
    cv::Mat tex(2400, 2400, CV_8UC1, cv::Scalar(128));
    cv::RNG rng(1337);
    for (int i = 0; i < 1200; ++i) {
        const int x = rng.uniform(40, 2360);
        const int y = rng.uniform(40, 2360);
        const int r = rng.uniform(5, 22);
        const int val = rng.uniform(0, 2) ? rng.uniform(15, 70) : rng.uniform(185, 248);
        if (i % 3 == 0) {
            cv::rectangle(tex, cv::Rect(x - r, y - r, 2 * r, 2 * r), cv::Scalar(val), -1);
        } else if (i % 3 == 1) {
            cv::circle(tex, cv::Point(x, y), r, cv::Scalar(val), -1);
        } else {
            cv::line(tex, cv::Point(x - r, y - r), cv::Point(x + r, y + r), cv::Scalar(val), 2);
        }
    }
    cv::GaussianBlur(tex, tex, cv::Size(3, 3), 0.6);
    return tex;
}

cv::Mat render_downward(const cv::Mat& tex, double x_m, double y_m, double z_m, double yaw_rad)
{
    // Nominal downward camera: cam +x -> body -y, cam +y -> body -x, cam +z -> body -z
    const double px_per_m = 400.0;
    const double c = std::cos(yaw_rad);
    const double s = std::sin(yaw_rad);
    cv::Mat out(400, 640, CV_8UC1);
    cv::Mat map_x(400, 640, CV_32FC1);
    cv::Mat map_y(400, 640, CV_32FC1);
    for (int v = 0; v < 400; ++v) {
        const double yc = (v - 200.0) / 320.0 * z_m;
        float* mx = map_x.ptr<float>(v);
        float* my = map_y.ptr<float>(v);
        for (int u = 0; u < 640; ++u) {
            const double xc = (u - 320.0) / 320.0 * z_m;
            // body coords: bx = -yc, by = -xc
            const double bx = -yc;
            const double by = -xc;
            const double wx = x_m + c * bx - s * by;
            const double wy = y_m + s * bx + c * by;
            mx[u] = static_cast<float>(1200.0 + wx * px_per_m);
            my[u] = static_cast<float>(1200.0 + wy * px_per_m);
        }
    }
    cv::remap(tex, out, map_x, map_y, cv::INTER_LINEAR, cv::BORDER_REFLECT);
    return out;
}

} // namespace

void run_square_test(const std::string& label, const std::string& vocab_path,
    const std::string& pattern_path, bool expect_bow)
{
    using namespace flyrat::mapping;

    LoopMapperConfig cfg;
    cfg.async_worker = false; // deterministic synchronous test
    cfg.vocab_path = vocab_path;
    cfg.brief_pattern_path = pattern_path;
    cfg.min_kf_gap = 10;
    cfg.min_inliers = 15;
    cfg.grid_resolution_m = 0.10;
    cfg.T_body_camera = Eigen::Isometry3d::Identity();
    cfg.T_body_camera.linear() << 0.0, -1.0, 0.0,
                                 -1.0,  0.0, 0.0,
                                  0.0,  0.0, -1.0;
    cfg.T_body_camera.translation() = Eigen::Vector3d(0.0, 0.0, -0.02);

    const auto t_init0 = std::chrono::steady_clock::now();
    LoopMapper mapper(cfg);
    const auto t_init1 = std::chrono::steady_clock::now();
    const double init_ms = std::chrono::duration<double, std::milli>(t_init1 - t_init0).count();
    const cv::Mat floor_tex = make_floor_texture();

    // Closed square trajectory: (0,0) -> (2,0) -> (2,2) -> (0,2) -> (0,0), 33 keyframes.
    constexpr int kSteps = 32;
    constexpr double kAlt = 1.2;
    auto true_pose = [kAlt](int i) -> Eigen::Vector3d {
        const double t = static_cast<double>(i) / static_cast<double>(kSteps);
        const double s = t * 4.0;
        if (s <= 1.0) return Eigen::Vector3d(2.0 * s, 0.0, kAlt);
        if (s <= 2.0) return Eigen::Vector3d(2.0, 2.0 * (s - 1.0), kAlt);
        if (s <= 3.0) return Eigen::Vector3d(2.0 * (3.0 - s), 2.0, kAlt);
        return Eigen::Vector3d(0.0, 2.0 * (4.0 - s), kAlt);
    };

    for (int i = 0; i <= kSteps; ++i) {
        const Eigen::Vector3d p_true = true_pose(i);
        const double frac = static_cast<double>(i) / static_cast<double>(kSteps);
        // Inject smooth accumulated drift: +0.35 m in x, -0.25 m in y, +8 deg yaw by end.
        const Eigen::Vector3d p_odom = p_true + Eigen::Vector3d(0.35 * frac, -0.25 * frac, 0.0);
        const double yaw_odom = (8.0 * 3.141592653589793 / 180.0) * frac;

        const cv::Mat img = render_downward(floor_tex, p_true.x(), p_true.y(), p_true.z(), 0.0);

        KeyframeInput kf;
        kf.timestamp = 10.0 + i * 0.5;
        kf.T_odom_body = Eigen::Isometry3d::Identity();
        kf.T_odom_body.linear() = Eigen::AngleAxisd(yaw_odom, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        kf.T_odom_body.translation() = p_odom;
        kf.width = img.cols;
        kf.height = img.rows;
        kf.gray_image.assign(img.data, img.data + img.total());
        kf.tof_height_m = p_true.z();
        kf.tof_valid = true;

        // Simulated 4x4 ToF footprint in body frame; place a 0.40 m raised table
        // centered around true world (1.0, 0.0).
        const bool over_table = (std::abs(p_true.x() - 1.0) < 0.25 && std::abs(p_true.y()) < 0.25);
        const float z_body = over_table ? -static_cast<float>(kAlt - 0.40) : -static_cast<float>(kAlt);
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                const float ox = (r - 1.5f) * 0.12f;
                const float oy = (c - 1.5f) * 0.12f;
                kf.tof_points_body.emplace_back(ox, oy, z_body);
            }
        }

        mapper.addKeyframe(std::move(kf));
    }

    const MappingStats st = mapper.stats();
    const MapSnapshot snap = mapper.snapshot();
    const auto& last_kf = snap.loop_graph.keyframes.back();
    const double end_err = std::hypot(last_kf.x, last_kf.y);

    std::printf("[%s] init=%.1f ms bow=%d kfs=%u loops=%u cells=%u pgo=%.2f ms end_xy=(%.3f, %.3f) err=%.3f m\n",
        label.c_str(), init_ms, st.using_bow ? 1 : 0, st.keyframes, st.loop_closures,
        st.elevation_cells, st.last_pgo_ms, last_kf.x, last_kf.y, end_err);

    check(st.using_bow == expect_bow, "expected BoW mode matches");
    check(st.keyframes == kSteps + 1, "all keyframes recorded");
    check(st.loop_closures >= 1, "at least one loop closure detected & accepted");
    check(end_err < 0.08, "PGO closed the 0.43 m loop drift down to < 8 cm");
    check(st.elevation_cells >= 20, "2.5D elevation grid populated");

    // Verify table elevation (~0.40 m) and floor elevation (~0.00 m) coexist.
    float max_cell_z = -10.0f;
    float min_cell_z = 10.0f;
    for (const auto& cell : snap.elevation_grid.cells) {
        max_cell_z = std::max(max_cell_z, cell.z_max);
        min_cell_z = std::min(min_cell_z, cell.z_mean);
    }
    std::printf("[%s] Elevation grid z range: min_mean=%.3f m, max=%.3f m\n",
        label.c_str(), min_cell_z, max_cell_z);
    check(std::abs(min_cell_z) < 0.10f, "floor elevation near 0 m");
    check(max_cell_z > 0.30f && max_cell_z < 0.50f, "raised table detected near 0.40 m");
}

void run_high_altitude_no_tof_test()
{
    using namespace flyrat::mapping;

    LoopMapperConfig cfg;
    cfg.async_worker = false;
    cfg.min_kf_gap = 10;
    cfg.min_inliers = 15;
    cfg.grid_resolution_m = 0.10;
    cfg.T_body_camera = Eigen::Isometry3d::Identity();
    cfg.T_body_camera.linear() << 0.0, -1.0, 0.0,
                                 -1.0,  0.0, 0.0,
                                  0.0,  0.0, -1.0;
    cfg.T_body_camera.translation() = Eigen::Vector3d(0.0, 0.0, -0.02);

    LoopMapper mapper(cfg);
    const cv::Mat floor_tex = make_floor_texture();

    constexpr int kSteps = 32;
    constexpr double kAlt = 4.5; // Beyond VL53L5CX 3.5 m range
    auto true_pose = [kAlt](int i) -> Eigen::Vector3d {
        const double t = static_cast<double>(i) / static_cast<double>(kSteps);
        const double s = t * 4.0;
        if (s <= 1.0) return Eigen::Vector3d(2.0 * s, 0.0, kAlt);
        if (s <= 2.0) return Eigen::Vector3d(2.0, 2.0 * (s - 1.0), kAlt);
        if (s <= 3.0) return Eigen::Vector3d(2.0 * (3.0 - s), 2.0, kAlt);
        return Eigen::Vector3d(0.0, 2.0 * (4.0 - s), kAlt);
    };

    for (int i = 0; i <= kSteps; ++i) {
        const Eigen::Vector3d p_true = true_pose(i);
        const double frac = static_cast<double>(i) / static_cast<double>(kSteps);
        const Eigen::Vector3d p_odom = p_true + Eigen::Vector3d(0.35 * frac, -0.25 * frac, 0.0);
        const double yaw_odom = (8.0 * 3.141592653589793 / 180.0) * frac;

        const cv::Mat img = render_downward(floor_tex, p_true.x(), p_true.y(), p_true.z(), 0.0);

        KeyframeInput kf;
        kf.timestamp = 100.0 + i * 0.5;
        kf.T_odom_body = Eigen::Isometry3d::Identity();
        kf.T_odom_body.linear() = Eigen::AngleAxisd(yaw_odom, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        kf.T_odom_body.translation() = p_odom;
        kf.width = img.cols;
        kf.height = img.rows;
        kf.gray_image.assign(img.data, img.data + img.total());
        kf.tof_height_m = 0.0;
        kf.tof_valid = false; // Force VIO altitude fallback

        mapper.addKeyframe(std::move(kf));
    }

    const MappingStats st = mapper.stats();
    const MapSnapshot snap = mapper.snapshot();
    const auto& last_kf = snap.loop_graph.keyframes.back();
    const double end_err = std::hypot(last_kf.x, last_kf.y);
    std::printf("[high-alt-no-tof] kfs=%u loops=%u pgo=%.2f ms end_xy=(%.3f, %.3f) err=%.3f m\n",
        st.keyframes, st.loop_closures, st.last_pgo_ms, last_kf.x, last_kf.y, end_err);

    check(st.loop_closures >= 1, "high-altitude no-ToF loop closure detected");
    check(end_err < 0.12, "high-altitude no-ToF PGO closed drift to < 12 cm");
}

void run_low_alt_no_tof_reject_test()
{
    using namespace flyrat::mapping;

    LoopMapperConfig cfg;
    cfg.async_worker = false;
    cfg.min_kf_gap = 10;
    cfg.min_inliers = 15;
    cfg.grid_resolution_m = 0.10;
    cfg.T_body_camera = Eigen::Isometry3d::Identity();
    cfg.T_body_camera.linear() << 0.0, -1.0, 0.0,
                                 -1.0,  0.0, 0.0,
                                  0.0,  0.0, -1.0;
    cfg.T_body_camera.translation() = Eigen::Vector3d(0.0, 0.0, -0.02);

    LoopMapper mapper(cfg);
    const cv::Mat floor_tex = make_floor_texture();

    for (int i = 0; i <= 20; ++i) {
        const cv::Mat img = render_downward(floor_tex, 0.0, 0.0, 0.25, 0.0);
        KeyframeInput kf;
        kf.timestamp = 200.0 + i * 0.5;
        kf.T_odom_body = Eigen::Isometry3d::Identity();
        kf.T_odom_body.translation() = Eigen::Vector3d(0.0, 0.0, 0.20);
        kf.width = img.cols;
        kf.height = img.rows;
        kf.gray_image.assign(img.data, img.data + img.total());
        kf.tof_height_m = 0.0;
        kf.tof_valid = false;
        mapper.addKeyframe(std::move(kf));
    }
    const MappingStats st = mapper.stats();
    std::printf("[low-alt-no-tof-reject] kfs=%u loops=%u\n", st.keyframes, st.loop_closures);
    check(st.loop_closures == 0, "low-altitude no-ToF desk clutter rejects planar loops");
}

int main()
{
    run_square_test("ORB-fallback", "", "", false);
    run_high_altitude_no_tof_test();
    run_low_alt_no_tof_reject_test();

    const std::string vocab = "/workspaces/flyrat/build/vocab/brief_k10L6.bin";
    const std::string pattern = "/workspaces/flyrat/libflyrat/configs/vocab/brief_pattern.yml";
    if (std::ifstream(vocab, std::ios::binary).good() && std::ifstream(pattern).good()) {
        run_square_test("DBoW2-BRIEF", vocab, pattern, true);
    }

    if (g_failures != 0) {
        std::printf("%d LoopMapper check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("LoopMapper checks passed\n");
    return 0;
}
