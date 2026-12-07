// SPDX-License-Identifier: MIT
//
// Asynchronous loop closure, 4-DoF pose-graph optimization and loop-consistent
// 2.5D elevation + sparse 3D mapping tailored for downward mono + ToF + IMU.
//
// Design:
//   - Keyframes arrive at ~1-3 Hz from the real-time odometry frontend.
//   - Place recognition uses VINS-Fusion's DBoW2 BRIEF vocabulary when
//     `vocab_path` + `brief_pattern_path` are configured, and gracefully falls
//     back to compact ORB Hamming matching when no vocabulary file is provided.
//   - Geometric verification exploits the downward ToF plane depth + gravity-
//     aligned IMU roll/pitch to run metric 3D-2D PnP RANSAC, avoiding planar
//     Essential-matrix degeneracy and rejecting false floor-texture loops.
//   - 4-DoF pose-graph optimization (x, y, z, yaw) runs via Ceres with Huber
//     robust loss on loop edges, updating T_map_odom cleanly without jarring
//     the high-rate odom frame used by flight control.
//   - Each keyframe anchors its local downward ToF 3D point cloud and visual
//     landmarks; on loop closure the 2.5D elevation grid is rebuilt from all
//     keyframe poses in < 1-2 ms so the map stays globally consistent.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "flyrat/sensors/protocol.hpp"

namespace flyrat::mapping {

struct LoopMapperConfig {
    // Optional DBoW2 BRIEF vocabulary (brief_k10L6.bin) + pattern (brief_pattern.yml).
    // When vocab_path is empty or unreadable, falls back to direct ORB matching.
    std::string vocab_path;
    std::string brief_pattern_path;

    // Camera intrinsics & extrinsics (must match the monocular camera).
    int image_width = 640;
    int image_height = 400;
    double fx = 320.0;
    double fy = 320.0;
    double cx = 320.0;
    double cy = 200.0;
    Eigen::Isometry3d T_body_camera = Eigen::Isometry3d::Identity();

    // Loop detection & geometric verification thresholds.
    int max_features = 260;
    int min_kf_gap = 12;
    double min_bow_score = 0.015;
    int min_inliers = 15;
    double max_hamming_dist = 58.0;
    double max_height_diff_m = 0.45;
    double max_loop_dist_m = 6.0;
    double max_tilt_diff_deg = 20.0;

    // 2.5D elevation map & point cloud export.
    double grid_resolution_m = 0.10;
    int max_export_points = 4000;
    int max_keyframes = 1500;

    // Run place recognition + PGO + map updates on a background worker thread.
    // Set false in unit tests for synchronous deterministic execution.
    bool async_worker = true;
};

struct KeyframeInput {
    double timestamp = 0.0;
    // Odometry pose T_odom_body (gravity-aligned world <- FLU body).
    Eigen::Isometry3d T_odom_body = Eigen::Isometry3d::Identity();
    // Contiguous 8-bit grayscale image (width * height bytes).
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> gray_image;
    // Downward ToF points already transformed into the FLU body frame.
    std::vector<Eigen::Vector3f> tof_points_body;
    // Active sparse visual landmarks transformed into the FLU body frame.
    std::vector<Eigen::Vector3f> visual_points_body;
    // Downward ToF height above floor (metres) for planar metric PnP & gating.
    double tof_height_m = 0.0;
    bool tof_valid = false;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct MappingStats {
    std::uint32_t keyframes = 0;
    std::uint32_t loop_closures = 0;
    std::uint32_t elevation_cells = 0;
    std::uint32_t pending_keyframes = 0;
    double last_process_ms = 0.0;
    double last_pgo_ms = 0.0;
    bool using_bow = false;
};

struct MapSnapshot {
    sensors::MapTransformPayload map_transform;
    sensors::LoopGraphPayload loop_graph;
    sensors::ElevationGridPayload elevation_grid;
    std::vector<sensors::MapPointWire> map_points;
};

class LoopMapper {
public:
    explicit LoopMapper(LoopMapperConfig config);
    ~LoopMapper();

    LoopMapper(const LoopMapper&) = delete;
    LoopMapper& operator=(const LoopMapper&) = delete;

    // Enqueues (or synchronously processes) a keyframe. Non-blocking when
    // async_worker=true (drops oldest pending KF if queue backs up).
    void addKeyframe(KeyframeInput kf);

    // Current loop-closed correction transform T_map_odom.
    Eigen::Isometry3d mapToOdom() const;

    // Thread-safe statistics and full visualization snapshot.
    MappingStats stats() const;
    MapSnapshot snapshot() const;

    // Saves optimized keyframe trajectory in TUM format (map frame).
    void saveTrajectory(const std::string& path) const;

    void reset();
    void shutdown();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flyrat::mapping
