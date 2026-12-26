// SPDX-License-Identifier: MIT
//
// 3D rolling-window occupancy grid with exact separable 3D ESDF
// (Felzenszwalb-Huttenlocher squared Euclidean distance transform) for dual
// VL53L5CX ToF obstacle avoidance and local planning.
//
// Coordinates:
//   - World frame is gravity-aligned `odom` (meters, FLU z-up).
//   - Global integer voxel index g = floor(p_world / resolution_m).
//   - Voxel center in world frame is (g + 0.5) * resolution_m.
//   - ESDF sign convention:
//       > 0 : free or unknown space (distance to nearest occupied voxel surface)
//       < 0 : inside occupied voxel(s) (negative distance to nearest free voxel)
//         0 : boundary between occupied and free/unknown voxels
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace flyrat::mapping {

struct LocalOccupancyConfig {
    double resolution_m = 0.10;
    int size_x = 64;
    int size_y = 64;
    int size_z = 32;

    std::int8_t log_odds_hit = 12;
    std::int8_t log_odds_miss = -10;
    std::int8_t log_odds_min = -30;
    std::int8_t log_odds_max = 36;
    std::int8_t occ_threshold = 18;

    double max_ray_range_m = 3.5;
    double esdf_max_dist_m = 2.0;
};

class LocalOccupancyGrid {
public:
    explicit LocalOccupancyGrid(LocalOccupancyConfig config = {});

    void reset();

    // Shifts the rolling ring-buffer origin so `center_world` lies near the
    // grid center, clearing only newly exposed slices.
    void recenter(const Eigen::Vector3d& center_world);

    // Integrates one scan from `sensor_origin_world`:
    //   - `hit_points_world`: rays carve traversed voxels as free and mark the
    //     endpoint voxel as occupied.
    //   - `free_endpoints_world`: open-space rays (e.g. VL53L5CX status 255)
    //     carve traversed voxels as free without marking the endpoint occupied.
    void integrateScan(
        const Eigen::Vector3d& sensor_origin_world,
        const std::vector<Eigen::Vector3d>& hit_points_world,
        const std::vector<Eigen::Vector3d>& free_endpoints_world = {});

    // Recomputes the exact 3D Euclidean signed distance field over the rolling
    // grid window from all currently occupied voxels.
    void updateEsdf();

    // Gently pulls positive log-odds toward zero so stale ghost voxels left
    // behind by VIO drift fade out if not re-observed.
    void decay(int step = 1);

    bool inBounds(const Eigen::Vector3d& p_world) const;
    bool isOccupied(const Eigen::Vector3d& p_world) const;

    // Trilinearly interpolated signed distance (m) to nearest occupied voxel.
    // When `grad_out` is non-null, writes the spatial gradient d(dist)/d(p)
    // pointing away from obstacles toward free space. Returns `esdf_max_dist_m`
    // (with zero gradient) outside grid bounds.
    double distance(const Eigen::Vector3d& p_world,
        Eigen::Vector3d* grad_out = nullptr) const;

    // Returns the minimum ESDF distance sampled along segment [a, b].
    double minClearanceAlongSegment(const Eigen::Vector3d& a,
        const Eigen::Vector3d& b, double step_m = 0.05) const;

    // Exports global integer voxel coordinates (gx, gy, gz) of occupied cells.
    // If more than `max_voxels` are occupied, subsamples deterministically.
    std::vector<Eigen::Vector3i> occupiedGridCoords(
        std::size_t max_voxels = 4000) const;

    double resolution() const { return config_.resolution_m; }
    std::size_t occupiedCount() const { return occupied_count_; }
    Eigen::Vector3i origin() const { return Eigen::Vector3i(ox_, oy_, oz_); }
    const LocalOccupancyConfig& config() const { return config_; }

private:
    int wrapX(int gx) const;
    int wrapY(int gy) const;
    int wrapZ(int gz) const;
    std::size_t slotIndex(int gx, int gy, int gz) const;
    bool inBoundsGrid(int gx, int gy, int gz) const;
    Eigen::Vector3i worldToGrid(const Eigen::Vector3d& p_world) const;

    void clearXSlice(int gx);
    void clearYSlice(int gy);
    void clearZSlice(int gz);

    void applyDelta(int gx, int gy, int gz, int delta);
    void castRay(const Eigen::Vector3d& origin, const Eigen::Vector3d& endpoint,
        bool mark_hit);

    LocalOccupancyConfig config_;
    bool initialized_ = false;
    int ox_ = 0;
    int oy_ = 0;
    int oz_ = 0;
    std::size_t occupied_count_ = 0;

    std::vector<std::int8_t> log_odds_;
    std::vector<float> esdf_;
};

} // namespace flyrat::mapping
