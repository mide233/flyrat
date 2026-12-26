// SPDX-License-Identifier: MIT
#include <cmath>
#include <cstdio>
#include <vector>

#include "flyrat/mapping/local_occupancy_grid.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char* what)
{
    if (!condition) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

void testWallAndFreeRayCarving()
{
    flyrat::mapping::LocalOccupancyConfig cfg;
    cfg.resolution_m = 0.10;
    cfg.size_x = 64;
    cfg.size_y = 64;
    cfg.size_z = 32;
    flyrat::mapping::LocalOccupancyGrid grid(cfg);

    const Eigen::Vector3d origin(0.0, 0.0, 1.0);
    std::vector<Eigen::Vector3d> hits;
    hits.emplace_back(1.55, 0.05, 1.05);
    grid.integrateScan(origin, hits);
    check(!grid.isOccupied(Eigen::Vector3d(1.55, 0.05, 1.05)),
        "single hit does not create ghost voxel");
    grid.integrateScan(origin, hits);
    check(grid.isOccupied(Eigen::Vector3d(1.55, 0.05, 1.05)),
        "two consistent hits mark voxel occupied");
    check(!grid.isOccupied(Eigen::Vector3d(0.85, 0.05, 1.05)),
        "ray interior remains free");

    // Repeated free rays passing through the voxel clear the obstacle.
    std::vector<Eigen::Vector3d> free_rays;
    for (int i = 0; i < 4; ++i) {
        free_rays.emplace_back(2.55, 0.05, 1.05);
        grid.integrateScan(origin, {}, free_rays);
        free_rays.clear();
    }
    check(!grid.isOccupied(Eigen::Vector3d(1.55, 0.05, 1.05)),
        "repeated free rays clear stale obstacle");
    check(grid.occupiedCount() == 0, "occupiedCount returns to zero");

    // Temporal decay fades unobserved positive log-odds voxels.
    grid.reset();
    grid.integrateScan(origin, hits);
    grid.integrateScan(origin, hits);
    check(grid.occupiedCount() == 1, "re-hit confirms voxel occupied");
    grid.decay(10);
    check(grid.occupiedCount() == 0, "decay clears unobserved stale voxel");
}

void testExactEsdfAndGradient()
{
    flyrat::mapping::LocalOccupancyConfig cfg;
    cfg.resolution_m = 0.10;
    cfg.size_x = 64;
    cfg.size_y = 64;
    cfg.size_z = 32;
    flyrat::mapping::LocalOccupancyGrid grid(cfg);

    const Eigen::Vector3d origin(0.05, 0.05, 1.05);
    std::vector<Eigen::Vector3d> wall_hits;
    for (int iy = -10; iy <= 10; ++iy) {
        for (int iz = -5; iz <= 5; ++iz) {
            wall_hits.emplace_back(1.55, iy * 0.10 + 0.05, 1.05 + iz * 0.10);
        }
    }
    grid.integrateScan(origin, wall_hits);
    grid.integrateScan(origin, wall_hits);
    grid.updateEsdf();

    // Wall voxel center is at x = 1.55 m. Query at x = 0.95 m -> true dist = 0.60 m.
    Eigen::Vector3d grad;
    const double d = grid.distance(Eigen::Vector3d(0.95, 0.05, 1.05), &grad);
    check(std::fabs(d - 0.60) < 0.03, "ESDF distance matches vertical wall");
    check(grad.x() < -0.9 && std::fabs(grad.y()) < 0.1 && std::fabs(grad.z()) < 0.1,
        "ESDF gradient points along -x away from wall");

    const double d_in = grid.distance(Eigen::Vector3d(1.55, 0.05, 1.05), nullptr);
    check(d_in < 0.0, "ESDF distance is negative inside occupied voxel");
}

void testRollingWindowShift()
{
    flyrat::mapping::LocalOccupancyConfig cfg;
    cfg.resolution_m = 0.10;
    cfg.size_x = 64;
    cfg.size_y = 64;
    cfg.size_z = 32;
    flyrat::mapping::LocalOccupancyGrid grid(cfg);

    // Place obstacle at x = 0.55 m while at origin (2 hits to confirm).
    grid.integrateScan(Eigen::Vector3d(0.05, 0.05, 1.05),
        { Eigen::Vector3d(0.55, 0.05, 1.05) });
    grid.integrateScan(Eigen::Vector3d(0.05, 0.05, 1.05),
        { Eigen::Vector3d(0.55, 0.05, 1.05) });
    check(grid.occupiedCount() == 1, "initial obstacle recorded");

    // Travel > 8 m in +x (exceeds full 6.4 m window width) and place new obstacle.
    for (int step = 1; step <= 9; ++step) {
        grid.recenter(Eigen::Vector3d(static_cast<double>(step), 0.05, 1.05));
    }
    check(!grid.inBounds(Eigen::Vector3d(0.55, 0.05, 1.05)),
        "old obstacle left rolling bounds");
    check(grid.occupiedCount() == 0, "old obstacle evicted with zero ghosting");

    grid.integrateScan(Eigen::Vector3d(8.55, 0.05, 1.05),
        { Eigen::Vector3d(9.05, 0.05, 1.05) });
    grid.integrateScan(Eigen::Vector3d(8.55, 0.05, 1.05),
        { Eigen::Vector3d(9.05, 0.05, 1.05) });
    grid.updateEsdf();
    check(grid.occupiedCount() == 1, "new obstacle recorded after rolling shift");
    check(grid.isOccupied(Eigen::Vector3d(9.05, 0.05, 1.05)),
        "new obstacle queryable at global coordinates");
    const auto coords = grid.occupiedGridCoords();
    check(coords.size() == 1 && coords[0].x() == 90 && coords[0].y() == 0 && coords[0].z() == 10,
        "exported occupied voxel matches global index");
}

void testSegmentClearance()
{
    flyrat::mapping::LocalOccupancyConfig cfg;
    cfg.resolution_m = 0.10;
    flyrat::mapping::LocalOccupancyGrid grid(cfg);

    grid.integrateScan(Eigen::Vector3d(0.05, 0.05, 1.05),
        { Eigen::Vector3d(1.05, 0.05, 1.05) });
    grid.integrateScan(Eigen::Vector3d(0.05, 0.05, 1.05),
        { Eigen::Vector3d(1.05, 0.05, 1.05) });
    grid.updateEsdf();

    const double c_hit = grid.minClearanceAlongSegment(
        Eigen::Vector3d(0.05, 0.05, 1.05),
        Eigen::Vector3d(2.05, 0.05, 1.05));
    const double c_safe = grid.minClearanceAlongSegment(
        Eigen::Vector3d(0.05, 0.85, 1.05),
        Eigen::Vector3d(2.05, 0.85, 1.05));
    check(c_hit < 0.0, "colliding segment has negative clearance");
    check(c_safe > 0.70, "safe detour segment has high clearance");
}

} // namespace

int main()
{
    testWallAndFreeRayCarving();
    testExactEsdfAndGradient();
    testRollingWindowShift();
    testSegmentClearance();
    if (g_failures != 0) {
        std::printf("%d local occupancy grid check(s) failed\n", g_failures);
        return 1;
    }
    std::printf("local occupancy grid tests passed\n");
    return 0;
}
