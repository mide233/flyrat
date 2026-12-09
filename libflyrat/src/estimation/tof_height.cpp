// SPDX-License-Identifier: MIT
#include "flyrat/estimation/tof_height.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace flyrat::estimation {

TofHeightSample extract_downward_height(const hardware::TofFrame& frame,
    const Eigen::Quaterniond& body_to_world, double stamp_s,
    const TofHeightConfig& config)
{
    TofHeightSample result;
    result.stamp_s = stamp_s;

    const Eigen::Matrix3d R_w_b = body_to_world.normalized().toRotationMatrix();
    const Eigen::Matrix3d R_w_tof = R_w_b * config.R_body_tof;

    // Downward optical axis (+z in ToF frame) expressed in world frame.
    // Upright means optic_world.z() == -1; inverted flip means > 0.
    const Eigen::Vector3d optic_world = R_w_tof.col(2);
    const double cos_tilt = std::clamp(-optic_world.z(), -1.0, 1.0);
    constexpr double kPi = 3.14159265358979323846;
    result.tilt_deg = std::acos(cos_tilt) * 180.0 / kPi;
    if (cos_tilt <= 0.0 || result.tilt_deg > config.max_tilt_deg) {
        return result;
    }

    const int resolution = std::max(1, std::min(frame.resolution, 8));
    const int zone_count = std::min(resolution * resolution, hardware::kTofMaxZones);
    const double half_tan = std::tan(0.5 * config.fov_deg * kPi / 180.0);
    const double sensor_z_world = (R_w_b * Eigen::Vector3d(0.0, 0.0, config.lever_arm_z)).z();

    std::vector<double> heights;
    heights.reserve(static_cast<std::size_t>(zone_count));

    for (int i = 0; i < zone_count; ++i) {
        const auto& zone = frame.zones[static_cast<std::size_t>(i)];
        if (!zone.valid() || zone.nb_target == 0) {
            continue;
        }
        const double z_tof = zone.distance_mm / 1000.0;
        if (z_tof < config.min_range_m || z_tof > config.max_range_m) {
            continue;
        }
        const int row = i / resolution;
        const int col = i % resolution;
        const double nx = (static_cast<double>(col) + 0.5) / static_cast<double>(resolution) * 2.0 - 1.0;
        const double ny = (static_cast<double>(row) + 0.5) / static_cast<double>(resolution) * 2.0 - 1.0;
        const Eigen::Vector3d p_tof(nx * half_tan * z_tof, ny * half_tan * z_tof, z_tof);
        // Vertical distance from body IMU origin down to the hit point on the floor.
        const double hit_z_rel = (R_w_tof * p_tof).z() + sensor_z_world;
        const double h_i = -hit_z_rel;
        if (std::isfinite(h_i) && h_i >= config.min_range_m * 0.5 && h_i <= config.max_range_m * 1.2) {
            heights.push_back(h_i);
        }
    }

    result.valid_zones = static_cast<int>(heights.size());
    if (result.valid_zones < config.min_valid_zones) {
        return result;
    }

    std::sort(heights.begin(), heights.end());
    const std::size_t n = heights.size();
    const std::size_t middle = n / 2;
    const double median = (n % 2 == 0)
        ? 0.5 * (heights[middle - 1] + heights[middle])
        : heights[middle];
    const double q25 = heights[n / 4];
    const double q75 = heights[(3 * n) / 4];
    result.spread_m = q75 - q25;
    result.planar = (config.max_spread_m <= 0.0) || (result.spread_m <= config.max_spread_m);
    result.height_m = median;
    result.valid = std::isfinite(result.height_m) && result.planar;
    return result;
}

} // namespace flyrat::estimation
