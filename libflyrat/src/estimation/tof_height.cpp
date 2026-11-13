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

    const int resolution = std::max(1, std::min(frame.resolution, 8));
    const int zone_count = std::min(resolution * resolution, hardware::kTofMaxZones);
    std::vector<double> distances;
    distances.reserve(static_cast<std::size_t>(zone_count));

    for (int i = 0; i < zone_count; ++i) {
        const auto& zone = frame.zones[static_cast<std::size_t>(i)];
        if (!zone.valid() || zone.nb_target == 0) {
            continue;
        }
        const double distance_m = zone.distance_mm / 1000.0;
        if (distance_m < config.min_range_m || distance_m > config.max_range_m) {
            continue;
        }
        distances.push_back(distance_m);
    }

    result.valid_zones = static_cast<int>(distances.size());
    if (result.valid_zones < config.min_valid_zones) {
        return result;
    }

    std::sort(distances.begin(), distances.end());
    const std::size_t middle = distances.size() / 2;
    const double median = distances.size() % 2 == 0
        ? 0.5 * (distances[middle - 1] + distances[middle])
        : distances[middle];

    // body z axis projected on world z. Positive when upright, negative when
    // inverted. The sensor looks along -body z, so the vertical component of
    // the measured range is median * cos(tilt).
    const double cos_tilt = std::clamp(
        body_to_world.normalized().toRotationMatrix()(2, 2), -1.0, 1.0);
    constexpr double kPi = 3.14159265358979323846;
    result.tilt_deg = std::acos(cos_tilt) * 180.0 / kPi;
    if (cos_tilt <= 0.0 || result.tilt_deg > config.max_tilt_deg) {
        return result;
    }

    result.height_m = median * cos_tilt - config.lever_arm_z;
    result.valid = std::isfinite(result.height_m);
    return result;
}

} // namespace flyrat::estimation
