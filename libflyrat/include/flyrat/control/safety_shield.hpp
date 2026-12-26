// SPDX-License-Identifier: MIT
//
// ESDF + forward-ToF velocity safety shield for indoor autonomous flight.
// Smoothly attenuates velocity components directed toward obstacles and adds
// gentle repulsion inside `d_repulse_m`, without restricting retreat or
// tangential motion.
#pragma once

#include <Eigen/Core>

#include "flyrat/mapping/local_occupancy_grid.hpp"

namespace flyrat {

struct SafetyShieldConfig {
    double d_slow_m = 1.00;
    double d_stop_m = 0.45;
    double d_repulse_m = 0.35;
    double max_repulse_mps = 0.40;
    double min_z_m = 0.25;
    double max_z_m = 2.80;
    double lookahead_m = 0.25;
};

struct SafetyShieldOutput {
    Eigen::Vector3d velocity_world = Eigen::Vector3d::Zero();
    double accel_ff_scale = 1.0;
    double esdf_dist_m = 2.0;
    double front_tof_min_m = 9.9;
    bool braking = false;
};

class SafetyShield {
public:
    explicit SafetyShield(SafetyShieldConfig config = {});

    SafetyShieldOutput filter(
        const Eigen::Vector3d& pos_world,
        const Eigen::Vector3d& vel_cmd_world,
        double yaw_rad,
        const mapping::LocalOccupancyGrid* grid,
        double front_tof_min_m = -1.0) const;

    const SafetyShieldConfig& config() const { return config_; }

private:
    double slowdownFactor(double dist_m) const;

    SafetyShieldConfig config_;
};

} // namespace flyrat
