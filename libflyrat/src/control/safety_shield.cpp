// SPDX-License-Identifier: MIT
#include "flyrat/control/safety_shield.hpp"

#include <algorithm>
#include <cmath>

namespace flyrat {

SafetyShield::SafetyShield(SafetyShieldConfig config)
    : config_(config)
{
    if (config_.d_slow_m <= config_.d_stop_m) {
        config_.d_slow_m = config_.d_stop_m + 0.10;
    }
    config_.d_repulse_m = std::max(0.0, config_.d_repulse_m);
    config_.max_repulse_mps = std::max(0.0, config_.max_repulse_mps);
}

double SafetyShield::slowdownFactor(double dist_m) const
{
    if (dist_m <= config_.d_stop_m) {
        return 0.0;
    }
    if (dist_m >= config_.d_slow_m) {
        return 1.0;
    }
    return (dist_m - config_.d_stop_m) / (config_.d_slow_m - config_.d_stop_m);
}

SafetyShieldOutput SafetyShield::filter(
    const Eigen::Vector3d& pos_world,
    const Eigen::Vector3d& vel_cmd_world,
    double yaw_rad,
    const mapping::LocalOccupancyGrid* grid,
    double front_tof_min_m) const
{
    SafetyShieldOutput out;
    out.velocity_world = vel_cmd_world;
    out.front_tof_min_m = (front_tof_min_m > 0.0 && std::isfinite(front_tof_min_m))
        ? front_tof_min_m
        : 9.9;

    double min_scale = 1.0;

    // 1) 3D ESDF check at current position (and brief lookahead along velocity).
    if (grid != nullptr && grid->occupiedCount() > 0) {
        Eigen::Vector3d grad_here = Eigen::Vector3d::Zero();
        double d_eff = grid->distance(pos_world, &grad_here);
        Eigen::Vector3d grad_eff = grad_here;

        const double v_norm = vel_cmd_world.norm();
        if (v_norm > 0.05 && config_.lookahead_m > 0.0) {
            const Eigen::Vector3d p_ahead
                = pos_world + (config_.lookahead_m / v_norm) * vel_cmd_world;
            Eigen::Vector3d grad_ahead = Eigen::Vector3d::Zero();
            const double d_ahead = grid->distance(p_ahead, &grad_ahead);
            if (d_ahead < d_eff && grad_ahead.norm() > 1e-3) {
                d_eff = d_ahead;
                grad_eff = grad_ahead;
            }
        }
        out.esdf_dist_m = d_eff;

        const double g_norm = grad_eff.norm();
        if (g_norm > 1e-3 && d_eff < config_.d_slow_m) {
            const Eigen::Vector3d n = grad_eff / g_norm; // points toward free space
            // Ignore floor-dominated normals so low-altitude indoor hover does
            // not continuously trip lateral braking; step 3 handles [min_z, max_z].
            const bool floor_dominated = (n.z() > 0.70);
            if (!floor_dominated) {
                const double v_toward = out.velocity_world.dot(n);
                if (v_toward < 0.0) {
                    const double s = slowdownFactor(d_eff);
                    min_scale = std::min(min_scale, s);
                    // Scale only the inward component; keep tangential & retreat free.
                    out.velocity_world -= (1.0 - s) * v_toward * n;
                    if (s < 0.99) {
                        out.braking = true;
                    }
                }
                if (d_eff < config_.d_repulse_m && config_.d_repulse_m > 1e-3) {
                    const double rep = std::clamp(
                        (config_.d_repulse_m - d_eff) / config_.d_repulse_m, 0.0, 1.0)
                        * config_.max_repulse_mps;
                    out.velocity_world += rep * n;
                    out.braking = true;
                    min_scale = std::min(min_scale, 0.0);
                }
            }
        }
    }

    // 2) Direct raw forward-ToF guard (catches brand-new dynamic obstacles
    //    before the 2 Hz ESDF update completes).
    if (front_tof_min_m > 0.0 && std::isfinite(front_tof_min_m)
        && front_tof_min_m < config_.d_slow_m) {
        const Eigen::Vector3d fwd(std::cos(yaw_rad), std::sin(yaw_rad), 0.0);
        const double v_fwd = out.velocity_world.dot(fwd);
        if (v_fwd > 0.0) {
            const double s = slowdownFactor(front_tof_min_m);
            min_scale = std::min(min_scale, s);
            out.velocity_world -= (1.0 - s) * v_fwd * fwd;
            if (s < 0.99) {
                out.braking = true;
            }
        }
    }

    // 3) Soft vertical flight envelope [min_z_m, max_z_m].
    const double z_band = 0.25;
    if (pos_world.z() < config_.min_z_m + z_band && out.velocity_world.z() < 0.0) {
        const double s = std::clamp((pos_world.z() - config_.min_z_m) / z_band, 0.0, 1.0);
        out.velocity_world.z() *= s;
        if (s < 0.99) {
            out.braking = true;
            min_scale = std::min(min_scale, s);
        }
    } else if (pos_world.z() > config_.max_z_m - z_band && out.velocity_world.z() > 0.0) {
        const double s = std::clamp((config_.max_z_m - pos_world.z()) / z_band, 0.0, 1.0);
        out.velocity_world.z() *= s;
        if (s < 0.99) {
            out.braking = true;
            min_scale = std::min(min_scale, s);
        }
    }

    out.accel_ff_scale = min_scale;
    return out;
}

} // namespace flyrat
