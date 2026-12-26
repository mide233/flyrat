// SPDX-License-Identifier: MIT
//
// Piecewise C^2 quintic (minimum-jerk) trajectory generator over 3D waypoints.
// Samples directly into flyrat::MpcReference so both Se3GeometricController
// and Ommpc share identical trajectory contracts.
#pragma once

#include <vector>

#include <Eigen/Core>

#include "flyrat/ommpc.hpp"

namespace flyrat {

enum class YawMode {
    kHold = 0,
    kFollowVelocity = 1,
    kExplicit = 2,
};

struct TrajectoryLimits {
    double max_speed_mps = 0.8;
    double max_accel_mps2 = 1.2;
    double max_climb_mps = 0.5;
    double max_climb_accel_mps2 = 0.8;
    double max_yaw_rate_rad_s = 0.8;
    double min_segment_s = 0.6;
};

struct TrajectoryWaypoint {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double yaw_rad = 0.0;
    bool has_yaw = false;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class SmoothTrajectory {
public:
    SmoothTrajectory() = default;

    // Builds a piecewise quintic polynomial trajectory visiting `waypoints`
    // in order while respecting `limits`. Returns false if fewer than 1
    // waypoint is provided.
    bool build(const std::vector<TrajectoryWaypoint>& waypoints,
        YawMode yaw_mode = YawMode::kHold,
        double hold_yaw_rad = 0.0,
        const TrajectoryLimits& limits = {},
        const Eigen::Vector3d& initial_velocity = Eigen::Vector3d::Zero(),
        const Eigen::Vector3d& initial_accel = Eigen::Vector3d::Zero());

    // Convenience builders for common safe indoor flight tests.
    static SmoothTrajectory makeHover(const Eigen::Vector3d& position, double yaw_rad);

    static SmoothTrajectory makeLineShuttle(const Eigen::Vector3d& start,
        const Eigen::Vector3d& delta, double yaw_rad,
        const TrajectoryLimits& limits = {},
        YawMode yaw_mode = YawMode::kHold);

    static SmoothTrajectory makeSquare(const Eigen::Vector3d& start,
        double side_m, double yaw_rad,
        const TrajectoryLimits& limits = {},
        YawMode yaw_mode = YawMode::kHold);

    MpcReference sample(double t_s) const;
    std::vector<MpcReference> sampleHorizon(
        double t_s, int horizon, double step_s) const;

    double duration() const { return total_duration_s_; }
    bool empty() const { return segments_.empty() && !has_hover_; }
    std::size_t segmentCount() const { return segments_.size(); }

private:
    struct Quintic1D {
        double c0 = 0.0;
        double c1 = 0.0;
        double c2 = 0.0;
        double c3 = 0.0;
        double c4 = 0.0;
        double c5 = 0.0;

        static Quintic1D solve(double p0, double v0, double a0,
            double p1, double v1, double a1, double T);
        double pos(double t) const;
        double vel(double t) const;
        double acc(double t) const;
    };

    struct Segment {
        double t0 = 0.0;
        double duration = 0.0;
        Quintic1D x;
        Quintic1D y;
        Quintic1D z;
        Quintic1D yaw;
    };

    std::vector<Segment> segments_;
    double total_duration_s_ = 0.0;
    YawMode yaw_mode_ = YawMode::kHold;
    double hold_yaw_rad_ = 0.0;
    TrajectoryLimits limits_ {};
    bool has_hover_ = false;
    Eigen::Vector3d hover_pos_ = Eigen::Vector3d::Zero();
};

} // namespace flyrat
