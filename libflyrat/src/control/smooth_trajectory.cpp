// SPDX-License-Identifier: MIT
#include "flyrat/control/smooth_trajectory.hpp"

#include <algorithm>
#include <cmath>

namespace flyrat {
namespace {

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double a)
{
    while (a > kPi) {
        a -= 2.0 * kPi;
    }
    while (a < -kPi) {
        a += 2.0 * kPi;
    }
    return a;
}

double shortestDeltaAngle(double from, double to)
{
    return normalizeAngle(to - from);
}

} // namespace

SmoothTrajectory::Quintic1D SmoothTrajectory::Quintic1D::solve(
    double p0, double v0, double a0,
    double p1, double v1, double a1, double T)
{
    Quintic1D q;
    q.c0 = p0;
    q.c1 = v0;
    q.c2 = 0.5 * a0;
    if (T <= 1e-6) {
        return q;
    }
    const double T2 = T * T;
    const double T3 = T2 * T;
    const double T4 = T3 * T;
    const double T5 = T4 * T;

    const double dp = p1 - p0 - v0 * T - 0.5 * a0 * T2;
    const double dv = v1 - v0 - a0 * T;
    const double da = a1 - a0;

    // Closed-form solution of the 3x3 boundary-value linear system.
    q.c3 = (10.0 * dp - 4.0 * dv * T + 0.5 * da * T2) / T3;
    q.c4 = (-15.0 * dp + 7.0 * dv * T - da * T2) / T4;
    q.c5 = (6.0 * dp - 3.0 * dv * T + 0.5 * da * T2) / T5;
    return q;
}

double SmoothTrajectory::Quintic1D::pos(double t) const
{
    return c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * c5))));
}

double SmoothTrajectory::Quintic1D::vel(double t) const
{
    return c1 + t * (2.0 * c2 + t * (3.0 * c3 + t * (4.0 * c4 + t * 5.0 * c5)));
}

double SmoothTrajectory::Quintic1D::acc(double t) const
{
    return 2.0 * c2 + t * (6.0 * c3 + t * (12.0 * c4 + t * 20.0 * c5));
}

bool SmoothTrajectory::build(const std::vector<TrajectoryWaypoint>& waypoints,
    YawMode yaw_mode, double hold_yaw_rad, const TrajectoryLimits& limits,
    const Eigen::Vector3d& initial_velocity,
    const Eigen::Vector3d& initial_accel)
{
    segments_.clear();
    total_duration_s_ = 0.0;
    has_hover_ = false;
    yaw_mode_ = yaw_mode;
    hold_yaw_rad_ = normalizeAngle(hold_yaw_rad);
    limits_ = limits;
    limits_.max_speed_mps = std::max(0.05, limits_.max_speed_mps);
    limits_.max_accel_mps2 = std::max(0.05, limits_.max_accel_mps2);
    limits_.max_climb_mps = std::max(0.05, limits_.max_climb_mps);
    limits_.max_climb_accel_mps2 = std::max(0.05, limits_.max_climb_accel_mps2);
    limits_.max_yaw_rate_rad_s = std::max(0.05, limits_.max_yaw_rate_rad_s);
    limits_.min_segment_s = std::max(0.1, limits_.min_segment_s);

    if (waypoints.empty()) {
        return false;
    }
    if (waypoints.size() == 1) {
        has_hover_ = true;
        hover_pos_ = waypoints[0].position;
        if (waypoints[0].has_yaw) {
            hold_yaw_rad_ = normalizeAngle(waypoints[0].yaw_rad);
        }
        return true;
    }

    const std::size_t n = waypoints.size();
    std::vector<Eigen::Vector3d> v_wp(n, Eigen::Vector3d::Zero());
    std::vector<Eigen::Vector3d> a_wp(n, Eigen::Vector3d::Zero());
    v_wp[0] = initial_velocity;
    a_wp[0] = initial_accel;

    // Smooth interior velocities on obtuse turns; stop cleanly at sharp corners.
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const Eigen::Vector3d d_prev = waypoints[i].position - waypoints[i - 1].position;
        const Eigen::Vector3d d_next = waypoints[i + 1].position - waypoints[i].position;
        const double l_prev = d_prev.head<2>().norm();
        const double l_next = d_next.head<2>().norm();
        if (l_prev < 0.05 || l_next < 0.05) {
            continue;
        }
        const Eigen::Vector2d u_prev = d_prev.head<2>() / l_prev;
        const Eigen::Vector2d u_next = d_next.head<2>() / l_next;
        const double cos_turn = std::clamp(u_prev.dot(u_next), -1.0, 1.0);
        if (cos_turn <= 0.0) {
            // Turn >= 90 deg -> stop cleanly to avoid overshoot.
            continue;
        }
        Eigen::Vector2d dir = u_prev + u_next;
        if (dir.norm() < 1e-6) {
            continue;
        }
        dir.normalize();
        const double half_cos = std::sqrt(0.5 * (1.0 + cos_turn));
        const double speed = 0.5 * limits_.max_speed_mps * half_cos;
        v_wp[i].head<2>() = dir * speed;
    }

    // Continuous unwrapped yaw profile for explicit/follow modes.
    std::vector<double> yaw_wp(n, hold_yaw_rad_);
    for (std::size_t i = 0; i < n; ++i) {
        double target_yaw = (i == 0) ? hold_yaw_rad_ : yaw_wp[i - 1];
        if (yaw_mode_ == YawMode::kExplicit && waypoints[i].has_yaw) {
            target_yaw = waypoints[i].yaw_rad;
        } else if (yaw_mode_ == YawMode::kFollowVelocity && i + 1 < n) {
            const Eigen::Vector2d dxy = (waypoints[i + 1].position - waypoints[i].position).head<2>();
            if (dxy.norm() > 0.15) {
                target_yaw = std::atan2(dxy.y(), dxy.x());
            }
        }
        if (i == 0) {
            yaw_wp[0] = normalizeAngle(target_yaw);
        } else {
            yaw_wp[i] = yaw_wp[i - 1] + shortestDeltaAngle(yaw_wp[i - 1], target_yaw);
        }
    }

    double t_accum = 0.0;
    for (std::size_t i = 0; i + 1 < n; ++i) {
        const Eigen::Vector3d& p0 = waypoints[i].position;
        const Eigen::Vector3d& p1 = waypoints[i + 1].position;
        const Eigen::Vector3d delta = p1 - p0;
        const double dxy = delta.head<2>().norm();
        const double dz = std::fabs(delta.z());
        const double dyaw = std::fabs(yaw_wp[i + 1] - yaw_wp[i]);

        // Initial duration from rest-to-rest quintic peak factors (1.875, 5.774).
        double T = limits_.min_segment_s;
        T = std::max(T, 1.9 * dxy / limits_.max_speed_mps);
        T = std::max(T, std::sqrt(6.0 * dxy / limits_.max_accel_mps2));
        T = std::max(T, 1.9 * dz / limits_.max_climb_mps);
        T = std::max(T, std::sqrt(6.0 * dz / limits_.max_climb_accel_mps2));
        T = std::max(T, 1.9 * dyaw / limits_.max_yaw_rate_rad_s);

        // Dilate duration if interior velocities/accels push peak past limits.
        Segment seg;
        for (int iter = 0; iter < 8; ++iter) {
            seg.t0 = t_accum;
            seg.duration = T;
            seg.x = Quintic1D::solve(p0.x(), v_wp[i].x(), a_wp[i].x(),
                p1.x(), v_wp[i + 1].x(), a_wp[i + 1].x(), T);
            seg.y = Quintic1D::solve(p0.y(), v_wp[i].y(), a_wp[i].y(),
                p1.y(), v_wp[i + 1].y(), a_wp[i + 1].y(), T);
            seg.z = Quintic1D::solve(p0.z(), v_wp[i].z(), a_wp[i].z(),
                p1.z(), v_wp[i + 1].z(), a_wp[i + 1].z(), T);
            seg.yaw = Quintic1D::solve(yaw_wp[i], 0.0, 0.0, yaw_wp[i + 1], 0.0, 0.0, T);

            double max_vxy = 0.0, max_axy = 0.0, max_vz = 0.0, max_az = 0.0, max_wy = 0.0;
            constexpr int kSamples = 20;
            for (int s = 0; s <= kSamples; ++s) {
                const double tau = T * static_cast<double>(s) / static_cast<double>(kSamples);
                max_vxy = std::max(max_vxy, std::hypot(seg.x.vel(tau), seg.y.vel(tau)));
                max_axy = std::max(max_axy, std::hypot(seg.x.acc(tau), seg.y.acc(tau)));
                max_vz = std::max(max_vz, std::fabs(seg.z.vel(tau)));
                max_az = std::max(max_az, std::fabs(seg.z.acc(tau)));
                max_wy = std::max(max_wy, std::fabs(seg.yaw.vel(tau)));
            }
            const double scale = std::max({
                max_vxy / limits_.max_speed_mps,
                std::sqrt(max_axy / limits_.max_accel_mps2),
                max_vz / limits_.max_climb_mps,
                std::sqrt(max_az / limits_.max_climb_accel_mps2),
                max_wy / limits_.max_yaw_rate_rad_s,
            });
            if (scale <= 1.02) {
                break;
            }
            T *= scale * 1.02;
        }
        segments_.push_back(seg);
        t_accum += seg.duration;
    }

    total_duration_s_ = t_accum;
    return true;
}

SmoothTrajectory SmoothTrajectory::makeHover(
    const Eigen::Vector3d& position, double yaw_rad)
{
    SmoothTrajectory tr;
    tr.build({ { position, yaw_rad, true } }, YawMode::kHold, yaw_rad);
    return tr;
}

SmoothTrajectory SmoothTrajectory::makeLineShuttle(
    const Eigen::Vector3d& start, const Eigen::Vector3d& delta,
    double yaw_rad, const TrajectoryLimits& limits, YawMode yaw_mode)
{
    SmoothTrajectory tr;
    std::vector<TrajectoryWaypoint> wps = {
        { start, yaw_rad, true },
        { start + delta, yaw_rad, true },
        { start, yaw_rad, true },
    };
    tr.build(wps, yaw_mode, yaw_rad, limits);
    return tr;
}

SmoothTrajectory SmoothTrajectory::makeSquare(
    const Eigen::Vector3d& start, double side_m, double yaw_rad,
    const TrajectoryLimits& limits, YawMode yaw_mode)
{
    const double c = std::cos(yaw_rad);
    const double s = std::sin(yaw_rad);
    const Eigen::Vector3d fwd(c * side_m, s * side_m, 0.0);
    const Eigen::Vector3d left(-s * side_m, c * side_m, 0.0);
    std::vector<TrajectoryWaypoint> wps = {
        { start, yaw_rad, true },
        { start + fwd, yaw_rad, true },
        { start + fwd + left, yaw_rad, true },
        { start + left, yaw_rad, true },
        { start, yaw_rad, true },
    };
    SmoothTrajectory tr;
    tr.build(wps, yaw_mode, yaw_rad, limits);
    return tr;
}

MpcReference SmoothTrajectory::sample(double t_s) const
{
    MpcReference ref;
    if (segments_.empty()) {
        ref.position = hover_pos_;
        ref.yaw = hold_yaw_rad_;
        return ref;
    }

    if (t_s <= 0.0) {
        const auto& seg = segments_.front();
        ref.position = Eigen::Vector3d(seg.x.pos(0.0), seg.y.pos(0.0), seg.z.pos(0.0));
        ref.velocity = Eigen::Vector3d(seg.x.vel(0.0), seg.y.vel(0.0), seg.z.vel(0.0));
        ref.acceleration = Eigen::Vector3d(seg.x.acc(0.0), seg.y.acc(0.0), seg.z.acc(0.0));
        ref.yaw = (yaw_mode_ == YawMode::kHold) ? hold_yaw_rad_ : normalizeAngle(seg.yaw.pos(0.0));
        ref.yaw_rate = (yaw_mode_ == YawMode::kHold) ? 0.0 : seg.yaw.vel(0.0);
        return ref;
    }
    if (t_s >= total_duration_s_) {
        const auto& seg = segments_.back();
        const double T = seg.duration;
        ref.position = Eigen::Vector3d(seg.x.pos(T), seg.y.pos(T), seg.z.pos(T));
        ref.velocity.setZero();
        ref.acceleration.setZero();
        ref.yaw = (yaw_mode_ == YawMode::kHold) ? hold_yaw_rad_ : normalizeAngle(seg.yaw.pos(T));
        ref.yaw_rate = 0.0;
        return ref;
    }

    for (const auto& seg : segments_) {
        if (t_s <= seg.t0 + seg.duration) {
            const double tau = std::clamp(t_s - seg.t0, 0.0, seg.duration);
            ref.position = Eigen::Vector3d(seg.x.pos(tau), seg.y.pos(tau), seg.z.pos(tau));
            ref.velocity = Eigen::Vector3d(seg.x.vel(tau), seg.y.vel(tau), seg.z.vel(tau));
            ref.acceleration = Eigen::Vector3d(seg.x.acc(tau), seg.y.acc(tau), seg.z.acc(tau));
            if (yaw_mode_ == YawMode::kHold) {
                ref.yaw = hold_yaw_rad_;
                ref.yaw_rate = 0.0;
            } else if (yaw_mode_ == YawMode::kFollowVelocity) {
                const double vx = ref.velocity.x();
                const double vy = ref.velocity.y();
                const double v2 = vx * vx + vy * vy;
                if (v2 > 0.15 * 0.15) {
                    ref.yaw = std::atan2(vy, vx);
                    ref.yaw_rate = std::clamp(
                        (vx * ref.acceleration.y() - vy * ref.acceleration.x()) / v2,
                        -limits_.max_yaw_rate_rad_s, limits_.max_yaw_rate_rad_s);
                } else {
                    ref.yaw = normalizeAngle(seg.yaw.pos(tau));
                    ref.yaw_rate = 0.0;
                }
            } else {
                ref.yaw = normalizeAngle(seg.yaw.pos(tau));
                ref.yaw_rate = seg.yaw.vel(tau);
            }
            return ref;
        }
    }

    const auto& seg = segments_.back();
    const double T = seg.duration;
    ref.position = Eigen::Vector3d(seg.x.pos(T), seg.y.pos(T), seg.z.pos(T));
    ref.yaw = (yaw_mode_ == YawMode::kHold) ? hold_yaw_rad_ : normalizeAngle(seg.yaw.pos(T));
    return ref;
}

std::vector<MpcReference> SmoothTrajectory::sampleHorizon(
    double t_s, int horizon, double step_s) const
{
    const int n = std::max(1, horizon);
    std::vector<MpcReference> out;
    out.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        out.push_back(sample(t_s + static_cast<double>(i) * step_s));
    }
    return out;
}

} // namespace flyrat
