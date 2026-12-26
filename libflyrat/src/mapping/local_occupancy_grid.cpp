// SPDX-License-Identifier: MIT
#include "flyrat/mapping/local_occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace flyrat::mapping {
namespace {

constexpr float kInf = 1e12f;

// Exact 1D squared Euclidean distance transform (Felzenszwalb & Huttenlocher, 2012).
// Computes d[q] = min_p ((q - p)^2 + f[p]) in O(n) time.
void edt1d(const float* f, float* d, int n,
    std::vector<int>& v, std::vector<float>& z)
{
    int k = 0;
    v[0] = 0;
    z[0] = -std::numeric_limits<float>::infinity();
    z[1] = std::numeric_limits<float>::infinity();

    for (int q = 1; q < n; ++q) {
        float s = 0.0f;
        while (true) {
            const int r = v[static_cast<std::size_t>(k)];
            s = ((f[q] + static_cast<float>(q * q))
                    - (f[r] + static_cast<float>(r * r)))
                / static_cast<float>(2 * q - 2 * r);
            if (s <= z[static_cast<std::size_t>(k)]) {
                --k;
                if (k < 0) {
                    k = 0;
                    break;
                }
            } else {
                break;
            }
        }
        ++k;
        v[static_cast<std::size_t>(k)] = q;
        z[static_cast<std::size_t>(k)] = s;
        z[static_cast<std::size_t>(k + 1)] = std::numeric_limits<float>::infinity();
    }

    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[static_cast<std::size_t>(k + 1)] < static_cast<float>(q)) {
            ++k;
        }
        const int r = v[static_cast<std::size_t>(k)];
        const float dq = static_cast<float>(q - r);
        d[q] = dq * dq + f[r];
    }
}

void edt3d(std::vector<float>& field, int sx, int sy, int sz)
{
    const int max_n = std::max({ sx, sy, sz });
    std::vector<float> f(static_cast<std::size_t>(max_n));
    std::vector<float> d(static_cast<std::size_t>(max_n));
    std::vector<int> v(static_cast<std::size_t>(max_n));
    std::vector<float> z(static_cast<std::size_t>(max_n + 1));

    const auto lin = [sx, sy](int x, int y, int zc) -> std::size_t {
        return (static_cast<std::size_t>(zc) * static_cast<std::size_t>(sy)
                   + static_cast<std::size_t>(y))
            * static_cast<std::size_t>(sx)
            + static_cast<std::size_t>(x);
    };

    // Transform along X
    for (int zc = 0; zc < sz; ++zc) {
        for (int y = 0; y < sy; ++y) {
            float* row = &field[lin(0, y, zc)];
            for (int x = 0; x < sx; ++x) {
                f[static_cast<std::size_t>(x)] = row[x];
            }
            edt1d(f.data(), d.data(), sx, v, z);
            for (int x = 0; x < sx; ++x) {
                row[x] = d[static_cast<std::size_t>(x)];
            }
        }
    }

    // Transform along Y
    for (int zc = 0; zc < sz; ++zc) {
        for (int x = 0; x < sx; ++x) {
            for (int y = 0; y < sy; ++y) {
                f[static_cast<std::size_t>(y)] = field[lin(x, y, zc)];
            }
            edt1d(f.data(), d.data(), sy, v, z);
            for (int y = 0; y < sy; ++y) {
                field[lin(x, y, zc)] = d[static_cast<std::size_t>(y)];
            }
        }
    }

    // Transform along Z
    for (int y = 0; y < sy; ++y) {
        for (int x = 0; x < sx; ++x) {
            for (int zc = 0; zc < sz; ++zc) {
                f[static_cast<std::size_t>(zc)] = field[lin(x, y, zc)];
            }
            edt1d(f.data(), d.data(), sz, v, z);
            for (int zc = 0; zc < sz; ++zc) {
                field[lin(x, y, zc)] = d[static_cast<std::size_t>(zc)];
            }
        }
    }
}

int wrapMod(int idx, int size)
{
    const int r = idx % size;
    return r < 0 ? r + size : r;
}

} // namespace

LocalOccupancyGrid::LocalOccupancyGrid(LocalOccupancyConfig config)
    : config_(config)
{
    if (config_.resolution_m <= 0.0) {
        config_.resolution_m = 0.10;
    }
    config_.size_x = std::max(4, config_.size_x);
    config_.size_y = std::max(4, config_.size_y);
    config_.size_z = std::max(4, config_.size_z);
    if (config_.max_ray_range_m <= 0.0) {
        config_.max_ray_range_m = 3.5;
    }
    if (config_.esdf_max_dist_m <= 0.0) {
        config_.esdf_max_dist_m = 2.0;
    }
    const std::size_t total = static_cast<std::size_t>(config_.size_x)
        * static_cast<std::size_t>(config_.size_y)
        * static_cast<std::size_t>(config_.size_z);
    log_odds_.assign(total, 0);
    esdf_.assign(total, static_cast<float>(config_.esdf_max_dist_m));
}

void LocalOccupancyGrid::reset()
{
    std::fill(log_odds_.begin(), log_odds_.end(), static_cast<std::int8_t>(0));
    std::fill(esdf_.begin(), esdf_.end(),
        static_cast<float>(config_.esdf_max_dist_m));
    initialized_ = false;
    ox_ = 0;
    oy_ = 0;
    oz_ = 0;
    occupied_count_ = 0;
}

int LocalOccupancyGrid::wrapX(int gx) const { return wrapMod(gx, config_.size_x); }
int LocalOccupancyGrid::wrapY(int gy) const { return wrapMod(gy, config_.size_y); }
int LocalOccupancyGrid::wrapZ(int gz) const { return wrapMod(gz, config_.size_z); }

std::size_t LocalOccupancyGrid::slotIndex(int gx, int gy, int gz) const
{
    const std::size_t lx = static_cast<std::size_t>(wrapX(gx));
    const std::size_t ly = static_cast<std::size_t>(wrapY(gy));
    const std::size_t lz = static_cast<std::size_t>(wrapZ(gz));
    return (lz * static_cast<std::size_t>(config_.size_y) + ly)
        * static_cast<std::size_t>(config_.size_x)
        + lx;
}

bool LocalOccupancyGrid::inBoundsGrid(int gx, int gy, int gz) const
{
    return gx >= ox_ && gx < ox_ + config_.size_x
        && gy >= oy_ && gy < oy_ + config_.size_y
        && gz >= oz_ && gz < oz_ + config_.size_z;
}

Eigen::Vector3i LocalOccupancyGrid::worldToGrid(const Eigen::Vector3d& p_world) const
{
    const double inv = 1.0 / config_.resolution_m;
    return Eigen::Vector3i(
        static_cast<int>(std::floor(p_world.x() * inv)),
        static_cast<int>(std::floor(p_world.y() * inv)),
        static_cast<int>(std::floor(p_world.z() * inv)));
}

void LocalOccupancyGrid::clearXSlice(int gx)
{
    const float max_d = static_cast<float>(config_.esdf_max_dist_m);
    for (int gz = oz_; gz < oz_ + config_.size_z; ++gz) {
        for (int gy = oy_; gy < oy_ + config_.size_y; ++gy) {
            const std::size_t idx = slotIndex(gx, gy, gz);
            if (log_odds_[idx] >= config_.occ_threshold && occupied_count_ > 0) {
                --occupied_count_;
            }
            log_odds_[idx] = 0;
            esdf_[idx] = max_d;
        }
    }
}

void LocalOccupancyGrid::clearYSlice(int gy)
{
    const float max_d = static_cast<float>(config_.esdf_max_dist_m);
    for (int gz = oz_; gz < oz_ + config_.size_z; ++gz) {
        for (int gx = ox_; gx < ox_ + config_.size_x; ++gx) {
            const std::size_t idx = slotIndex(gx, gy, gz);
            if (log_odds_[idx] >= config_.occ_threshold && occupied_count_ > 0) {
                --occupied_count_;
            }
            log_odds_[idx] = 0;
            esdf_[idx] = max_d;
        }
    }
}

void LocalOccupancyGrid::clearZSlice(int gz)
{
    const float max_d = static_cast<float>(config_.esdf_max_dist_m);
    for (int gy = oy_; gy < oy_ + config_.size_y; ++gy) {
        for (int gx = ox_; gx < ox_ + config_.size_x; ++gx) {
            const std::size_t idx = slotIndex(gx, gy, gz);
            if (log_odds_[idx] >= config_.occ_threshold && occupied_count_ > 0) {
                --occupied_count_;
            }
            log_odds_[idx] = 0;
            esdf_[idx] = max_d;
        }
    }
}

void LocalOccupancyGrid::recenter(const Eigen::Vector3d& center_world)
{
    if (!center_world.allFinite()) {
        return;
    }
    const Eigen::Vector3i c = worldToGrid(center_world);
    const int new_ox = c.x() - config_.size_x / 2;
    const int new_oy = c.y() - config_.size_y / 2;
    const int new_oz = c.z() - config_.size_z / 2;

    if (!initialized_) {
        ox_ = new_ox;
        oy_ = new_oy;
        oz_ = new_oz;
        initialized_ = true;
        return;
    }

    const int dx = new_ox - ox_;
    const int dy = new_oy - oy_;
    const int dz = new_oz - oz_;
    if (dx == 0 && dy == 0 && dz == 0) {
        return;
    }
    if (std::abs(dx) >= config_.size_x || std::abs(dy) >= config_.size_y
        || std::abs(dz) >= config_.size_z) {
        std::fill(log_odds_.begin(), log_odds_.end(), static_cast<std::int8_t>(0));
        std::fill(esdf_.begin(), esdf_.end(),
            static_cast<float>(config_.esdf_max_dist_m));
        occupied_count_ = 0;
        ox_ = new_ox;
        oy_ = new_oy;
        oz_ = new_oz;
        return;
    }

    if (dx > 0) {
        for (int gx = ox_; gx < ox_ + dx; ++gx) {
            clearXSlice(gx);
        }
    } else if (dx < 0) {
        for (int gx = ox_ + config_.size_x + dx; gx < ox_ + config_.size_x; ++gx) {
            clearXSlice(gx);
        }
    }
    ox_ = new_ox;

    if (dy > 0) {
        for (int gy = oy_; gy < oy_ + dy; ++gy) {
            clearYSlice(gy);
        }
    } else if (dy < 0) {
        for (int gy = oy_ + config_.size_y + dy; gy < oy_ + config_.size_y; ++gy) {
            clearYSlice(gy);
        }
    }
    oy_ = new_oy;

    if (dz > 0) {
        for (int gz = oz_; gz < oz_ + dz; ++gz) {
            clearZSlice(gz);
        }
    } else if (dz < 0) {
        for (int gz = oz_ + config_.size_z + dz; gz < oz_ + config_.size_z; ++gz) {
            clearZSlice(gz);
        }
    }
    oz_ = new_oz;
}

void LocalOccupancyGrid::applyDelta(int gx, int gy, int gz, int delta)
{
    if (!inBoundsGrid(gx, gy, gz)) {
        return;
    }
    const std::size_t idx = slotIndex(gx, gy, gz);
    const int prev = static_cast<int>(log_odds_[idx]);
    const int next = std::clamp(prev + delta,
        static_cast<int>(config_.log_odds_min),
        static_cast<int>(config_.log_odds_max));
    const bool was_occ = prev >= static_cast<int>(config_.occ_threshold);
    const bool is_occ = next >= static_cast<int>(config_.occ_threshold);
    if (!was_occ && is_occ) {
        ++occupied_count_;
    } else if (was_occ && !is_occ && occupied_count_ > 0) {
        --occupied_count_;
    }
    log_odds_[idx] = static_cast<std::int8_t>(next);
}

void LocalOccupancyGrid::castRay(const Eigen::Vector3d& origin,
    const Eigen::Vector3d& endpoint, bool mark_hit)
{
    if (!origin.allFinite() || !endpoint.allFinite()) {
        return;
    }
    Eigen::Vector3d dir = endpoint - origin;
    double dist = dir.norm();
    if (dist < 1e-4) {
        return;
    }
    bool effective_hit = mark_hit;
    if (dist > config_.max_ray_range_m) {
        dir *= (config_.max_ray_range_m / dist);
        dist = config_.max_ray_range_m;
        effective_hit = false;
    }
    const Eigen::Vector3d clipped_end = origin + dir;
    const Eigen::Vector3i start_g = worldToGrid(origin);
    const Eigen::Vector3i end_g = worldToGrid(clipped_end);

    if (start_g == end_g) {
        if (effective_hit) {
            applyDelta(end_g.x(), end_g.y(), end_g.z(), config_.log_odds_hit);
        }
        return;
    }

    const double res = config_.resolution_m;
    const Eigen::Vector3d ray_unit = dir / dist;

    int x = start_g.x();
    int y = start_g.y();
    int z = start_g.z();

    const int step_x = ray_unit.x() > 0.0 ? 1 : (ray_unit.x() < 0.0 ? -1 : 0);
    const int step_y = ray_unit.y() > 0.0 ? 1 : (ray_unit.y() < 0.0 ? -1 : 0);
    const int step_z = ray_unit.z() > 0.0 ? 1 : (ray_unit.z() < 0.0 ? -1 : 0);

    const double big = std::numeric_limits<double>::infinity();
    const double t_delta_x = step_x != 0 ? res / std::fabs(ray_unit.x()) : big;
    const double t_delta_y = step_y != 0 ? res / std::fabs(ray_unit.y()) : big;
    const double t_delta_z = step_z != 0 ? res / std::fabs(ray_unit.z()) : big;

    double t_max_x = big;
    if (step_x > 0) {
        t_max_x = ((x + 1) * res - origin.x()) / ray_unit.x();
    } else if (step_x < 0) {
        t_max_x = (x * res - origin.x()) / ray_unit.x();
    }
    double t_max_y = big;
    if (step_y > 0) {
        t_max_y = ((y + 1) * res - origin.y()) / ray_unit.y();
    } else if (step_y < 0) {
        t_max_y = (y * res - origin.y()) / ray_unit.y();
    }
    double t_max_z = big;
    if (step_z > 0) {
        t_max_z = ((z + 1) * res - origin.z()) / ray_unit.z();
    } else if (step_z < 0) {
        t_max_z = (z * res - origin.z()) / ray_unit.z();
    }

    const int max_steps = config_.size_x + config_.size_y + config_.size_z + 16;
    for (int step = 0; step < max_steps; ++step) {
        if (x == end_g.x() && y == end_g.y() && z == end_g.z()) {
            break;
        }
        applyDelta(x, y, z, config_.log_odds_miss);

        if (t_max_x <= t_max_y && t_max_x <= t_max_z) {
            x += step_x;
            t_max_x += t_delta_x;
        } else if (t_max_y <= t_max_z) {
            y += step_y;
            t_max_y += t_delta_y;
        } else {
            z += step_z;
            t_max_z += t_delta_z;
        }
    }

    if (effective_hit) {
        applyDelta(end_g.x(), end_g.y(), end_g.z(), config_.log_odds_hit);
    } else {
        applyDelta(end_g.x(), end_g.y(), end_g.z(), config_.log_odds_miss);
    }
}

void LocalOccupancyGrid::integrateScan(
    const Eigen::Vector3d& sensor_origin_world,
    const std::vector<Eigen::Vector3d>& hit_points_world,
    const std::vector<Eigen::Vector3d>& free_endpoints_world)
{
    if (!sensor_origin_world.allFinite()) {
        return;
    }
    recenter(sensor_origin_world);
    for (const auto& p : free_endpoints_world) {
        castRay(sensor_origin_world, p, false);
    }
    for (const auto& p : hit_points_world) {
        castRay(sensor_origin_world, p, true);
    }
}

void LocalOccupancyGrid::decay(int step)
{
    if (step <= 0 || !initialized_) {
        return;
    }
    const int thr = static_cast<int>(config_.occ_threshold);
    for (auto& lo : log_odds_) {
        if (lo > 0) {
            const int prev = static_cast<int>(lo);
            const int next = std::max(0, prev - step);
            if (prev >= thr && next < thr && occupied_count_ > 0) {
                --occupied_count_;
            }
            lo = static_cast<std::int8_t>(next);
        }
    }
}

void LocalOccupancyGrid::updateEsdf()
{
    const float max_d = static_cast<float>(config_.esdf_max_dist_m);
    if (occupied_count_ == 0 || !initialized_) {
        std::fill(esdf_.begin(), esdf_.end(), max_d);
        return;
    }

    const int sx = config_.size_x;
    const int sy = config_.size_y;
    const int sz = config_.size_z;
    const std::size_t total = static_cast<std::size_t>(sx)
        * static_cast<std::size_t>(sy) * static_cast<std::size_t>(sz);

    std::vector<float> pos_sq(total, kInf);
    std::vector<float> neg_sq(total, kInf);

    bool any_free = false;
    for (int z = 0; z < sz; ++z) {
        for (int y = 0; y < sy; ++y) {
            const std::size_t row_off = (static_cast<std::size_t>(z)
                * static_cast<std::size_t>(sy) + static_cast<std::size_t>(y))
                * static_cast<std::size_t>(sx);
            for (int x = 0; x < sx; ++x) {
                const bool occ = log_odds_[slotIndex(ox_ + x, oy_ + y, oz_ + z)]
                    >= config_.occ_threshold;
                if (occ) {
                    pos_sq[row_off + static_cast<std::size_t>(x)] = 0.0f;
                } else {
                    neg_sq[row_off + static_cast<std::size_t>(x)] = 0.0f;
                    any_free = true;
                }
            }
        }
    }

    edt3d(pos_sq, sx, sy, sz);
    if (any_free) {
        edt3d(neg_sq, sx, sy, sz);
    }

    const float res = static_cast<float>(config_.resolution_m);
    for (int z = 0; z < sz; ++z) {
        for (int y = 0; y < sy; ++y) {
            const std::size_t row_off = (static_cast<std::size_t>(z)
                * static_cast<std::size_t>(sy) + static_cast<std::size_t>(y))
                * static_cast<std::size_t>(sx);
            for (int x = 0; x < sx; ++x) {
                const std::size_t li = row_off + static_cast<std::size_t>(x);
                const std::size_t si = slotIndex(ox_ + x, oy_ + y, oz_ + z);
                if (log_odds_[si] >= config_.occ_threshold) {
                    const float d_in = any_free
                        ? -std::sqrt(std::max(0.0f, neg_sq[li])) * res
                        : -max_d;
                    esdf_[si] = std::max(-max_d, d_in);
                } else {
                    const float d_out = std::sqrt(std::max(0.0f, pos_sq[li])) * res;
                    esdf_[si] = std::min(max_d, d_out);
                }
            }
        }
    }
}

bool LocalOccupancyGrid::inBounds(const Eigen::Vector3d& p_world) const
{
    if (!initialized_ || !p_world.allFinite()) {
        return false;
    }
    const Eigen::Vector3i g = worldToGrid(p_world);
    return inBoundsGrid(g.x(), g.y(), g.z());
}

bool LocalOccupancyGrid::isOccupied(const Eigen::Vector3d& p_world) const
{
    if (!inBounds(p_world)) {
        return false;
    }
    const Eigen::Vector3i g = worldToGrid(p_world);
    return log_odds_[slotIndex(g.x(), g.y(), g.z())] >= config_.occ_threshold;
}

double LocalOccupancyGrid::distance(const Eigen::Vector3d& p_world,
    Eigen::Vector3d* grad_out) const
{
    if (!initialized_ || !p_world.allFinite()) {
        if (grad_out != nullptr) {
            grad_out->setZero();
        }
        return config_.esdf_max_dist_m;
    }

    const double inv_res = 1.0 / config_.resolution_m;
    const double cx = p_world.x() * inv_res - 0.5;
    const double cy = p_world.y() * inv_res - 0.5;
    const double cz = p_world.z() * inv_res - 0.5;

    if (cx < ox_ - 0.5 || cx > ox_ + config_.size_x - 0.5
        || cy < oy_ - 0.5 || cy > oy_ + config_.size_y - 0.5
        || cz < oz_ - 0.5 || cz > oz_ + config_.size_z - 0.5) {
        if (grad_out != nullptr) {
            grad_out->setZero();
        }
        return config_.esdf_max_dist_m;
    }

    const double x_cl = std::clamp(cx,
        static_cast<double>(ox_), static_cast<double>(ox_ + config_.size_x - 1) - 1e-4);
    const double y_cl = std::clamp(cy,
        static_cast<double>(oy_), static_cast<double>(oy_ + config_.size_y - 1) - 1e-4);
    const double z_cl = std::clamp(cz,
        static_cast<double>(oz_), static_cast<double>(oz_ + config_.size_z - 1) - 1e-4);

    const int x0 = static_cast<int>(std::floor(x_cl));
    const int y0 = static_cast<int>(std::floor(y_cl));
    const int z0 = static_cast<int>(std::floor(z_cl));
    const double fx = x_cl - x0;
    const double fy = y_cl - y0;
    const double fz = z_cl - z0;

    const double c000 = esdf_[slotIndex(x0, y0, z0)];
    const double c100 = esdf_[slotIndex(x0 + 1, y0, z0)];
    const double c010 = esdf_[slotIndex(x0, y0 + 1, z0)];
    const double c110 = esdf_[slotIndex(x0 + 1, y0 + 1, z0)];
    const double c001 = esdf_[slotIndex(x0, y0, z0 + 1)];
    const double c101 = esdf_[slotIndex(x0 + 1, y0, z0 + 1)];
    const double c011 = esdf_[slotIndex(x0, y0 + 1, z0 + 1)];
    const double c111 = esdf_[slotIndex(x0 + 1, y0 + 1, z0 + 1)];

    const double c00 = c000 + (c100 - c000) * fx;
    const double c10 = c010 + (c110 - c010) * fx;
    const double c01 = c001 + (c101 - c001) * fx;
    const double c11 = c011 + (c111 - c011) * fx;

    const double c0 = c00 + (c10 - c00) * fy;
    const double c1 = c01 + (c11 - c01) * fy;

    if (grad_out != nullptr) {
        const double ddx = ((c100 - c000) * (1.0 - fy) + (c110 - c010) * fy) * (1.0 - fz)
            + ((c101 - c001) * (1.0 - fy) + (c111 - c011) * fy) * fz;
        const double ddy = (c10 - c00) * (1.0 - fz) + (c11 - c01) * fz;
        const double ddz = c1 - c0;
        *grad_out = Eigen::Vector3d(ddx, ddy, ddz) * inv_res;
    }

    return c0 + (c1 - c0) * fz;
}

double LocalOccupancyGrid::minClearanceAlongSegment(const Eigen::Vector3d& a,
    const Eigen::Vector3d& b, double step_m) const
{
    if (!a.allFinite() || !b.allFinite()) {
        return config_.esdf_max_dist_m;
    }
    const double step = std::max(0.01, step_m);
    const double len = (b - a).norm();
    const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
    double min_d = config_.esdf_max_dist_m;
    for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        min_d = std::min(min_d, distance(a + t * (b - a), nullptr));
    }
    return min_d;
}

std::vector<Eigen::Vector3i> LocalOccupancyGrid::occupiedGridCoords(
    std::size_t max_voxels) const
{
    std::vector<Eigen::Vector3i> out;
    if (!initialized_ || occupied_count_ == 0 || max_voxels == 0) {
        return out;
    }
    out.reserve(std::min(occupied_count_, max_voxels));
    const std::size_t stride = (occupied_count_ > max_voxels)
        ? (occupied_count_ + max_voxels - 1) / max_voxels
        : 1;
    std::size_t seen = 0;
    for (int gz = oz_; gz < oz_ + config_.size_z; ++gz) {
        for (int gy = oy_; gy < oy_ + config_.size_y; ++gy) {
            for (int gx = ox_; gx < ox_ + config_.size_x; ++gx) {
                if (log_odds_[slotIndex(gx, gy, gz)] >= config_.occ_threshold) {
                    if ((seen % stride) == 0 && out.size() < max_voxels) {
                        out.emplace_back(gx, gy, gz);
                    }
                    ++seen;
                }
            }
        }
    }
    return out;
}

} // namespace flyrat::mapping
