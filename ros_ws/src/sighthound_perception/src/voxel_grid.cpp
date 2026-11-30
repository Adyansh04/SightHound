/**
 * @file voxel_grid.cpp
 * @brief Voxel grids over a point set.
 */

#include "sighthound_perception/voxel_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "sighthound_perception/geometry.hpp"

namespace sighthound_perception
{

/// The points' box: its lowest and highest corner, m.
std::pair<Vec3, Vec3> boundsOf(std::span<const Point3> points)
{
    Vec3 lo{
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::max()};
    Vec3 hi{-lo[0], -lo[1], -lo[2]};
    for (const Point3 & p : points)
    {
        const Vec3 v = vec(p);
        for (std::size_t k = 0; k < 3; ++k)
        {
            lo[k] = std::min(lo[k], v[k]);
            hi[k] = std::max(hi[k], v[k]);
        }
    }
    return {lo, hi};
}

NearestGrid::NearestGrid(std::span<const Point3> points, double voxel_m, double reach_m)
    : voxel_m_(voxel_m)
{
    if (points.empty())
    {
        return;
    }
    const auto [lo, hi] = boundsOf(points);
    for (std::size_t k = 0; k < 3; ++k)
    {
        origin_[k] = lo[k] - reach_m;
        dims_[k] = static_cast<int>(std::ceil((hi[k] - lo[k] + (2.0 * reach_m)) / voxel_m)) + 1;
    }
    const std::size_t total = static_cast<std::size_t>(dims_[0]) * dims_[1] * dims_[2];
    nearest_.assign(total, -1);
    std::vector<float> best(total, std::numeric_limits<float>::max());
    const int reach = static_cast<int>(std::ceil(reach_m / voxel_m));
    const double reach2 = reach_m * reach_m;
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        const Vec3 p = vec(points[i]);
        const int cx = static_cast<int>(std::floor((p[0] - origin_[0]) / voxel_m));
        const int cy = static_cast<int>(std::floor((p[1] - origin_[1]) / voxel_m));
        const int cz = static_cast<int>(std::floor((p[2] - origin_[2]) / voxel_m));
        for (int dz = -reach; dz <= reach; ++dz)
        {
            for (int dy = -reach; dy <= reach; ++dy)
            {
                for (int dx = -reach; dx <= reach; ++dx)
                {
                    const auto c = cell(cx + dx, cy + dy, cz + dz);
                    if (!c)
                    {
                        continue;
                    }
                    const double ex = origin_[0] + ((cx + dx + 0.5) * voxel_m) - p[0];
                    const double ey = origin_[1] + ((cy + dy + 0.5) * voxel_m) - p[1];
                    const double ez = origin_[2] + ((cz + dz + 0.5) * voxel_m) - p[2];
                    const double d2 = (ex * ex) + (ey * ey) + (ez * ez);
                    if (d2 <= reach2 && d2 < best[*c])
                    {
                        best[*c] = static_cast<float>(d2);
                        nearest_[*c] = static_cast<std::int32_t>(i);
                    }
                }
            }
        }
    }
}

std::optional<std::size_t> NearestGrid::cell(int ix, int iy, int iz) const
{
    if (ix < 0 || iy < 0 || iz < 0 || ix >= dims_[0] || iy >= dims_[1] || iz >= dims_[2])
    {
        return std::nullopt;
    }
    return (static_cast<std::size_t>(iz) * dims_[1] * dims_[0])
           + (static_cast<std::size_t>(iy) * dims_[0]) + static_cast<std::size_t>(ix);
}

std::int32_t NearestGrid::nearest(const Point3 & query) const
{
    const auto c = cell(
        static_cast<int>(std::floor((query.x - origin_[0]) / voxel_m_)),
        static_cast<int>(std::floor((query.y - origin_[1]) / voxel_m_)),
        static_cast<int>(std::floor((query.z - origin_[2]) / voxel_m_)));
    return c ? nearest_[*c] : -1;
}

std::optional<double> NearestGrid::distance(
    const Point3 & query, std::span<const Point3> points) const
{
    const int cx = static_cast<int>(std::floor((query.x - origin_[0]) / voxel_m_));
    const int cy = static_cast<int>(std::floor((query.y - origin_[1]) / voxel_m_));
    const int cz = static_cast<int>(std::floor((query.z - origin_[2]) / voxel_m_));
    std::optional<double> best;
    for (int dz = -1; dz <= 1; ++dz)
    {
        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                const auto c = cell(cx + dx, cy + dy, cz + dz);
                if (!c || nearest_[*c] < 0)
                {
                    continue;
                }
                const double d =
                    separation(vec(query), vec(points[static_cast<std::size_t>(nearest_[*c])]));
                if (!best || d < *best)
                {
                    best = d;
                }
            }
        }
    }
    return best;
}

Occupancy::Occupancy(std::span<const Point3> points, double voxel_m, double cover_m)
    : voxel_m_(voxel_m)
{
    const int reach = static_cast<int>(std::ceil(cover_m / voxel_m));
    const auto [lo, hi] = boundsOf(points);
    for (std::size_t k = 0; k < 3; ++k)
    {
        origin_[k] = lo[k] - ((reach + 1) * voxel_m);
        dims_[k] = static_cast<int>(std::ceil((hi[k] - origin_[k]) / voxel_m)) + reach + 2;
    }
    cells_.assign(static_cast<std::size_t>(dims_[0]) * dims_[1] * dims_[2], 0);
    for (const Point3 & p : points)
    {
        const std::array<int, 3> c = cellOf(vec(p));
        for (int dz = -reach; dz <= reach; ++dz)
        {
            for (int dy = -reach; dy <= reach; ++dy)
            {
                for (int dx = -reach; dx <= reach; ++dx)
                {
                    if (const auto i = index({c[0] + dx, c[1] + dy, c[2] + dz}))
                    {
                        cells_[*i] = 1;
                    }
                }
            }
        }
    }
}

bool Occupancy::covered(const Vec3 & v) const
{
    const auto i = index(cellOf(v));
    return i && cells_[*i] != 0;
}

std::array<int, 3> Occupancy::cellOf(const Vec3 & v) const
{
    return {
        static_cast<int>(std::floor((v[0] - origin_[0]) / voxel_m_)),
        static_cast<int>(std::floor((v[1] - origin_[1]) / voxel_m_)),
        static_cast<int>(std::floor((v[2] - origin_[2]) / voxel_m_))};
}

std::optional<std::size_t> Occupancy::index(const std::array<int, 3> & c) const
{
    if (c[0] < 0 || c[1] < 0 || c[2] < 0 || c[0] >= dims_[0] || c[1] >= dims_[1]
        || c[2] >= dims_[2])
    {
        return std::nullopt;
    }
    return (static_cast<std::size_t>(c[2]) * dims_[1] * dims_[0])
           + (static_cast<std::size_t>(c[1]) * dims_[0]) + static_cast<std::size_t>(c[0]);
}

}  // namespace sighthound_perception
