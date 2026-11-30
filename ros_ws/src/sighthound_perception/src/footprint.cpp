/**
 * @file footprint.cpp
 * @brief Rotated rectangles on the floor: containment, overlap, stretching and the keepout grid.
 */

#include "sighthound_perception/footprint.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace sighthound_perception
{
namespace
{

using Corners = std::array<std::array<double, 2>, 4>;

/// A rectangle's corners, map, m.
Corners corners(const Footprint & r)
{
    const double c = std::cos(r.yaw);
    const double s = std::sin(r.yaw);
    Corners out{};
    const Corners signs{{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}};
    for (std::size_t k = 0; k < 4; ++k)
    {
        const double a = signs.at(k)[0] * r.length / 2.0;
        const double b = signs.at(k)[1] * r.width / 2.0;
        out.at(k) = {r.x + (a * c) - (b * s), r.y + (a * s) + (b * c)};
    }
    return out;
}

/// Whether the rectangles' corners, projected on an axis, leave a gap between them.
bool separated(const Corners & a, const Corners & b, double ax, double ay)
{
    const auto span = [ax, ay](const Corners & pts) {
        double low = (pts[0][0] * ax) + (pts[0][1] * ay);
        double high = low;
        for (const auto & p : pts)
        {
            const double v = (p[0] * ax) + (p[1] * ay);
            low = std::min(low, v);
            high = std::max(high, v);
        }
        return std::array<double, 2>{low, high};
    };
    const auto [a_low, a_high] = span(a);
    const auto [b_low, b_high] = span(b);
    return a_high < b_low || b_high < a_low;
}

}  // namespace

bool contains(const Footprint & rect, double x, double y)
{
    const double dx = x - rect.x;
    const double dy = y - rect.y;
    const double c = std::cos(rect.yaw);
    const double s = std::sin(rect.yaw);
    return std::abs((dx * c) + (dy * s)) <= rect.length / 2.0
           && std::abs((-dx * s) + (dy * c)) <= rect.width / 2.0;
}

bool overlaps(const Footprint & a, const Footprint & b)
{
    const auto ca = corners(a);
    const auto cb = corners(b);
    // Overlapping unless one of the four edge directions separates them.
    const std::array<double, 2> yaws{a.yaw, b.yaw};
    return std::ranges::none_of(yaws, [&ca, &cb](double yaw) {
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        return separated(ca, cb, c, s) || separated(ca, cb, -s, c);
    });
}

Footprint stretchAlong(const Footprint & fit, const Footprint & other)
{
    const double c = std::cos(fit.yaw);
    const double s = std::sin(fit.yaw);
    const double oc = std::cos(other.yaw);
    const double os = std::sin(other.yaw);
    double low = -fit.length / 2.0;
    double high = fit.length / 2.0;
    for (const double a : {-other.length / 2.0, other.length / 2.0})
    {
        for (const double b : {-other.width / 2.0, other.width / 2.0})
        {
            // The other box's corner, along the fit's long side from the fit's centre.
            const double along = ((other.x + (a * oc) - (b * os) - fit.x) * c)
                                 + ((other.y + (a * os) + (b * oc) - fit.y) * s);
            low = std::min(low, along);
            high = std::max(high, along);
        }
    }
    Footprint out = fit;
    const double mid = (low + high) / 2.0;
    out.x += mid * c;
    out.y += mid * s;
    out.length = high - low;
    return out;
}

double edgeDistance(const Footprint & footprint, double bearing)
{
    const double along = std::abs(std::cos(bearing));
    const double across = std::abs(std::sin(bearing));
    const double to_end = along > 1e-9 ? footprint.length / 2.0 / along : 1e9;
    const double to_side = across > 1e-9 ? footprint.width / 2.0 / across : 1e9;
    return std::min(to_end, to_side);
}

std::vector<std::array<float, 3>> footprintPoints(
    const std::array<double, 2> & centre,
    double yaw_rad,
    double length_m,
    double width_m,
    double spacing_m,
    double z_m)
{
    std::vector<std::array<float, 3>> points;
    const bool sound = std::isfinite(spacing_m) && spacing_m > 0.0 && std::isfinite(length_m)
                       && length_m >= 0.0 && std::isfinite(width_m) && width_m >= 0.0
                       && std::isfinite(centre[0]) && std::isfinite(centre[1])
                       && std::isfinite(yaw_rad);
    if (!sound)
    {
        return points;
    }
    // Steps that land on both edges, so the outline is always covered.
    const double along_steps = std::max(1.0, std::ceil(length_m / spacing_m));
    const double across_steps = std::max(1.0, std::ceil(width_m / spacing_m));
    if ((along_steps + 1.0) * (across_steps + 1.0) > static_cast<double>(kMaxGridPoints))
    {
        return points;
    }
    const auto along = static_cast<int>(along_steps);
    const auto across = static_cast<int>(across_steps);
    const double c = std::cos(yaw_rad);
    const double s = std::sin(yaw_rad);
    points.reserve(static_cast<std::size_t>(along + 1) * static_cast<std::size_t>(across + 1));
    for (int i = 0; i <= along; ++i)
    {
        const double a = (length_m * i / along) - (length_m / 2.0);
        for (int j = 0; j <= across; ++j)
        {
            const double b = (width_m * j / across) - (width_m / 2.0);
            points.push_back(
                {static_cast<float>(centre[0] + (a * c) - (b * s)),
                 static_cast<float>(centre[1] + (a * s) + (b * c)),
                 static_cast<float>(z_m)});
        }
    }
    return points;
}

}  // namespace sighthound_perception
