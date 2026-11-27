/**
 * @file keepout.cpp
 * @brief Keeps a ladder's keepout from trapping the robot where it stands.
 */

#include "sighthound_perception/keepout.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"

namespace sighthound_perception
{
namespace
{

/// A rectangle's corners, map, m.
std::array<std::array<double, 2>, 4> corners(const Footprint & r)
{
    const double c = std::cos(r.yaw);
    const double s = std::sin(r.yaw);
    std::array<std::array<double, 2>, 4> out{};
    const std::array<std::array<double, 2>, 4> signs{{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}};
    for (std::size_t k = 0; k < 4; ++k)
    {
        const double a = signs.at(k)[0] * r.length / 2.0;
        const double b = signs.at(k)[1] * r.width / 2.0;
        out.at(k) = {r.x + (a * c) - (b * s), r.y + (a * s) + (b * c)};
    }
    return out;
}

/// Whether the rectangles' corners, projected on an axis, leave a gap between them.
bool separated(
    const std::array<std::array<double, 2>, 4> & a,
    const std::array<std::array<double, 2>, 4> & b,
    double ax,
    double ay)
{
    const auto span = [ax, ay](const std::array<std::array<double, 2>, 4> & pts) {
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

std::vector<std::array<float, 3>> KeepoutGuard::filter(
    const std::string & id,
    const Footprint & box,
    std::vector<std::array<float, 3>> points,
    const std::optional<Footprint> & robot)
{
    auto exempt = exempt_.find(id);
    if (robot)
    {
        const bool on_robot = overlaps(box, *robot);
        if (exempt != exempt_.end() && !on_robot)
        {
            exempt_.erase(exempt);  // The robot has left the box.
            exempt = exempt_.end();
        }
        if (exempt == exempt_.end() && on_robot)
        {
            // The box came onto the robot, rather than the robot walking into it.
            const auto last = last_box_.find(id);
            if (last == last_box_.end() || !overlaps(last->second, *robot))
            {
                exempt = exempt_.emplace(id, *robot).first;
            }
        }
    }
    last_box_[id] = box;
    if (exempt != exempt_.end())
    {
        const Footprint & zone = exempt->second;
        std::erase_if(
            points, [&zone](const std::array<float, 3> & p) { return contains(zone, p[0], p[1]); });
    }
    return points;
}

void KeepoutGuard::keepOnly(const std::vector<std::string> & ids)
{
    const auto gone = [&ids](const auto & entry) {
        return std::find(ids.begin(), ids.end(), entry.first) == ids.end();
    };
    std::erase_if(last_box_, gone);
    std::erase_if(exempt_, gone);
}

}  // namespace sighthound_perception
