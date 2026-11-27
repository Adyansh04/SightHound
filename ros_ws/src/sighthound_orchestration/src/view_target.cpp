/**
 * @file view_target.cpp
 * @brief The point of a ladder a station looks at, and the heading that faces a point.
 */

#include "sighthound_orchestration/view_target.hpp"

#include <array>
#include <cmath>
#include <optional>

namespace sighthound_orchestration
{

std::array<double, 2> pointAlong(
    const LadderAxis & axis, double along_m, double station_x_m, double station_y_m)
{
    const double ax = std::cos(axis.yaw_rad);
    const double ay = std::sin(axis.yaw_rad);
    const std::array<double, 2> plus{axis.x_m + (along_m * ax), axis.y_m + (along_m * ay)};
    const std::array<double, 2> minus{axis.x_m - (along_m * ax), axis.y_m - (along_m * ay)};
    const auto distance = [&](const std::array<double, 2> & p) {
        return std::hypot(p[0] - station_x_m, p[1] - station_y_m);
    };
    return distance(plus) <= distance(minus) ? plus : minus;
}

std::optional<double> headingTo(
    double from_x_m, double from_y_m, double to_x_m, double to_y_m, double min_m)
{
    const double dx = to_x_m - from_x_m;
    const double dy = to_y_m - from_y_m;
    const double distance = std::hypot(dx, dy);
    if (!std::isfinite(distance) || distance < min_m)
    {
        return std::nullopt;
    }
    return std::atan2(dy, dx);
}

}  // namespace sighthound_orchestration
