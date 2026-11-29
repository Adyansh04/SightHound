#include "sighthound_navigation/goal_behind.hpp"

#include <cmath>
#include <numbers>
#include <optional>

namespace sighthound_navigation
{

std::optional<double> backDistance(
    const Pose2 & robot, double goal_x_m, double goal_y_m, const BehindLimits & limits)
{
    // A bearing up to pi / 2 is beside or ahead: there is nothing to back towards.
    if (!(limits.min_bearing_rad > std::numbers::pi / 2.0)
        || !(limits.min_distance_m < limits.max_distance_m))
    {
        return std::nullopt;
    }
    const double dx = goal_x_m - robot.x_m;
    const double dy = goal_y_m - robot.y_m;
    const double distance = std::hypot(dx, dy);
    if (!std::isfinite(distance) || !std::isfinite(robot.yaw_rad)
        || distance < limits.min_distance_m || distance > limits.max_distance_m)
    {
        return std::nullopt;
    }
    const double bearing =
        std::remainder(std::atan2(dy, dx) - robot.yaw_rad, 2.0 * std::numbers::pi);
    if (std::abs(bearing) < limits.min_bearing_rad)
    {
        return std::nullopt;
    }
    return -distance * std::cos(bearing);
}

bool goalWithin(const Pose2 & robot, double goal_x_m, double goal_y_m, double max_distance_m)
{
    const double distance = std::hypot(goal_x_m - robot.x_m, goal_y_m - robot.y_m);
    return std::isfinite(distance) && distance <= max_distance_m;
}

}  // namespace sighthound_navigation
