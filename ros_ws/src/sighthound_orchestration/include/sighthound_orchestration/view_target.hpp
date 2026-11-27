#ifndef SIGHTHOUND_ORCHESTRATION_VIEW_TARGET_HPP
#define SIGHTHOUND_ORCHESTRATION_VIEW_TARGET_HPP

/**
 * @file view_target.hpp
 * @brief The point of a ladder a station looks at, and the heading that faces a point. No ROS.
 */

#include <array>
#include <optional>

namespace sighthound_orchestration
{

/**
 * @brief A ladder's footprint as a line: its centre and the heading of its long side.
 */
struct LadderAxis
{
    double x_m = 0.0;
    double y_m = 0.0;
    double yaw_rad = 0.0;
};

/**
 * @brief The point of a ladder a station looks at: `along_m` along its long side from its centre,
 * on whichever end the station stands beside (a fit may turn the side's heading by half a turn).
 *
 * @param axis The ladder.
 * @param along_m How far along the long side from the centre, m; 0 for the centre.
 * @param station_x_m Where the station stands, m.
 * @param station_y_m Where the station stands, m.
 * @return The point, x and y in metres.
 */
std::array<double, 2> pointAlong(
    const LadderAxis & axis, double along_m, double station_x_m, double station_y_m);

/**
 * @brief The heading from one point towards another.
 *
 * @param from_x_m Start, m.
 * @param from_y_m Start, m.
 * @param to_x_m End, m.
 * @param to_y_m End, m.
 * @param min_m Nearer than this the heading is too unsteady to turn to, m.
 * @return The heading, rad, or nullopt when the points are nearer than `min_m` or not finite.
 */
std::optional<double> headingTo(
    double from_x_m, double from_y_m, double to_x_m, double to_y_m, double min_m);

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_VIEW_TARGET_HPP
