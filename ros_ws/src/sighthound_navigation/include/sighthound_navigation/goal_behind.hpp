#pragma once

#include <optional>

namespace sighthound_navigation
{

/**
 * @brief A pose in the plane.
 */
struct Pose2
{
    /**
     * @brief Position along x, in metres.
     */
    double x_m = 0.0;

    /**
     * @brief Position along y, in metres.
     */
    double y_m = 0.0;

    /**
     * @brief Heading, in radians.
     */
    double yaw_rad = 0.0;
};

/**
 * @brief When a goal lies close behind the robot.
 */
struct BehindLimits
{
    /**
     * @brief Goals further than this are walked to, in metres.
     */
    double max_distance_m = 1.2;

    /**
     * @brief Goals nearer than this need no backing, in metres.
     */
    double min_distance_m = 0.25;

    /**
     * @brief How far off the heading, either side, a goal must lie to count as behind, in
     *        radians; more than pi / 2.
     */
    double min_bearing_rad = 2.0;
};

/**
 * @brief How far the robot backs straight towards a goal close behind it.
 *
 * @param[in] robot The robot's pose.
 * @param[in] goal_x_m The goal's x, in the frame of @p robot, in metres.
 * @param[in] goal_y_m The goal's y, in the frame of @p robot, in metres.
 * @param[in] limits What counts as close behind.
 *
 * @return The distance to back along the heading, in metres and positive: the goal's distance
 *         along the heading's line; nullopt when the goal is not close behind, the limits are
 *         invalid, or an input is not finite.
 */
[[nodiscard]] std::optional<double> backDistance(
    const Pose2 & robot, double goal_x_m, double goal_y_m, const BehindLimits & limits);

/**
 * @brief Whether a goal lies within a distance of the robot.
 *
 * @param[in] robot The robot's pose.
 * @param[in] goal_x_m The goal's x, in the frame of @p robot, in metres.
 * @param[in] goal_y_m The goal's y, in the frame of @p robot, in metres.
 * @param[in] max_distance_m The distance, in metres, up to and including which the goal is near.
 *
 * @return True when the goal is within @p max_distance_m; false when it is further or an input is
 *         not finite.
 */
[[nodiscard]] bool goalWithin(
    const Pose2 & robot, double goal_x_m, double goal_y_m, double max_distance_m);

}  // namespace sighthound_navigation
