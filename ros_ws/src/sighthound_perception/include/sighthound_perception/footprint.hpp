/**
 * @file footprint.hpp
 * @brief A rotated rectangle on the floor: a ladder's footprint, a keepout box, the robot.
 */

#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace sighthound_perception
{

/// A rotated rectangle on the floor: the ladder's footprint.
struct Footprint
{
    double x = 0.0;       ///< Centre, map, m.
    double y = 0.0;       ///< Centre, map, m.
    double length = 0.0;  ///< Long side, m.
    double width = 0.0;   ///< Short side, m.
    double yaw = 0.0;     ///< Heading of the long side, rad, in (-pi, pi].
};

/**
 * @brief Whether a rotated rectangle on the floor holds a point.
 * @param[in] rect The rectangle.
 * @param[in] x    The point, map, m.
 * @param[in] y    The point, map, m.
 * @return True inside or on its edge.
 */
[[nodiscard]] bool contains(const Footprint & rect, double x, double y);

/**
 * @brief Whether two rotated rectangles on the floor overlap (separating axes).
 * @param[in] a One rectangle.
 * @param[in] b The other.
 * @return True when they share any area or touch.
 */
[[nodiscard]] bool overlaps(const Footprint & a, const Footprint & b);

/**
 * @brief A footprint stretched along its long side to cover another box's reach along that side.
 * @details For the keepout of a ladder whose fit has not converged: the first views may miss a
 *          long lying ladder's ends, never its sides, so the footprint keeps its width and heading
 *          and takes the other box's extent along its length.
 *
 * @param[in] fit   The footprint to stretch.
 * @param[in] other The other box (the world model's, of any heading).
 * @return The footprint, longer at either end where @p other reaches further along its long side.
 */
[[nodiscard]] Footprint stretchAlong(const Footprint & fit, const Footprint & other);

/**
 * @brief From a footprint's centre to its edge along a bearing from its long side.
 * @param[in] footprint The rectangle.
 * @param[in] bearing   Direction from the centre, against the long side, rad.
 * @return The distance, m.
 */
[[nodiscard]] double edgeDistance(const Footprint & footprint, double bearing);

/**
 * @brief Points on a grid covering a rotated rectangle on the floor, raised to a height.
 * @details Fed to a costmap source, they mark a footprint too low for the costmaps' own marking
 *          band, such as a lying ladder's.
 *
 * @param[in] centre    The footprint's centre in the map, m.
 * @param[in] yaw_rad   Its long side's heading, rad.
 * @param[in] length_m  Its long side, m.
 * @param[in] width_m   Its short side, m.
 * @param[in] spacing_m Grid spacing, m.
 * @param[in] z_m       Height to put the points at, m.
 * @return Points on a grid over the footprint, its edges included; none for a spacing that is not
 *         positive, a negative or non-finite side, or a grid of more than kMaxGridPoints points.
 */
[[nodiscard]] std::vector<std::array<float, 3>> footprintPoints(
    const std::array<double, 2> & centre,
    double yaw_rad,
    double length_m,
    double width_m,
    double spacing_m,
    double z_m);

/// The most points footprintPoints() makes: a box of 100 m x 100 m at the default 0.1 m.
inline constexpr std::size_t kMaxGridPoints = 1'000'000;

}  // namespace sighthound_perception
