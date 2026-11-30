/**
 * @file reach.hpp
 * @brief Where the robot can walk to on a costmap.
 */

#pragma once

#include <array>
#include <vector>

#include "sighthound_perception/cost_grid.hpp"

namespace sighthound_perception
{

/// Where the robot can walk from where it stands: the walk to each cell of a costmap.
struct Reach
{
    double origin_x = 0.0;       ///< The first cell's corner, map, m.
    double origin_y = 0.0;       ///< The first cell's corner, map, m.
    double resolution_m = 0.05;  ///< A cell's side, m.
    int width = 0;               ///< Cells along x.
    int height = 0;              ///< Cells along y.
    std::vector<float> walk_m;   ///< Per cell, row-major, the walk there, m; < 0 out of reach.

    /**
     * @brief The shortest walk to a cell within @p tolerance_m of a point.
     * @param[in] x           The point, map, m.
     * @param[in] y           The point, map, m.
     * @param[in] tolerance_m Cells this close count, m; 0 is the point's own cell.
     * @return The walk, m; negative when the robot cannot get there or the point is off the map.
     */
    [[nodiscard]] double to(double x, double y, double tolerance_m) const;
};

/**
 * @brief The walk from the robot to every cell it can get to, as the global planner sees the
 *        costmap: the shortest 8-connected path over cells of at most @p max_cost.
 * @details Every cell within @p start_radius_m of the robot that holds no obstacle starts a walk,
 *          whatever its cost, as the planner starts from where the robot stands: backed against a
 *          wall, the robot is inside the wall's inflation.
 * @param[in] grid            The costmap.
 * @param[in] robot           Where the robot stands, map, m.
 * @param[in] max_cost        The highest cost the robot's centre may cross, 0 to 100 (99 is the
 *                            costmap's inscribed cost, which Nav2's planner does not cross).
 * @param[in] unknown_is_free An unknown cell can be crossed (Nav2's planner with allow_unknown).
 * @param[in] start_radius_m  The cells round the robot a walk starts from, m.
 * @return The walks; every cell out of reach when the robot is off the map.
 */
[[nodiscard]] Reach reachFrom(
    const CostGrid & grid,
    const std::array<double, 2> & robot,
    int max_cost,
    bool unknown_is_free,
    double start_radius_m);

}  // namespace sighthound_perception
