/**
 * @file cost_grid.hpp
 * @brief A costmap and the checks of a station's footprint and sight line on it.
 */

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/station.hpp"

namespace sighthound_perception
{

/// A costmap as nav_msgs/OccupancyGrid holds it: row-major cells, 0 to 100, -1 unknown.
struct CostGrid
{
    double origin_x = 0.0;              ///< The first cell's corner, map, m.
    double origin_y = 0.0;              ///< The first cell's corner, map, m.
    double resolution_m = 0.05;         ///< A cell's side, m.
    int width = 0;                      ///< Cells along x.
    int height = 0;                     ///< Cells along y.
    std::span<const std::int8_t> data;  ///< width x height cells, row-major from origin.
};

/**
 * @brief The column and row of the cell holding a point.
 * @param[in] origin_x     The first cell's corner, map, m.
 * @param[in] origin_y     The first cell's corner, map, m.
 * @param[in] resolution_m A cell's side, m.
 * @param[in] width        Cells along x.
 * @param[in] height       Cells along y.
 * @param[in] x            The point, map, m.
 * @param[in] y            The point, map, m.
 * @return The cell, or none off the map.
 */
[[nodiscard]] std::optional<std::array<long, 2>> cellOf(
    double origin_x,
    double origin_y,
    double resolution_m,
    int width,
    int height,
    double x,
    double y);

/**
 * @brief Whether the robot can stand at a station: no cell under its footprint, a rectangle along
 *        the station's heading, above a cost.
 * @param[in] grid            The costmap.
 * @param[in] station         The station.
 * @param[in] length_m        The footprint along the heading, padding included, m.
 * @param[in] width_m         The footprint across it, padding included, m.
 * @param[in] max_cost        The highest cost allowed, 0 to 100 (100 is lethal).
 * @param[in] unknown_is_free An unknown cell passes (as Nav2's planner with allow_unknown).
 * @return False when a cell is too costly, unknown (unless allowed) or off the map.
 */
[[nodiscard]] bool freeFootprint(
    const CostGrid & grid,
    const Station & station,
    double length_m,
    double width_m,
    int max_cost,
    bool unknown_is_free);

/**
 * @brief Whether the robot can turn on the spot at a station to any heading: freeFootprint() at
 *        every 30 deg of a half turn, after which the rectangle repeats.
 * @details Nav2's spin and its controllers refuse a turn whose footprint touches an obstacle, and
 *          a walk may end at a station with any heading. Between those headings the corners' arcs
 *          bulge 0.02 m past the rectangles, inside a padding of 0.05 m each side.
 * @param[in] grid            The costmap.
 * @param[in] station         The station.
 * @param[in] length_m        The footprint along the heading, padding included, m.
 * @param[in] width_m         The footprint across it, padding included, m.
 * @param[in] max_cost        The highest cost allowed, 0 to 100 (100 is lethal).
 * @param[in] unknown_is_free An unknown cell passes.
 * @return False when the footprint at some heading is not free.
 */
[[nodiscard]] bool roomToTurn(
    const CostGrid & grid,
    const Station & station,
    double length_m,
    double width_m,
    int max_cost,
    bool unknown_is_free);

/**
 * @brief Whether the line between two points crosses no cell above a cost (unknown cells pass:
 *        they block no view).
 * @param[in] grid     The costmap.
 * @param[in] from     One end, map, m.
 * @param[in] to       The other end, map, m.
 * @param[in] max_cost The highest cost allowed, 0 to 100.
 * @return False when a cell on the line costs more or the line leaves the map.
 */
[[nodiscard]] bool clearLine(
    const CostGrid & grid,
    const std::array<double, 2> & from,
    const std::array<double, 2> & to,
    int max_cost);

/**
 * @brief Whether a station's view of a ladder is clear: the line from the station to just outside
 *        the footprint's edge, on the station's bearing, crosses no cell above a cost.
 * @param[in] grid      The costmap.
 * @param[in] footprint The ladder's footprint.
 * @param[in] station   The station.
 * @param[in] margin_m  The line ends this far outside the edge, past the ladder's own inflation, m.
 * @param[in] max_cost  The highest cost allowed, 0 to 100.
 * @return False when something stands between the station and the ladder.
 */
[[nodiscard]] bool viewClear(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    int max_cost);

/**
 * @brief Whether a station's sight line passes no wall close by the ladder: on from where
 *        viewClear() stops to nearer the footprint's edge, the line crosses no lethal cell.
 * @details Nearer the edge than @p own_m lie the ladder's own points; a box no fit has settled
 *          may sit off them by more, so a station failing this is only a last choice.
 * @param[in] grid      The costmap.
 * @param[in] footprint The ladder's footprint.
 * @param[in] station   The station.
 * @param[in] margin_m  Where viewClear()'s line stops, outside the edge, m.
 * @param[in] own_m     Where this line stops, outside the edge, m.
 * @return False when a lethal cell lies on the line between the two.
 */
[[nodiscard]] bool nearClear(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    double own_m);

/**
 * @brief Whether a station's view square onto the part of the ladder in front of it is clear:
 *        the line from the station to just outside the footprint there crosses no cell above a
 *        cost.
 * @param[in] grid      The costmap.
 * @param[in] footprint The ladder's footprint.
 * @param[in] station   The station.
 * @param[in] margin_m  The line ends this far outside the footprint, m.
 * @param[in] max_cost  The highest cost allowed, 0 to 100.
 * @return False when something stands between the station and the ladder.
 */
[[nodiscard]] bool viewClearInFront(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    int max_cost);

}  // namespace sighthound_perception
