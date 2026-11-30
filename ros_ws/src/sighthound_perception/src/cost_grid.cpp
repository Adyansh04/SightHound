/**
 * @file cost_grid.cpp
 * @brief Costmap checks of a station: its footprint, room to turn and sight lines.
 */

#include "sighthound_perception/cost_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/station.hpp"

namespace sighthound_perception
{
namespace
{

constexpr int kLethal = 100;  // nav_msgs/OccupancyGrid's lethal cost

/// The cell's cost, or none off the map.
std::optional<std::int8_t> costAt(const CostGrid & grid, double x, double y)
{
    const auto column = static_cast<long>(std::floor((x - grid.origin_x) / grid.resolution_m));
    const auto row = static_cast<long>(std::floor((y - grid.origin_y) / grid.resolution_m));
    if (column < 0 || row < 0 || column >= grid.width || row >= grid.height)
    {
        return std::nullopt;
    }
    const auto index = static_cast<std::size_t>((row * grid.width) + column);
    return index < grid.data.size() ? std::optional(grid.data[index]) : std::nullopt;
}

}  // namespace

/// A cell's column and row, or none off the map.
std::optional<std::array<long, 2>> cellOf(
    double origin_x,
    double origin_y,
    double resolution_m,
    int width,
    int height,
    double x,
    double y)
{
    const auto column = static_cast<long>(std::floor((x - origin_x) / resolution_m));
    const auto row = static_cast<long>(std::floor((y - origin_y) / resolution_m));
    if (column < 0 || row < 0 || column >= width || row >= height)
    {
        return std::nullopt;
    }
    return std::array{column, row};
}

bool freeFootprint(
    const CostGrid & grid,
    const Station & station,
    double length_m,
    double width_m,
    int max_cost,
    bool unknown_is_free)
{
    if (grid.resolution_m <= 0.0)
    {
        return false;
    }
    // Samples at half a cell, so no cell under the footprint is missed.
    const double step = grid.resolution_m / 2.0;
    const auto along = static_cast<int>(std::ceil(length_m / step));
    const auto across = static_cast<int>(std::ceil(width_m / step));
    const double c = std::cos(station.yaw);
    const double s = std::sin(station.yaw);
    for (int i = 0; i <= along; ++i)
    {
        const double a = (length_m * i / along) - (length_m / 2.0);
        for (int j = 0; j <= across; ++j)
        {
            const double b = (width_m * j / across) - (width_m / 2.0);
            const auto cost =
                costAt(grid, station.x + (a * c) - (b * s), station.y + (a * s) + (b * c));
            if (!cost || *cost > max_cost || (*cost < 0 && !unknown_is_free))
            {
                return false;
            }
        }
    }
    return true;
}

bool roomToTurn(
    const CostGrid & grid,
    const Station & station,
    double length_m,
    double width_m,
    int max_cost,
    bool unknown_is_free)
{
    constexpr int kHeadings = 6;
    Station turned = station;
    for (int k = 0; k < kHeadings; ++k)
    {
        turned.yaw = station.yaw + (std::numbers::pi * k / kHeadings);
        if (!freeFootprint(grid, turned, length_m, width_m, max_cost, unknown_is_free))
        {
            return false;
        }
    }
    return true;
}

bool clearLine(
    const CostGrid & grid,
    const std::array<double, 2> & from,
    const std::array<double, 2> & to,
    int max_cost)
{
    if (grid.resolution_m <= 0.0)
    {
        return false;
    }
    const double length = std::hypot(to[0] - from[0], to[1] - from[1]);
    const auto steps = static_cast<int>(std::ceil(length / (grid.resolution_m / 2.0)));
    for (int k = 0; k <= steps; ++k)
    {
        const double t = steps == 0 ? 0.0 : static_cast<double>(k) / steps;
        const auto cost =
            costAt(grid, from[0] + (t * (to[0] - from[0])), from[1] + (t * (to[1] - from[1])));
        if (!cost || *cost > max_cost)
        {
            return false;
        }
    }
    return true;
}

bool viewClear(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    int max_cost)
{
    const double heading = footprint.yaw + station.bearing;
    const double reach = edgeDistance(footprint, station.bearing) + margin_m;
    return clearLine(
        grid,
        {station.x, station.y},
        {footprint.x + (reach * std::cos(heading)), footprint.y + (reach * std::sin(heading))},
        max_cost);
}

bool nearClear(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    double own_m)
{
    const double heading = footprint.yaw + station.bearing;
    const double edge = edgeDistance(footprint, station.bearing);
    const auto out = [&](double m) {
        return std::array<double, 2>{
            footprint.x + ((edge + m) * std::cos(heading)),
            footprint.y + ((edge + m) * std::sin(heading))};
    };
    return clearLine(grid, out(margin_m), out(own_m), kLethal - 1);
}

bool viewClearInFront(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    int max_cost)
{
    const double c = std::cos(footprint.yaw);
    const double s = std::sin(footprint.yaw);
    const double dx = station.x - footprint.x;
    const double dy = station.y - footprint.y;
    // Where the station stands along the ladder, kept on it, and on which side.
    const double along =
        std::clamp((dx * c) + (dy * s), -footprint.length / 2.0, footprint.length / 2.0);
    const double across = (-dx * s) + (dy * c);
    const double out = std::copysign((footprint.width / 2.0) + margin_m, across);
    return clearLine(
        grid,
        {station.x, station.y},
        {footprint.x + (along * c) - (out * s), footprint.y + (along * s) + (out * c)},
        max_cost);
}

}  // namespace sighthound_perception
