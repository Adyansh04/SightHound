/**
 * @file reach.cpp
 * @brief The walk from the robot to every cell of a costmap.
 */

#include "sighthound_perception/reach.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>
#include <queue>
#include <utility>
#include <vector>

#include "sighthound_perception/cost_grid.hpp"

namespace sighthound_perception
{
namespace
{

constexpr int kLethal = 100;  // nav_msgs/OccupancyGrid's lethal cost

using Open = std::pair<float, std::size_t>;  // the walk so far, the cell
using OpenQueue = std::priority_queue<Open, std::vector<Open>, std::greater<>>;

/// Starts a walk from every cell within @p radius_m of @p start that holds no obstacle.
void seedWalks(
    const CostGrid & grid,
    const std::array<long, 2> & start,
    double radius_m,
    std::vector<float> & walk_m,
    OpenQueue & open)
{
    const auto [start_column, start_row] = start;
    const auto span = static_cast<long>(std::ceil(std::max(radius_m, 0.0) / grid.resolution_m));
    const long last_row = std::min(start_row + span, long{grid.height} - 1);
    const long last_column = std::min(start_column + span, long{grid.width} - 1);
    for (long r = std::max(start_row - span, 0L); r <= last_row; ++r)
    {
        for (long c = std::max(start_column - span, 0L); c <= last_column; ++c)
        {
            const double off_m =
                std::hypot(
                    static_cast<double>(c - start_column), static_cast<double>(r - start_row))
                * grid.resolution_m;
            const auto cell = static_cast<std::size_t>((r * grid.width) + c);
            if (off_m <= radius_m + 1e-9 && grid.data[cell] < kLethal)
            {
                walk_m[cell] = static_cast<float>(off_m);
                open.emplace(static_cast<float>(off_m), cell);
            }
        }
    }
}

}  // namespace

double Reach::to(double x, double y, double tolerance_m) const
{
    const auto cell = cellOf(origin_x, origin_y, resolution_m, width, height, x, y);
    if (!cell)
    {
        return -1.0;
    }
    const auto [column, row] = *cell;
    const auto span = static_cast<long>(std::ceil(std::max(tolerance_m, 0.0) / resolution_m));
    double best = -1.0;
    for (long r = std::max(row - span, 0L); r <= std::min(row + span, long{height} - 1); ++r)
    {
        for (long c = std::max(column - span, 0L); c <= std::min(column + span, long{width} - 1);
             ++c)
        {
            const double off_m =
                std::hypot(static_cast<double>(c - column), static_cast<double>(r - row))
                * resolution_m;
            const auto index = static_cast<std::size_t>((r * width) + c);
            if (off_m > tolerance_m + 1e-9 || index >= walk_m.size() || walk_m[index] < 0.0F)
            {
                continue;
            }
            if (best < 0.0 || walk_m[index] < best)
            {
                best = walk_m[index];
            }
        }
    }
    return best;
}

Reach reachFrom(
    const CostGrid & grid,
    const std::array<double, 2> & robot,
    int max_cost,
    bool unknown_is_free,
    double start_radius_m)
{
    Reach reach{
        .origin_x = grid.origin_x,
        .origin_y = grid.origin_y,
        .resolution_m = grid.resolution_m,
        .width = grid.width,
        .height = grid.height,
        .walk_m = {}};
    const std::size_t cells = static_cast<std::size_t>(std::max(grid.width, 0))
                              * static_cast<std::size_t>(std::max(grid.height, 0));
    reach.walk_m.assign(cells, -1.0F);
    const auto start = cellOf(
        grid.origin_x,
        grid.origin_y,
        grid.resolution_m,
        grid.width,
        grid.height,
        robot[0],
        robot[1]);
    if (cells == 0 || grid.data.size() < cells || !start)
    {
        return reach;
    }
    const long width = grid.width;
    const auto index = [width](long column, long row) {
        return static_cast<std::size_t>((row * width) + column);
    };
    OpenQueue open;
    seedWalks(grid, *start, start_radius_m, reach.walk_m, open);
    const auto passable = [&grid, max_cost, unknown_is_free](std::size_t cell) {
        return grid.data[cell] < 0 ? unknown_is_free : grid.data[cell] <= max_cost;
    };
    constexpr std::array<std::array<long, 2>, 8> kSteps{
        {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};
    const auto straight = static_cast<float>(grid.resolution_m);
    const auto diagonal = static_cast<float>(grid.resolution_m * std::numbers::sqrt2);
    while (!open.empty())
    {
        const auto [walk, cell] = open.top();
        open.pop();
        if (walk > reach.walk_m[cell])
        {
            continue;  // a shorter walk reached it since
        }
        const auto column = static_cast<long>(cell % static_cast<std::size_t>(width));
        const auto row = static_cast<long>(cell / static_cast<std::size_t>(width));
        for (const auto & [dc, dr] : kSteps)
        {
            const long c = column + dc;
            const long r = row + dr;
            if (c < 0 || r < 0 || c >= width || r >= grid.height || !passable(index(c, r)))
            {
                continue;
            }
            const float next = walk + ((dc != 0 && dr != 0) ? diagonal : straight);
            float & known = reach.walk_m[index(c, r)];
            if (known < 0.0F || next < known)
            {
                known = next;
                open.emplace(next, index(c, r));
            }
        }
    }
    return reach;
}

}  // namespace sighthound_perception
