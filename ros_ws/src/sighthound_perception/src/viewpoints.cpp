/**
 * @file viewpoints.cpp
 * @brief Candidate stations round a ladder, the costmap checks, and the stations per stance.
 */

#include "sighthound_perception/viewpoints.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numbers>
#include <optional>
#include <queue>
#include <span>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{
namespace
{

constexpr double kQuarterTurn = std::numbers::pi / 2.0;
constexpr int kLethal = 100;  // nav_msgs/OccupancyGrid's lethal cost

double wrapAngle(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

// Within 45 deg of a view's bearing, a candidate beats the best so far by: a sight line clear of
// walls close by, room to turn, then nearer the bearing; of equals the first stays.
bool better(const Station & candidate, const Station * best, double bearing)
{
    const double off = std::abs(wrapAngle(candidate.bearing - bearing));
    if (off > (std::numbers::pi / 4.0) + 1e-6)
    {
        return false;
    }
    if (best == nullptr)
    {
        return true;
    }
    const double best_off = std::abs(wrapAngle(best->bearing - bearing));
    return std::tuple{!candidate.near_clear, !candidate.turns, off}
           < std::tuple{!best->near_clear, !best->turns, best_off};
}

/// From a footprint's centre to its edge along a bearing from its long side, m.
double edgeDistance(const Footprint & footprint, double bearing)
{
    const double along = std::abs(std::cos(bearing));
    const double across = std::abs(std::sin(bearing));
    const double to_end = along > 1e-9 ? footprint.length / 2.0 / along : 1e9;
    const double to_side = across > 1e-9 ? footprint.width / 2.0 / across : 1e9;
    return std::min(to_end, to_side);
}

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

struct Target
{
    double bearing;
    bool top_in_view;
    std::vector<Posture> postures;
};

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

std::vector<Station> candidateStations(
    const Footprint & footprint, double top_m, const ViewpointRule & rule)
{
    std::vector<Station> out;
    out.reserve(24);
    const double top_gap = (top_m - rule.top.camera_height_m) / std::tan(rule.top.reach_rad);
    // Near, top in view, then outer: a near view from further back.
    for (const int ring : {0, 1, 2})
    {
        const bool top_in_view = ring == 1;
        for (int k = 0; k < 8; ++k)
        {
            const double bearing = wrapAngle(k * std::numbers::pi / 4.0);
            const double heading = footprint.yaw + bearing;
            const double edge = edgeDistance(footprint, bearing);
            const double gap = ring == 2 ? rule.outer_gap_m : rule.near_gap_m;
            const double reach =
                top_in_view
                    ? std::clamp(
                          edge + std::max(rule.near_gap_m, top_gap) + rule.top.camera_ahead_m,
                          rule.top.min_m,
                          rule.top.max_m)
                    : edge + gap + rule.top.camera_ahead_m;
            out.push_back(
                {.x = footprint.x + (reach * std::cos(heading)),
                 .y = footprint.y + (reach * std::sin(heading)),
                 .yaw = wrapAngle(heading + std::numbers::pi),
                 .bearing = bearing,
                 .top_in_view = top_in_view,
                 .postures = {}});
        }
    }
    return out;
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

namespace
{
// The views a stance needs, in the order they are filled.
std::vector<Target> targetsFor(Stance stance)
{
    // Neutral first: it comes straight after the turn, before a posture change can move the
    // heading (the simulator's gait turns a few degrees as the body pitches).
    const std::vector<Posture> around{Posture::kNeutral, Posture::kLookDown, Posture::kLookUp};
    const std::vector<Posture> beside{Posture::kNeutral, Posture::kLookDown};
    const std::vector<Posture> at_end{Posture::kNeutral, Posture::kLookDown};
    return stance == Stance::kLying
               ? std::vector<
                     Target>{{kQuarterTurn, false, beside}, {-kQuarterTurn, false, beside}, {0.0, false, at_end}, {std::numbers::pi, false, at_end}}
               : std::vector<Target>{
                     {0.0, false, around},
                     {kQuarterTurn, false, around},
                     {0.0, true, {Posture::kLookUp}},
                     {std::numbers::pi, false, around},
                     {-kQuarterTurn, false, around}};
}

bool serves(const Station & station, const Target & target)
{
    return station.top_in_view == target.top_in_view
           && std::abs(wrapAngle(station.bearing - target.bearing))
                  < (std::numbers::pi / 4.0) + 1e-6;
}
}  // namespace

std::vector<MissedTarget> missedTargets(
    std::span<const Station> chosen, Stance stance, std::size_t max_stations)
{
    std::vector<MissedTarget> missed;
    std::size_t served = 0;
    for (const Target & target : targetsFor(stance))
    {
        if (served >= max_stations)
        {
            break;
        }
        if (std::ranges::any_of(chosen, [&](const Station & s) { return serves(s, target); }))
        {
            ++served;
        }
        else
        {
            missed.push_back({target.bearing, target.top_in_view});
        }
    }
    return missed;
}

std::vector<Station> chooseStations(
    std::span<const Station> free, Stance stance, std::size_t max_stations)
{
    const std::vector<Target> targets = targetsFor(stance);
    std::vector<Station> chosen;
    std::vector<bool> taken(free.size(), false);
    for (const Target & target : targets)
    {
        if (chosen.size() >= max_stations)
        {
            break;
        }
        std::size_t best = free.size();
        for (std::size_t i = 0; i < free.size(); ++i)
        {
            if (!taken[i] && free[i].top_in_view == target.top_in_view
                && better(free[i], best < free.size() ? &free[best] : nullptr, target.bearing))
            {
                best = i;
            }
        }
        if (best < free.size())
        {
            taken[best] = true;
            chosen.push_back(free[best]);
            chosen.back().postures = target.postures;
            chosen.back().target = static_cast<std::uint8_t>(&target - targets.data());
        }
    }
    return chosen;
}

std::vector<Miss> whyMissed(
    std::span<const MissedTarget> missed,
    std::span<const Station> candidates,
    std::span<const Drop> drops)
{
    std::vector<Miss> why;
    why.reserve(missed.size());
    for (const MissedTarget & target : missed)
    {
        Miss reason = Miss::kBlocked;
        for (std::size_t i = 0; i < candidates.size() && i < drops.size(); ++i)
        {
            const Station & c = candidates[i];
            const bool in_window = c.top_in_view == target.top_in_view
                                   && std::abs(wrapAngle(c.bearing - target.bearing_rad))
                                          < (std::numbers::pi / 4.0) + 1e-6;
            if (in_window && drops[i] == Drop::kWay)
            {
                reason = Miss::kNoWayIn;
                break;
            }
            if (in_window && drops[i] == Drop::kFree)
            {
                reason = Miss::kTaken;
            }
        }
        why.push_back(reason);
    }
    return why;
}

std::string_view sideOf(double bearing_rad)
{
    const double bearing = std::abs(wrapAngle(bearing_rad));
    constexpr double kQuarter = std::numbers::pi / 4.0;
    if (bearing <= kQuarter)
    {
        return "front";
    }
    if (bearing >= 3.0 * kQuarter)
    {
        return "back";
    }
    return wrapAngle(bearing_rad) > 0.0 ? "left" : "right";
}

std::string_view nameOf(Miss miss)
{
    switch (miss)
    {
        case Miss::kNoWayIn:
            return "no way in";
        case Miss::kTaken:
            return "taken";
        case Miss::kBlocked:
            break;
    }
    return "blocked";
}

std::vector<Station> fillStations(
    std::span<const Station> free,
    std::span<const Station> chosen,
    Stance stance,
    std::size_t max_stations,
    const FillRule & rule)
{
    std::vector<Station> added;
    const std::size_t want = std::min(rule.fill_to, max_stations);
    if (chosen.size() >= want)
    {
        return added;
    }
    const std::vector<Target> targets = targetsFor(stance);
    const std::vector<Posture> every =
        stance == Stance::kLying
            ? std::vector{Posture::kNeutral, Posture::kLookDown}
            : std::vector{Posture::kNeutral, Posture::kLookDown, Posture::kLookUp};
    std::vector<Station> all(chosen.begin(), chosen.end());
    const auto gap_m = [&all](const Station & candidate) {
        double gap = 1e9;
        for (const Station & s : all)
        {
            gap = std::min(gap, std::hypot(candidate.x - s.x, candidate.y - s.y));
        }
        return gap;
    };
    const auto rank = [&](const Station & s) {
        const double gap = gap_m(s);
        return std::tuple{gap < rule.spacing_m, !s.near_clear, !s.turns, -gap};
    };
    for (std::size_t k = 0; k < targets.size() && all.size() < want; ++k)
    {
        if (std::ranges::any_of(chosen, [&](const Station & s) { return s.target == k; }))
        {
            continue;
        }
        const Station * best = nullptr;
        for (const Station & candidate : free)
        {
            if (gap_m(candidate) > 1e-6 && (best == nullptr || rank(candidate) < rank(*best)))
            {
                best = &candidate;
            }
        }
        if (best == nullptr)
        {
            break;
        }
        Station station = *best;
        station.postures = every;
        station.target = static_cast<std::uint8_t>(k);
        station.fill = true;
        added.push_back(station);
        all.push_back(std::move(station));
    }
    // One spot: more of the ladder from there, turned either side.
    if (all.size() == 1)
    {
        for (const double side : {1.0, -1.0})
        {
            if (chosen.size() + added.size() >= want)
            {
                break;
            }
            Station turned = all.front();
            turned.yaw = wrapAngle(turned.yaw + (side * rule.heading_rad));
            turned.postures = every;
            turned.fill = true;
            turned.one_viewpoint = true;
            added.push_back(std::move(turned));
        }
    }
    return added;
}

std::vector<Station> alternateStations(
    std::span<const Station> free, std::span<const Station> chosen, Stance stance)
{
    const std::vector<Target> targets = targetsFor(stance);
    const auto same_spot = [](const Station & a, const Station & b) {
        return std::hypot(a.x - b.x, a.y - b.y) < 1e-6;
    };
    std::vector<Station> alternates;
    for (const Station & first : chosen)
    {
        if (first.target >= targets.size())
        {
            continue;
        }
        const Target & target = targets[first.target];
        const Station * best = nullptr;
        for (const Station & candidate : free)
        {
            // One spot serves one view: a first choice or another view's alternate takes it.
            const bool taken =
                std::ranges::any_of(
                    chosen, [&](const Station & s) { return same_spot(s, candidate); })
                || std::ranges::any_of(
                    alternates, [&](const Station & s) { return same_spot(s, candidate); });
            if (!taken && candidate.top_in_view == target.top_in_view
                && better(candidate, best, target.bearing))
            {
                best = &candidate;
            }
        }
        if (best != nullptr)
        {
            alternates.push_back(*best);
            alternates.back().postures = target.postures;
            alternates.back().target = first.target;
            alternates.back().alternate = true;
        }
    }
    return alternates;
}

std::vector<Station> alongLength(
    std::span<const Station> sides, const Footprint & footprint, double step_m)
{
    std::vector<Station> out;
    if (step_m <= 0.0)
    {
        return out;
    }
    const double c = std::cos(footprint.yaw);
    const double s = std::sin(footprint.yaw);
    // The view's centre stays on the ladder: offsets out to its half length.
    const auto steps = static_cast<int>(std::floor((footprint.length / 2.0) / step_m + 1e-9));
    std::uint8_t next_target = 0;
    for (const Station & s : sides)
    {
        next_target = std::max(next_target, static_cast<std::uint8_t>(s.target + 1));
    }
    for (int k = 1; k <= steps; ++k)
    {
        for (const double sign : {1.0, -1.0})
        {
            for (const Station & side : sides)
            {
                // An end station looks along the ladder: moved along it, it sees no more.
                if (std::abs(std::sin(side.bearing)) < std::sin(std::numbers::pi / 4.0))
                {
                    continue;
                }
                Station along = side;
                const double offset = sign * k * step_m;
                along.x += offset * c;
                along.y += offset * s;
                along.target = next_target++;
                along.alternate = false;
                along.along_m = offset;
                out.push_back(std::move(along));
            }
        }
    }
    return out;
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

std::vector<Station> walkingOrder(
    std::vector<Station> stations,
    const std::array<double, 2> & centre,
    const std::array<double, 2> & robot)
{
    if (stations.size() < 2)
    {
        return stations;
    }
    const auto angle = [&centre](const Station & s) {
        return std::atan2(s.y - centre[1], s.x - centre[0]);
    };
    std::ranges::sort(
        stations, [&angle](const Station & a, const Station & b) { return angle(a) < angle(b); });
    const auto distance = [](const Station & s, double x, double y) {
        return std::hypot(s.x - x, s.y - y);
    };
    const bool walks =
        std::ranges::all_of(stations, [](const Station & s) { return s.walk_m >= 0.0; });
    const auto nearest =
        std::ranges::min_element(stations, [&](const Station & a, const Station & b) {
            return walks ? a.walk_m < b.walk_m
                         : distance(a, robot[0], robot[1]) < distance(b, robot[0], robot[1]);
        });
    std::ranges::rotate(stations, nearest);
    // Counter-clockwise now; turn round when the clockwise neighbour is nearer.
    const Station & first = stations.front();
    if (distance(stations.back(), first.x, first.y) < distance(stations[1], first.x, first.y))
    {
        std::reverse(stations.begin() + 1, stations.end());
    }
    return stations;
}

std::vector<Station> labelStations(
    const Footprint & footprint,
    const std::array<double, 3> & label,
    const std::array<double, 3> & normal,
    const LabelRule & rule)
{
    const double flat = std::hypot(normal[0], normal[1]);
    if (rule.gap_m <= 0.0 || flat < std::abs(normal[2]))
    {
        return {};
    }
    const double nx = normal[0] / flat;
    const double ny = normal[1] / flat;
    const double along = ((label[0] - footprint.x) * std::cos(footprint.yaw))
                         + ((label[1] - footprint.y) * std::sin(footprint.yaw));
    std::vector<Station> out;
    for (const double gap : {rule.gap_m, rule.gap_m + rule.step_m})
    {
        for (const double swing : {0.0, rule.swing_rad, -rule.swing_rad})
        {
            const double dx = (nx * std::cos(swing)) - (ny * std::sin(swing));
            const double dy = (nx * std::sin(swing)) + (ny * std::cos(swing));
            Station station;
            station.x = label[0] + (dx * (gap + rule.camera_ahead_m));
            station.y = label[1] + (dy * (gap + rule.camera_ahead_m));
            station.yaw = std::atan2(-dy, -dx);
            station.bearing = std::remainder(
                std::atan2(station.y - footprint.y, station.x - footprint.x) - footprint.yaw,
                2.0 * std::numbers::pi);
            station.postures = {
                Posture::kNeutral,
                label[2] < rule.look_down_below_m ? Posture::kLookDown : Posture::kLookUp};
            station.target = kLabelTarget;
            station.along_m = along;
            station.label = true;
            out.push_back(std::move(station));
        }
    }
    return out;
}

}  // namespace sighthound_perception
