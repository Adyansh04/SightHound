/**
 * @file viewpoint_plan.cpp
 * @brief The stations round a ladder on a costmap and the approach without canopy.
 */

#include "sighthound_perception/viewpoint_plan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <iterator>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/ladder_msgs.hpp"
#include "sighthound_perception/params.hpp"
#include "sighthound_perception/stance.hpp"
#include "sighthound_perception/viewpoints.hpp"

namespace sighthound_perception
{

using sighthound_msgs::msg::Ladder;

namespace
{

/// Where the robot can walk from @p robot, when the check is on and the robot is known.
[[nodiscard]] std::optional<Reach> reachOf(
    const PlanParams & params,
    const CostGrid & grid,
    const std::optional<std::array<double, 2>> & robot)
{
    if (!params.reach_check || !robot)
    {
        return std::nullopt;
    }
    return reachFrom(
        grid, *robot, params.reach_max_cost, params.unknown_is_free, params.reach_start_m);
}

/// The free candidates of @p candidates; with @p reach, only those the robot can walk to.
[[nodiscard]] FreeStations freeOf(
    const PlanParams & params,
    const CostGrid & grid,
    const Footprint & footprint,
    const std::vector<Station> & candidates,
    const std::optional<Reach> & reach)
{
    FreeStations out;
    std::vector<Station> & free = out.stations;
    for (const Station & station : candidates)
    {
        const double walk_m =
            reach ? reach->to(station.x, station.y, params.reach_tolerance_m) : -1.0;
        if (!freeFootprint(
                grid,
                station,
                params.robot_length_m,
                params.robot_width_m,
                params.station_max_cost,
                params.unknown_is_free))
        {
            ++out.blocked_spot;
            out.drops.push_back(Drop::kSpot);
        }
        else if (!viewClear(grid, footprint, station, params.view_margin_m, params.view_max_cost))
        {
            ++out.blocked_view;
            out.drops.push_back(Drop::kView);
        }
        else if (reach && walk_m < 0.0)
        {
            ++out.no_way_in;
            out.drops.push_back(Drop::kWay);
        }
        else
        {
            out.drops.push_back(Drop::kFree);
            free.push_back(station);
            free.back().walk_m = walk_m;
            free.back().turns = roomToTurn(
                grid,
                station,
                params.robot_length_m,
                params.robot_width_m,
                params.station_max_cost,
                params.unknown_is_free);
            free.back().near_clear =
                nearClear(grid, footprint, station, params.view_margin_m, params.view_own_m);
        }
    }
    return out;
}

/// Adds the free stations along a lying ladder's sides, where the robot can turn too (they are
/// extra views), to @p stations; returns how many were blocked.
std::size_t addAlongLength(
    const PlanParams & params,
    const CostGrid & grid,
    const Footprint & footprint,
    const std::optional<Reach> & reach,
    std::vector<Station> & stations)
{
    std::size_t blocked = 0;
    for (Station & along : alongLength(stations, footprint, params.lying_step_m))
    {
        along.walk_m = reach ? reach->to(along.x, along.y, params.reach_tolerance_m) : -1.0;
        if ((!reach || along.walk_m >= 0.0)
            && freeFootprint(
                grid,
                along,
                params.robot_length_m,
                params.robot_width_m,
                params.station_max_cost,
                params.unknown_is_free)
            && roomToTurn(
                grid,
                along,
                params.robot_length_m,
                params.robot_width_m,
                params.station_max_cost,
                params.unknown_is_free)
            && viewClearInFront(grid, footprint, along, params.view_margin_m, params.view_max_cost))
        {
            stations.push_back(std::move(along));
        }
        else
        {
            ++blocked;
        }
    }
    return blocked;
}

}  // namespace

void validate(const PlanParams & params)
{
    requireParam(params.robot_length_m > 0.0, "robot_length_m", params.robot_length_m);
    requireParam(params.robot_width_m > 0.0, "robot_width_m", params.robot_width_m);
    requireParam(
        params.station_max_cost >= 0 && params.station_max_cost <= 100,
        "station_max_cost",
        params.station_max_cost);
    requireParam(
        params.view_max_cost >= 0 && params.view_max_cost <= 100,
        "view_max_cost",
        params.view_max_cost);
    requireParam(
        params.reach_max_cost >= 0 && params.reach_max_cost <= 100,
        "reach_max_cost",
        params.reach_max_cost);
    requireParam(params.view_margin_m >= 0.0, "view_margin_m", params.view_margin_m);
    requireParam(params.view_own_m >= 0.0, "view_own_m", params.view_own_m);
    requireParam(params.reach_start_m >= 0.0, "reach_start_m", params.reach_start_m);
    requireParam(params.reach_tolerance_m >= 0.0, "reach_tolerance_m", params.reach_tolerance_m);
    requireParam(params.view.near_gap_m > 0.0, "near_gap_m", params.view.near_gap_m);
    requireParam(params.view.outer_gap_m > 0.0, "outer_gap_m", params.view.outer_gap_m);
    requireParam(params.unsure_gap_m >= 0.0, "unsure_gap_m", params.unsure_gap_m);
    requireParam(params.fill.spacing_m >= 0.0, "fill_spacing_m", params.fill.spacing_m);
    requireParam(
        params.label.gap_m >= 0.0 && params.label.step_m >= 0.0, "label_gap_m", params.label.gap_m);
    // A step of a few centimetres along a ladder makes hundreds of stations; their target numbers
    // are a byte.
    requireParam(params.lying_step_m >= 0.25, "lying_step_m", params.lying_step_m);
    requireParam(params.label_normal_min > 0.0, "label_normal_min", params.label_normal_min);
    requireParam(params.one_viewpoint_m >= 0.0, "one_viewpoint_m", params.one_viewpoint_m);
}

Plan planStations(
    const PlanParams & params,
    const Ladder & ladder,
    const CostGrid & grid,
    const std::optional<std::array<double, 2>> & robot,
    std::size_t max_stations)
{
    Plan plan;
    const Footprint footprint = footprintOf(ladder);
    // A box the local fit has not settled may be off: the ring keeps further back from it.
    ViewpointRule rule = params.view;
    if (ladder.pose_source != Ladder::POSE_LOCAL || !ladder.converged)
    {
        rule.near_gap_m += params.unsure_gap_m;
    }
    const std::vector<Station> candidates = candidateStations(footprint, ladder.size.z, rule);
    plan.candidates = candidates.size();
    const std::optional<Reach> reach = reachOf(params, grid, robot);
    plan.reach_checked = reach.has_value();
    // Why candidates were dropped, for the operator: where the robot stands, what it sees, or
    // that it cannot walk there.
    plan.found = freeOf(params, grid, footprint, candidates, reach);
    const std::vector<Station> & free = plan.found.stations;
    plan.stance = static_cast<Stance>(ladder.stance);
    const std::size_t wanted = viewCount(plan.stance);
    plan.max = max_stations == 0 ? wanted : std::min(max_stations, wanted);
    std::vector<Station> stations = chooseStations(free, plan.stance, plan.max);
    // A ladder in a corner: still two or three views, from wherever the robot can stand.
    plan.filled = fillStations(free, stations, plan.stance, plan.max, params.fill);
    stations.insert(stations.end(), plan.filled.begin(), plan.filled.end());
    // The two sides see a lying ladder's middle alone: all its stations see its whole length.
    const std::size_t before_along = stations.size();
    if (plan.stance == Stance::kLying && max_stations == 0)
    {
        plan.blocked_along = addAlongLength(params, grid, footprint, reach, stations);
    }
    plan.along = stations.size() - before_along;
    plan.one_viewpoint = !stations.empty() && std::ranges::all_of(stations, [&](const Station & s) {
        return std::hypot(s.x - stations.front().x, s.y - stations.front().y)
               < params.one_viewpoint_m;
    });
    plan.missed = missedTargets(stations, plan.stance, plan.max);
    plan.why = whyMissed(plan.missed, candidates, plan.found.drops);
    // A close, square view of the label the localizer placed on the named model, for a full
    // inspection (all the stance's stations); it serves no view of the stance, so it changes
    // neither the gaps nor the one-spot flag.
    const double normal =
        std::hypot(ladder.label_normal.x, ladder.label_normal.y, ladder.label_normal.z);
    if (max_stations == 0 && !ladder.model.empty() && normal > params.label_normal_min
        && params.label.gap_m > 0.0)
    {
        const FreeStations close = freeOf(
            params,
            grid,
            footprint,
            labelStations(
                footprint,
                {ladder.label_position.x, ladder.label_position.y, ladder.label_position.z},
                {ladder.label_normal.x, ladder.label_normal.y, ladder.label_normal.z},
                params.label),
            reach);
        plan.label = !close.stations.empty();
        if (*plan.label)
        {
            stations.push_back(close.stations.front());
            plan.label_views = 1;
        }
    }
    plan.first_choices = stations.size();
    // Walked after every first choice, and only for a view whose first choice failed.
    std::vector<Station> alternates = alternateStations(free, stations, plan.stance);
    if (robot)
    {
        stations = walkingOrder(std::move(stations), {footprint.x, footprint.y}, *robot);
        alternates = walkingOrder(std::move(alternates), {footprint.x, footprint.y}, *robot);
    }
    std::ranges::move(alternates, std::back_inserter(stations));
    plan.stations = std::move(stations);
    return plan;
}

std::string describe(const Plan & plan)
{
    const std::span<const Station> chosen(plan.stations.data(), plan.first_choices);
    const auto tight = std::ranges::count_if(chosen, [](const Station & s) { return !s.turns; });
    const auto past_wall =
        std::ranges::count_if(chosen, [](const Station & s) { return !s.near_clear; });
    std::string missed;
    for (std::size_t i = 0; i < plan.missed.size(); ++i)
    {
        const MissedTarget & target = plan.missed[i];
        missed += missed.empty() ? "; no station for " : ", ";
        missed +=
            target.top_in_view
                ? std::string("the top view")
                : std::format("bearing {:.0f} deg", target.bearing_rad * 180.0 / std::numbers::pi);
        missed += std::format(" ({})", nameOf(plan.why.at(i)));
    }
    std::string filled;
    if (plan.one_viewpoint && !plan.filled.empty())
    {
        filled = std::format("; {} more from the one free spot, turned", plan.filled.size());
    }
    else if (!plan.filled.empty())
    {
        filled = std::format("; {} filled in from any free side", plan.filled.size());
    }
    std::string label;
    if (plan.label)
    {
        label = *plan.label ? "; a close view of its label" : "; its label's close view blocked";
    }
    return std::format(
        "{} of {} stations free round the {} ladder ({} of {} candidates; {} where the robot "
        "cannot stand, {} without a clear view, {} it cannot walk to{}){}{}{}{}{}{}{}",
        std::min(plan.viewsServed(), plan.max),
        plan.max,
        stanceWord(plan.stance),
        plan.found.stations.size(),
        plan.candidates,
        plan.found.blocked_spot,
        plan.found.blocked_view,
        plan.found.no_way_in,
        plan.reach_checked ? "" : ", not checked",
        plan.along > 0
            ? std::format("; {} more along it ({} blocked)", plan.along, plan.blocked_along)
            : std::string(),
        plan.stations.size() > plan.first_choices
            ? std::format("; {} alternates", plan.stations.size() - plan.first_choices)
            : std::string(),
        filled,
        tight > 0 ? std::format("; {} without room to turn on the spot", tight) : std::string(),
        past_wall > 0 ? std::format("; {} seeing it past a wall close by", past_wall)
                      : std::string(),
        label,
        missed);
}

Approach bestApproach(
    const PlanParams & params,
    const Ladder & ladder,
    const CostGrid & grid,
    const std::optional<std::array<double, 2>> & robot)
{
    const Footprint footprint = footprintOf(ladder);
    // Unknown, the first free one; known, the shortest walk where the walks are known.
    Approach out;
    out.found = freeOf(
        params,
        grid,
        footprint,
        candidateStations(footprint, ladder.size.z, params.view),
        reachOf(params, grid, robot));
    const Station * best = nullptr;
    for (const Station & station : out.found.stations)
    {
        const auto nearer = [&robot](const Station & a, const Station & b) {
            if (a.walk_m >= 0.0 && b.walk_m >= 0.0)
            {
                return a.walk_m < b.walk_m;
            }
            return std::hypot(a.x - (*robot)[0], a.y - (*robot)[1])
                   < std::hypot(b.x - (*robot)[0], b.y - (*robot)[1]);
        };
        // A sight line clear of walls close by first, then room to turn, then the nearest.
        const auto rank = [](const Station & s) {
            return std::pair{!s.near_clear, !s.turns};
        };
        const bool first = best == nullptr || rank(station) < rank(*best)
                           || (rank(station) == rank(*best) && robot && nearer(station, *best));
        if (station.top_in_view && first)
        {
            best = &station;
        }
    }
    if (best != nullptr)
    {
        out.station = *best;
    }
    return out;
}

}  // namespace sighthound_perception
