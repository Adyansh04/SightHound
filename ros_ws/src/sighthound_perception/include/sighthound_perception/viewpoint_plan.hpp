/**
 * @file viewpoint_plan.hpp
 * @brief The stations round one ladder on a costmap, free and in walking order, and what the
 *        reply says of them; and the one station to approach it from without canopy.
 */

#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <sighthound_msgs/msg/ladder.hpp>
#include <string>
#include <vector>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/stance.hpp"
#include "sighthound_perception/viewpoints.hpp"

namespace sighthound_perception
{

/// What the robot needs at a station and how the stations are chosen; ladder_index.yaml holds
/// the values and how they were tuned.
struct PlanParams
{
    ViewpointRule view;           ///< The rings of candidates and the top view's standoff.
    double unsure_gap_m = 0.15;   ///< Added to the near gap round a box no local fit settled, m.
    double robot_length_m = 1.3;  ///< The footprint a station must have free, padding included, m.
    double robot_width_m = 0.7;   ///< Across it, m.
    int station_max_cost = 99;    ///< Of 100: nothing lethal under the footprint.
    double view_margin_m = 0.5;   ///< The view line stops this far outside the ladder, m.
    double view_own_m = 0.2;      ///< Nearer it, lethal cells may be the ladder's own points, m.
    int view_max_cost = 98;       ///< Of 100, along the view line.
    bool unknown_is_free = true;  ///< Unknown cells pass, as for Nav2's planner.
    bool reach_check = true;      ///< Only stations the robot can walk to.
    int reach_max_cost = 98;      ///< Of 100: the robot's centre stays out of inscribed cells.
    double reach_start_m = 0.5;   ///< The walk starts from every free cell this close, m.
    double reach_tolerance_m = 0.2;  ///< A station counts as reached this close, m.
    FillRule fill;                   ///< Two or three views of a ladder in a corner.
    LabelRule label;                 ///< The close view of a named model's label.
    double label_normal_min = 0.5;   ///< A label whose normal is shorter than this is not placed.
    std::size_t min_stations = 2;    ///< Fewer free: the ladder cannot be PASS.
    double lying_step_m = 1.0;       ///< Between stations along a lying ladder, m.
    double one_viewpoint_m = 0.05;   ///< Stations this close to one another are one spot, m.
};

/**
 * @brief Checks the values once, where they are loaded.
 * @param[in] params The values.
 * @throws std::invalid_argument Naming the first value out of its range, and the value.
 */
void validate(const PlanParams & params);

/// The candidates where the robot can stand, see the ladder and walk to, and how many were
/// dropped for each.
struct FreeStations
{
    std::vector<Station> stations;
    std::vector<Drop> drops;       ///< Per candidate, why it was left out.
    std::size_t blocked_spot = 0;  ///< Where the robot cannot stand.
    std::size_t blocked_view = 0;  ///< Without a clear view.
    std::size_t no_way_in = 0;     ///< Where it cannot walk to.
};

/// The stations round a ladder, and what the reply says of them.
struct Plan
{
    FreeStations found;  ///< The candidates kept, and the others counted.
    std::size_t candidates = 0;
    std::size_t max = 0;  ///< The most stations asked for.
    Stance stance = Stance::kUnknown;
    bool reach_checked = false;
    std::vector<Station> stations;  ///< The first choices, then the alternates.
    std::size_t first_choices = 0;  ///< Leading stations that are first choices, a label view too.
    std::size_t label_views = 0;    ///< Of those, close views of the label (0 or 1).
    std::size_t along = 0;          ///< Of the first choices, along a lying ladder's sides.
    std::size_t blocked_along = 0;
    std::vector<Station> filled;  ///< Of the first choices, filled in (fillStations()).
    bool one_viewpoint = false;   ///< Every first choice at one spot.
    std::optional<bool> label;    ///< A close label view planned (false: its spots blocked).
    std::vector<MissedTarget> missed;
    std::vector<Miss> why;  ///< Per missed view.

    /// First choices that serve a view of the stance: the label's close view serves none.
    [[nodiscard]] std::size_t viewsServed() const
    {
        return first_choices - label_views;
    }
};

/**
 * @brief A ladder's stations on a costmap, in walking order from the robot when it is known.
 * @param[in] params       The rules.
 * @param[in] ladder       The ladder's entry.
 * @param[in] grid         The global costmap.
 * @param[in] robot        Where the robot stands, map, m; none when not known.
 * @param[in] max_stations The most stations asked for; 0 for all the stance needs.
 * @return The plan.
 */
[[nodiscard]] Plan planStations(
    const PlanParams & params,
    const sighthound_msgs::msg::Ladder & ladder,
    const CostGrid & grid,
    const std::optional<std::array<double, 2>> & robot,
    std::size_t max_stations);

/**
 * @brief What the reply says of a plan: how many stations, why candidates were dropped, and the
 *        views no station serves with why, so the patrol and the protocol can say which sides
 *        went unphotographed.
 * @param[in] plan The plan.
 * @return The text.
 */
[[nodiscard]] std::string describe(const Plan & plan);

/// The station to approach a ladder from and what was left out on the way.
struct Approach
{
    std::optional<Station> station;  ///< None when no top-in-view station is free.
    FreeStations found;
};

/**
 * @brief Without canopy's world model, the free top-in-view station nearest the robot (by walk
 *        where the walks are known), by the viewpoints' own costmap checks.
 * @param[in] params The rules.
 * @param[in] ladder The ladder's entry.
 * @param[in] grid   The global costmap.
 * @param[in] robot  Where the robot stands, map, m; none when not known.
 * @return The choice.
 */
[[nodiscard]] Approach bestApproach(
    const PlanParams & params,
    const sighthound_msgs::msg::Ladder & ladder,
    const CostGrid & grid,
    const std::optional<std::array<double, 2>> & robot);

}  // namespace sighthound_perception
