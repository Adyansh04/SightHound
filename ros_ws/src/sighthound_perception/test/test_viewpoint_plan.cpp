/**
 * @file test_viewpoint_plan.cpp
 * @brief The plan of stations round a ladder on an open costmap, and the words that describe it.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "sighthound_perception/viewpoint_plan.hpp"

namespace sighthound_perception
{
namespace
{

using sighthound_msgs::msg::Ladder;

/// An open 40 x 40 m floor, 0.1 m cells, origin at (-20, -20).
struct OpenFloor
{
    std::vector<std::int8_t> cells = std::vector<std::int8_t>(400 * 400, 0);
    [[nodiscard]] CostGrid grid() const
    {
        return {
            .origin_x = -20.0,
            .origin_y = -20.0,
            .resolution_m = 0.1,
            .width = 400,
            .height = 400,
            .data = cells};
    }
};

Ladder standing()
{
    Ladder ladder;
    ladder.id = "L1";
    ladder.pose.position.z = 1.25;
    ladder.pose.orientation.w = 1.0;
    ladder.size.x = 1.8;
    ladder.size.y = 0.6;
    ladder.size.z = 2.5;
    ladder.stance = Ladder::STANCE_UPRIGHT;
    ladder.pose_source = Ladder::POSE_LOCAL;
    ladder.converged = true;
    return ladder;
}

TEST(PlanStations, AnOpenFloorGivesEveryViewOfTheStance)
{
    const OpenFloor floor;
    const Plan plan = planStations(PlanParams{}, standing(), floor.grid(), std::nullopt, 0);
    EXPECT_EQ(plan.max, 5U);
    EXPECT_EQ(plan.viewsServed(), 5U);
    EXPECT_TRUE(plan.missed.empty());
    EXPECT_EQ(plan.label_views, 0U);
    EXPECT_FALSE(plan.one_viewpoint);
    EXPECT_EQ(describe(plan).rfind("5 of 5 stations free round the upright ladder", 0), 0U);
}

TEST(PlanStations, TheLabelViewIsAFirstChoiceButServesNoViewOfTheStance)
{
    const OpenFloor floor;
    Ladder ladder = standing();
    ladder.model = "step5";
    ladder.label_position.x = 0.3;
    ladder.label_position.y = 0.31;
    ladder.label_position.z = 1.0;
    ladder.label_normal.y = 1.0;
    const Plan plan = planStations(PlanParams{}, ladder, floor.grid(), std::nullopt, 0);
    ASSERT_TRUE(plan.label.has_value());
    EXPECT_TRUE(*plan.label);
    EXPECT_EQ(plan.label_views, 1U);
    EXPECT_EQ(plan.first_choices, plan.viewsServed() + 1U);
    EXPECT_EQ(plan.viewsServed(), 5U);
    EXPECT_TRUE(std::ranges::any_of(plan.stations, [](const Station & s) { return s.label; }));
}

TEST(Describe, CountsOnlyTheViewsServedNotTheLabelsCloseView)
{
    Plan plan;
    plan.stance = Stance::kUpright;
    plan.max = 5;
    plan.candidates = 24;
    plan.first_choices = 3;
    plan.label_views = 1;
    plan.stations.resize(3);
    EXPECT_EQ(describe(plan).rfind("2 of 5 stations free", 0), 0U);
}

TEST(BestApproach, ChoosesATopInViewStationAndSaysWhenThereIsNone)
{
    OpenFloor floor;
    const Approach open = bestApproach(PlanParams{}, standing(), floor.grid(), std::nullopt);
    ASSERT_TRUE(open.station.has_value());
    EXPECT_TRUE(open.station->top_in_view);
    // Everything lethal: no station is free, and the counts say why.
    std::ranges::fill(floor.cells, std::int8_t{100});
    const Approach walled = bestApproach(PlanParams{}, standing(), floor.grid(), std::nullopt);
    EXPECT_FALSE(walled.station.has_value());
    EXPECT_EQ(walled.found.blocked_spot, 24U);
}

TEST(Validate, RefusesValuesThatWouldFloodOrBlindThePlanner)
{
    EXPECT_NO_THROW(validate(PlanParams{}));
    PlanParams bad;
    bad.lying_step_m = 0.01;
    EXPECT_THROW(validate(bad), std::invalid_argument);
    bad = PlanParams{};
    bad.station_max_cost = 120;
    EXPECT_THROW(validate(bad), std::invalid_argument);
    bad = PlanParams{};
    bad.robot_length_m = 0.0;
    EXPECT_THROW(validate(bad), std::invalid_argument);
}

}  // namespace
}  // namespace sighthound_perception
