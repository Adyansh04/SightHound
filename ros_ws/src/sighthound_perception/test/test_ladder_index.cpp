/**
 * @file test_ladder_index.cpp
 * @brief Ladder ids hold for the run and are never reused; the standoff fits the top in view.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <sstream>

#include "sighthound_perception/ladder_index.hpp"

namespace sighthound_perception
{
namespace
{

TEST(LadderIds, GivesIdsInOrderAndKeepsThem)
{
    LadderIds ids;
    EXPECT_EQ(ids.idOf("O7"), "L1");
    EXPECT_EQ(ids.idOf("O3"), "L2");
    EXPECT_EQ(ids.idOf("O7"), "L1");
    EXPECT_TRUE(ids.knows("O3"));
    EXPECT_FALSE(ids.knows("O4"));
    // A new object after others: the next id, never one already given.
    EXPECT_EQ(ids.idOf("O1"), "L3");
}

TEST(LadderIds, AnIdPastWhatTheCounterCanFollowIsSkippedNotWrapped)
{
    LadderIds ids;
    std::stringstream corrupt("O1 L2147483647\nO2 L4\n");
    ids.restore(corrupt);
    EXPECT_EQ(ids.size(), 1U);
    EXPECT_EQ(ids.idOf("O3"), "L5");
}

TEST(LadderIds, HoldAcrossARestartThroughTheirFile)
{
    LadderIds before;
    before.idOf("O7");
    before.idOf("O3");
    std::stringstream file;
    before.write(file);
    LadderIds after;
    after.restore(file);
    EXPECT_EQ(after.size(), 2U);
    // The restarted index sees O3 first now: it keeps L2, and a new object gets L3.
    EXPECT_EQ(after.idOf("O3"), "L2");
    EXPECT_EQ(after.idOf("O7"), "L1");
    EXPECT_EQ(after.idOf("O9"), "L3");
    // Lines that do not read are skipped.
    std::stringstream bad("O1 X5\nO2 L\nO3 L0\nO4 L2x\nO5 L4\n");
    LadderIds partial;
    partial.restore(bad);
    EXPECT_EQ(partial.size(), 1U);
    EXPECT_EQ(partial.idOf("O6"), "L5");
}

TEST(TooSmall, DropsFragmentsButNotLadders)
{
    // From the site_flat runs of 15 Nov: L8, a fragment of it, and a lying ladder.
    EXPECT_FALSE(tooSmall({.length = 0.48, .width = 0.76, .height = 0.96}, 0.5));
    EXPECT_TRUE(tooSmall({.length = 0.13, .width = 0.43, .height = 0.12}, 0.5));
    EXPECT_FALSE(tooSmall({.length = 3.0, .width = 0.94, .height = 0.1}, 0.5));
}

TEST(SameLadder, MergesTheVenueRunsDoubleTracksAndKeepsNeighboursApart)
{
    const DuplicateRule rule;
    // 28 Nov venue runs, one HACA combination ladder (1.5 x 0.6 m) tracked twice: L1 and L3,
    // then in another run two tracks 0.16 m apart, headings a half turn apart.
    EXPECT_TRUE(sameLadder(
        {.x = -0.56, .y = -2.20, .length = 1.52, .width = 0.59, .yaw = 3.11},
        {.x = -0.61, .y = -2.30, .length = 1.48, .width = 0.64, .yaw = 3.11},
        rule));
    EXPECT_TRUE(sameLadder(
        {.x = -0.63, .y = -2.15, .length = 1.5, .width = 0.6, .yaw = 0.0},
        {.x = -0.52, .y = -2.26, .length = 1.5, .width = 0.6, .yaw = 3.14},
        rule));
    // Side by side (a ladder's width apart), end to end, or turned a quarter: two ladders.
    EXPECT_FALSE(sameLadder(
        {.x = 0.0, .y = 0.0, .length = 1.5, .width = 0.6, .yaw = 0.0},
        {.x = 0.0, .y = 0.7, .length = 1.5, .width = 0.6, .yaw = 0.0},
        rule));
    EXPECT_FALSE(sameLadder(
        {.x = 0.0, .y = 0.0, .length = 1.5, .width = 0.6, .yaw = 0.0},
        {.x = 1.6, .y = 0.0, .length = 1.5, .width = 0.6, .yaw = 0.0},
        rule));
    EXPECT_FALSE(sameLadder(
        {.x = 0.0, .y = 0.0, .length = 1.5, .width = 0.6, .yaw = 0.0},
        {.x = 0.05, .y = 0.0, .length = 1.5, .width = 0.6, .yaw = 1.57},
        rule));
}

TEST(StandoffFor, PutsTheTopAtTheTopOfTheViewWithinTheLimits)
{
    const StandoffRule rule;
    // A 2.4 m ladder: its top at the look-up view's highest ray, plus the camera's offset.
    const double expected =
        ((2.4 - rule.camera_height_m) / std::tan(rule.reach_rad)) + rule.camera_ahead_m;
    EXPECT_NEAR(standoffFor(2.4, rule), expected, 1e-9);
    EXPECT_DOUBLE_EQ(standoffFor(0.8, rule), rule.min_m);   // a step stool: never too close
    EXPECT_DOUBLE_EQ(standoffFor(12.0, rule), rule.max_m);  // an extension ladder: at most this
}

}  // namespace
}  // namespace sighthound_perception
