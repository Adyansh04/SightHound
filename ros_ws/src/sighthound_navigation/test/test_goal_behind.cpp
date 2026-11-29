#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

#include "sighthound_navigation/goal_behind.hpp"

using sighthound_navigation::backDistance;
using sighthound_navigation::BehindLimits;
using sighthound_navigation::goalWithin;

namespace
{
constexpr double kPi = std::numbers::pi;
// What an empty answer reads as: it fails every EXPECT_NEAR below.
constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
}  // namespace

TEST(GoalBehind, AGoalStraightBehindIsBackedToItsDistance)
{
    const auto back = backDistance({}, -0.8, 0.0, BehindLimits{});
    ASSERT_TRUE(back.has_value());
    EXPECT_NEAR(back.value_or(kNone), 0.8, 1e-9);  // m
}

TEST(GoalBehind, AGoalDiagonallyBehindIsBackedAlongTheHeadingOnly)
{
    // 1 m away at 135 deg: 0.71 m back, the rest left to the alignment.
    const auto back = backDistance({}, -std::sqrt(0.5), std::sqrt(0.5), BehindLimits{});
    ASSERT_TRUE(back.has_value());
    EXPECT_NEAR(back.value_or(kNone), std::sqrt(0.5), 1e-9);  // m
}

TEST(GoalBehind, GoalsAheadOrBesideAreNotBehind)
{
    EXPECT_FALSE(backDistance({}, 0.8, 0.0, BehindLimits{}).has_value());
    EXPECT_FALSE(backDistance({}, 0.0, 0.8, BehindLimits{}).has_value());
    // 100 deg off the heading: beside, under the 2.0 rad (115 deg) limit.
    const double bearing = 100.0 * kPi / 180.0;
    EXPECT_FALSE(
        backDistance({}, std::cos(bearing), std::sin(bearing), BehindLimits{}).has_value());
}

TEST(GoalBehind, GoalsTooFarOrTooNearAreLeftToTheWalk)
{
    EXPECT_FALSE(backDistance({}, -1.5, 0.0, BehindLimits{}).has_value());
    EXPECT_FALSE(backDistance({}, -0.1, 0.0, BehindLimits{}).has_value());
}

TEST(GoalBehind, TheHeadingWrapsRound)
{
    // Facing -x, at (2, 1): a goal at (2.9, 1) lies straight behind.
    const auto back =
        backDistance({.x_m = 2.0, .y_m = 1.0, .yaw_rad = kPi}, 2.9, 1.0, BehindLimits{});
    ASSERT_TRUE(back.has_value());
    EXPECT_NEAR(back.value_or(kNone), 0.9, 1e-9);  // m
}

TEST(GoalBehind, InvalidLimitsOrInputsBackNowhere)
{
    BehindLimits beside{};
    beside.min_bearing_rad = kPi / 2.0;
    EXPECT_FALSE(backDistance({}, -0.8, 0.0, beside).has_value());
    BehindLimits inverted{};
    inverted.min_distance_m = 2.0;
    EXPECT_FALSE(backDistance({}, -0.8, 0.0, inverted).has_value());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(backDistance({}, nan, 0.0, BehindLimits{}).has_value());
    EXPECT_FALSE(backDistance({.yaw_rad = nan}, -0.8, 0.0, BehindLimits{}).has_value());
}

TEST(GoalWithin, AGoalNearerThanTheLimitOrOnItIsNear)
{
    EXPECT_TRUE(goalWithin({.x_m = 1.0, .y_m = 1.0}, 1.6, 1.8, 1.0));
    EXPECT_TRUE(goalWithin({}, 0.6, 0.8, 1.0));  // exactly 1 m
}

TEST(GoalWithin, AGoalFurtherThanTheLimitIsNot)
{
    EXPECT_FALSE(goalWithin({}, 0.0, 1.01, 1.0));
    EXPECT_FALSE(goalWithin({.x_m = -2.0}, 0.0, 0.0, 1.0));
}

TEST(GoalWithin, NonFiniteInputsAreNeverNear)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(goalWithin({}, nan, 0.0, 1.0));
    EXPECT_FALSE(goalWithin({.x_m = nan}, 0.0, 0.0, 1.0));
    EXPECT_FALSE(goalWithin({}, inf, 0.0, inf));
    EXPECT_FALSE(goalWithin({}, 0.0, 0.0, nan));
}
