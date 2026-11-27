/**
 * @file test_view_target.cpp
 * @brief The point of a ladder a station looks at, the heading to a point, and the ladders'
 *        axes the turns read. No ROS graph.
 */

#include <gmock/gmock.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

#include <sighthound_msgs/msg/ladder.hpp>
#include <sighthound_msgs/msg/ladder_array.hpp>

#include "sighthound_orchestration/skills/ladder_leaves.hpp"
#include "sighthound_orchestration/view_target.hpp"

namespace
{

using sighthound_orchestration::headingTo;
using sighthound_orchestration::LadderAxis;
using sighthound_orchestration::pointAlong;

constexpr double kPi = std::numbers::pi;
// A 3 m ladder lying along x at (2, 1).
const LadderAxis kLying{.x_m = 2.0, .y_m = 1.0, .yaw_rad = 0.0};

TEST(PointAlong, NoOffsetIsTheCentre)
{
    const auto point = pointAlong(kLying, 0.0, 9.0, 9.0);
    EXPECT_NEAR(point[0], 2.0, 1e-9);  // m
    EXPECT_NEAR(point[1], 1.0, 1e-9);
}

TEST(PointAlong, TheEndTheStationStandsBeside)
{
    // A station 1 m along +x, beside the ladder: the point in front of it.
    const auto ahead = pointAlong(kLying, 1.0, 3.0, 2.2);
    EXPECT_NEAR(ahead[0], 3.0, 1e-9);
    // The same station after a fit turned the side's heading by half a turn.
    const LadderAxis turned{.x_m = 2.0, .y_m = 1.0, .yaw_rad = kPi};
    const auto still = pointAlong(turned, 1.0, 3.0, 2.2);
    EXPECT_NEAR(still[0], 3.0, 1e-9);
    EXPECT_NEAR(still[1], 1.0, 1e-9);
}

TEST(HeadingTo, PointsAtTheTarget)
{
    const auto heading = headingTo(0.0, 0.0, -1.0, 1.0, 0.3);
    ASSERT_TRUE(heading.has_value());
    EXPECT_NEAR(heading.value_or(0.0), 3.0 * kPi / 4.0, 1e-9);  // rad
}

TEST(HeadingTo, NoneWhenTooNearOrNotFinite)
{
    EXPECT_FALSE(headingTo(0.0, 0.0, 0.1, 0.1, 0.3).has_value());
    EXPECT_FALSE(
        headingTo(0.0, 0.0, std::numeric_limits<double>::quiet_NaN(), 1.0, 0.3).has_value());
}

TEST(LadderAxes, AnObservationsFitHoldsUntilTheNextList)
{
    sighthound_orchestration::LadderAxes axes;
    sighthound_msgs::msg::LadderArray list;
    for (const auto & [id, x_m] : {std::pair{"L1", 1.0}, std::pair{"L2", 5.0}})
    {
        sighthound_msgs::msg::Ladder ladder;
        ladder.id = id;
        ladder.pose.position.x = x_m;
        ladder.size.x = 0.6;
        ladder.size.y = 1.2;
        list.ladders.push_back(ladder);
    }
    axes.update(list);
    sighthound_msgs::msg::Ladder refit = list.ladders[0];
    refit.pose.position.x = 1.4;
    axes.put(refit);
    // A ladder missing from the axes reads as NaN, which no expectation matches.
    const auto at = [&axes](const char * id) {
        constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
        return axes.find(id).value_or(LadderAxis{.x_m = kNone, .y_m = kNone, .yaw_rad = kNone});
    };
    EXPECT_NEAR(at("L1").x_m, 1.4, 1e-9);            // m: the refit, before /ladders lists it
    EXPECT_NEAR(at("L1").yaw_rad, kPi / 2.0, 1e-9);  // rad: the long side along y
    EXPECT_NEAR(at("L2").x_m, 5.0, 1e-9);            // m: the other ladders kept
    axes.update(list);
    EXPECT_NEAR(at("L1").x_m, 1.0, 1e-9);  // m: the next list replaces it
}

}  // namespace
