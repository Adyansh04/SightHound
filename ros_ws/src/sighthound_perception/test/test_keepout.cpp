/**
 * @file test_keepout.cpp
 * @brief Tests of the keepout guard: a keepout never traps the robot where it stands.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <numbers>
#include <optional>
#include <vector>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/keepout.hpp"

namespace sighthound_perception
{
namespace
{

constexpr double kForgetS = 5.0;

std::vector<std::array<float, 3>> pointsOf(const Footprint & box)
{
    return footprintPoints({box.x, box.y}, box.yaw, box.length, box.width, 0.1, 0.5);
}

/// Whether any point lies inside a rectangle.
bool anyInside(const std::vector<std::array<float, 3>> & points, const Footprint & rect)
{
    return std::ranges::any_of(
        points, [&rect](const std::array<float, 3> & p) { return contains(rect, p[0], p[1]); });
}

TEST(Overlaps, RotatedRectanglesBySeparatingAxes)
{
    const Footprint a{.x = 0.0, .y = 0.0, .length = 2.0, .width = 1.0};
    EXPECT_TRUE(overlaps(a, {.x = 1.4, .y = 0.0, .length = 1.0, .width = 1.0}));
    EXPECT_FALSE(overlaps(a, {.x = 1.6, .y = 0.0, .length = 1.0, .width = 1.0}));
    // Turned 45 deg, a 1 m square's corner reaches 0.71 m from its centre: 1.75 m off, a gap.
    const Footprint diamond{
        .x = 1.75, .y = 0.0, .length = 1.0, .width = 1.0, .yaw = std::numbers::pi / 4.0};
    EXPECT_FALSE(overlaps(a, diamond));
    EXPECT_TRUE(overlaps(
        a, {.x = 1.65, .y = 0.0, .length = 1.4, .width = 1.4, .yaw = std::numbers::pi / 4.0}));
    EXPECT_TRUE(contains(diamond, 1.75, 0.6));
    EXPECT_FALSE(contains(diamond, 1.75 + 0.6, 0.6));
}

TEST(KeepoutGuard, AKeepoutThatAppearsOnTheRobotLeavesItsFloorOutUntilItLeaves)
{
    KeepoutGuard guard(kForgetS);
    // A lying ladder's box confirmed while the robot stands with its nose over the box's edge.
    const Footprint box{.x = 6.2, .y = 5.6, .length = 3.2, .width = 1.4};
    Footprint robot{.x = 6.8, .y = 4.6, .length = 1.5, .width = 0.9, .yaw = std::numbers::pi / 2.0};
    auto kept = guard.filter("L3", box, pointsOf(box), robot);
    EXPECT_FALSE(anyInside(kept, robot));
    EXPECT_LT(kept.size(), pointsOf(box).size());
    // Backing away, still overlapping: the floor it stood on stays out, the rest is kept.
    robot.y = 4.4;
    kept = guard.filter("L3", box, pointsOf(box), robot);
    EXPECT_LT(kept.size(), pointsOf(box).size());
    // Clear of the box: the exemption ends, and walking back in finds the whole box.
    robot.y = 3.5;
    EXPECT_EQ(guard.filter("L3", box, pointsOf(box), robot).size(), pointsOf(box).size());
    robot.y = 4.6;
    EXPECT_EQ(guard.filter("L3", box, pointsOf(box), robot).size(), pointsOf(box).size());
}

TEST(KeepoutGuard, ARobotWalkingIntoAKnownKeepoutGetsNoExemption)
{
    KeepoutGuard guard(kForgetS);
    const Footprint box{.x = 0.0, .y = 0.0, .length = 3.0, .width = 0.8};
    Footprint robot{.x = 0.0, .y = -2.0, .length = 1.5, .width = 0.9};
    EXPECT_EQ(guard.filter("L1", box, pointsOf(box), robot).size(), pointsOf(box).size());
    robot.y = -0.6;  // the controller let it brush the box
    EXPECT_EQ(guard.filter("L1", box, pointsOf(box), robot).size(), pointsOf(box).size());
}

TEST(KeepoutGuard, ARefitThatGrowsOntoTheRobotIsExemptAndForgottenLadderReset)
{
    KeepoutGuard guard(kForgetS);
    const Footprint robot{.x = 0.0, .y = -1.2, .length = 1.5, .width = 0.9};
    const Footprint small{.x = 0.0, .y = 0.0, .length = 3.0, .width = 0.6};
    const Footprint grown{.x = 0.0, .y = -0.3, .length = 3.0, .width = 1.4};
    EXPECT_EQ(guard.filter("L2", small, pointsOf(small), robot).size(), pointsOf(small).size());
    EXPECT_LT(guard.filter("L2", grown, pointsOf(grown), robot).size(), pointsOf(grown).size());
    // Without the robot's pose nothing new is exempt, and a forgotten ladder starts afresh.
    guard.keepOnly({}, 100.0);
    guard.keepOnly({}, 100.0 + kForgetS);
    EXPECT_EQ(
        guard.filter("L2", grown, pointsOf(grown), std::nullopt).size(), pointsOf(grown).size());
}

TEST(KeepoutGuard, ALadderAbsentForAMomentKeepsItsBoxSoTheRobotGetsNoExemptionOnReturn)
{
    KeepoutGuard guard(kForgetS);
    const Footprint box{.x = 0.0, .y = 0.0, .length = 3.0, .width = 0.8};
    const Footprint robot{.x = 0.0, .y = -0.6, .length = 1.5, .width = 0.9};
    // Known with the robot clear, then not covered for one tick (its stance flickered), then back
    // while the robot overlaps it: it is the robot that walked in, not a box that came onto it.
    const Footprint clear{.x = 0.0, .y = -3.0, .length = 1.5, .width = 0.9};
    EXPECT_EQ(guard.filter("L1", box, pointsOf(box), clear).size(), pointsOf(box).size());
    guard.keepOnly({}, 10.0);
    EXPECT_EQ(guard.filter("L1", box, pointsOf(box), robot).size(), pointsOf(box).size());
}

TEST(KeepoutGuard, ALadderAbsentPastTheForgetTimeIsForgotten)
{
    KeepoutGuard guard(kForgetS);
    const Footprint box{.x = 0.0, .y = 0.0, .length = 3.0, .width = 0.8};
    const Footprint robot{.x = 0.0, .y = -0.6, .length = 1.5, .width = 0.9};
    const Footprint clear{.x = 0.0, .y = -3.0, .length = 1.5, .width = 0.9};
    EXPECT_EQ(guard.filter("L1", box, pointsOf(box), clear).size(), pointsOf(box).size());
    guard.keepOnly({}, 10.0);
    guard.keepOnly({}, 10.0 + kForgetS + 0.1);
    // A box that appears on the robot is exempt again: the ladder is new to the guard.
    EXPECT_LT(guard.filter("L1", box, pointsOf(box), robot).size(), pointsOf(box).size());
}

}  // namespace
}  // namespace sighthound_perception
