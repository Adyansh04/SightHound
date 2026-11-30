/**
 * @file test_footprint.cpp
 * @brief Rotated rectangles on the floor and the keepout grid over them, with the inputs a
 *        misconfiguration or a bad fit can give it.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

#include "sighthound_perception/footprint.hpp"

namespace sighthound_perception
{
namespace
{

TEST(FootprintPoints, CoversTheOutlineOfARotatedBox)
{
    const auto points = footprintPoints({1.0, 2.0}, std::numbers::pi / 2.0, 2.0, 1.0, 0.5, 0.4);
    ASSERT_EQ(points.size(), 5U * 3U);
    for (const auto & p : points)
    {
        // A hair wider than the box: the points on its edge are floats.
        EXPECT_TRUE(contains(
            {.x = 1.0, .y = 2.0, .length = 2.001, .width = 1.001, .yaw = std::numbers::pi / 2.0},
            p[0],
            p[1]));
        EXPECT_FLOAT_EQ(p[2], 0.4F);
    }
}

TEST(FootprintPoints, GivesNothingForInputsThatWouldBeUndefinedOrHuge)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, nan, 1.0, 0.1, 0.5).empty());
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, 1.0, inf, 0.1, 0.5).empty());
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, 1.0, 1.0, nan, 0.5).empty());
    EXPECT_TRUE(footprintPoints({nan, 0.0}, 0.0, 1.0, 1.0, 0.1, 0.5).empty());
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, 1.0, 1.0, 0.0, 0.5).empty());
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, -1.0, 1.0, 0.1, 0.5).empty());
    // 1e6 m at 0.1 m would be ten million steps along: refused rather than allocated.
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, 1e6, 1.0, 0.1, 0.5).empty());
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, 1.0, 1.0, 1e-12, 0.5).empty());
}

TEST(Footprint, ContainsAndOverlapsFollowTheHeading)
{
    const Footprint a{.x = 0.0, .y = 0.0, .length = 4.0, .width = 1.0, .yaw = 0.0};
    const Footprint turned{
        .x = 0.0, .y = 0.0, .length = 4.0, .width = 1.0, .yaw = std::numbers::pi / 2.0};
    EXPECT_TRUE(contains(a, 1.9, 0.4));
    EXPECT_FALSE(contains(turned, 1.9, 0.4));
    EXPECT_TRUE(overlaps(a, turned));
    EXPECT_FALSE(overlaps(a, {.x = 0.0, .y = 3.0, .length = 4.0, .width = 1.0, .yaw = 0.0}));
}

TEST(Footprint, StretchAlongTakesTheOtherBoxsReachAndKeepsTheWidth)
{
    const Footprint fit{.x = 0.0, .y = 0.0, .length = 2.0, .width = 0.6, .yaw = 0.0};
    const Footprint other{.x = 0.5, .y = 0.0, .length = 4.0, .width = 2.0, .yaw = 0.0};
    const Footprint out = stretchAlong(fit, other);
    EXPECT_NEAR(out.length, 4.0, 1e-9);  // -1.5 to 2.5 along x, the fit alone is -1 to 1
    EXPECT_NEAR(out.x, 0.5, 1e-9);
    EXPECT_DOUBLE_EQ(out.width, 0.6);
}

TEST(Footprint, EdgeDistanceIsTheEndAlongTheLengthAndTheSideAcross)
{
    const Footprint box{.x = 0.0, .y = 0.0, .length = 4.0, .width = 1.0, .yaw = 0.0};
    EXPECT_NEAR(edgeDistance(box, 0.0), 2.0, 1e-9);
    EXPECT_NEAR(edgeDistance(box, std::numbers::pi / 2.0), 0.5, 1e-9);
}

}  // namespace
}  // namespace sighthound_perception
