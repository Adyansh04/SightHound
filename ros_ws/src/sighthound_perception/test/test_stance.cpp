/**
 * @file test_stance.cpp
 * @brief The stance rule on the boxes the simulator's ladders give, and the keepout grid.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{
namespace
{

const StanceRule kRule;

TEST(StanceOf, StandingStepLaddersAreUpright)
{
    // A 1.8 m step ladder, 1.06 x 0.62 m footprint (r 1.7), and canopy's inflated box of it.
    EXPECT_EQ(stanceOf(1.06, 0.62, 1.79, 10, kRule).stance, Stance::kUpright);
    EXPECT_EQ(stanceOf(1.28, 1.08, 1.80, 10, kRule).stance, Stance::kUpright);
    // A leaning 3 m ladder, its shadow on the floor about 1 m: upright, not lying.
    EXPECT_EQ(stanceOf(1.01, 0.93, 2.88, 10, kRule).stance, Stance::kUpright);
}

TEST(StanceOf, LyingLaddersAreLying)
{
    EXPECT_EQ(stanceOf(3.00, 0.94, 0.09, 10, kRule).stance, Stance::kLying);  // flat
    EXPECT_EQ(stanceOf(1.84, 1.01, 0.57, 10, kRule).stance, Stance::kLying);  // on its side
    EXPECT_EQ(stanceOf(1.79, 0.69, 0.62, 10, kRule).stance, Stance::kLying);  // folded, side
}

TEST(StanceOf, UnclearShapesStayUnknown)
{
    // A multi ladder in canopy's inflated box: r about 1.0.
    EXPECT_EQ(stanceOf(1.32, 1.12, 1.32, 10, kRule).stance, Stance::kUnknown);
    // Only the lower half of a standing ladder seen: low and short, never called lying.
    EXPECT_EQ(stanceOf(1.0, 0.6, 0.5, 10, kRule).stance, Stance::kUnknown);
    // A low box too tall to lie flat (a crate on its side): unknown.
    EXPECT_EQ(stanceOf(2.0, 1.0, 0.95, 10, kRule).stance, Stance::kUnknown);
    // Too few sightings, or no size.
    EXPECT_EQ(stanceOf(3.0, 0.9, 0.1, 2, kRule).stance, Stance::kUnknown);
    EXPECT_EQ(stanceOf(0.0, 0.0, 1.0, 10, kRule).stance, Stance::kUnknown);
}

TEST(StanceOf, ConfidenceGrowsPastTheThreshold)
{
    const StanceResult at = stanceOf(1.0, 0.5, 1.2, 10, kRule);
    const StanceResult far = stanceOf(1.0, 0.5, 2.4, 10, kRule);
    EXPECT_NEAR(at.confidence, 0.5, 1e-9);
    EXPECT_NEAR(far.confidence, 1.0, 1e-9);
    EXPECT_DOUBLE_EQ(stanceOf(1.3, 1.1, 1.3, 10, kRule).confidence, 0.0);
}

TEST(FootprintPoints, CoversTheRotatedRectangleEdgeToEdge)
{
    const auto points = footprintPoints({2.0, -1.0}, std::numbers::pi / 2.0, 3.0, 1.0, 0.1, 0.5);
    ASSERT_EQ(points.size(), 31U * 11U);
    double min_x = 1e9;
    double max_x = -1e9;
    double min_y = 1e9;
    double max_y = -1e9;
    for (const auto & p : points)
    {
        min_x = std::min<double>(min_x, p[0]);
        max_x = std::max<double>(max_x, p[0]);
        min_y = std::min<double>(min_y, p[1]);
        max_y = std::max<double>(max_y, p[1]);
        EXPECT_FLOAT_EQ(p[2], 0.5F);
    }
    // Long side along y (yaw 90 deg): 3 m in y, 1 m in x, centred on (2, -1).
    EXPECT_NEAR(max_y - min_y, 3.0, 1e-5);
    EXPECT_NEAR(max_x - min_x, 1.0, 1e-5);
    EXPECT_NEAR((max_x + min_x) / 2.0, 2.0, 1e-5);
    EXPECT_NEAR((max_y + min_y) / 2.0, -1.0, 1e-5);
}

TEST(FootprintPoints, RejectsABadSpacing)
{
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, 1.0, 1.0, 0.0, 0.5).empty());
    EXPECT_TRUE(footprintPoints({0.0, 0.0}, 0.0, -1.0, 1.0, 0.1, 0.5).empty());
}

}  // namespace
}  // namespace sighthound_perception
