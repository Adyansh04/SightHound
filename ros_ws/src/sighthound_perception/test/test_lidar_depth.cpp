/**
 * @file test_lidar_depth.cpp
 * @brief Lidar points land where the camera sees them, nearest first, within the depth limits.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

#include "sighthound_perception/lidar_depth.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{
namespace
{

const Pinhole kCamera{.fx = 100.0, .fy = 100.0, .cx = 50.0, .cy = 40.0, .width = 100, .height = 80};

float at(const std::vector<float> & depth, int u, int v)
{
    return depth[(static_cast<std::size_t>(v) * kCamera.width) + u];
}

TEST(LidarDepth, APointFillsItsSquareAtItsPixel)
{
    // 2 m ahead, 0.4 m right and 0.2 m down: pixel (70, 50).
    const std::vector<std::array<float, 3>> points{{0.4F, 0.2F, 2.0F}};
    const auto depth = lidarDepth(points, kCamera, SplatRule{.half_px = 1});
    EXPECT_FLOAT_EQ(at(depth, 70, 50), 2.0F);
    EXPECT_FLOAT_EQ(at(depth, 71, 51), 2.0F);  // the square's corner
    EXPECT_TRUE(std::isnan(at(depth, 72, 50)));
    EXPECT_TRUE(std::isnan(at(depth, 10, 10)));
}

TEST(LidarDepth, TheNearerPointWinsAndLimitsHold)
{
    const std::vector<std::array<float, 3>> points{
        {0.0F, 0.0F, 6.0F},   // a wall behind, at the image centre
        {0.0F, 0.0F, 3.0F},   // a rung in front of it, same pixel
        {0.0F, 0.0F, 0.1F},   // too near: the robot's own body
        {0.0F, 0.0F, 20.0F},  // too far
        {0.0F, 0.0F, -2.0F},  // behind the camera
    };
    const auto depth = lidarDepth(points, kCamera, SplatRule{.half_px = 0});
    EXPECT_FLOAT_EQ(at(depth, 50, 40), 3.0F);
    int filled = 0;
    for (const float pixel : depth)
    {
        filled += std::isnan(pixel) ? 0 : 1;
    }
    EXPECT_EQ(filled, 1);
}

TEST(LidarDepth, PointsOffTheImageAreClipped)
{
    const std::vector<std::array<float, 3>> points{{10.0F, 0.0F, 1.0F}, {0.49F, 0.0F, 1.0F}};
    const auto depth = lidarDepth(points, kCamera, SplatRule{.half_px = 2});
    // The second lands on u = 99, the last column: its square is cut at the border.
    EXPECT_FLOAT_EQ(at(depth, 99, 40), 1.0F);
    EXPECT_FLOAT_EQ(at(depth, 97, 40), 1.0F);
}

TEST(LidarDepth, APointWithAnInfiniteCoordinateIsLeftOut)
{
    const float inf = std::numeric_limits<float>::infinity();
    const std::vector<std::array<float, 3>> points{
        {inf, 0.0F, 2.0F}, {0.0F, -inf, 2.0F}, {1e30F, 0.0F, 2.0F}};
    const std::vector<float> depth = lidarDepth(points, kCamera, SplatRule{});
    EXPECT_TRUE(std::ranges::all_of(depth, [](float d) { return std::isnan(d); }));
}

TEST(LidarDepth, ValidateRefusesDepthsAUint16MillimetreImageCannotHold)
{
    EXPECT_NO_THROW(validate(SplatRule{}));
    SplatRule far;
    far.max_m = 70.0F;  // 70 000 mm wraps a uint16
    EXPECT_THROW(validate(far), std::invalid_argument);
    SplatRule inverted;
    inverted.min_m = 5.0F;
    inverted.max_m = 2.0F;
    EXPECT_THROW(validate(inverted), std::invalid_argument);
    SplatRule negative;
    negative.half_px = -1;
    EXPECT_THROW(validate(negative), std::invalid_argument);
}

}  // namespace
}  // namespace sighthound_perception
