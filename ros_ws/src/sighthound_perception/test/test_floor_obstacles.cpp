/**
 * @file test_floor_obstacles.cpp
 * @brief Low obstacles from depth: a floor seen by a tilted camera, the floor's fit under a shaking
 *        trunk, the split by height, and what persistence keeps.
 */

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "sighthound_perception/floor_obstacles.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{
namespace
{

/// A floor 0.03 m off z = 0 and tilted 3 deg about x, as a step's shake leaves it, with a 0.10 m
/// box on it at x 1.5 to 1.7 m and a 0.03 m board at x 2.0 to 2.2 m.
std::vector<Point3f> shakenFloor()
{
    const double tilt = 3.0 * std::numbers::pi / 180.0;
    std::vector<Point3f> points;
    for (int i = 0; i < 60; ++i)
    {
        for (int j = -20; j <= 20; ++j)
        {
            const double x = 0.8 + (0.025 * i);
            const double y = 0.025 * j;
            double z = 0.03 + (y * std::tan(tilt));
            if (x >= 1.5 && x <= 1.7 && std::abs(y) <= 0.1)
            {
                z += 0.10;
            }
            else if (x >= 2.0 && x <= 2.2 && std::abs(y) <= 0.1)
            {
                z += 0.03;
            }
            points.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)});
        }
    }
    return points;
}

TEST(FitFloor, FindsAShakenFloorAndTheBoxOnItNotTheBoard)
{
    const FloorRule rule;
    const std::vector<Point3f> points = shakenFloor();
    const auto fitted = fitFloor(points, rule, 7);
    ASSERT_TRUE(fitted.has_value());
    const Plane floor = fitted.value_or(Plane{});
    EXPECT_NEAR(std::acos(floor.normal[2]), 3.0 * std::numbers::pi / 180.0, 0.005);  // 0.3 deg
    EXPECT_NEAR(floor.height({1.0F, 0.0F, 0.03F}), 0.0, 0.005);                      // 5 mm
    const FloorSplit split = splitByFloor(points, floor, rule);
    ASSERT_FALSE(split.obstacles.empty());
    for (const Point3f & p : split.obstacles)
    {
        EXPECT_GE(p[0], 1.5F - 1e-4F);
        EXPECT_LE(p[0], 1.7F + 1e-4F);  // the box only: the 3 cm board is under 5 cm
    }
    EXPECT_GT(split.floor.size(), points.size() / 2);
}

TEST(FitFloor, NoneWithTooFewPointsOrOnlyAWall)
{
    const FloorRule rule;
    EXPECT_FALSE(fitFloor({}, rule, 1).has_value());
    std::vector<Point3f> wall;
    for (int i = 0; i < 40; ++i)
    {
        for (int j = 0; j < 20; ++j)
        {
            wall.push_back({1.0F, 0.02F * static_cast<float>(i), 0.005F * static_cast<float>(j)});
        }
    }
    EXPECT_FALSE(fitFloor(wall, rule, 1).has_value());  // vertical: too tilted to be a floor
}

TEST(BackProject, AFloorSeenFromAboveLiesAtZeroAndTheRobotsOwnPartIsDropped)
{
    // 0.6 m up at x 0.4 m, looking 45 deg down: optical x right, y down, z ahead.
    const double s = std::sin(std::numbers::pi / 4.0);
    const std::array<double, 12> base_from_camera{
        0.0, -s, s, 0.4, -1.0, 0.0, 0.0, 0.0, 0.0, -s, -s, 0.6};
    const Pinhole camera{.fx = 40.0, .fy = 40.0, .cx = 32.0, .cy = 24.0, .width = 64, .height = 48};
    std::vector<std::uint16_t> depth(std::size_t{64} * 48, 0);
    for (int v = 0; v < 48; ++v)
    {
        for (int u = 0; u < 64; ++u)
        {
            // Where the pixel's ray (optical direction with z = 1) meets the floor: its height
            // per metre of depth does not depend on the column.
            const double dy = (v - 24.0) / 40.0;
            const double down = (-s * dy) - s;  // the ray's z in the base frame per metre of depth
            if (down < -1e-3)
            {
                depth[(static_cast<std::size_t>(v) * 64) + static_cast<std::size_t>(u)] =
                    static_cast<std::uint16_t>(std::lround(0.6 / -down * 1000.0));
            }
        }
    }
    depth[0] = 0;  // no reading there
    FloorRule rule;
    rule.stride_px = 1;
    rule.body_m = {0.65, 0.35};
    const std::vector<Point3f> points = backProject(depth, camera, base_from_camera, rule);
    ASSERT_GT(points.size(), 1000U);
    for (const Point3f & p : points)
    {
        EXPECT_NEAR(p[2], 0.0, 0.002);  // 2 mm: the millimetre depths
        EXPECT_FALSE(std::abs(p[0]) < 0.65F && std::abs(p[1]) < 0.35F);
    }
}

TEST(Persistence, KeepsAVoxelSeenInEnoughOfTheLastImages)
{
    Persistence persistence(0.05, 3, 2);
    const Point3f box{1.02F, 0.01F, 0.07F};
    const Point3f once{2.02F, 0.01F, 0.07F};
    persistence.add(std::vector{box, once});
    EXPECT_TRUE(persistence.kept().empty());
    persistence.add(std::vector{box, box});  // twice in one image counts once
    ASSERT_EQ(persistence.kept().size(), 1U);
    EXPECT_NEAR(persistence.kept()[0][0], 1.025, 1e-6);  // its voxel's centre
    persistence.add({});
    persistence.add({});
    EXPECT_TRUE(persistence.kept().empty());  // out of the window
}

TEST(Persistence, ARefusedVoxelSizeStopsTheNodeInsteadOfDividingByZero)
{
    EXPECT_THROW(Persistence(0.0, 5, 3), std::invalid_argument);
    EXPECT_THROW(Persistence(-0.05, 5, 3), std::invalid_argument);
    EXPECT_THROW(Persistence(std::nan(""), 5, 3), std::invalid_argument);
    EXPECT_NO_THROW(Persistence(0.05, 0, 3));  // a window of 0 counts as 1
}

TEST(Persistence, APointPastTheKeyRangeDoesNotMarkAFarawayVoxel)
{
    Persistence persistence(0.05, 3, 1);
    // 2^20 voxels of 5 cm is 52 km: this one used to wrap onto the voxel at 7.6 km of the origin.
    persistence.add(std::vector{Point3f{60000.0F, 0.0F, 0.0F}, Point3f{1.0F, 0.0F, 0.0F}});
    EXPECT_EQ(persistence.kept().size(), 1U);
}

TEST(FloorRule, ValidateRefusesWhatWouldDivideByZeroOrWrap)
{
    EXPECT_NO_THROW(validate(FloorRule{.body_m = {0.65, 0.35}}));
    FloorRule bad;
    bad.stride_px = 0;
    EXPECT_THROW(validate(bad), std::invalid_argument);
    bad = FloorRule{};
    bad.max_range_m = bad.min_range_m;
    EXPECT_THROW(validate(bad), std::invalid_argument);
    bad = FloorRule{};
    bad.iterations = 0;
    EXPECT_THROW(validate(bad), std::invalid_argument);
    bad = FloorRule{};
    bad.min_inlier_share = 1.5;
    EXPECT_THROW(validate(bad), std::invalid_argument);
    bad = FloorRule{};
    bad.max_height_m = bad.min_height_m;
    EXPECT_THROW(validate(bad), std::invalid_argument);
}

}  // namespace
}  // namespace sighthound_perception
