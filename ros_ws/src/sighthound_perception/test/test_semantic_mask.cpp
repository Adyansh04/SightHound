/**
 * @file test_semantic_mask.cpp
 * @brief The semantic layer's inputs: instances painted on the label grid, the best score winning,
 *        and the points on the same grid.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "sighthound_perception/pinhole.hpp"
#include "sighthound_perception/semantic_mask.hpp"

namespace sighthound_perception
{
namespace
{

TEST(LabelMask, InstancesLandOnTheirCellsAndTheBetterScoreWins)
{
    // A 40 x 20 image at stride 4: a 10 x 5 grid.
    const std::vector<std::uint8_t> full(std::size_t{16} * 8, 255);
    const std::vector<std::uint8_t> half = [] {
        std::vector<std::uint8_t> m(std::size_t{8} * 8, 0);
        for (std::size_t row = 0; row < 8; ++row)
        {
            for (std::size_t col = 0; col < 4; ++col)
            {
                m[(row * 8) + col] = 255;  // its left half only
            }
        }
        return m;
    }();
    const std::vector<Instance> instances{
        {.class_id = 1, .score = 0.6F, .x = 4, .y = 4, .width = 16, .height = 8, .mask = full},
        {.class_id = 2, .score = 0.9F, .x = 12, .y = 4, .width = 8, .height = 8, .mask = half},
        {.class_id = 3, .score = 0.9F, .x = 0, .y = 0, .width = 8, .height = 8, .mask = {}},
    };
    const auto labels = labelMask(40, 20, 4, instances);
    ASSERT_EQ(labels.size(), 50U);
    const auto at = [&](std::size_t col, std::size_t row) {
        return labels[(row * 10) + col];
    };
    EXPECT_EQ(at(1, 1), 1);  // pixel (4, 4): the first instance only
    EXPECT_EQ(at(3, 1), 2);  // pixel (12, 4): both, the better score wins
    EXPECT_EQ(at(4, 1), 1);  // pixel (16, 4): outside the second's left half
    EXPECT_EQ(at(0, 0), 0);  // the third has no mask to fill its box
    EXPECT_EQ(at(5, 1), 0);  // pixel (20, 4): past the first's box
}

TEST(OrganisedPoints, OnTheMasksGridWithNanWhereThereIsNoDepth)
{
    const Pinhole camera{.fx = 10.0, .fy = 10.0, .cx = 4.0, .cy = 2.0, .width = 8, .height = 4};
    std::vector<std::uint16_t> depth(32U, 2000);
    depth[2] = 0;  // pixel (2, 0): no reading
    const auto points = organisedPoints(depth, camera, 2, 0.3, 5.0);
    ASSERT_EQ(points.size(), 8U);  // 4 x 2
    EXPECT_TRUE(std::isnan(points[1][2]));
    EXPECT_NEAR(points[0][0], -0.8, 1e-6);  // (0 - 4) * 2 m / 10 px
    EXPECT_NEAR(points[0][2], 2.0, 1e-6);
    EXPECT_NEAR(points[5][1], 0.0, 1e-6);  // row 1 is pixel row 2, the principal point's
}

TEST(LabelMask, ABoxStartingLeftOfOrAboveTheImageIsClippedNotReadOutOfRange)
{
    // 8 x 8 mask whose box starts at (-4, -4): only its lower right quarter is in the image.
    const std::vector<std::uint8_t> full(std::size_t{8} * 8, 255);
    const std::vector<Instance> instances{
        {.class_id = 1, .score = 0.9F, .x = -4, .y = -4, .width = 8, .height = 8, .mask = full}};
    const auto labels = labelMask(40, 20, 4, instances);
    ASSERT_EQ(labels.size(), 50U);
    EXPECT_EQ(labels[0], 1);   // pixel (0, 0)
    EXPECT_EQ(labels[1], 0);   // pixel (4, 0) lies outside the box (x from -4 to 4)
    EXPECT_EQ(labels[10], 0);  // pixel (0, 4)
}

}  // namespace
}  // namespace sighthound_perception
