/**
 * @file test_masked_view.cpp
 * @brief Masked depth to points (erosion, depth window, holes, a box partly outside the image)
 *        and the ray through a mask's top (its column, cut by the frame or not).
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <opencv2/core.hpp>
#include <optional>
#include <stdexcept>

#include "sighthound_perception/masked_view.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{
namespace
{

/// The value a test needs from an optional: an empty one fails the test (as an exception).
template <typename T>
T valueOf(const std::optional<T> & optional)
{
    if (!optional.has_value())
    {
        throw std::runtime_error("expected a value");
    }
    return *optional;
}

const Pinhole kCamera{.fx = 100.0, .fy = 100.0, .cx = 50.0, .cy = 40.0, .width = 100, .height = 80};

/// An 80 x 100 depth image, @p metres everywhere.
cv::Mat depthOf(float metres)
{
    return {80, 100, CV_32FC1, cv::Scalar(metres)};
}

/// A full mask over @p roi.
InstanceMask boxMask(const cv::Rect & roi)
{
    return {roi, cv::Mat(roi.size(), CV_8UC1, cv::Scalar(255))};
}

TEST(MaskedPoints, BackProjectsTheErodedMask)
{
    const auto points = maskedPoints(boxMask({40, 30, 20, 20}), depthOf(2.0F), kCamera, 3, {});
    // A 20 px square eroded by 3 px on each side.
    ASSERT_EQ(points.size(), 14U * 14U);
    // The first kept pixel is (43, 33): x = (43 - 50) / 100 * 2, y = (33 - 40) / 100 * 2.
    EXPECT_NEAR(points.front().x, -0.14, 1e-5);
    EXPECT_NEAR(points.front().y, -0.14, 1e-5);
    EXPECT_NEAR(points.front().z, 2.0, 1e-6);
    EXPECT_EQ(maskedPoints(boxMask({40, 30, 20, 20}), depthOf(2.0F), kCamera, 0, {}).size(), 400U);
}

TEST(MaskedPoints, LeavesOutDepthOutsideTheWindowAndHoles)
{
    cv::Mat depth = depthOf(2.0F);
    depth(cv::Rect(40, 30, 10, 20)).setTo(5.0F);  // beyond the 3 m window
    depth.at<float>(45, 55) = std::numeric_limits<float>::quiet_NaN();
    depth.at<float>(46, 55) = 0.0F;
    const auto points = maskedPoints(boxMask({40, 30, 20, 20}), depth, kCamera, 0, {0.28, 3.0});
    EXPECT_EQ(points.size(), 200U - 2U);
}

TEST(MaskedPoints, ClipsABoxPartlyOutsideTheImageAndRefusesBadMasks)
{
    EXPECT_EQ(maskedPoints(boxMask({90, 70, 20, 20}), depthOf(2.0F), kCamera, 0, {}).size(), 100U);
    EXPECT_TRUE(maskedPoints(boxMask({200, 200, 5, 5}), depthOf(2.0F), kCamera, 0, {}).empty());
    const InstanceMask wrong_size{{40, 30, 20, 20}, cv::Mat(10, 10, CV_8UC1, cv::Scalar(255))};
    EXPECT_TRUE(maskedPoints(wrong_size, depthOf(2.0F), kCamera, 0, {}).empty());
    const cv::Mat millimetres(80, 100, CV_16UC1, cv::Scalar(2000));
    EXPECT_TRUE(maskedPoints(boxMask({40, 30, 20, 20}), millimetres, kCamera, 0, {}).empty());
}

TEST(MaskTop, RayThroughTheTopRowsMeanColumn)
{
    const InstanceMask instance{{20, 10, 30, 40}, cv::Mat::zeros(40, 30, CV_8UC1)};
    instance.mask(cv::Rect(10, 5, 4, 30)).setTo(255);  // columns 30-33 of the image, from row 15
    instance.mask(cv::Rect(0, 30, 30, 5)).setTo(255);  // a rung lower down: not the top
    const TopRay top = valueOf(maskTop(instance, kCamera, 2, 2));
    EXPECT_NEAR(top.direction.x, (31.5 - 50.0) / 100.0, 1e-5);
    EXPECT_NEAR(top.direction.y, (15.0 - 40.0) / 100.0, 1e-5);
    EXPECT_FLOAT_EQ(top.direction.z, 1.0F);
    EXPECT_FALSE(top.cut_by_frame);
}

TEST(MaskTop, AMaskAtTheFramesTopIsCutAndAnEmptyOneHasNone)
{
    const TopRay top = valueOf(maskTop(boxMask({20, 1, 10, 10}), kCamera, 2, 2));
    EXPECT_TRUE(top.cut_by_frame);
    const InstanceMask empty{{20, 10, 5, 5}, cv::Mat::zeros(5, 5, CV_8UC1)};
    EXPECT_FALSE(maskTop(empty, kCamera, 2, 2).has_value());
}

}  // namespace
}  // namespace sighthound_perception
