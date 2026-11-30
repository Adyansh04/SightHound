#include <gtest/gtest.h>

#include <cstddef>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

#include "sam3_inference/image_preprocess.hpp"
#include "sam3_inference/mask_postprocess.hpp"

namespace sam3_inference
{
namespace
{

TEST(Preprocess, ScalesToMinusOneAndOneInThreePlanes)
{
    const cv::Mat      rgb(10, 20, CV_8UC3, cv::Scalar(0, 255, 51));
    cv::Mat            resized;
    cv::Mat            normalised;
    const std::size_t  plane = static_cast<std::size_t>(kInputSizePx) * kInputSizePx;
    std::vector<float> planar(3 * plane);
    preprocessImage(rgb, resized, normalised, planar.data());
    EXPECT_EQ(resized.size(), cv::Size(kInputSizePx, kInputSizePx));
    EXPECT_NEAR(planar[0], -1.0F, 1e-6F);
    EXPECT_NEAR(planar[plane], 1.0F, 1e-6F);
    EXPECT_NEAR(planar[(2 * plane) + plane - 1], (51.0F / 127.5F) - 1.0F, 1e-6F);
}

TEST(MaskFromLogits, CropsToTheBoxOfTheLogitsAboveZero)
{
    cv::Mat logits(8, 8, CV_32F, cv::Scalar(-1.0F));
    logits(cv::Rect(2, 4, 3, 2)).setTo(1.0F);
    cv::Mat                       upsampled;
    const std::optional<MaskCrop> crop = maskFromLogits(logits, cv::Size(8, 8), upsampled);
    ASSERT_TRUE(crop.has_value());
    EXPECT_EQ(crop->box, cv::Rect(2, 4, 3, 2));
    EXPECT_EQ(crop->mask.size(), cv::Size(3, 2));
    EXPECT_EQ(cv::countNonZero(crop->mask), 6);
}

TEST(MaskFromLogits, NothingAboveZeroGivesNoMask)
{
    const cv::Mat logits(8, 8, CV_32F, cv::Scalar(-0.5F));
    cv::Mat       upsampled;
    EXPECT_FALSE(maskFromLogits(logits, cv::Size(16, 16), upsampled).has_value());
}

TEST(SortBestFirst, OrdersFromTheFirstIndexAndKeepsTies)
{
    std::vector<Instance> instances;
    instances.push_back({ "old", 0.1F, {}, {} });
    instances.push_back({ "a", 0.5F, {}, {} });
    instances.push_back({ "b", 0.9F, {}, {} });
    instances.push_back({ "c", 0.5F, {}, {} });
    sortBestFirst(instances, 1);
    ASSERT_EQ(instances.size(), 4U);
    EXPECT_EQ(instances[0].label, "old");
    EXPECT_EQ(instances[1].label, "b");
    EXPECT_EQ(instances[2].label, "a");
    EXPECT_EQ(instances[3].label, "c");
}

}  // namespace
}  // namespace sam3_inference
