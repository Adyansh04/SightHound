#pragma once

#include <cstddef>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

#include "sam3_inference/sam3_engine.hpp"

namespace sam3_inference
{

/// A mask cropped to its bounding box.
struct MaskCrop
{
    cv::Rect box;   ///< Bounding box of the mask in the image, pixels.
    cv::Mat  mask;  ///< CV_8UC1 mask cropped to `box`, 255 inside.
};

/**
 * @brief Turns a decoder mask's logits into a mask at the image's size, as SAM 3 does: bilinear
 *        to the image size, then the sigmoid above 0.5, i.e. logits above 0.
 * @param[in]     logits    CV_32F logits, square.
 * @param[in]     image_size The image's size.
 * @param[in,out] upsampled Scratch for the resized logits, reused between calls.
 * @return The cropped mask; none when no pixel is above the threshold.
 */
[[nodiscard]] std::optional<MaskCrop>
maskFromLogits(const cv::Mat& logits, const cv::Size& image_size, cv::Mat& upsampled);

/**
 * @brief Orders the instances from @p first on, best score first; equal scores keep their order.
 * @param[in,out] instances The instances.
 * @param[in]     first     Index of the first instance of the prompt.
 */
void sortBestFirst(std::vector<Instance>& instances, std::size_t first);

}  // namespace sam3_inference
