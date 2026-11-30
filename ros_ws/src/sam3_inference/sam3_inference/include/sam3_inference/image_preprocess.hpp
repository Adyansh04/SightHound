#pragma once

#include <opencv2/core.hpp>

namespace sam3_inference
{

/// The side of the square image the model reads, pixels.
inline constexpr int kInputSizePx = 1008;

/**
 * @brief Prepares an image as SAM 3's processor does: stretched to kInputSizePx square, scaled to
 *        [-1, 1], and split into three planes.
 * @param[in]     rgb        A non-empty CV_8UC3 RGB image.
 * @param[in,out] resized    Scratch for the stretched image, reused between calls.
 * @param[in,out] normalised Scratch for the scaled image (CV_32FC3), reused between calls.
 * @param[out]    planar     3 * kInputSizePx * kInputSizePx floats: the red, green and blue
 *                           planes in turn.
 */
void preprocessImage(const cv::Mat& rgb, cv::Mat& resized, cv::Mat& normalised, float* planar);

}  // namespace sam3_inference
