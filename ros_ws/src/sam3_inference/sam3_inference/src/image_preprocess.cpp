#include "sam3_inference/image_preprocess.hpp"

#include <array>
#include <cstddef>
#include <opencv2/imgproc.hpp>

namespace sam3_inference
{

void preprocessImage(const cv::Mat& rgb, cv::Mat& resized, cv::Mat& normalised, float* planar)
{
    // As SAM 3's processor: stretched to 1008 x 1008, scaled to [-1, 1], planar.
    cv::resize(rgb, resized, cv::Size(kInputSizePx, kInputSizePx), 0.0, 0.0, cv::INTER_LINEAR);
    resized.convertTo(normalised, CV_32FC3, 1.0 / 127.5, -1.0);
    const std::size_t plane = static_cast<std::size_t>(kInputSizePx) * kInputSizePx;
    // The three planes of the pinned upload buffer: split writes straight into them.
    std::array<cv::Mat, 3> planes{
        cv::Mat(kInputSizePx, kInputSizePx, CV_32F, planar),
        cv::Mat(kInputSizePx, kInputSizePx, CV_32F, planar + plane),
        cv::Mat(kInputSizePx, kInputSizePx, CV_32F, planar + (2 * plane))
    };
    cv::split(normalised, planes.data());
}

}  // namespace sam3_inference
