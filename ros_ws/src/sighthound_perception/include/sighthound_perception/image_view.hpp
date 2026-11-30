/**
 * @file image_view.hpp
 * @brief Checked views of image buffers: a 16-bit depth image, a mono mask, a camera's
 *        intrinsics against the image they go with. A buffer that does not hold what its header
 *        says gives no view.
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <opencv2/core.hpp>
#include <optional>
#include <span>
#include <string_view>

#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

/// An image's header and bytes, as a message carries them; the bytes are not copied.
struct ImageRef
{
    std::string_view encoding;
    std::uint32_t width = 0;   ///< px.
    std::uint32_t height = 0;  ///< px.
    std::uint32_t step = 0;    ///< Bytes per row.
    bool big_endian = false;
    std::span<const std::uint8_t> data;
};

/**
 * @brief Whether the buffer holds every row the header declares.
 * @param[in] image          The image.
 * @param[in] bytes_per_pixel One pixel's size in its encoding.
 * @return True for a non-empty image whose step covers a row and whose data covers all rows.
 */
[[nodiscard]] bool rowsSound(const ImageRef & image, std::size_t bytes_per_pixel);

/**
 * @brief The depth of a 16UC1 image (millimetres) as a row-major span of width x height values.
 * @param[in] image The image.
 * @return The values, or none for another encoding, a big-endian buffer, padded rows, a short
 *         or misaligned buffer.
 */
[[nodiscard]] std::optional<std::span<const std::uint16_t>> depthMillimetres(
    const ImageRef & image);

/**
 * @brief Whether an image is a mono8 mask whose buffer holds all its rows.
 * @param[in] image The image.
 * @return True for mono8 with a step of at least its width and data for every row.
 */
[[nodiscard]] bool isMask(const ImageRef & image);

/**
 * @brief The pixels of an image as a cv::Mat over its buffer, no copy.
 * @param[in] image   The image; its buffer must outlive the result.
 * @param[in] type    The OpenCV type the encoding stands for, such as CV_8UC1.
 * @param[in] encoding The encoding it must have, such as "mono8".
 * @return The matrix, or an empty one for another encoding or a short buffer.
 */
[[nodiscard]] cv::Mat pixelsOf(const ImageRef & image, int type, std::string_view encoding);

/**
 * @brief Depth in metres from a 16UC1 (millimetres, as RealSense and lidar_depth send it) or
 *        32FC1 (metres) image.
 * @param[in] image The depth image.
 * @return CV_32FC1 metres, or an empty matrix for any other encoding or a short buffer.
 */
[[nodiscard]] cv::Mat depthMetres(const ImageRef & image);

/**
 * @brief Whether a colour and a depth frame are close enough in time to be read together.
 * @param[in] color_s   The colour frame's stamp, s.
 * @param[in] depth_s   The depth frame's stamp, s.
 * @param[in] max_gap_s The largest gap, s.
 * @return True when the stamps differ by at most @p max_gap_s.
 */
[[nodiscard]] inline bool framesPaired(double color_s, double depth_s, double max_gap_s)
{
    return std::abs(color_s - depth_s) <= max_gap_s;
}

/**
 * @brief A camera's intrinsics for an image, when the two agree.
 * @param[in] intrinsics The intrinsics with the size they were calibrated at (CameraInfo).
 * @param[in] width      The image's width, px.
 * @param[in] height     The image's height, px.
 * @return The camera, or none when the sizes differ, a focal length is not positive and finite,
 *         or a size is zero.
 */
[[nodiscard]] std::optional<Pinhole> pinholeFor(
    const Pinhole & intrinsics, std::uint32_t width, std::uint32_t height);

}  // namespace sighthound_perception
