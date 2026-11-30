/**
 * @file image_view.cpp
 * @brief Checked views of image buffers.
 */

#include "sighthound_perception/image_view.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

bool rowsSound(const ImageRef & image, std::size_t bytes_per_pixel)
{
    if (image.width == 0 || image.height == 0)
    {
        return false;
    }
    const std::size_t row_bytes = static_cast<std::size_t>(image.width) * bytes_per_pixel;
    // data.size() >= step * height, written so that the product cannot overflow.
    return image.step >= row_bytes && image.data.size() / image.height >= image.step;
}

std::optional<std::span<const std::uint16_t>> depthMillimetres(const ImageRef & image)
{
    if (image.encoding != "16UC1" || image.big_endian || !rowsSound(image, sizeof(std::uint16_t))
        || image.step != image.width * sizeof(std::uint16_t)
        || reinterpret_cast<std::uintptr_t>(image.data.data()) % alignof(std::uint16_t) != 0)
    {
        return std::nullopt;
    }
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the buffer's bytes as uint16
    const auto * values = reinterpret_cast<const std::uint16_t *>(image.data.data());
    return std::span<const std::uint16_t>(
        values, static_cast<std::size_t>(image.width) * image.height);
}

bool isMask(const ImageRef & image)
{
    return image.encoding == "mono8" && rowsSound(image, 1);
}

cv::Mat pixelsOf(const ImageRef & image, int type, std::string_view encoding)
{
    if (image.encoding != encoding
        || !rowsSound(image, static_cast<std::size_t>(CV_ELEM_SIZE(type))))
    {
        return {};
    }
    // cv::Mat has no read-only view; the buffer outlives the Mat and is only read through it.
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast)
    auto * pixels = const_cast<std::uint8_t *>(image.data.data());
    return {
        static_cast<int>(image.height), static_cast<int>(image.width), type, pixels, image.step};
}

cv::Mat depthMetres(const ImageRef & image)
{
    cv::Mat metres = pixelsOf(image, CV_32FC1, "32FC1");
    if (!metres.empty())
    {
        return metres;
    }
    const cv::Mat millimetres = pixelsOf(image, CV_16UC1, "16UC1");
    cv::Mat converted;
    if (!millimetres.empty())
    {
        millimetres.convertTo(converted, CV_32FC1, 0.001);
    }
    return converted;
}

std::optional<Pinhole> pinholeFor(
    const Pinhole & intrinsics, std::uint32_t width, std::uint32_t height)
{
    if (width == 0 || height == 0 || intrinsics.width != static_cast<int>(width)
        || intrinsics.height != static_cast<int>(height) || !std::isfinite(intrinsics.fx)
        || !std::isfinite(intrinsics.fy) || intrinsics.fx <= 0.0 || intrinsics.fy <= 0.0)
    {
        return std::nullopt;
    }
    return intrinsics;
}

}  // namespace sighthound_perception
