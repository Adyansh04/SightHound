/**
 * @file semantic_mask.hpp
 * @brief What the semantic costmap layer reads from a camera: a label mask of the segmenter's
 *        instances and the camera's points on the same grid, both at a stride of the image.
 */

#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "sighthound_perception/floor_obstacles.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

/// One instance as the segmenter gives it: its mask cropped to its box.
struct Instance
{
    std::uint8_t class_id = 0;  ///< From 1: the prompt's place in the prompt list, plus one.
    float score = 0.0F;         ///< 0 to 1.
    int x = 0;                  ///< The box's left column, px.
    int y = 0;                  ///< The box's top row, px.
    int width = 0;              ///< px.
    int height = 0;             ///< px.
    std::span<const std::uint8_t> mask;  ///< width x height, row-major, non-zero inside.
};

/**
 * @brief A label mask of an image at a stride: each cell the class of the best-scoring instance
 *        holding the cell's pixel (its top left), 0 where none does.
 * @param[in] image_width  The image's width, px.
 * @param[in] image_height The image's height, px.
 * @param[in] stride       Every n-th pixel of every n-th row; 1 or more.
 * @param[in] instances    The instances.
 * @return (image_height / stride) x (image_width / stride) labels, row-major.
 */
[[nodiscard]] std::vector<std::uint8_t> labelMask(
    int image_width, int image_height, int stride, std::span<const Instance> instances);

/**
 * @brief An organised cloud of a depth image on the same grid as labelMask(): each cell's pixel
 *        back-projected into the camera's optical frame.
 * @param[in] depth_mm    Row-major depths, mm, 0 for none; the camera's size.
 * @param[in] camera      The intrinsics.
 * @param[in] stride      As for labelMask().
 * @param[in] min_range_m Nearer depths are no point, m.
 * @param[in] max_range_m And farther ones, m.
 * @return The points, row-major; NaN where there is no point.
 */
[[nodiscard]] std::vector<Point3f> organisedPoints(
    std::span<const std::uint16_t> depth_mm,
    const Pinhole & camera,
    int stride,
    double min_range_m,
    double max_range_m);

}  // namespace sighthound_perception
