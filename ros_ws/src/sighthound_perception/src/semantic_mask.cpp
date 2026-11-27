/**
 * @file semantic_mask.cpp
 * @brief The label mask and the organised points the semantic costmap layer reads.
 */

#include "sighthound_perception/semantic_mask.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

#include "sighthound_perception/floor_obstacles.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

std::vector<std::uint8_t> labelMask(
    int image_width, int image_height, int stride, std::span<const Instance> instances)
{
    const int step = std::max(stride, 1);
    const int cols = std::max(image_width, 0) / step;
    const int rows = std::max(image_height, 0) / step;
    std::vector<std::uint8_t> labels(
        static_cast<std::size_t>(cols) * static_cast<std::size_t>(rows), 0);
    std::vector<float> best(labels.size(), -1.0F);
    for (const Instance & instance : instances)
    {
        if (instance.mask.size() < static_cast<std::size_t>(std::max(instance.width, 0))
                                       * static_cast<std::size_t>(std::max(instance.height, 0)))
        {
            continue;  // a mask that does not fill its box is no mask
        }
        // Only the cells whose pixel lies in the box.
        const int first_col = (std::max(instance.x, 0) + step - 1) / step;
        const int first_row = (std::max(instance.y, 0) + step - 1) / step;
        for (int r = first_row; r < rows && r * step < instance.y + instance.height; ++r)
        {
            for (int c = first_col; c < cols && c * step < instance.x + instance.width; ++c)
            {
                const auto in_box = (static_cast<std::size_t>(r * step - instance.y)
                                     * static_cast<std::size_t>(instance.width))
                                    + static_cast<std::size_t>(c * step - instance.x);
                const auto cell = (static_cast<std::size_t>(r) * static_cast<std::size_t>(cols))
                                  + static_cast<std::size_t>(c);
                if (instance.mask[in_box] != 0 && instance.score > best[cell])
                {
                    best[cell] = instance.score;
                    labels[cell] = instance.class_id;
                }
            }
        }
    }
    return labels;
}

std::vector<Point3f> organisedPoints(
    std::span<const std::uint16_t> depth_mm,
    const Pinhole & camera,
    int stride,
    double min_range_m,
    double max_range_m)
{
    const int step = std::max(stride, 1);
    const int cols = std::max(camera.width, 0) / step;
    const int rows = std::max(camera.height, 0) / step;
    constexpr float kNone = std::numeric_limits<float>::quiet_NaN();
    std::vector<Point3f> points(
        static_cast<std::size_t>(cols) * static_cast<std::size_t>(rows),
        Point3f{kNone, kNone, kNone});
    const auto width = static_cast<std::size_t>(std::max(camera.width, 0));
    if (camera.fx <= 0.0 || camera.fy <= 0.0
        || depth_mm.size() < width * static_cast<std::size_t>(std::max(camera.height, 0)))
    {
        return points;
    }
    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            const std::size_t pixel =
                (static_cast<std::size_t>(r * step) * width) + static_cast<std::size_t>(c * step);
            const double z = depth_mm[pixel] * 1e-3;
            if (z < min_range_m || z > max_range_m)
            {
                continue;
            }
            points
                [(static_cast<std::size_t>(r) * static_cast<std::size_t>(cols))
                 + static_cast<std::size_t>(c)] = {
                    static_cast<float>((c * step - camera.cx) * z / camera.fx),
                    static_cast<float>((r * step - camera.cy) * z / camera.fy),
                    static_cast<float>(z)};
        }
    }
    return points;
}

}  // namespace sighthound_perception
