/**
 * @file lidar_depth.cpp
 * @brief Lidar points drawn into a sparse depth image.
 */

#include "sighthound_perception/lidar_depth.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <vector>

#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

std::vector<float> lidarDepth(
    std::span<const std::array<float, 3>> points, const Pinhole & camera, const SplatRule & rule)
{
    std::vector<float> depth(
        static_cast<std::size_t>(camera.width) * static_cast<std::size_t>(camera.height),
        std::numeric_limits<float>::quiet_NaN());
    for (const auto & [x, y, z] : points)
    {
        // NaN fails both comparisons and is left out.
        const bool in_range = z >= rule.min_m && z <= rule.max_m;
        if (!in_range)
        {
            continue;
        }
        const auto u = static_cast<int>(std::lround(camera.fx * x / z + camera.cx));
        const auto v = static_cast<int>(std::lround(camera.fy * y / z + camera.cy));
        for (int row = std::max(v - rule.half_px, 0);
             row <= std::min(v + rule.half_px, camera.height - 1);
             ++row)
        {
            for (int col = std::max(u - rule.half_px, 0);
                 col <= std::min(u + rule.half_px, camera.width - 1);
                 ++col)
            {
                float & pixel = depth[(static_cast<std::size_t>(row) * camera.width) + col];
                // The nearest wins: a point seen through a gap never covers the one in front.
                if (std::isnan(pixel) || z < pixel)
                {
                    pixel = z;
                }
            }
        }
    }
    return depth;
}

}  // namespace sighthound_perception
