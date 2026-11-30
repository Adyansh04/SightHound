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

#include "sighthound_perception/params.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

void validate(const SplatRule & rule)
{
    requireParam(rule.half_px >= 0, "splat_half_px", rule.half_px);
    requireParam(std::isfinite(rule.min_m) && rule.min_m > 0.0F, "min_depth_m", rule.min_m);
    requireParam(
        std::isfinite(rule.max_m) && rule.max_m > rule.min_m && rule.max_m <= kMaxImageDepthM,
        "max_depth_m",
        rule.max_m);
}

std::vector<float> lidarDepth(
    std::span<const std::array<float, 3>> points, const Pinhole & camera, const SplatRule & rule)
{
    std::vector<float> depth(
        static_cast<std::size_t>(camera.width) * static_cast<std::size_t>(camera.height),
        std::numeric_limits<float>::quiet_NaN());
    for (const auto & [x, y, z] : points)
    {
        // NaN fails both comparisons; an infinite x or y has no pixel.
        const bool in_range =
            z >= rule.min_m && z <= rule.max_m && std::isfinite(x) && std::isfinite(y);
        if (!in_range)
        {
            continue;
        }
        const double u_px = (camera.fx * x / z) + camera.cx;
        const double v_px = (camera.fy * y / z) + camera.cy;
        // A pixel this far out is off any image, and would not fit an int.
        constexpr double kFarPx = 1e6;
        if (std::abs(u_px) > kFarPx || std::abs(v_px) > kFarPx)
        {
            continue;
        }
        const auto u = static_cast<int>(std::lround(u_px));
        const auto v = static_cast<int>(std::lround(v_px));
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
