/**
 * @file lidar_depth.hpp
 * @brief A sparse depth image for a camera without depth, from lidar points.
 */

#pragma once

#include <array>
#include <span>
#include <vector>

#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

/// How lidar points become depth pixels.
struct SplatRule
{
    int half_px = 2;     ///< Each point fills a square this far either side of its pixel, px.
    float min_m = 0.25;  ///< Nearer points are left out, m.
    float max_m = 8.0;   ///< And farther ones, m.
};

/// The farthest depth a 16-bit millimetre image holds, m.
inline constexpr double kMaxImageDepthM = 65.5;

/**
 * @brief Checks the rule once, where it is loaded.
 * @param[in] rule The rule.
 * @throws std::invalid_argument Naming the first value out of its range, and the value.
 */
void validate(const SplatRule & rule);

/**
 * @brief Draws points into a depth image: each a small square at its pixel, the nearest kept.
 *
 * @param[in] points Points in the camera's optical frame (z forward, x right, y down), m; one
 *                   whose x, y or z is not finite is left out.
 * @param[in] camera The camera.
 * @param[in] rule   Splat size and depth limits.
 * @return Row-major depth along the optical axis (z), m; NaN where no point fell.
 */
[[nodiscard]] std::vector<float> lidarDepth(
    std::span<const std::array<float, 3>> points, const Pinhole & camera, const SplatRule & rule);

}  // namespace sighthound_perception
