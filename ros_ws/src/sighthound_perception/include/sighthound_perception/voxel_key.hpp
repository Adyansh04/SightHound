/**
 * @file voxel_key.hpp
 * @brief A voxel of a point cloud as one 63-bit key, 21 bits an axis.
 */

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace sighthound_perception
{

/// Voxel indices run from -kVoxelHalf to kVoxelHalf - 1 on each axis (a 100 km span at 0.1 m).
inline constexpr std::int64_t kVoxelHalf = std::int64_t{1} << 20;

/**
 * @brief The key of the voxel holding a point.
 * @param[in] p       The point, m.
 * @param[in] voxel_m The voxel's edge, m; must be positive.
 * @return The key, or none for a point that is not finite or whose voxel is outside the key's
 *         range (it would share a key with a faraway voxel).
 */
[[nodiscard]] inline std::optional<std::uint64_t> voxelKey(
    const std::array<double, 3> & p, double voxel_m)
{
    std::uint64_t key = 0;
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        const double cell = std::floor(p.at(axis) / voxel_m);
        if (!(cell >= static_cast<double>(-kVoxelHalf) && cell < static_cast<double>(kVoxelHalf)))
        {
            return std::nullopt;
        }
        key |= static_cast<std::uint64_t>(static_cast<std::int64_t>(cell) + kVoxelHalf)
               << (21U * axis);
    }
    return key;
}

/**
 * @brief The centre of a voxel.
 * @param[in] key     A key from voxelKey().
 * @param[in] voxel_m The voxel's edge it was made with, m.
 * @return The centre, m.
 */
[[nodiscard]] inline std::array<double, 3> voxelCentre(std::uint64_t key, double voxel_m)
{
    constexpr std::uint64_t kMask = (std::uint64_t{1} << 21) - 1;
    std::array<double, 3> centre{};
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        const auto index = static_cast<std::int64_t>((key >> (21U * axis)) & kMask) - kVoxelHalf;
        centre.at(axis) = (static_cast<double>(index) + 0.5) * voxel_m;
    }
    return centre;
}

}  // namespace sighthound_perception
