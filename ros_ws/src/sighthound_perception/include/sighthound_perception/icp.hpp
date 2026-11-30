/**
 * @file icp.hpp
 * @brief The trimmed point-to-point ICP that places a library model on a ladder's points, and
 *        the poses it starts from.
 */

#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/geometry.hpp"
#include "sighthound_perception/match_params.hpp"
#include "sighthound_perception/model_library.hpp"

namespace sighthound_perception
{

/// Pairs fewer than this end an ICP run: the pose would follow noise.
inline constexpr std::size_t kMinPairs = 20;

/// A model's placement: map = rotation * model + translation.
struct Pose
{
    Mat3 rotation = kIdentity;
    Vec3 translation{};
    double anchor_z = 0.0;  ///< The floor-aligned height the z shift is measured from, m.
};

/// A point and the model surface point it pairs with.
struct Pair
{
    double distance_m;
    Vec3 seen;   ///< The point, map.
    Vec3 model;  ///< Its surface point, map.
};

/// Whether the model's type is one that leans on something.
[[nodiscard]] bool leans(const LibraryModel & model, const MatchParams & params);

/**
 * @brief A tilt about the model's wider horizontal side, which a leaning ladder turns about: its
 *        top moves along the narrow side.
 * @param[in] model    The model.
 * @param[in] tilt_rad The tilt, rad.
 * @return The rotation.
 */
[[nodiscard]] Mat3 leanAbout(const LibraryModel & model, double tilt_rad);

/**
 * @brief The starting poses: the model on the floor, its low footprint's centre on the fitted
 *        one, at the fitted heading and three quarter turns from it; leaning types also tilted,
 *        and for a lying ladder laid on each side.
 * @param[in] model     The model.
 * @param[in] footprint The local fit's footprint.
 * @param[in] floor_z   The floor under the ladder, map, m.
 * @param[in] lying     The fit's stance is lying.
 * @param[in] params    The thresholds.
 * @return The poses, each anchored at its floor-aligned height.
 */
[[nodiscard]] std::vector<Pose> starts(
    const LibraryModel & model,
    const Footprint & footprint,
    double floor_z,
    bool lying,
    const MatchParams & params);

/**
 * @brief A trimmed point-to-point ICP over heading and x, y, z; the model's tilt stays.
 * @details The height moves at most MatchParams::max_shift_z_m from the pose's anchor, however
 *          many runs follow one another.
 * @param[in]     model  The model.
 * @param[in]     seen   The ladder's points, map, m.
 * @param[in,out] pose   The pose to refine.
 * @param[in]     steps  The most steps.
 * @param[in]     params The thresholds.
 * @param[in]     pairs  Scratch, reused between calls.
 */
void refine(
    const LibraryModel & model,
    std::span<const Point3> seen,
    Pose & pose,
    std::size_t steps,
    const MatchParams & params,
    std::vector<Pair> & pairs);

}  // namespace sighthound_perception
