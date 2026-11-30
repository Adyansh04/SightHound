/**
 * @file model_match.hpp
 * @brief Which model of the asset library a ladder is, from its points: each model fitted to the
 *        points by ICP from the local fit's footprint, scored by how close the points lie to its
 *        surface and how much of its surface facing the cameras they cover.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/match_params.hpp"
#include "sighthound_perception/model_library.hpp"
#include "sighthound_perception/voxel_grid.hpp"

namespace sighthound_perception
{

/// A rigid placement of a model in the map: map = rotation * model + translation.
struct Placement
{
    std::array<double, 9> rotation{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};  ///< Row-major.
    std::array<double, 3> translation{};                                          ///< m.
};

/// How well one model fits the points.
struct ModelFit
{
    std::string name;
    double score = 0.0;     ///< error_m plus the unseen share's weight, m: lower is better.
    double error_m = 0.0;   ///< Mean distance of the points to the surface, each at most
                            ///< score_cap_m, m.
    double coverage = 0.0;  ///< Share of the surface facing a camera that has points near it.
    Placement pose;         ///< Where the model sits in the map.
};

/// The match of one ladder against the library.
struct ModelMatch
{
    std::vector<ModelFit> ranked;    ///< Every model, best first.
    std::string model;               ///< The best model when it is named, else empty.
    double margin_m = 0.0;           ///< How much worse the best model with other facts scores, m.
    std::string reason;              ///< Why no model is named, else empty.
    std::size_t points = 0;          ///< Points the match used, after thinning.
    std::optional<LabelFace> label;  ///< The named model's label in the map, when it has one.
};

/**
 * @brief Fits every model to a ladder's points and names the best when it fits well and alone.
 * @details Each model starts on the floor with its low footprint's centre on the fitted one, at
 *          the fitted heading and the three quarter turns from it; types that lean also start
 *          tilted, and a lying ladder's models start laid on each side. A trimmed ICP over x, y,
 *          z and heading refines each start; the best start per model is refined further and
 *          scored.
 *
 * @param[in] points    The ladder's points, map, m (LadderFit::cloud()).
 * @param[in] views     What the cameras that saw the points could see (LadderFit::views()).
 * @param[in] footprint The local fit's footprint.
 * @param[in] floor_z   The floor's height under the ladder, map, m.
 * @param[in] lying     The fit's stance is lying.
 * @param[in] library   The models.
 * @param[in] params    The thresholds.
 * @return The match, or none with too few points or an empty library.
 */
[[nodiscard]] std::optional<ModelMatch> matchModel(
    std::span<const Point3> points,
    std::span<const ViewCone> views,
    const Footprint & footprint,
    double floor_z,
    bool lying,
    std::span<const LibraryModel> library,
    const MatchParams & params);

}  // namespace sighthound_perception
