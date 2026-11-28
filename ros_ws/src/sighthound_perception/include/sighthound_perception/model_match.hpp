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

namespace sighthound_perception
{

/// The shape match's thresholds; ladder_localizer.yaml holds the values and how they were tuned.
struct MatchParams
{
    double voxel_m = 0.025;        ///< Step of the models' nearest-point grids and the thinning, m.
    double reach_m = 0.2;          ///< A grid knows the nearest surface point this far out, m.
    std::size_t min_points = 300;  ///< Fewer points after thinning: no match.
    std::size_t max_points = 4000;  ///< The points are thinned to at most this many.
    std::size_t coarse_steps = 8;   ///< ICP steps from every starting pose...
    std::size_t fine_steps = 25;    ///< ...then from each model's best one.
    double pair_start_m = 0.2;   ///< A point pairs with the surface this close at the first step...
    double pair_end_m = 0.08;    ///< ...shrinking to this, m.
    double trim = 0.2;           ///< The worst share of pairs each ICP step leaves out.
    double max_shift_z_m = 0.1;  ///< The model rises or sinks at most this from the floor, m.
    double score_cap_m = 0.1;    ///< A point's distance counts at most this in the score, m.
    double cover_m = 0.04;       ///< A surface point counts as seen with a point this close, m.
    double cover_weight_m = 0.05;  ///< The score adds this times the share of the surface a
                                   ///< camera faced and had in view with no point near it, m.
    double low_band_m = 1.2;       ///< A model's footprint is its part below this height, m.
    double lean_max_deg = 25.0;    ///< Types that lean start tilted up to this either way, deg...
    double lean_step_deg = 5.0;    ///< ...in these steps, deg; the best is then tried 1 and 2 deg
                                   ///< either way.
    std::vector<std::string> leaning_types{"anlegeleiter", "schiebeleiter", "seilzugleiter"};
    double max_error_m = 0.05;     ///< A model is named only when the points lie this close...
    double min_margin_m = 0.005;   ///< ...the best with other facts scores this much worse, m...
    std::size_t min_stations = 2;  ///< ...and cameras saw it from this many places...
    double station_gap_m = 0.5;    ///< ...this far apart, m: one place shows part of a ladder.
};

/**
 * @brief Checks the thresholds once, where they are loaded.
 * @param[in] params The thresholds.
 * @throws std::invalid_argument Naming the first parameter out of its range, and its value.
 */
void validate(const MatchParams & params);

/**
 * @class NearestGrid
 * @brief The nearest surface point of a model for each voxel round it, in the model's frame.
 */
class NearestGrid
{
public:
    NearestGrid() = default;

    /**
     * @brief Builds the grid over the points' box grown by @p reach_m.
     * @param[in] points  The surface sample, m.
     * @param[in] voxel_m The voxel size, m.
     * @param[in] reach_m How far from the surface a voxel still knows its nearest point, m.
     */
    NearestGrid(std::span<const Point3> points, double voxel_m, double reach_m);

    /**
     * @brief The surface point nearest the voxel holding @p query.
     * @param[in] query A point in the model's frame, m.
     * @return The point's index, or -1 outside the grid or beyond its reach.
     */
    [[nodiscard]] std::int32_t nearest(const Point3 & query) const;

    /**
     * @brief The nearest surface point among those of the query's voxel and its 26 neighbours.
     * @param[in] query  A point in the model's frame, m.
     * @param[in] points The surface sample the grid was built from.
     * @return The distance to it, m, or none outside the grid or beyond its reach.
     */
    [[nodiscard]] std::optional<double> distance(
        const Point3 & query, std::span<const Point3> points) const;

private:
    [[nodiscard]] std::optional<std::size_t> cell(int ix, int iy, int iz) const;

    std::array<double, 3> origin_{};
    double voxel_m_ = 1.0;
    std::array<int, 3> dims_{};
    std::vector<std::int32_t> nearest_;
};

/// One model of the asset library, as the localizer matches it.
/// Where a ladder's label sits: its centre and the outward normal of its face.
struct LabelFace
{
    Point3 centre;  ///< The label's centre, m.
    Point3 normal;  ///< Its face's outward normal (unit length).
};

struct LibraryModel
{
    std::string name;
    std::string type;                ///< The checklist type, such as "stehleiter".
    std::string facts;               ///< The manifest's facts, serialised: equal facts read alike.
    std::vector<Point3> points;      ///< The surface sample, model frame (Z up, base at 0), m.
    std::vector<Point3> normals;     ///< Each point's face normal.
    NearestGrid grid;                ///< Nearest surface point by voxel.
    std::optional<LabelFace> label;  ///< Its label in the model's frame, when it has one.
};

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
 * @brief Where a label box of a manifest (`part_boxes.label`) faces: its centre, and the normal
 *        along the box's thinnest side that points away from the model's middle.
 * @param[in] min_m   The box's lowest corner, model frame, m.
 * @param[in] size_m  The box's size, m.
 * @param[in] middle  The model's middle (its box centre), model frame, m.
 * @return The label face, in the model's frame.
 */
[[nodiscard]] LabelFace labelFace(
    const std::array<double, 3> & min_m,
    const std::array<double, 3> & size_m,
    const std::array<double, 3> & middle);

/**
 * @brief Reads the library's sound models (manifests `<name>.json` naming a `surface` PLY,
 *        without defects) from a folder.
 * @param[in]  dir     The models folder (build.py --models).
 * @param[in]  params  The grid's voxel and reach.
 * @param[out] skipped Each manifest left out, with why.
 * @return The models, by name; empty when the folder holds none.
 */
[[nodiscard]] std::vector<LibraryModel> loadLibrary(
    const std::filesystem::path & dir,
    const MatchParams & params,
    std::vector<std::string> & skipped);

/**
 * @brief Reads a binary little-endian PLY of float x, y, z, nx, ny, nz.
 * @param[in]  path    The file.
 * @param[out] points  Its points, m.
 * @param[out] normals Its normals.
 * @return False when the file is missing or not of that layout.
 */
[[nodiscard]] bool readSurfacePly(
    const std::filesystem::path & path,
    std::vector<Point3> & points,
    std::vector<Point3> & normals);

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
