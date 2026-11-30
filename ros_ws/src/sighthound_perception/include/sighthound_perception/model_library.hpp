/**
 * @file model_library.hpp
 * @brief The asset library's models as the shape match reads them: a surface sample with normals,
 *        its nearest-point grid and the label's place.
 */

#pragma once

#include <array>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "sighthound_perception/geometry.hpp"
#include "sighthound_perception/voxel_grid.hpp"

namespace sighthound_perception
{

/// Where a ladder's label sits: its centre and the outward normal of its face.
struct LabelFace
{
    Point3 centre;  ///< The label's centre, m.
    Point3 normal;  ///< Its face's outward normal (unit length).
};

/// One model of the asset library, as the localizer matches it.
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

/// The most points a surface sample may hold: a model's sample is some thousands.
inline constexpr std::size_t kMaxSurfacePoints = 2'000'000;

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
 * @param[in]  voxel_m The nearest-point grid's voxel, m.
 * @param[in]  reach_m How far out from the surface the grid knows its nearest point, m.
 * @param[out] skipped Each manifest left out, with why.
 * @return The models, by name; empty when the folder holds none.
 */
[[nodiscard]] std::vector<LibraryModel> loadLibrary(
    const std::filesystem::path & dir,
    double voxel_m,
    double reach_m,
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

}  // namespace sighthound_perception
