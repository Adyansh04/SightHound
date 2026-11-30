/**
 * @file voxel_grid.hpp
 * @brief Voxel grids over a point set: the nearest surface point of a model round it, and the cells
 *        near observed points.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "sighthound_perception/geometry.hpp"

namespace sighthound_perception
{

/**
 * @brief The points' box.
 * @param[in] points The points, m.
 * @return Its lowest and highest corner, m; for no points the extremes of double, swapped.
 */
[[nodiscard]] std::pair<Vec3, Vec3> boundsOf(std::span<const Point3> points);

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

/// Cells near the observed points: a surface point there counts as seen.
class Occupancy
{
public:
    /**
     * @brief Marks every cell within @p cover_m of a point.
     * @param[in] points  The observed points, m.
     * @param[in] voxel_m The cell size, m.
     * @param[in] cover_m How close a cell must be to a point to be marked, m.
     */
    Occupancy(std::span<const Point3> points, double voxel_m, double cover_m);

    /// Whether the cell holding @p v is marked.
    [[nodiscard]] bool covered(const Vec3 & v) const;

private:
    [[nodiscard]] std::array<int, 3> cellOf(const Vec3 & v) const;
    [[nodiscard]] std::optional<std::size_t> index(const std::array<int, 3> & c) const;

    double voxel_m_;
    Vec3 origin_{};
    std::array<int, 3> dims_{};
    std::vector<std::uint8_t> cells_;
};

}  // namespace sighthound_perception
