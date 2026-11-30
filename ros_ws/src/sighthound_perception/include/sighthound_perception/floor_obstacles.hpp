/**
 * @file floor_obstacles.hpp
 * @brief Low obstacles from a depth camera: its points in a frame on the floor, the floor fitted
 *        in each image, what stands on it, and what was seen in enough images to keep.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <unordered_map>
#include <vector>

#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

/// A point, m.
using Point3f = std::array<float, 3>;

/// Where the floor is looked for, and what counts as an obstacle on it.
struct FloorRule
{
    int stride_px = 4;         ///< Every n-th pixel of every n-th row.
    double min_range_m = 0.4;  ///< Nearer readings are dropped, m.
    double max_range_m = 3.5;  ///< And farther ones, m.
    std::array<double, 2>
        body_m{};  ///< Half the robot's footprint (x, y), whose points are its own, m.
    double floor_band_m = 0.12;     ///< Floor candidates lie this near the frame's z = 0, m.
    double inlier_m = 0.02;         ///< A point this near a plane is on it, m.
    int iterations = 64;            ///< RANSAC tries.
    double min_inlier_share = 0.3;  ///< Of the candidates, on the plane, for it to be the floor.
    int min_floor_points = 200;     ///< Fewer candidates: no floor is fitted.
    double max_tilt_rad = 0.2;      ///< The floor's normal lies within this of the frame's z.
    double min_height_m = 0.05;     ///< Above the floor, an obstacle from this height, m.
    double max_height_m = 0.6;      ///< To this height; above, the lidar sees it, m.
};

/**
 * @brief Checks the rule once, where it is loaded.
 * @param[in] rule The rule.
 * @throws std::invalid_argument Naming the first value out of its range, and the value.
 */
void validate(const FloorRule & rule);

/// A plane, normal of unit length pointing up: normal . p + offset = 0.
struct Plane
{
    std::array<double, 3> normal{0.0, 0.0, 1.0};  ///< Unit, z above 0.
    double offset = 0.0;                          ///< m.

    /**
     * @brief How far above the plane a point is.
     * @param[in] p The point, m.
     * @return Its signed height, m; negative below.
     */
    [[nodiscard]] double height(const Point3f & p) const;
};

/**
 * @brief A depth image's points in another frame.
 * @param[in] depth_mm          Row-major depths, mm, 0 for none; the camera's size.
 * @param[in] camera            The camera's intrinsics.
 * @param[in] frame_from_camera The optical frame in the target frame: a row-major 3 x 4 matrix
 *                              (rotation, then translation in m).
 * @param[in] rule              The stride, the ranges and the robot's own footprint.
 * @return The points, m; none outside the ranges or inside the robot's footprint.
 */
[[nodiscard]] std::vector<Point3f> backProject(
    std::span<const std::uint16_t> depth_mm,
    const Pinhole & camera,
    const std::array<double, 12> & frame_from_camera,
    const FloorRule & rule);

/**
 * @brief The floor among points in a frame on the floor: the plane through most of the points
 *        within FloorRule::floor_band_m of z = 0, fitted again on its inliers.
 * @param[in] points The points, m.
 * @param[in] rule   The band, the inlier distance, the tries and the limits.
 * @param[in] seed   The random tries' seed.
 * @return The floor; none with too few candidates, too few on the plane or too tilted a plane.
 */
[[nodiscard]] std::optional<Plane> fitFloor(
    std::span<const Point3f> points, const FloorRule & rule, std::uint32_t seed);

/// The points on the floor and those standing on it.
struct FloorSplit
{
    std::vector<Point3f> obstacles;  ///< From FloorRule::min_height_m to max_height_m above it.
    std::vector<Point3f> floor;      ///< Within FloorRule::inlier_m of it.
};

/**
 * @brief Splits points by their height above the floor.
 * @param[in] points The points, m.
 * @param[in] floor  The floor.
 * @param[in] rule   The heights.
 * @return The floor's points and the obstacles'; the others are in neither.
 */
[[nodiscard]] FloorSplit splitByFloor(
    std::span<const Point3f> points, const Plane & floor, const FloorRule & rule);

/**
 * @class Persistence
 * @brief Obstacles kept per voxel once they are seen in enough of the last images: one image's
 *        noise or a shaking step's misfit does not mark the costmap.
 */
class Persistence
{
public:
    /**
     * @brief An empty history.
     * @param[in] voxel_m    The voxels' edge, m.
     * @param[in] window     How many of the last images count.
     * @param[in] min_images In how many of them a voxel must hold an obstacle point.
     * @throws std::invalid_argument For a voxel edge that is not positive and finite.
     */
    Persistence(double voxel_m, std::size_t window, std::size_t min_images);

    /**
     * @brief Adds one image's obstacle points, in a frame fixed to the world (odom).
     * @param[in] points The points, m; one whose voxel lies outside voxel_key.hpp's range is left
     *                   out.
     */
    void add(std::span<const Point3f> points);

    /**
     * @brief The voxels seen in at least min_images of the last window images.
     * @return Their centres, m.
     */
    [[nodiscard]] std::vector<Point3f> kept() const;

private:
    double voxel_m_;
    std::size_t window_;
    std::size_t min_images_;
    std::deque<std::vector<std::uint64_t>> images_;        // each image's voxels, sorted, once each
    std::unordered_map<std::uint64_t, std::size_t> seen_;  // per voxel, in how many images
};

}  // namespace sighthound_perception
