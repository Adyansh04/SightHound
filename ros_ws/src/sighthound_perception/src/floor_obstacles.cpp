/**
 * @file floor_obstacles.cpp
 * @brief Low obstacles from a depth camera: back-projection, the floor's fit, the split by height
 *        and the persistence per voxel.
 */

#include "sighthound_perception/floor_obstacles.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <numbers>
#include <optional>
#include <random>
#include <span>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "sighthound_perception/params.hpp"
#include "sighthound_perception/pinhole.hpp"
#include "sighthound_perception/voxel_key.hpp"

namespace sighthound_perception
{
namespace
{

/// The plane through three points, normal up; none when they lie on a line.
std::optional<Plane> through(const Point3f & a, const Point3f & b, const Point3f & c)
{
    const std::array<double, 3> u{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const std::array<double, 3> v{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    std::array<double, 3> n{
        (u[1] * v[2]) - (u[2] * v[1]),
        (u[2] * v[0]) - (u[0] * v[2]),
        (u[0] * v[1]) - (u[1] * v[0])};
    const double length = std::hypot(n[0], n[1], n[2]);
    if (length < 1e-9)
    {
        return std::nullopt;
    }
    const double sign = n[2] < 0.0 ? -1.0 : 1.0;
    for (double & component : n)
    {
        component *= sign / length;
    }
    return Plane{.normal = n, .offset = -((n[0] * a[0]) + (n[1] * a[1]) + (n[2] * a[2]))};
}

/// The plane z = a x + b y + c fitted to the points by least squares; none when singular.
std::optional<Plane> leastSquares(std::span<const Point3f> points)
{
    cv::Matx33d normal_matrix = cv::Matx33d::zeros();
    cv::Vec3d right = cv::Vec3d::all(0.0);
    for (const Point3f & p : points)
    {
        const cv::Vec3d row(p[0], p[1], 1.0);
        normal_matrix += row * row.t();
        right += row * static_cast<double>(p[2]);
    }
    cv::Vec3d abc;
    if (!cv::solve(normal_matrix, right, abc, cv::DECOMP_CHOLESKY))
    {
        return std::nullopt;
    }
    const double length = std::hypot(abc[0], abc[1], 1.0);
    return Plane{
        .normal = {-abc[0] / length, -abc[1] / length, 1.0 / length}, .offset = -abc[2] / length};
}

double tilt(const Plane & plane)
{
    return std::acos(std::clamp(plane.normal[2], -1.0, 1.0));
}

}  // namespace

double Plane::height(const Point3f & p) const
{
    return (normal[0] * p[0]) + (normal[1] * p[1]) + (normal[2] * p[2]) + offset;
}

std::vector<Point3f> backProject(
    std::span<const std::uint16_t> depth_mm,
    const Pinhole & camera,
    const std::array<double, 12> & frame_from_camera,
    const FloorRule & rule)
{
    std::vector<Point3f> out;
    const auto width = static_cast<std::size_t>(std::max(camera.width, 0));
    const auto height = static_cast<std::size_t>(std::max(camera.height, 0));
    if (camera.fx <= 0.0 || camera.fy <= 0.0 || depth_mm.size() < width * height)
    {
        return out;
    }
    const auto stride = static_cast<std::size_t>(std::max(rule.stride_px, 1));
    out.reserve(((width / stride) + 1) * ((height / stride) + 1));
    const auto & m = frame_from_camera;
    for (std::size_t v = 0; v < height; v += stride)
    {
        for (std::size_t u = 0; u < width; u += stride)
        {
            const double z = depth_mm[(v * width) + u] * 1e-3;
            // 0 is no reading, below any minimum.
            if (z < rule.min_range_m || z > rule.max_range_m)
            {
                continue;
            }
            const double x = (static_cast<double>(u) - camera.cx) * z / camera.fx;
            const double y = (static_cast<double>(v) - camera.cy) * z / camera.fy;
            const double px = (m[0] * x) + (m[1] * y) + (m[2] * z) + m[3];
            const double py = (m[4] * x) + (m[5] * y) + (m[6] * z) + m[7];
            const double pz = (m[8] * x) + (m[9] * y) + (m[10] * z) + m[11];
            // The robot's own legs and body.
            if (std::abs(px) < rule.body_m[0] && std::abs(py) < rule.body_m[1])
            {
                continue;
            }
            out.push_back({static_cast<float>(px), static_cast<float>(py), static_cast<float>(pz)});
        }
    }
    return out;
}

std::optional<Plane> fitFloor(
    std::span<const Point3f> points, const FloorRule & rule, std::uint32_t seed)
{
    std::vector<Point3f> candidates;
    for (const Point3f & p : points)
    {
        if (std::abs(p[2]) <= rule.floor_band_m)
        {
            candidates.push_back(p);
        }
    }
    if (candidates.size() < static_cast<std::size_t>(std::max(rule.min_floor_points, 3)))
    {
        return std::nullopt;
    }
    std::mt19937 random(seed);
    std::uniform_int_distribution<std::size_t> pick(0, candidates.size() - 1);
    const auto inliers = [&](const Plane & plane) {
        return static_cast<std::size_t>(std::ranges::count_if(candidates, [&](const Point3f & p) {
            return std::abs(plane.height(p)) <= rule.inlier_m;
        }));
    };
    std::optional<Plane> best;
    std::size_t best_count = 0;
    for (int i = 0; i < rule.iterations; ++i)
    {
        // Named, not arguments: the order of evaluation of arguments differs between compilers.
        const Point3f first = candidates[pick(random)];
        const Point3f second = candidates[pick(random)];
        const Point3f third = candidates[pick(random)];
        const std::optional<Plane> plane = through(first, second, third);
        if (!plane || tilt(*plane) > rule.max_tilt_rad)
        {
            continue;
        }
        const std::size_t count = inliers(*plane);
        if (count > best_count)
        {
            best = plane;
            best_count = count;
        }
    }
    if (!best
        || static_cast<double>(best_count)
               < rule.min_inlier_share * static_cast<double>(candidates.size()))
    {
        return std::nullopt;
    }
    std::vector<Point3f> on;
    on.reserve(best_count);
    std::ranges::copy_if(candidates, std::back_inserter(on), [&](const Point3f & p) {
        return std::abs(best->height(p)) <= rule.inlier_m;
    });
    const std::optional<Plane> refined = leastSquares(on);
    return refined && tilt(*refined) <= rule.max_tilt_rad ? refined : best;
}

FloorSplit splitByFloor(
    std::span<const Point3f> points, const Plane & floor, const FloorRule & rule)
{
    FloorSplit split;
    for (const Point3f & p : points)
    {
        const double h = floor.height(p);
        if (std::abs(h) <= rule.inlier_m)
        {
            split.floor.push_back(p);
        }
        else if (h >= rule.min_height_m && h <= rule.max_height_m)
        {
            split.obstacles.push_back(p);
        }
    }
    return split;
}

void validate(const FloorRule & rule)
{
    requireParam(rule.stride_px >= 1, "stride_px", rule.stride_px);
    requireParam(rule.min_range_m >= 0.0, "min_range_m", rule.min_range_m);
    requireParam(rule.max_range_m > rule.min_range_m, "max_range_m", rule.max_range_m);
    requireParam(
        std::isfinite(rule.body_m[0]) && std::isfinite(rule.body_m[1]) && rule.body_m[0] >= 0.0
            && rule.body_m[1] >= 0.0,
        "body_m",
        rule.body_m[0]);
    requireParam(rule.floor_band_m > 0.0, "floor_band_m", rule.floor_band_m);
    requireParam(rule.inlier_m > 0.0, "inlier_m", rule.inlier_m);
    requireParam(rule.iterations >= 1, "iterations", rule.iterations);
    requireParam(
        rule.min_inlier_share > 0.0 && rule.min_inlier_share <= 1.0,
        "min_inlier_share",
        rule.min_inlier_share);
    requireParam(rule.min_floor_points >= 3, "min_floor_points", rule.min_floor_points);
    requireParam(
        rule.max_tilt_rad > 0.0 && rule.max_tilt_rad < std::numbers::pi / 2.0,
        "max_tilt_rad",
        rule.max_tilt_rad);
    requireParam(rule.min_height_m >= 0.0, "min_height_m", rule.min_height_m);
    requireParam(rule.max_height_m > rule.min_height_m, "max_height_m", rule.max_height_m);
}

Persistence::Persistence(double voxel_m, std::size_t window, std::size_t min_images)
    : voxel_m_(voxel_m), window_(std::max<std::size_t>(window, 1)), min_images_(min_images)
{
    requireParam(std::isfinite(voxel_m) && voxel_m > 0.0, "voxel_m", voxel_m);
}

void Persistence::add(std::span<const Point3f> points)
{
    std::vector<std::uint64_t> keys;
    keys.reserve(points.size());
    for (const Point3f & p : points)
    {
        if (const auto key = voxelKey({p[0], p[1], p[2]}, voxel_m_))
        {
            keys.push_back(*key);
        }
    }
    std::ranges::sort(keys);
    const auto repeats = std::ranges::unique(keys);
    keys.erase(repeats.begin(), repeats.end());
    for (const std::uint64_t key : keys)
    {
        ++seen_[key];
    }
    images_.push_back(std::move(keys));
    if (images_.size() > window_)
    {
        for (const std::uint64_t key : images_.front())
        {
            const auto it = seen_.find(key);
            if (it != seen_.end() && --it->second == 0)
            {
                seen_.erase(it);
            }
        }
        images_.pop_front();
    }
}

std::vector<Point3f> Persistence::kept() const
{
    std::vector<Point3f> out;
    for (const auto & [key, images] : seen_)
    {
        if (images >= min_images_)
        {
            const auto centre = voxelCentre(key, voxel_m_);
            out.push_back(
                {static_cast<float>(centre[0]),
                 static_cast<float>(centre[1]),
                 static_cast<float>(centre[2])});
        }
    }
    return out;
}

}  // namespace sighthound_perception
