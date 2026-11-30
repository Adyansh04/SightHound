/**
 * @file model_match.cpp
 * @brief The shape match of a ladder's points against the asset library's models.
 */

#include "sighthound_perception/model_match.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "sighthound_perception/geometry.hpp"
#include "sighthound_perception/icp.hpp"
#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/voxel_grid.hpp"
#include "sighthound_perception/voxel_key.hpp"

namespace sighthound_perception
{
namespace
{

// The points' height range grows by this before the surface in it counts as seen, m.
constexpr double kHeightPadMetres = 0.05;
// Cameras this close count as one viewpoint in the facing test, m...
constexpr double kSameOriginMetres = 0.2;
// ...and when their optical axes agree to this cosine (about 5.7 deg).
constexpr double kSameAxisCos = 0.995;
// A leaning model's best start is tried again tilted by these, deg: the starts are 5 deg apart.
constexpr std::array<double, 4> kLeanRefineDeg{-2.0, -1.0, 1.0, 2.0};

/// The points, one per voxel, then every k-th so that at most @p max are left.
[[nodiscard]] std::vector<Point3> thin(
    std::span<const Point3> points, double voxel_m, std::size_t max)
{
    std::unordered_set<std::uint64_t> seen;
    seen.reserve(points.size());
    std::vector<Point3> out;
    for (const Point3 & p : points)
    {
        // A point that is not finite, or whose voxel is out of the key's range, is left out.
        const std::optional<std::uint64_t> key = voxelKey(vec(p), voxel_m);
        if (key && seen.insert(*key).second)
        {
            out.push_back(p);
        }
    }
    if (out.size() > max && max > 0)
    {
        const double stride = static_cast<double>(out.size()) / static_cast<double>(max);
        std::vector<Point3> kept;
        kept.reserve(max);
        for (std::size_t k = 0; k < max; ++k)
        {
            kept.push_back(out[static_cast<std::size_t>(static_cast<double>(k) * stride)]);
        }
        out = std::move(kept);
    }
    return out;
}

/// How well the model at @p pose explains the points and covers its surface facing a camera.
[[nodiscard]] ModelFit score(
    const LibraryModel & model,
    std::span<const Point3> seen,
    std::span<const ViewCone> views,
    const Pose & pose,
    const Occupancy & occupancy,
    double z_lo,
    double z_hi,
    const MatchParams & params)
{
    // Each point counts at most score_cap_m: clutter weighs on every model alike, and a model
    // that leaves part of the ladder unexplained pays for it (a trimmed mean would let it).
    double sum = 0.0;
    for (const Point3 & p : seen)
    {
        const Vec3 s = vec(p);
        const Vec3 local = unrotated(
            pose.rotation,
            {s[0] - pose.translation[0], s[1] - pose.translation[1], s[2] - pose.translation[2]});
        sum += std::min(
            model.grid.distance(point(local), model.points).value_or(params.score_cap_m),
            params.score_cap_m);
    }
    const double error = sum / static_cast<double>(seen.size());
    std::size_t expected = 0;
    std::size_t covered = 0;
    for (std::size_t i = 0; i < model.points.size(); ++i)
    {
        const Vec3 m = rotated(pose.rotation, vec(model.points[i]));
        const Vec3 w{
            m[0] + pose.translation[0], m[1] + pose.translation[1], m[2] + pose.translation[2]};
        if (w[2] < z_lo || w[2] > z_hi)
        {
            continue;
        }
        const Vec3 n = rotated(pose.rotation, vec(model.normals[i]));
        // Seen by a camera: facing it, inside its field of view and its depth range.
        const bool in_view = std::ranges::any_of(views, [&](const ViewCone & v) {
            const Vec3 c = vec(v.origin);
            const Vec3 d{w[0] - c[0], w[1] - c[1], w[2] - c[2]};
            const double range = std::hypot(d[0], d[1], d[2]);
            if (range < 1e-6 || range > v.range_m
                || (n[0] * d[0]) + (n[1] * d[1]) + (n[2] * d[2]) >= 0.0)
            {
                return false;
            }
            const double along =
                ((d[0] * v.axis.x) + (d[1] * v.axis.y) + (d[2] * v.axis.z)) / range;
            return along >= std::cos(v.half_fov_rad);
        });
        if (!in_view)
        {
            continue;
        }
        ++expected;
        covered += occupancy.covered(w) ? 1 : 0;
    }
    const double coverage =
        expected > 0 ? static_cast<double>(covered) / static_cast<double>(expected) : 0.0;
    ModelFit fit{
        .name = model.name,
        .score = error + (params.cover_weight_m * (1.0 - coverage)),
        .error_m = error,
        .coverage = coverage,
        .pose = {}};
    fit.pose.rotation = pose.rotation;
    fit.pose.translation = pose.translation;
    return fit;
}

/// The cameras that saw the points, one per pose, and how many places apart they stood at.
struct Views
{
    std::vector<ViewCone> distinct;
    std::size_t stations = 0;
};

/// @p views, with the cameras at (nearly) one pose counted once; places @p gap_m apart count as
/// stations.
[[nodiscard]] Views viewsOf(std::span<const ViewCone> views, double gap_m)
{
    Views out;
    std::vector<Vec3> places;
    for (const ViewCone & v : views)
    {
        const Vec3 o = vec(v.origin);
        const bool same = std::ranges::any_of(out.distinct, [&](const ViewCone & u) {
            return separation(vec(u.origin), o) < kSameOriginMetres
                   && (u.axis.x * v.axis.x) + (u.axis.y * v.axis.y) + (u.axis.z * v.axis.z)
                          > kSameAxisCos;
        });
        if (!same)
        {
            out.distinct.push_back(v);
        }
        const bool apart = std::ranges::none_of(
            places, [&](const Vec3 & q) { return std::hypot(q[0] - o[0], q[1] - o[1]) < gap_m; });
        if (apart)
        {
            places.push_back(o);
        }
    }
    out.stations = places.size();
    return out;
}

/// The points' height range, padded, m: the model's surface outside it counts as unseen.
[[nodiscard]] std::pair<double, double> heightsOf(std::span<const Point3> seen)
{
    const auto [lo, hi] = boundsOf(seen);
    return {lo[2] - kHeightPadMetres, hi[2] + kHeightPadMetres};
}

/// What every model is fitted to: the points, the cameras and where points are.
struct Scene
{
    std::span<const Point3> seen;
    Views views;
    std::pair<double, double> heights;
    Occupancy occupancy;
};

/// @p model fitted to the scene: every start refined briefly, the best one fully, and for a type
/// that leans, tilts of 1 and 2 deg either way from it.
[[nodiscard]] ModelFit fitModel(
    const LibraryModel & model,
    const Scene & scene,
    const Footprint & footprint,
    double floor_z,
    bool lying,
    const MatchParams & params,
    std::vector<Pair> & pairs)
{
    const auto fit_at = [&](Pose & pose, std::size_t steps) {
        refine(model, scene.seen, pose, steps, params, pairs);
        return score(
            model,
            scene.seen,
            scene.views.distinct,
            pose,
            scene.occupancy,
            scene.heights.first,
            scene.heights.second,
            params);
    };
    std::optional<ModelFit> best_start;
    Pose best_pose;
    for (Pose pose : starts(model, footprint, floor_z, lying, params))
    {
        ModelFit fit = fit_at(pose, params.coarse_steps);
        if (!best_start || fit.score < best_start->score)
        {
            best_start = std::move(fit);
            best_pose = pose;
        }
    }
    ModelFit fit = fit_at(best_pose, params.fine_steps);
    if (lying || !leans(model, params))
    {
        return fit;
    }
    // The starts' tilts are coarse; ICP keeps the tilt, so nearby ones are tried here.
    for (const double delta_deg : kLeanRefineDeg)
    {
        Pose pose = best_pose;
        pose.rotation = multiply(pose.rotation, leanAbout(model, delta_deg * kDegToRad));
        double min_z = std::numeric_limits<double>::max();
        for (const Point3 & p : model.points)
        {
            min_z = std::min(min_z, rotated(pose.rotation, vec(p))[2]);
        }
        pose.translation[2] = floor_z - min_z;
        pose.anchor_z = pose.translation[2];
        ModelFit tried = fit_at(pose, params.fine_steps);
        if (tried.score < fit.score)
        {
            fit = std::move(tried);
        }
    }
    return fit;
}

/// Names the best of @p match's ranking when it fits well, alone and from enough places, with its
/// label in the map; otherwise says why not.
void decide(
    ModelMatch & match,
    std::span<const LibraryModel> library,
    std::size_t stations,
    const MatchParams & params)
{
    const ModelFit & best = match.ranked.front();
    const auto facts_of = [&library](const std::string & name) -> const std::string & {
        return std::ranges::find(library, name, &LibraryModel::name)->facts;
    };
    const std::string & best_facts = facts_of(best.name);
    const auto runner = std::ranges::find_if(
        match.ranked.begin() + 1, match.ranked.end(), [&](const ModelFit & fit) {
            return facts_of(fit.name) != best_facts;
        });
    match.margin_m = runner != match.ranked.end() ? runner->score - best.score
                                                  : std::numeric_limits<double>::infinity();
    if (stations < params.min_stations)
    {
        match.reason =
            std::format("seen from {} place(s), {} needed", stations, params.min_stations);
        return;
    }
    if (best.error_m > params.max_error_m)
    {
        match.reason = std::format(
            "no model fits within {:.3f} m (best {} at {:.3f} m)",
            params.max_error_m,
            best.name,
            best.error_m);
        return;
    }
    if (match.margin_m < params.min_margin_m)
    {
        match.reason = std::format(
            "{} fits nearly as well as {} ({:.3f} m)", runner->name, best.name, match.margin_m);
        return;
    }
    match.model = best.name;
    const LibraryModel & named = *std::ranges::find(library, best.name, &LibraryModel::name);
    if (named.label)
    {
        const Vec3 c = rotated(best.pose.rotation, vec(named.label->centre));
        match.label = LabelFace{
            .centre = point(
                {c[0] + best.pose.translation[0],
                 c[1] + best.pose.translation[1],
                 c[2] + best.pose.translation[2]}),
            .normal = point(rotated(best.pose.rotation, vec(named.label->normal)))};
    }
}

}  // namespace

std::optional<ModelMatch> matchModel(
    std::span<const Point3> points,
    std::span<const ViewCone> views,
    const Footprint & footprint,
    double floor_z,
    bool lying,
    std::span<const LibraryModel> library,
    const MatchParams & params)
{
    if (library.empty())
    {
        return std::nullopt;
    }
    const std::vector<Point3> seen = thin(points, params.voxel_m, params.max_points);
    if (seen.size() < params.min_points)
    {
        return std::nullopt;
    }
    const Scene scene{
        .seen = seen,
        .views = viewsOf(views, params.station_gap_m),
        .heights = heightsOf(seen),
        .occupancy = Occupancy(seen, params.voxel_m, params.cover_m)};
    ModelMatch match;
    match.points = seen.size();
    std::vector<Pair> pairs;
    for (const LibraryModel & model : library)
    {
        match.ranked.push_back(fitModel(model, scene, footprint, floor_z, lying, params, pairs));
    }
    std::ranges::sort(
        match.ranked, [](const ModelFit & a, const ModelFit & b) { return a.score < b.score; });
    decide(match, library, scene.views.stations, params);
    return match;
}

}  // namespace sighthound_perception
