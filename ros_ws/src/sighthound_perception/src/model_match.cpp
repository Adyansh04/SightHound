/**
 * @file model_match.cpp
 * @brief The shape match of a ladder's points against the asset library's models.
 */

#include "sighthound_perception/model_match.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <iterator>
#include <limits>
#include <nlohmann/json.hpp>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_set>
#include <utility>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"

namespace sighthound_perception
{
namespace
{

using Mat3 = std::array<double, 9>;
using Vec3 = std::array<double, 3>;

constexpr Mat3 kIdentity{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
constexpr double kDegToRad = std::numbers::pi / 180.0;
// Pairs fewer than this end an ICP run: the pose would follow noise.
constexpr std::size_t kMinPairs = 20;
// The points' height range grows by this before the surface in it counts as seen, m.
constexpr double kHeightPadMetres = 0.05;
// Cameras this close count as one viewpoint in the facing test, m.
constexpr double kSameOriginMetres = 0.2;

[[nodiscard]] Mat3 multiply(const Mat3 & a, const Mat3 & b)
{
    Mat3 out{};
    for (std::size_t r = 0; r < 3; ++r)
    {
        for (std::size_t c = 0; c < 3; ++c)
        {
            out[(r * 3) + c] =
                (a[r * 3] * b[c]) + (a[(r * 3) + 1] * b[3 + c]) + (a[(r * 3) + 2] * b[6 + c]);
        }
    }
    return out;
}

[[nodiscard]] Vec3 rotated(const Mat3 & m, const Vec3 & v)
{
    return {
        (m[0] * v[0]) + (m[1] * v[1]) + (m[2] * v[2]),
        (m[3] * v[0]) + (m[4] * v[1]) + (m[5] * v[2]),
        (m[6] * v[0]) + (m[7] * v[1]) + (m[8] * v[2])};
}

[[nodiscard]] Vec3 unrotated(const Mat3 & m, const Vec3 & v)
{
    return {
        (m[0] * v[0]) + (m[3] * v[1]) + (m[6] * v[2]),
        (m[1] * v[0]) + (m[4] * v[1]) + (m[7] * v[2]),
        (m[2] * v[0]) + (m[5] * v[1]) + (m[8] * v[2])};
}

[[nodiscard]] Mat3 aboutZ(double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0};
}

[[nodiscard]] Mat3 aboutX(double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c};
}

[[nodiscard]] Mat3 aboutY(double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c};
}

[[nodiscard]] Vec3 vec(const Point3 & p)
{
    return {p.x, p.y, p.z};
}

[[nodiscard]] Point3 point(const Vec3 & v)
{
    return {
        .x = static_cast<float>(v[0]),
        .y = static_cast<float>(v[1]),
        .z = static_cast<float>(v[2])};
}

[[nodiscard]] double separation(const Vec3 & a, const Vec3 & b)
{
    return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

/// The points' box: its lowest and highest corner, m.
[[nodiscard]] std::pair<Vec3, Vec3> bounds(std::span<const Point3> points)
{
    Vec3 lo{
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::max()};
    Vec3 hi{-lo[0], -lo[1], -lo[2]};
    for (const Point3 & p : points)
    {
        const Vec3 v = vec(p);
        for (std::size_t k = 0; k < 3; ++k)
        {
            lo[k] = std::min(lo[k], v[k]);
            hi[k] = std::max(hi[k], v[k]);
        }
    }
    return {lo, hi};
}

/// A manifest's first label box as a face, the normal away from the model's middle; none without
/// one, and a note in @p skipped when it is malformed.
[[nodiscard]] std::optional<LabelFace> labelOf(
    const nlohmann::json & manifest,
    std::span<const Point3> points,
    const std::string & name,
    std::vector<std::string> & skipped)
{
    const auto boxes = manifest.value("part_boxes", nlohmann::json::object());
    if (!boxes.contains("label") || !boxes["label"].is_array() || boxes["label"].empty())
    {
        return std::nullopt;
    }
    try
    {
        const auto & box = boxes["label"][0];
        const auto [lo, hi] = bounds(points);
        return labelFace(
            box.at("min_m").get<std::array<double, 3>>(),
            box.at("size_m").get<std::array<double, 3>>(),
            {(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0});
    }
    catch (const nlohmann::json::exception & bad)
    {
        skipped.push_back(std::format("{}: label box unreadable ({})", name, bad.what()));
        return std::nullopt;
    }
}

/// The points, one per voxel, then every k-th so that at most @p max are left.
[[nodiscard]] std::vector<Point3> thin(
    std::span<const Point3> points, double voxel_m, std::size_t max)
{
    // 21 bits a voxel index, offset so negative map coordinates pack too.
    constexpr std::int64_t kOffset = std::int64_t{1} << 20;
    std::unordered_set<std::int64_t> seen;
    seen.reserve(points.size());
    std::vector<Point3> out;
    for (const Point3 & p : points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        {
            continue;
        }
        const auto index = [voxel_m](float v) {
            return static_cast<std::int64_t>(std::floor(v / voxel_m)) + kOffset;
        };
        const std::int64_t key = (index(p.x) << 42) | (index(p.y) << 21) | index(p.z);
        if (seen.insert(key).second)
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

/// Cells near the observed points: a surface point there counts as seen.
class Occupancy
{
public:
    Occupancy(std::span<const Point3> points, double voxel_m, double cover_m) : voxel_m_(voxel_m)
    {
        const int reach = static_cast<int>(std::ceil(cover_m / voxel_m));
        Vec3 lo{
            std::numeric_limits<double>::max(),
            std::numeric_limits<double>::max(),
            std::numeric_limits<double>::max()};
        Vec3 hi{-lo[0], -lo[1], -lo[2]};
        for (const Point3 & p : points)
        {
            const Vec3 v = vec(p);
            for (std::size_t k = 0; k < 3; ++k)
            {
                lo[k] = std::min(lo[k], v[k]);
                hi[k] = std::max(hi[k], v[k]);
            }
        }
        for (std::size_t k = 0; k < 3; ++k)
        {
            origin_[k] = lo[k] - ((reach + 1) * voxel_m);
            dims_[k] = static_cast<int>(std::ceil((hi[k] - origin_[k]) / voxel_m)) + reach + 2;
        }
        cells_.assign(static_cast<std::size_t>(dims_[0]) * dims_[1] * dims_[2], 0);
        for (const Point3 & p : points)
        {
            const std::array<int, 3> c = cellOf(vec(p));
            for (int dz = -reach; dz <= reach; ++dz)
            {
                for (int dy = -reach; dy <= reach; ++dy)
                {
                    for (int dx = -reach; dx <= reach; ++dx)
                    {
                        if (const auto i = index({c[0] + dx, c[1] + dy, c[2] + dz}))
                        {
                            cells_[*i] = 1;
                        }
                    }
                }
            }
        }
    }

    [[nodiscard]] bool covered(const Vec3 & v) const
    {
        const auto i = index(cellOf(v));
        return i && cells_[*i] != 0;
    }

private:
    [[nodiscard]] std::array<int, 3> cellOf(const Vec3 & v) const
    {
        return {
            static_cast<int>(std::floor((v[0] - origin_[0]) / voxel_m_)),
            static_cast<int>(std::floor((v[1] - origin_[1]) / voxel_m_)),
            static_cast<int>(std::floor((v[2] - origin_[2]) / voxel_m_))};
    }

    [[nodiscard]] std::optional<std::size_t> index(const std::array<int, 3> & c) const
    {
        if (c[0] < 0 || c[1] < 0 || c[2] < 0 || c[0] >= dims_[0] || c[1] >= dims_[1]
            || c[2] >= dims_[2])
        {
            return std::nullopt;
        }
        return (static_cast<std::size_t>(c[2]) * dims_[1] * dims_[0])
               + (static_cast<std::size_t>(c[1]) * dims_[0]) + static_cast<std::size_t>(c[0]);
    }

    double voxel_m_;
    Vec3 origin_{};
    std::array<int, 3> dims_{};
    std::vector<std::uint8_t> cells_;
};

struct Pose
{
    Mat3 rotation = kIdentity;
    Vec3 translation{};
};

struct Pair
{
    double distance_m;
    Vec3 seen;   // The point, map.
    Vec3 model;  // Its surface point, map.
};

/// The model's type is one that leans on something.
[[nodiscard]] bool leans(const LibraryModel & model, const MatchParams & params)
{
    return std::ranges::find(params.leaning_types, model.type) != params.leaning_types.end();
}

/// A tilt about the model's wider horizontal side, which a leaning ladder turns about: its top
/// moves along the narrow side.
[[nodiscard]] Mat3 leanAbout(const LibraryModel & model, double tilt_rad)
{
    double min_x = std::numeric_limits<double>::max();
    double max_x = -min_x;
    double min_y = min_x;
    double max_y = -min_x;
    for (const Point3 & p : model.points)
    {
        min_x = std::min<double>(min_x, p.x);
        max_x = std::max<double>(max_x, p.x);
        min_y = std::min<double>(min_y, p.y);
        max_y = std::max<double>(max_y, p.y);
    }
    return (max_x - min_x) >= (max_y - min_y) ? aboutX(tilt_rad) : aboutY(tilt_rad);
}

/// The starting poses: the model on the floor, its low footprint's centre on the fitted one.
[[nodiscard]] std::vector<Pose> starts(
    const LibraryModel & model,
    const Footprint & footprint,
    double floor_z,
    bool lying,
    const MatchParams & params)
{
    std::vector<Mat3> bases;
    if (lying)
    {
        const double quarter = std::numbers::pi / 2.0;
        bases = {aboutX(quarter), aboutX(-quarter), aboutY(quarter), aboutY(-quarter)};
    }
    else if (leans(model, params))
    {
        const int steps = static_cast<int>(std::floor(params.lean_max_deg / params.lean_step_deg));
        for (int k = -steps; k <= steps; ++k)
        {
            bases.push_back(leanAbout(model, k * params.lean_step_deg * kDegToRad));
        }
    }
    else
    {
        bases = {kIdentity};
    }
    std::vector<Pose> out;
    std::vector<Vec3> turned(model.points.size());
    for (const Mat3 & base : bases)
    {
        for (int k = 0; k < 4; ++k)
        {
            const Mat3 r = multiply(aboutZ(footprint.yaw + (k * std::numbers::pi / 2.0)), base);
            double min_z = std::numeric_limits<double>::max();
            for (std::size_t i = 0; i < model.points.size(); ++i)
            {
                turned[i] = rotated(r, vec(model.points[i]));
                min_z = std::min(min_z, turned[i][2]);
            }
            double lo_x = std::numeric_limits<double>::max();
            double hi_x = -lo_x;
            double lo_y = lo_x;
            double hi_y = -lo_x;
            for (const Vec3 & v : turned)
            {
                if (v[2] < min_z + params.low_band_m)
                {
                    lo_x = std::min(lo_x, v[0]);
                    hi_x = std::max(hi_x, v[0]);
                    lo_y = std::min(lo_y, v[1]);
                    hi_y = std::max(hi_y, v[1]);
                }
            }
            out.push_back(
                {.rotation = r,
                 .translation = {
                     footprint.x - ((lo_x + hi_x) / 2.0),
                     footprint.y - ((lo_y + hi_y) / 2.0),
                     floor_z - min_z}});
        }
    }
    return out;
}

/// A trimmed point-to-point ICP over heading and x, y, z; the model's tilt stays.
void refine(
    const LibraryModel & model,
    std::span<const Point3> seen,
    Pose & pose,
    std::size_t steps,
    const MatchParams & params,
    std::vector<Pair> & pairs)
{
    const double z0 = pose.translation[2];
    for (std::size_t step = 0; step < steps; ++step)
    {
        const double cap = std::max(
            params.pair_end_m, params.pair_start_m * std::pow(0.75, static_cast<double>(step)));
        pairs.clear();
        for (const Point3 & p : seen)
        {
            const Vec3 s = vec(p);
            const Vec3 local = unrotated(
                pose.rotation,
                {s[0] - pose.translation[0],
                 s[1] - pose.translation[1],
                 s[2] - pose.translation[2]});
            const std::int32_t i = model.grid.nearest(point(local));
            if (i < 0)
            {
                continue;
            }
            const Vec3 m = vec(model.points[static_cast<std::size_t>(i)]);
            const double d = separation(local, m);
            if (d > cap)
            {
                continue;
            }
            const Vec3 placed = rotated(pose.rotation, m);
            pairs.push_back(
                {.distance_m = d,
                 .seen = s,
                 .model = {
                     placed[0] + pose.translation[0],
                     placed[1] + pose.translation[1],
                     placed[2] + pose.translation[2]}});
        }
        if (pairs.size() < kMinPairs)
        {
            return;
        }
        const auto keep = std::max<std::size_t>(
            kMinPairs,
            static_cast<std::size_t>(static_cast<double>(pairs.size()) * (1.0 - params.trim)));
        if (keep < pairs.size())
        {
            std::nth_element(
                pairs.begin(),
                pairs.begin() + static_cast<std::ptrdiff_t>(keep),
                pairs.end(),
                [](const Pair & a, const Pair & b) { return a.distance_m < b.distance_m; });
            pairs.resize(keep);
        }
        Vec3 pc{};
        Vec3 qc{};
        for (const Pair & pair : pairs)
        {
            for (std::size_t k = 0; k < 3; ++k)
            {
                pc[k] += pair.seen[k];
                qc[k] += pair.model[k];
            }
        }
        for (std::size_t k = 0; k < 3; ++k)
        {
            pc[k] /= static_cast<double>(pairs.size());
            qc[k] /= static_cast<double>(pairs.size());
        }
        double cross = 0.0;
        double dot = 0.0;
        for (const Pair & pair : pairs)
        {
            const double qx = pair.model[0] - qc[0];
            const double qy = pair.model[1] - qc[1];
            const double px = pair.seen[0] - pc[0];
            const double py = pair.seen[1] - pc[1];
            cross += (qx * py) - (qy * px);
            dot += (qx * px) + (qy * py);
        }
        const double turn = std::atan2(cross, dot);
        const Mat3 dr = aboutZ(turn);
        const Vec3 rq = rotated(dr, qc);
        const Vec3 dt{pc[0] - rq[0], pc[1] - rq[1], pc[2] - rq[2]};
        const Vec3 rt = rotated(dr, pose.translation);
        pose.rotation = multiply(dr, pose.rotation);
        pose.translation = {
            rt[0] + dt[0],
            rt[1] + dt[1],
            std::clamp(rt[2] + dt[2], z0 - params.max_shift_z_m, z0 + params.max_shift_z_m)};
        if (std::abs(turn) < 1e-4 && std::hypot(dt[0], dt[1], dt[2]) < 1e-4)
        {
            return;
        }
    }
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
                   && (u.axis.x * v.axis.x) + (u.axis.y * v.axis.y) + (u.axis.z * v.axis.z) > 0.995;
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
    const auto [lo, hi] = bounds(seen);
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
    for (const double delta_deg : {-2.0, -1.0, 1.0, 2.0})
    {
        Pose pose = best_pose;
        pose.rotation = multiply(pose.rotation, leanAbout(model, delta_deg * kDegToRad));
        double min_z = std::numeric_limits<double>::max();
        for (const Point3 & p : model.points)
        {
            min_z = std::min(min_z, rotated(pose.rotation, vec(p))[2]);
        }
        pose.translation[2] = floor_z - min_z;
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

void validate(const MatchParams & params)
{
    const auto require = [](bool ok, const char * name, double value) {
        if (!ok)
        {
            throw std::invalid_argument(
                std::format("match parameter {} out of range: {}", name, value));
        }
    };
    require(params.voxel_m > 0.0, "voxel_m", params.voxel_m);
    require(params.reach_m >= params.voxel_m, "reach_m", params.reach_m);
    require(
        params.max_points >= params.min_points,
        "max_points",
        static_cast<double>(params.max_points));
    require(params.min_points >= kMinPairs, "min_points", static_cast<double>(params.min_points));
    require(params.fine_steps > 0, "fine_steps", static_cast<double>(params.fine_steps));
    require(
        params.pair_end_m > 0.0 && params.pair_end_m <= params.pair_start_m,
        "pair_end_m",
        params.pair_end_m);
    require(params.pair_start_m <= params.reach_m, "pair_start_m", params.pair_start_m);
    require(params.trim >= 0.0 && params.trim < 0.9, "trim", params.trim);
    require(params.max_shift_z_m >= 0.0, "max_shift_z_m", params.max_shift_z_m);
    require(params.score_cap_m > 0.0, "score_cap_m", params.score_cap_m);
    require(params.cover_m >= 0.0, "cover_m", params.cover_m);
    require(params.cover_weight_m >= 0.0, "cover_weight_m", params.cover_weight_m);
    require(params.low_band_m > 0.0, "low_band_m", params.low_band_m);
    require(
        params.lean_max_deg >= 0.0 && params.lean_max_deg < 60.0,
        "lean_max_deg",
        params.lean_max_deg);
    require(params.lean_step_deg > 0.0, "lean_step_deg", params.lean_step_deg);
    require(params.max_error_m > 0.0, "max_error_m", params.max_error_m);
    require(params.min_margin_m >= 0.0, "min_margin_m", params.min_margin_m);
    require(params.station_gap_m >= 0.0, "station_gap_m", params.station_gap_m);
}

NearestGrid::NearestGrid(std::span<const Point3> points, double voxel_m, double reach_m)
    : voxel_m_(voxel_m)
{
    if (points.empty())
    {
        return;
    }
    const auto [lo, hi] = bounds(points);
    for (std::size_t k = 0; k < 3; ++k)
    {
        origin_[k] = lo[k] - reach_m;
        dims_[k] = static_cast<int>(std::ceil((hi[k] - lo[k] + (2.0 * reach_m)) / voxel_m)) + 1;
    }
    const std::size_t total = static_cast<std::size_t>(dims_[0]) * dims_[1] * dims_[2];
    nearest_.assign(total, -1);
    std::vector<float> best(total, std::numeric_limits<float>::max());
    const int reach = static_cast<int>(std::ceil(reach_m / voxel_m));
    const double reach2 = reach_m * reach_m;
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        const Vec3 p = vec(points[i]);
        const int cx = static_cast<int>(std::floor((p[0] - origin_[0]) / voxel_m));
        const int cy = static_cast<int>(std::floor((p[1] - origin_[1]) / voxel_m));
        const int cz = static_cast<int>(std::floor((p[2] - origin_[2]) / voxel_m));
        for (int dz = -reach; dz <= reach; ++dz)
        {
            for (int dy = -reach; dy <= reach; ++dy)
            {
                for (int dx = -reach; dx <= reach; ++dx)
                {
                    const auto c = cell(cx + dx, cy + dy, cz + dz);
                    if (!c)
                    {
                        continue;
                    }
                    const double ex = origin_[0] + ((cx + dx + 0.5) * voxel_m) - p[0];
                    const double ey = origin_[1] + ((cy + dy + 0.5) * voxel_m) - p[1];
                    const double ez = origin_[2] + ((cz + dz + 0.5) * voxel_m) - p[2];
                    const double d2 = (ex * ex) + (ey * ey) + (ez * ez);
                    if (d2 <= reach2 && d2 < best[*c])
                    {
                        best[*c] = static_cast<float>(d2);
                        nearest_[*c] = static_cast<std::int32_t>(i);
                    }
                }
            }
        }
    }
}

std::optional<std::size_t> NearestGrid::cell(int ix, int iy, int iz) const
{
    if (ix < 0 || iy < 0 || iz < 0 || ix >= dims_[0] || iy >= dims_[1] || iz >= dims_[2])
    {
        return std::nullopt;
    }
    return (static_cast<std::size_t>(iz) * dims_[1] * dims_[0])
           + (static_cast<std::size_t>(iy) * dims_[0]) + static_cast<std::size_t>(ix);
}

std::int32_t NearestGrid::nearest(const Point3 & query) const
{
    const auto c = cell(
        static_cast<int>(std::floor((query.x - origin_[0]) / voxel_m_)),
        static_cast<int>(std::floor((query.y - origin_[1]) / voxel_m_)),
        static_cast<int>(std::floor((query.z - origin_[2]) / voxel_m_)));
    return c ? nearest_[*c] : -1;
}

std::optional<double> NearestGrid::distance(
    const Point3 & query, std::span<const Point3> points) const
{
    const int cx = static_cast<int>(std::floor((query.x - origin_[0]) / voxel_m_));
    const int cy = static_cast<int>(std::floor((query.y - origin_[1]) / voxel_m_));
    const int cz = static_cast<int>(std::floor((query.z - origin_[2]) / voxel_m_));
    std::optional<double> best;
    for (int dz = -1; dz <= 1; ++dz)
    {
        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                const auto c = cell(cx + dx, cy + dy, cz + dz);
                if (!c || nearest_[*c] < 0)
                {
                    continue;
                }
                const double d =
                    separation(vec(query), vec(points[static_cast<std::size_t>(nearest_[*c])]));
                if (!best || d < *best)
                {
                    best = d;
                }
            }
        }
    }
    return best;
}

bool readSurfacePly(
    const std::filesystem::path & path, std::vector<Point3> & points, std::vector<Point3> & normals)
{
    static_assert(std::endian::native == std::endian::little, "the PLY is read as little-endian");
    std::ifstream in(path, std::ios::binary);
    if (!in)
    {
        return false;
    }
    std::string line;
    std::size_t count = 0;
    std::vector<std::string> properties;
    bool binary = false;
    while (std::getline(in, line) && line != "end_header")
    {
        if (line.starts_with("format binary_little_endian"))
        {
            binary = true;
        }
        else if (line.starts_with("element vertex "))
        {
            const std::string digits = line.substr(15);
            if (digits.empty() || !std::ranges::all_of(digits, [](char c) {
                    return std::isdigit(static_cast<unsigned char>(c)) != 0;
                }))
            {
                return false;
            }
            count = std::stoul(digits);
        }
        else if (line.starts_with("property float "))
        {
            properties.push_back(line.substr(15));
        }
    }
    const std::vector<std::string> expected{"x", "y", "z", "nx", "ny", "nz"};
    if (!binary || properties != expected || count == 0)
    {
        return false;
    }
    std::vector<char> bytes(count * 6 * sizeof(float));
    in.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    if (!in)
    {
        return false;
    }
    std::vector<float> data(count * 6);
    std::memcpy(data.data(), bytes.data(), bytes.size());
    points.resize(count);
    normals.resize(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        points[i] = {.x = data[i * 6], .y = data[(i * 6) + 1], .z = data[(i * 6) + 2]};
        normals[i] = {.x = data[(i * 6) + 3], .y = data[(i * 6) + 4], .z = data[(i * 6) + 5]};
    }
    return true;
}

std::vector<LibraryModel> loadLibrary(
    const std::filesystem::path & dir,
    const MatchParams & params,
    std::vector<std::string> & skipped)
{
    std::vector<LibraryModel> library;
    std::error_code error;
    if (!std::filesystem::is_directory(dir, error))
    {
        skipped.push_back(std::format("{}: no such folder", dir.string()));
        return library;
    }
    std::vector<std::filesystem::path> manifests;
    for (const auto & entry : std::filesystem::directory_iterator(dir, error))
    {
        if (entry.path().extension() == ".json")
        {
            manifests.push_back(entry.path());
        }
    }
    std::ranges::sort(manifests);
    for (const std::filesystem::path & path : manifests)
    {
        nlohmann::json manifest;
        try
        {
            std::ifstream in(path);
            manifest = nlohmann::json::parse(in);
        }
        catch (const nlohmann::json::exception & bad)
        {
            skipped.push_back(
                std::format("{}: unreadable ({})", path.filename().string(), bad.what()));
            continue;
        }
        const std::string name = manifest.value("name", path.stem().string());
        if (manifest.contains("defects") && !manifest["defects"].empty())
        {
            continue;  // A defect variant shares its sound model's shape and facts.
        }
        if (!manifest.contains("surface") || !manifest["surface"].is_string())
        {
            skipped.push_back(std::format("{}: no surface sample", name));
            continue;
        }
        LibraryModel model{
            .name = name,
            .type = manifest.value("type", std::string{}),
            .facts = manifest.value("facts", nlohmann::json::object()).dump(),
            .points = {},
            .normals = {},
            .grid = {}};
        if (!readSurfacePly(
                dir / manifest["surface"].get<std::string>(), model.points, model.normals))
        {
            skipped.push_back(std::format("{}: surface sample unreadable", name));
            continue;
        }
        model.grid = NearestGrid(model.points, params.voxel_m, params.reach_m);
        model.label = labelOf(manifest, model.points, name, skipped);
        library.push_back(std::move(model));
    }
    return library;
}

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

LabelFace labelFace(
    const std::array<double, 3> & min_m,
    const std::array<double, 3> & size_m,
    const std::array<double, 3> & middle)
{
    const Vec3 centre{
        min_m[0] + (size_m[0] / 2.0), min_m[1] + (size_m[1] / 2.0), min_m[2] + (size_m[2] / 2.0)};
    const auto thin =
        static_cast<std::size_t>(std::distance(size_m.begin(), std::ranges::min_element(size_m)));
    Vec3 normal{};
    normal[thin] = centre[thin] >= middle[thin] ? 1.0 : -1.0;
    return {.centre = point(centre), .normal = point(normal)};
}

}  // namespace sighthound_perception
