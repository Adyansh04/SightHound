/**
 * @file icp.cpp
 * @brief The trimmed ICP of the shape match.
 */

#include "sighthound_perception/icp.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "sighthound_perception/geometry.hpp"

namespace sighthound_perception
{

bool leans(const LibraryModel & model, const MatchParams & params)
{
    return std::ranges::find(params.leaning_types, model.type) != params.leaning_types.end();
}

Mat3 leanAbout(const LibraryModel & model, double tilt_rad)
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

std::vector<Pose> starts(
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
                 .translation =
                     {footprint.x - ((lo_x + hi_x) / 2.0),
                      footprint.y - ((lo_y + hi_y) / 2.0),
                      floor_z - min_z},
                 .anchor_z = floor_z - min_z});
        }
    }
    return out;
}

void refine(
    const LibraryModel & model,
    std::span<const Point3> seen,
    Pose & pose,
    std::size_t steps,
    const MatchParams & params,
    std::vector<Pair> & pairs)
{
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
            std::clamp(
                rt[2] + dt[2],
                pose.anchor_z - params.max_shift_z_m,
                pose.anchor_z + params.max_shift_z_m)};
        if (std::abs(turn) < 1e-4 && std::hypot(dt[0], dt[1], dt[2]) < 1e-4)
        {
            return;
        }
    }
}

}  // namespace sighthound_perception
