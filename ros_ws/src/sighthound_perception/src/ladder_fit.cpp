/**
 * @file ladder_fit.cpp
 * @brief The local ladder fit: filters, trimmed footprint, mask-top height, convergence.
 */

#include "sighthound_perception/ladder_fit.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{
namespace
{

/// The p-th percentile (0 to 100) of values, by partial sort of a copy.
// ponytail: copies per call (4 per heading step, once per view); reuse a scratch buffer if fits
// ever run per frame.
double percentile(std::vector<double> values, double p)
{
    if (values.empty())
    {
        return 0.0;
    }
    const auto k = static_cast<std::size_t>(
        std::clamp(p / 100.0, 0.0, 1.0) * static_cast<double>(values.size() - 1));
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(k), values.end());
    return values[k];
}

double wrapAngle(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

/// The smaller angle between two headings of a line (modulo pi), rad.
double lineAngleBetween(double a, double b)
{
    const double d = std::fmod(std::abs(a - b), std::numbers::pi);
    return std::min(d, std::numbers::pi - d);
}

void require(bool ok, std::string_view name, double value)
{
    if (!ok)
    {
        throw std::invalid_argument(
            std::format("ladder fit parameter {} = {} is out of range", name, value));
    }
}

/// Adds @p camera's points in its front band that are off the floor and near the prior to
/// @p points; returns how many.
std::size_t keepPoints(
    const SensorPoints & camera,
    const Prior & prior,
    double gate_m,
    const FitParams & params,
    std::vector<Point3> & points)
{
    std::size_t kept = 0;
    for (const Point3 & p : frontBand(camera.points, camera.origin, params))
    {
        const bool off_floor = p.z > prior.floor_z + params.floor_clearance_m;
        const bool near_prior = std::hypot(p.x - prior.centre[0], p.y - prior.centre[1]) < gate_m;
        if (off_floor && near_prior)
        {
            points.push_back(p);
            ++kept;
        }
    }
    return kept;
}
}  // namespace

void validate(const FitParams & params)
{
    require(params.front_band_m > 0.0, "front_band_m", params.front_band_m);
    require(
        params.front_band_percentile >= 0.0 && params.front_band_percentile <= 100.0,
        "front_band_percentile",
        params.front_band_percentile);
    require(params.floor_clearance_m >= 0.0, "floor_clearance_m", params.floor_clearance_m);
    require(params.prior_gate_m > 0.0, "prior_gate_m", params.prior_gate_m);
    require(params.prior_gate_pad_m >= 0.0, "prior_gate_pad_m", params.prior_gate_pad_m);
    require(params.low_band_m > 0.0, "low_band_m", params.low_band_m);
    require(
        params.trim_percent >= 0.0 && params.trim_percent < 50.0,
        "trim_percent",
        params.trim_percent);
    require(
        params.yaw_step_rad > 0.0 && params.yaw_step_rad < std::numbers::pi / 2.0,
        "yaw_step_rad",
        params.yaw_step_rad);
    require(params.min_points >= 3, "min_points", static_cast<double>(params.min_points));
    require(params.converged_centre_m > 0.0, "converged_centre_m", params.converged_centre_m);
    require(params.converged_yaw_rad > 0.0, "converged_yaw_rad", params.converged_yaw_rad);
    require(params.converged_size_ratio > 0.0, "converged_size_ratio", params.converged_size_ratio);
    require(
        params.converged_min_move_m >= 0.0, "converged_min_move_m", params.converged_min_move_m);
    require(
        params.converged_steps >= 1,
        "converged_steps",
        static_cast<double>(params.converged_steps));
    require(
        params.unconfirmed_after >= 1,
        "unconfirmed_after",
        static_cast<double>(params.unconfirmed_after));
    require(params.phantom_max_m >= 0.0, "phantom_max_m", params.phantom_max_m);
    require(params.two_ladders_width_m > 0.0, "two_ladders_width_m", params.two_ladders_width_m);
}

std::vector<Point3> frontBand(
    std::span<const Point3> points, const Point3 & origin, const FitParams & params)
{
    std::vector<Point3> kept;
    std::vector<double> range;
    kept.reserve(points.size());
    range.reserve(points.size());
    for (const Point3 & p : points)
    {
        // A NaN or infinite coordinate gives a range that is not finite.
        const double r = std::hypot(p.x - origin.x, p.y - origin.y, p.z - origin.z);
        if (std::isfinite(r))
        {
            kept.push_back(p);
            range.push_back(r);
        }
    }
    if (kept.empty())
    {
        return kept;
    }
    const double limit = percentile(range, params.front_band_percentile) + params.front_band_m;
    std::size_t n = 0;
    for (std::size_t i = 0; i < kept.size(); ++i)
    {
        if (range[i] <= limit)
        {
            kept[n++] = kept[i];
        }
    }
    kept.resize(n);
    return kept;
}

std::optional<Footprint> trimmedFootprint(
    std::span<const std::array<double, 2>> xy, const FitParams & params)
{
    if (xy.size() < params.min_points || params.yaw_step_rad <= 0.0)
    {
        return std::nullopt;
    }
    const double low = params.trim_percent;
    const double high = 100.0 - params.trim_percent;
    std::vector<double> u(xy.size());
    std::vector<double> v(xy.size());
    std::optional<Footprint> best;
    double best_area = 0.0;
    const auto steps = static_cast<int>(std::ceil(std::numbers::pi / params.yaw_step_rad));
    for (int k = 0; k < steps; ++k)
    {
        const double a = k * params.yaw_step_rad;
        const double c = std::cos(a);
        const double s = std::sin(a);
        for (std::size_t i = 0; i < xy.size(); ++i)
        {
            u[i] = (xy[i][0] * c) + (xy[i][1] * s);
            v[i] = (xy[i][1] * c) - (xy[i][0] * s);
        }
        const double u0 = percentile(u, low);
        const double u1 = percentile(u, high);
        const double v0 = percentile(v, low);
        const double v1 = percentile(v, high);
        const double area = (u1 - u0) * (v1 - v0);
        if (!best || area < best_area)
        {
            const double mu = (u0 + u1) / 2.0;
            const double mv = (v0 + v1) / 2.0;
            best = Footprint{
                .x = (mu * c) - (mv * s),
                .y = (mu * s) + (mv * c),
                .length = u1 - u0,
                .width = v1 - v0,
                .yaw = a};
            best_area = area;
        }
    }
    if (!best)
    {
        return std::nullopt;
    }
    if (best->width > best->length)
    {
        std::swap(best->length, best->width);
        best->yaw += std::numbers::pi / 2.0;
    }
    best->yaw = wrapAngle(best->yaw);
    return best;
}

Footprint stretchAlong(const Footprint & fit, const Footprint & other)
{
    const double c = std::cos(fit.yaw);
    const double s = std::sin(fit.yaw);
    const double oc = std::cos(other.yaw);
    const double os = std::sin(other.yaw);
    double low = -fit.length / 2.0;
    double high = fit.length / 2.0;
    for (const double a : {-other.length / 2.0, other.length / 2.0})
    {
        for (const double b : {-other.width / 2.0, other.width / 2.0})
        {
            // The other box's corner, along the fit's long side from the fit's centre.
            const double along = ((other.x + (a * oc) - (b * os) - fit.x) * c)
                                 + ((other.y + (a * os) + (b * oc) - fit.y) * s);
            low = std::min(low, along);
            high = std::max(high, along);
        }
    }
    Footprint out = fit;
    const double mid = (low + high) / 2.0;
    out.x += mid * c;
    out.y += mid * s;
    out.length = high - low;
    return out;
}

std::optional<double> topAboveFloor(
    std::span<const MaskTop> tops, const std::array<double, 2> & centre, double floor_z)
{
    std::optional<double> highest;
    for (const MaskTop & top : tops)
    {
        const double horizontal = std::hypot(top.direction.x, top.direction.y);
        if (top.cut_by_frame || !(horizontal > 1e-6))
        {
            continue;
        }
        // The ray's closest approach to the vertical line through the centre.
        const double t = (((centre[0] - top.origin.x) * top.direction.x)
                          + ((centre[1] - top.origin.y) * top.direction.y))
                         / (horizontal * horizontal);
        const double z = top.origin.z + (t * top.direction.z) - floor_z;
        if (!(t > 0.0) || !std::isfinite(z))
        {
            continue;
        }
        highest = highest ? std::max(*highest, z) : z;
    }
    return highest;
}

LadderFit::LadderFit(const Prior & prior, const FitParams & params, const StanceRule & stance)
    : prior_(prior)
    , gate_m_(std::max(params.prior_gate_m, prior.half_diagonal_m + params.prior_gate_pad_m))
    , params_(params)
    , stance_(stance)
{}

std::optional<std::size_t> LadderFit::pick(std::span<const SensorPoints> candidates) const
{
    const std::array<double, 2> centre =
        last_ ? std::array<double, 2>{last_->footprint.x, last_->footprint.y} : prior_.centre;
    std::optional<std::size_t> best;
    double best_distance = gate_m_;
    std::vector<double> x;
    std::vector<double> y;
    for (std::size_t i = 0; i < candidates.size(); ++i)
    {
        x.clear();
        y.clear();
        for (const Point3 & p : frontBand(candidates[i].points, candidates[i].origin, params_))
        {
            if (p.z > prior_.floor_z + params_.floor_clearance_m)
            {
                x.push_back(p.x);
                y.push_back(p.y);
            }
        }
        if (x.size() < params_.min_points)
        {
            continue;
        }
        const double d =
            std::hypot(percentile(x, 50.0) - centre[0], percentile(y, 50.0) - centre[1]);
        if (d < best_distance)
        {
            best = i;
            best_distance = d;
        }
    }
    return best;
}

std::optional<LadderEstimate> LadderFit::addView(
    std::span<const SensorPoints> cameras, std::span<const MaskTop> tops)
{
    ++attempts_;
    std::size_t added = 0;
    for (const SensorPoints & camera : cameras)
    {
        const std::size_t kept = keepPoints(camera, prior_, gate_m_, params_, points_);
        if (kept > 0)
        {
            cones_.push_back(
                {.origin = camera.origin,
                 .axis = camera.axis,
                 .half_fov_rad = camera.half_fov_rad,
                 .range_m = camera.range_m});
        }
        added += kept;
    }
    tops_.insert(tops_.end(), tops.begin(), tops.end());
    if (added == 0)
    {
        // Nothing new: the fit stands as it was, and an unchanged fit proves no convergence.
        return last_;
    }
    ++views_;
    std::vector<std::array<double, 2>> low;
    low.reserve(points_.size());
    std::vector<double> z;
    z.reserve(points_.size());
    for (const Point3 & p : points_)
    {
        z.push_back(p.z);
        if (p.z - prior_.floor_z < params_.low_band_m)
        {
            low.push_back({p.x, p.y});
        }
    }
    if (low.size() < params_.min_points)
    {
        // A ladder seen only above the band (feet hidden) still has a footprint: use every point.
        low.clear();
        for (const Point3 & p : points_)
        {
            low.push_back({p.x, p.y});
        }
    }
    const std::optional<Footprint> footprint = trimmedFootprint(low, params_);
    if (!footprint)
    {
        return last_;
    }
    const Footprint & box = *footprint;
    LadderEstimate estimate;
    estimate.footprint = box;
    estimate.floor_z = prior_.floor_z;
    const double points_height = percentile(z, 100.0 - params_.trim_percent) - prior_.floor_z;
    const std::optional<double> top = topAboveFloor(tops_, {box.x, box.y}, prior_.floor_z);
    estimate.height_m = top ? std::max(*top, points_height) : points_height;
    estimate.height_is_lower_bound = !top.has_value();
    estimate.stance = stanceOf(
        box.length, box.width, estimate.height_m, static_cast<std::uint32_t>(views_), stance_);
    estimate.views = views_;
    estimate.points = points_.size();
    std::array<double, 2> station{};
    for (const SensorPoints & camera : cameras)
    {
        station[0] += camera.origin.x / static_cast<double>(cameras.size());
        station[1] += camera.origin.y / static_cast<double>(cameras.size());
    }
    const bool moved =
        !last_station_
        || std::hypot(station[0] - (*last_station_)[0], station[1] - (*last_station_)[1])
               >= params_.converged_min_move_m;
    if (last_ && moved)
    {
        const Footprint & before = last_->footprint;
        const auto ratio = [](double a, double b) {
            return std::abs(a - b) / std::max(b, 1e-3);
        };
        const bool steady =
            std::hypot(box.x - before.x, box.y - before.y) < params_.converged_centre_m
            && lineAngleBetween(box.yaw, before.yaw) < params_.converged_yaw_rad
            && ratio(box.length, before.length) < params_.converged_size_ratio
            && ratio(box.width, before.width) < params_.converged_size_ratio;
        // Two stations can both see only part of a ladder: it takes a run of steady steps.
        steady_ = steady ? steady_ + 1 : 0;
    }
    // Another posture at the same station sees the same face: it confirms nothing.
    estimate.converged = steady_ >= params_.converged_steps;
    if (moved)
    {
        last_station_ = station;
    }
    last_ = estimate;
    return last_;
}

std::uint8_t LadderFit::flags() const
{
    std::uint8_t flags = 0;
    const bool never_seen = views_ == 0 && attempts_ >= params_.unconfirmed_after;
    const bool too_small = last_ && last_->height_m < params_.phantom_max_m
                           && last_->footprint.length < params_.phantom_max_m;
    if (never_seen || too_small)
    {
        flags |= kFlagNotConfirmed;
    }
    // A step ladder on its side is as wide as its legs' spread: only one not lying is suspect.
    if (last_ && last_->stance.stance != Stance::kLying
        && last_->footprint.width > params_.two_ladders_width_m)
    {
        flags |= kFlagPossiblyTwo;
    }
    return flags;
}

}  // namespace sighthound_perception
