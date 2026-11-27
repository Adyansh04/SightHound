/**
 * @file stance.cpp
 * @brief The shape rule for a ladder's stance and the footprint grid for the costmaps.
 */

#include "sighthound_perception/stance.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <stdexcept>
#include <vector>

namespace sighthound_perception
{

void validate(const StanceRule & rule)
{
    const auto require = [](bool ok, const char * name, double value) {
        if (!ok)
        {
            throw std::invalid_argument(
                std::format("stance parameter {} = {} is out of range", name, value));
        }
    };
    require(rule.lying_ratio > 0.0, "lying_ratio", rule.lying_ratio);
    require(rule.upright_ratio > rule.lying_ratio, "upright_ratio", rule.upright_ratio);
    require(rule.lying_max_height_m > 0.0, "lying_max_height_m", rule.lying_max_height_m);
    require(rule.lying_min_length_m > 0.0, "lying_min_length_m", rule.lying_min_length_m);
}

StanceResult stanceOf(
    double length_m,
    double width_m,
    double height_m,
    std::uint32_t observations,
    const StanceRule & rule)
{
    const double longest = std::max(length_m, width_m);
    if (observations < rule.min_observations || longest <= 0.0 || height_m <= 0.0)
    {
        return {};
    }
    const double ratio = height_m / longest;
    if (ratio >= rule.upright_ratio)
    {
        return {
            Stance::kUpright,
            std::min(1.0, 0.5 + ((ratio - rule.upright_ratio) / rule.upright_ratio))};
    }
    if (ratio <= rule.lying_ratio && height_m <= rule.lying_max_height_m
        && longest >= rule.lying_min_length_m)
    {
        return {
            Stance::kLying, std::min(1.0, 0.5 + ((rule.lying_ratio - ratio) / rule.lying_ratio))};
    }
    return {};
}

std::vector<std::array<float, 3>> footprintPoints(
    const std::array<double, 2> & centre,
    double yaw_rad,
    double length_m,
    double width_m,
    double spacing_m,
    double z_m)
{
    std::vector<std::array<float, 3>> points;
    if (spacing_m <= 0.0 || length_m < 0.0 || width_m < 0.0)
    {
        return points;
    }
    // Steps that land on both edges, so the outline is always covered.
    const auto steps = [spacing_m](double extent) {
        return std::max(1, static_cast<int>(std::ceil(extent / spacing_m)));
    };
    const int along = steps(length_m);
    const int across = steps(width_m);
    const double c = std::cos(yaw_rad);
    const double s = std::sin(yaw_rad);
    points.reserve(static_cast<std::size_t>(along + 1) * static_cast<std::size_t>(across + 1));
    for (int i = 0; i <= along; ++i)
    {
        const double a = (length_m * i / along) - (length_m / 2.0);
        for (int j = 0; j <= across; ++j)
        {
            const double b = (width_m * j / across) - (width_m / 2.0);
            points.push_back(
                {static_cast<float>(centre[0] + (a * c) - (b * s)),
                 static_cast<float>(centre[1] + (a * s) + (b * c)),
                 static_cast<float>(z_m)});
        }
    }
    return points;
}

}  // namespace sighthound_perception
