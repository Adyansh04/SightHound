/**
 * @file match_params.cpp
 * @brief Range checks of the shape match's thresholds.
 */

#include "sighthound_perception/match_params.hpp"

#include <format>
#include <stdexcept>

#include "sighthound_perception/icp.hpp"

namespace sighthound_perception
{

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

}  // namespace sighthound_perception
