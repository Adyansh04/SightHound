/**
 * @file match_params.hpp
 * @brief The shape match's thresholds.
 */

#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace sighthound_perception
{

/// The shape match's thresholds; ladder_localizer.yaml holds the values and how they were tuned.
struct MatchParams
{
    double voxel_m = 0.025;        ///< Step of the models' nearest-point grids and the thinning, m.
    double reach_m = 0.2;          ///< A grid knows the nearest surface point this far out, m.
    std::size_t min_points = 300;  ///< Fewer points after thinning: no match.
    std::size_t max_points = 4000;  ///< The points are thinned to at most this many.
    std::size_t coarse_steps = 8;   ///< ICP steps from every starting pose...
    std::size_t fine_steps = 25;    ///< ...then from each model's best one.
    double pair_start_m = 0.2;   ///< A point pairs with the surface this close at the first step...
    double pair_end_m = 0.08;    ///< ...shrinking to this, m.
    double trim = 0.2;           ///< The worst share of pairs each ICP step leaves out.
    double max_shift_z_m = 0.1;  ///< The model rises or sinks at most this from the floor, m.
    double score_cap_m = 0.1;    ///< A point's distance counts at most this in the score, m.
    double cover_m = 0.04;       ///< A surface point counts as seen with a point this close, m.
    double cover_weight_m = 0.05;  ///< The score adds this times the share of the surface a
                                   ///< camera faced and had in view with no point near it, m.
    double low_band_m = 1.2;       ///< A model's footprint is its part below this height, m.
    double lean_max_deg = 25.0;    ///< Types that lean start tilted up to this either way, deg...
    double lean_step_deg = 5.0;    ///< ...in these steps, deg; the best is then tried 1 and 2 deg
                                   ///< either way.
    std::vector<std::string> leaning_types{"anlegeleiter", "schiebeleiter", "seilzugleiter"};
    double max_error_m = 0.05;     ///< A model is named only when the points lie this close...
    double min_margin_m = 0.005;   ///< ...the best with other facts scores this much worse, m...
    std::size_t min_stations = 2;  ///< ...and cameras saw it from this many places...
    double station_gap_m = 0.5;    ///< ...this far apart, m: one place shows part of a ladder.
};

/**
 * @brief Checks the thresholds once, where they are loaded.
 * @param[in] params The thresholds.
 * @throws std::invalid_argument Naming the first parameter out of its range, and its value.
 */
void validate(const MatchParams & params);

}  // namespace sighthound_perception
