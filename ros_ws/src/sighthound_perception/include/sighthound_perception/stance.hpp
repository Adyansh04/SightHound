/**
 * @file stance.hpp
 * @brief Whether a ladder stands or lies, from its box, and the floor it covers when it lies.
 */

#pragma once

#include <cstdint>

namespace sighthound_perception
{

/// A ladder's stance, with the values of sighthound_msgs/Ladder's STANCE_* constants.
enum class Stance : std::uint8_t
{
    kUnknown = 0,  ///< The shape cannot tell (or too few sightings).
    kUpright = 1,  ///< Standing or leaning.
    kLying = 2,    ///< Fallen or laid flat, on its back or its side.
};

/**
 * @brief The shape rule: the box's height against its longest floor side, r = h / max(l, w).
 * @details What the rule cannot tell stays unknown; the thresholds come from stance.yaml.
 */
struct StanceRule
{
    double upright_ratio = 1.2;       ///< r at or above this is upright.
    double lying_ratio = 0.5;         ///< r at or below this may be lying...
    double lying_max_height_m = 0.8;  ///< ...if no taller than this, m...
    double lying_min_length_m = 1.5;  ///< ...and at least this long, m (a half-seen ladder is not).
    std::uint32_t min_observations = 3;  ///< Fewer sightings: unknown.
};

/// The rule's answer, with how clearly the ratio passed its threshold (0 to 1; 0 when unknown).
struct StanceResult
{
    Stance stance = Stance::kUnknown;
    double confidence = 0.0;
};

/**
 * @brief Checks the rule's thresholds once, where they are loaded.
 * @param[in] rule The thresholds.
 * @throws std::invalid_argument Naming the first threshold out of its range, and its value.
 */
void validate(const StanceRule & rule);

/**
 * @brief The stance of a box under the rule.
 * @param[in] length_m     The box's longer floor side, m.
 * @param[in] width_m      Its shorter floor side, m.
 * @param[in] height_m     Its height, m.
 * @param[in] observations The sightings behind the box.
 * @param[in] rule         The thresholds.
 * @return Upright, lying or unknown, with a confidence of 0.5 at the threshold rising to 1.
 */
[[nodiscard]] StanceResult stanceOf(
    double length_m,
    double width_m,
    double height_m,
    std::uint32_t observations,
    const StanceRule & rule);

}  // namespace sighthound_perception
