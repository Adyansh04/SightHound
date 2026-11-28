/**
 * @file ladder_merge.hpp
 * @brief The one rule for what a ladder's local fit and a vision-language model's answer change in
 *        canopy's entry, shared by ladder_index (/ladders) and ladder_localizer (its results).
 */

#pragma once

#include <sighthound_msgs/msg/ladder.hpp>

namespace sighthound_perception
{

/**
 * @brief canopy's entry for a ladder with its local fit's results over it.
 * @param[in] ladder The entry from canopy's map.
 * @param[in] local  The local fit's entry for the same ladder.
 * @return The entry with the fit's views and doubts, its pose, size, height flag and model match
 *         when it has a pose, and its stance when it decided one (the map's stays otherwise).
 */
[[nodiscard]] inline sighthound_msgs::msg::Ladder mergeLocal(
    sighthound_msgs::msg::Ladder ladder, const sighthound_msgs::msg::Ladder & local)
{
    using sighthound_msgs::msg::Ladder;
    ladder.local_views = local.local_views;
    ladder.local_flags = local.local_flags;
    if (local.pose_source == Ladder::POSE_LOCAL)
    {
        ladder.pose = local.pose;
        ladder.size = local.size;
        ladder.pose_source = Ladder::POSE_LOCAL;
        ladder.converged = local.converged;
        ladder.height_is_lower_bound = local.height_is_lower_bound;
        ladder.model = local.model;
        ladder.model_error = local.model_error;
        ladder.model_margin = local.model_margin;
        ladder.model_pose = local.model_pose;
        ladder.label_position = local.label_position;
        ladder.label_normal = local.label_normal;
    }
    if (local.stance != Ladder::STANCE_UNKNOWN)
    {
        ladder.stance = local.stance;
        ladder.stance_confidence = local.stance_confidence;
        ladder.stance_source = local.stance_source;
    }
    return ladder;
}

/**
 * @brief A ladder with a vision-language model's stance where its shape left it unknown.
 * @param[in] ladder The entry, its local fit merged in.
 * @param[in] vlm    The model's answer for the same ladder (stance_source STANCE_FROM_VLM).
 * @return The entry with the model's stance when the entry's is unknown; unchanged otherwise.
 */
[[nodiscard]] inline sighthound_msgs::msg::Ladder mergeVlm(
    sighthound_msgs::msg::Ladder ladder, const sighthound_msgs::msg::Ladder & vlm)
{
    using sighthound_msgs::msg::Ladder;
    if (ladder.stance == Ladder::STANCE_UNKNOWN && vlm.stance != Ladder::STANCE_UNKNOWN)
    {
        ladder.stance = vlm.stance;
        ladder.stance_confidence = vlm.stance_confidence;
        ladder.stance_source = Ladder::STANCE_FROM_VLM;
    }
    return ladder;
}

}  // namespace sighthound_perception
