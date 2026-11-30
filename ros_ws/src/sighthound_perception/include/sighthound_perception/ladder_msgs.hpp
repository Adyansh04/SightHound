/**
 * @file ladder_msgs.hpp
 * @brief sighthound_msgs/Ladder entries: their footprint and heading, what a local fit and a
 *        vision-language model's answer change in canopy's entry, and an entry made from a fit.
 *        Shared by ladder_index (/ladders) and ladder_localizer (its results).
 */

#pragma once

#include <geometry_msgs/msg/quaternion.hpp>
#include <optional>
#include <sighthound_msgs/msg/ladder.hpp>
#include <string>
#include <vector>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/model_match.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{

/**
 * @brief The heading of an orientation about z.
 * @param[in] q The orientation.
 * @return The heading, rad.
 */
[[nodiscard]] double yawOf(const geometry_msgs::msg::Quaternion & q);

/**
 * @brief The orientation of a heading about z.
 * @param[in] yaw_rad The heading, rad.
 * @return The quaternion.
 */
[[nodiscard]] geometry_msgs::msg::Quaternion quaternionAboutZ(double yaw_rad);

/**
 * @brief A ladder's footprint with its length along its yaw: canopy's box may give the short side
 *        as x, which would put a lying ladder's side stations at its ends.
 * @param[in] ladder The entry.
 * @return The footprint, map, m.
 */
[[nodiscard]] Footprint footprintOf(const sighthound_msgs::msg::Ladder & ladder);

/**
 * @brief A stance as the viewpoint service's message says it.
 * @param[in] stance The stance.
 * @return "lying", "upright" or "stance-unknown".
 */
[[nodiscard]] const char * stanceWord(Stance stance);

/**
 * @brief canopy's entry for a ladder with its local fit's results over it.
 * @param[in] ladder The entry from canopy's map.
 * @param[in] local  The local fit's entry for the same ladder.
 * @return The entry with the fit's views and doubts, its pose, size, height flag and model match
 *         when it has a pose, and its stance when it decided one (the map's stays otherwise).
 */
[[nodiscard]] sighthound_msgs::msg::Ladder mergeLocal(
    sighthound_msgs::msg::Ladder ladder, const sighthound_msgs::msg::Ladder & local);

/**
 * @brief A ladder with a vision-language model's stance where its shape left it unknown.
 * @param[in] ladder The entry, its local fit merged in.
 * @param[in] vlm    The model's answer for the same ladder (stance_source STANCE_FROM_VLM).
 * @return The entry with the model's stance when the entry's is unknown; unchanged otherwise.
 */
[[nodiscard]] sighthound_msgs::msg::Ladder mergeVlm(
    sighthound_msgs::msg::Ladder ladder, const sighthound_msgs::msg::Ladder & vlm);

/**
 * @brief The ladder as its local fit has it: the fit's pose, size, stance and model match once it
 *        has a fit, its views and doubts always.
 * @param[in] entry The ladder's entry on /ladders.
 * @param[in] fit   Its fit.
 * @param[in] match The shape match, when one was made.
 * @return The local entry; with no estimate it has the map's pose and size and an unknown stance.
 */
[[nodiscard]] sighthound_msgs::msg::Ladder ladderFromFit(
    const sighthound_msgs::msg::Ladder & entry,
    const LadderFit & fit,
    const std::optional<ModelMatch> & match);

/**
 * @brief One line on a view of a ladder: the notes of each camera and what the fit says now.
 * @param[in] id    The ladder's id.
 * @param[in] fit   Its fit.
 * @param[in] notes What each camera found.
 * @return The text.
 */
[[nodiscard]] std::string describeFit(
    const std::string & id, const LadderFit & fit, const std::vector<std::string> & notes);

}  // namespace sighthound_perception
