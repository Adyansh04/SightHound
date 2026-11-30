/**
 * @file ladder_box.hpp
 * @brief A /ladders entry as the image index's ladder box.
 */

#pragma once

#include <sighthound_msgs/msg/ladder.hpp>

#include "sighthound_inspection/image_index.hpp"

namespace sighthound_inspection
{

/**
 * @brief A ladder's box and the review's flags for it.
 * @param[in] ladder Its /ladders entry.
 * @return The box in the map, flags, gaps and matched model.
 */
[[nodiscard]] LadderBox ladderBox(const sighthound_msgs::msg::Ladder & ladder);

}  // namespace sighthound_inspection
