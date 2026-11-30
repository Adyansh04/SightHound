/**
 * @file ladder_index_params.hpp
 * @brief The ladder index's parameters: declared from the node, checked once at start.
 */

#pragma once

#include <rclcpp/rclcpp.hpp>

#include "sighthound_perception/ladder_book.hpp"
#include "sighthound_perception/ladder_index.hpp"
#include "sighthound_perception/viewpoint_plan.hpp"

namespace sighthound_perception
{

/// What shapes the keepout cloud; ladder_index.yaml holds the values and how they were tuned.
struct KeepoutParams
{
    double spacing_m = 0.1;  ///< Grid spacing of the points, m.
    double height_m = 0.5;   ///< Inside the costmaps' marking band, m.
    double margin_m = 0.1;   ///< Added round a ladder's box, m.
    double clear_m = 0.1;    ///< Round the robot's footprint left out of a box on it, m.
    double period_s = 1.0;   ///< Between clouds, s.
    double forget_s = 5.0;   ///< A ladder absent from the keepout this long is forgotten, s.
};

/// Everything ladder_index.yaml sets that is not a topic or a frame.
struct LadderIndexParams
{
    BookParams book;
    StandoffRule standoff;
    KeepoutParams keepout;
    PlanParams plan;
};

/**
 * @brief Checks the values once, where they are loaded.
 * @param[in] params The values.
 * @throws std::invalid_argument Naming the first value out of its range, and the value.
 */
void validate(const LadderIndexParams & params);

/**
 * @brief Declares the node's parameters, with the defaults of the structs, and reads them.
 * @param[in] node The node.
 * @return The values, checked with validate().
 * @throws std::invalid_argument For a value out of its range.
 */
[[nodiscard]] LadderIndexParams declareLadderIndexParams(rclcpp::Node & node);

}  // namespace sighthound_perception
