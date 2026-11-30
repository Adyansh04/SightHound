#ifndef SIGHTHOUND_ORCHESTRATION_PORT_TYPES_HPP
#define SIGHTHOUND_ORCHESTRATION_PORT_TYPES_HPP

/**
 * @file port_types.hpp
 * @brief The custom port type a tree can write as a string, and its parser.
 */

#include <behaviortree_cpp/basic_types.h>

namespace sighthound_orchestration
{

/**
 * @brief A base goal written into the tree XML as "x;y;yaw", in metres and radians.
 */
struct Station
{
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

}  // namespace sighthound_orchestration

// BT looks up convertFromString specialisations in its own namespace.
namespace BT
{
/**
 * @brief Parses "x;y;yaw" into a Station.
 */
template <>
sighthound_orchestration::Station convertFromString(StringView str);
}  // namespace BT

#endif  // SIGHTHOUND_ORCHESTRATION_PORT_TYPES_HPP
