#ifndef SIGHTHOUND_ORCHESTRATION_PORT_TYPES_HPP
#define SIGHTHOUND_ORCHESTRATION_PORT_TYPES_HPP

/**
 * @file port_types.hpp
 * @brief Custom port types a tree can write as a string, and their parsers.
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

/**
 * @brief A point written into the tree XML as "x;y;z", in metres.
 */
struct Point3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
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

/**
 * @brief Parses "x;y;z" into a Point3.
 */
template <>
sighthound_orchestration::Point3 convertFromString(StringView str);
}  // namespace BT

#endif  // SIGHTHOUND_ORCHESTRATION_PORT_TYPES_HPP
