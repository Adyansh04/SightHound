#ifndef SIGHTHOUND_ORCHESTRATION_YAW_HPP
#define SIGHTHOUND_ORCHESTRATION_YAW_HPP

/**
 * @file yaw.hpp
 * @brief The heading of a quaternion, shared by the leaves that read or write a map yaw.
 */

#include <cmath>
#include <geometry_msgs/msg/quaternion.hpp>

namespace sighthound_orchestration
{

/**
 * @brief The rotation about the vertical axis a quaternion stands for, in radians.
 *
 * @param q Orientation of a base that stands upright on the floor.
 */
inline double yawOf(const geometry_msgs::msg::Quaternion & q)
{
    return std::atan2(2.0 * ((q.w * q.z) + (q.x * q.y)), 1.0 - (2.0 * ((q.y * q.y) + (q.z * q.z))));
}

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_YAW_HPP
