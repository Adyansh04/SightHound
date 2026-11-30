#ifndef SIGHTHOUND_ADAPTER_ROBOT_STATE_HPP
#define SIGHTHOUND_ADAPTER_ROBOT_STATE_HPP

/**
 * @file robot_state.hpp
 * @brief The robot's LowState and SportModeState as standard messages.
 */

#include <memory>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "unitree_go/msg/low_state.hpp"
#include "unitree_go/msg/sport_mode_state.hpp"

namespace sighthound_adapter
{

/**
 * @brief The IMU of a LowState.
 * @details The quaternion is copied from Unitree's (w, x, y, z) order; the covariances are
 *          diagonal.
 */
[[nodiscard]] std::unique_ptr<sensor_msgs::msg::Imu> makeImu(
    const unitree_go::msg::LowState & msg,
    const builtin_interfaces::msg::Time & stamp,
    const std::string & frame_id);

/**
 * @brief The joints of a LowState, named in Unitree's motor order (kJointNames).
 */
[[nodiscard]] sensor_msgs::msg::JointState makeJointState(
    const unitree_go::msg::LowState & msg, const builtin_interfaces::msg::Time & stamp);

/**
 * @brief The leg odometry of a SportModeState: position in `sport_odom`, the trunk's attitude and
 *        the velocity in the child frame `base_link`.
 * @details The sport state's velocity is in the world frame; it is rotated by the yaw of the
 *          attitude, as nav_msgs carries a twist in the child frame.
 */
[[nodiscard]] nav_msgs::msg::Odometry makeSportOdometry(
    const unitree_go::msg::SportModeState & msg, const builtin_interfaces::msg::Time & stamp);

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_ROBOT_STATE_HPP
