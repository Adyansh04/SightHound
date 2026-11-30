#include "sighthound_adapter/robot_state.hpp"

#include <cmath>
#include <cstddef>
#include <utility>

#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{

namespace
{
/// LowState's IMU covariances (diagonal): orientation and gyroscope, accelerometer.
constexpr double kImuAngleCovariance = 1e-4;
constexpr double kImuAccelCovariance = 1e-3;
}  // namespace

std::unique_ptr<sensor_msgs::msg::Imu> makeImu(
    const unitree_go::msg::LowState & msg,
    const builtin_interfaces::msg::Time & stamp,
    const std::string & frame_id)
{
    auto imu = std::make_unique<sensor_msgs::msg::Imu>();
    imu->header.stamp = stamp;
    imu->header.frame_id = frame_id;
    const auto & s = msg.imu_state;
    imu->orientation.w = s.quaternion[0];
    imu->orientation.x = s.quaternion[1];
    imu->orientation.y = s.quaternion[2];
    imu->orientation.z = s.quaternion[3];
    imu->angular_velocity.x = s.gyroscope[0];
    imu->angular_velocity.y = s.gyroscope[1];
    imu->angular_velocity.z = s.gyroscope[2];
    imu->linear_acceleration.x = s.accelerometer[0];
    imu->linear_acceleration.y = s.accelerometer[1];
    imu->linear_acceleration.z = s.accelerometer[2];
    for (const std::size_t i : {0U, 4U, 8U})
    {
        imu->orientation_covariance[i] = kImuAngleCovariance;
        imu->angular_velocity_covariance[i] = kImuAngleCovariance;
        imu->linear_acceleration_covariance[i] = kImuAccelCovariance;
    }
    return imu;
}

sensor_msgs::msg::JointState makeJointState(
    const unitree_go::msg::LowState & msg, const builtin_interfaces::msg::Time & stamp)
{
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = stamp;
    joints.name.reserve(kJointNames.size());
    joints.position.reserve(kJointNames.size());
    joints.velocity.reserve(kJointNames.size());
    joints.effort.reserve(kJointNames.size());
    for (std::size_t i = 0; i < kJointNames.size(); ++i)
    {
        joints.name.emplace_back(kJointNames[i]);
        joints.position.push_back(msg.motor_state[i].q);
        joints.velocity.push_back(msg.motor_state[i].dq);
        joints.effort.push_back(msg.motor_state[i].tau_est);
    }
    return joints;
}

nav_msgs::msg::Odometry makeSportOdometry(
    const unitree_go::msg::SportModeState & msg, const builtin_interfaces::msg::Time & stamp)
{
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "sport_odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = msg.position[0];
    odom.pose.pose.position.y = msg.position[1];
    odom.pose.pose.position.z = msg.position[2];
    const auto & q = msg.imu_state.quaternion;
    odom.pose.pose.orientation.w = q[0];
    odom.pose.pose.orientation.x = q[1];
    odom.pose.pose.orientation.y = q[2];
    odom.pose.pose.orientation.z = q[3];
    const double yaw =
        std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
    odom.twist.twist.linear.x =
        (std::cos(yaw) * msg.velocity[0]) + (std::sin(yaw) * msg.velocity[1]);
    odom.twist.twist.linear.y =
        (-std::sin(yaw) * msg.velocity[0]) + (std::cos(yaw) * msg.velocity[1]);
    odom.twist.twist.angular.z = msg.yaw_speed;
    return odom;
}

}  // namespace sighthound_adapter
