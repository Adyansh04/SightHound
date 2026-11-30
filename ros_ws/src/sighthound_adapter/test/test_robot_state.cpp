/**
 * @file test_robot_state.cpp
 * @brief LowState and SportModeState as IMU, joint and odometry messages.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "builtin_interfaces/msg/time.hpp"
#include "sighthound_adapter/robot_state.hpp"
#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{
namespace
{
builtin_interfaces::msg::Time stamp()
{
    builtin_interfaces::msg::Time t;
    t.sec = 12;
    t.nanosec = 34;
    return t;
}

TEST(MakeImu, CopiesQuaternionInWxyzOrderAndFillsTheDiagonals)
{
    unitree_go::msg::LowState msg;
    msg.imu_state.quaternion = {0.1F, 0.2F, 0.3F, 0.4F};
    msg.imu_state.gyroscope = {1.0F, 2.0F, 3.0F};
    msg.imu_state.accelerometer = {4.0F, 5.0F, 6.0F};
    const auto imu = makeImu(msg, stamp(), "imu_link");
    EXPECT_EQ(imu->header.frame_id, "imu_link");
    EXPECT_EQ(imu->header.stamp.sec, 12);
    EXPECT_FLOAT_EQ(static_cast<float>(imu->orientation.w), 0.1F);
    EXPECT_FLOAT_EQ(static_cast<float>(imu->orientation.x), 0.2F);
    EXPECT_FLOAT_EQ(static_cast<float>(imu->orientation.y), 0.3F);
    EXPECT_FLOAT_EQ(static_cast<float>(imu->orientation.z), 0.4F);
    EXPECT_DOUBLE_EQ(imu->angular_velocity.z, 3.0);
    EXPECT_DOUBLE_EQ(imu->linear_acceleration.x, 4.0);
    for (const std::size_t i : {0U, 4U, 8U})
    {
        EXPECT_DOUBLE_EQ(imu->orientation_covariance[i], 1e-4);
        EXPECT_DOUBLE_EQ(imu->angular_velocity_covariance[i], 1e-4);
        EXPECT_DOUBLE_EQ(imu->linear_acceleration_covariance[i], 1e-3);
    }
    EXPECT_DOUBLE_EQ(imu->orientation_covariance[1], 0.0);
}

TEST(MakeJointState, NamesJointsInMotorOrder)
{
    unitree_go::msg::LowState msg;
    msg.motor_state[0].q = 0.5F;
    msg.motor_state[11].dq = -1.5F;
    msg.motor_state[3].tau_est = 2.5F;
    const auto joints = makeJointState(msg, stamp());
    ASSERT_EQ(joints.name.size(), 12U);
    EXPECT_EQ(joints.name[0], "FR_hip_joint");
    EXPECT_EQ(joints.name[11], "RL_calf_joint");
    EXPECT_DOUBLE_EQ(joints.position[0], 0.5);
    EXPECT_DOUBLE_EQ(joints.velocity[11], -1.5);
    EXPECT_DOUBLE_EQ(joints.effort[3], 2.5);
    EXPECT_EQ(joints.header.stamp.nanosec, 34U);
}

TEST(MakeSportOdometry, RotatesTheWorldVelocityIntoTheChildFrame)
{
    unitree_go::msg::SportModeState msg;
    msg.position = {1.0F, 2.0F, 0.3F};
    // Yawed 90 degrees: world +x is the body's -y.
    const float half = static_cast<float>(std::numbers::pi / 4.0);
    msg.imu_state.quaternion = {std::cos(half), 0.0F, 0.0F, std::sin(half)};
    msg.velocity = {1.0F, 0.0F, 0.0F};
    msg.yaw_speed = 0.25F;
    const auto odom = makeSportOdometry(msg, stamp());
    EXPECT_EQ(odom.header.frame_id, "sport_odom");
    EXPECT_EQ(odom.child_frame_id, "base_link");
    EXPECT_DOUBLE_EQ(odom.pose.pose.position.y, 2.0);
    EXPECT_NEAR(odom.pose.pose.orientation.z, std::sin(half), 1e-6);
    EXPECT_NEAR(odom.twist.twist.linear.x, 0.0, 1e-6);
    EXPECT_NEAR(odom.twist.twist.linear.y, -1.0, 1e-6);
    EXPECT_DOUBLE_EQ(odom.twist.twist.angular.z, 0.25);
}

TEST(MakeSportOdometry, LeavesTheVelocityAloneAtZeroYaw)
{
    unitree_go::msg::SportModeState msg;
    msg.imu_state.quaternion = {1.0F, 0.0F, 0.0F, 0.0F};
    msg.velocity = {0.3F, -0.2F, 0.0F};
    const auto odom = makeSportOdometry(msg, stamp());
    EXPECT_NEAR(odom.twist.twist.linear.x, 0.3, 1e-6);
    EXPECT_NEAR(odom.twist.twist.linear.y, -0.2, 1e-6);
}

}  // namespace
}  // namespace sighthound_adapter
