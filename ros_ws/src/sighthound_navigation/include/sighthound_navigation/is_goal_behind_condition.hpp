#pragma once

#include <memory>
#include <optional>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_behavior_tree/bt_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sighthound_navigation/goal_behind.hpp"
#include "tf2_ros/buffer.h"

namespace sighthound_navigation
{

/// The distance up to which IsGoalNear counts a goal as near by default, in metres.
inline constexpr double kNearDistanceM = 1.0;

/// What IsGoalBehind counts as close behind by default.
inline constexpr BehindLimits kBehind{};

/**
 * @brief The robot's pose and the goal's position, both in the global frame.
 */
struct RobotAndGoal
{
    /**
     * @brief The robot's pose.
     */
    Pose2 robot;

    /**
     * @brief The goal's x, in metres.
     */
    double goal_x_m = 0.0;

    /**
     * @brief The goal's y, in metres.
     */
    double goal_y_m = 0.0;
};

/**
 * @class GoalCondition
 * @brief The robot's pose and the goal for this package's conditions on the goal.
 * @details
 * The robot's pose comes from TF (global_frame to robot_base_frame, bt_navigator's parameters
 * unless the ports give them); the goal from the goal port.
 */
class GoalCondition : public BT::ConditionNode
{
public:
    /**
     * @brief Reads the node, TF buffer and frames from the blackboard and bt_navigator.
     * @param[in] name The node's name in the tree.
     * @param[in] conf The node's configuration.
     */
    GoalCondition(const std::string & name, const BT::NodeConfiguration & conf);

protected:
    /**
     * @brief The robot's pose and the goal now.
     * @return nullopt when the goal or the robot's pose is not known.
     */
    [[nodiscard]] std::optional<RobotAndGoal> robotAndGoal();

private:
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<tf2_ros::Buffer> tf_;
    std::string global_frame_;
    std::string robot_base_frame_;
    double transform_tolerance_s_ = 0.1;
};

/**
 * @class IsGoalBehindCondition
 * @brief A Nav2 behaviour tree condition: SUCCESS when the goal lies close behind the robot.
 * @details
 * The 1.2 m B2 turns round slowly, so a short way back is quicker walked backwards. On SUCCESS
 * it writes the distance to back, negative, for DriveOnHeading's dist_to_travel.
 *
 * @code
 * <IsGoalBehind goal="{goal}" max_distance="1.2" min_bearing="2.0" back_distance="{back}"/>
 * @endcode
 */
class IsGoalBehindCondition : public GoalCondition
{
public:
    using GoalCondition::GoalCondition;

    /**
     * @brief Checks the goal against the robot's pose.
     * @return SUCCESS with back_distance set when the goal is close behind; FAILURE otherwise,
     *         or when the goal or the robot's pose is not known.
     */
    BT::NodeStatus tick() override;

    /**
     * @brief The node's ports.
     * @return goal; max_distance (m), min_distance (m), min_bearing (rad); the frames;
     *         back_distance (m, negative) out.
     */
    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "The goal"),
            BT::InputPort<double>(
                "max_distance", kBehind.max_distance_m, "Goals further off are walked to, m"),
            BT::InputPort<double>(
                "min_distance", kBehind.min_distance_m, "Goals nearer need no backing, m"),
            BT::InputPort<double>(
                "min_bearing",
                kBehind.min_bearing_rad,
                "How far off the heading a goal is behind, rad"),
            BT::InputPort<std::string>("global_frame", "Global frame"),
            BT::InputPort<std::string>("robot_base_frame", "Robot base frame"),
            BT::OutputPort<double>("back_distance", "Distance to back, m, negative"),
        };
    }
};

/**
 * @class IsGoalNearCondition
 * @brief A Nav2 behaviour tree condition: SUCCESS when the goal lies within a distance of the
 *        robot.
 * @details
 * The walk follows the path cut short of the goal (TruncatePath); for a goal nearer than the cut,
 * what is left is a stub pointing at the goal, which turned the walking controller round to face
 * it. The trees skip the walk for such a goal and leave it to the aligning controller.
 *
 * @code
 * <IsGoalNear goal="{goal}" max_distance="1.0"/>
 * @endcode
 */
class IsGoalNearCondition : public GoalCondition
{
public:
    using GoalCondition::GoalCondition;

    /**
     * @brief Checks the goal's distance from the robot.
     * @return SUCCESS when the goal lies within max_distance; FAILURE otherwise, or when the
     *         goal or the robot's pose is not known.
     */
    BT::NodeStatus tick() override;

    /**
     * @brief The node's ports.
     * @return goal; max_distance (m); the frames.
     */
    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "The goal"),
            BT::InputPort<double>("max_distance", kNearDistanceM, "Goals within this are near, m"),
            BT::InputPort<std::string>("global_frame", "Global frame"),
            BT::InputPort<std::string>("robot_base_frame", "Robot base frame"),
        };
    }
};

}  // namespace sighthound_navigation
