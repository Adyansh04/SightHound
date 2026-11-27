#include "sighthound_navigation/is_goal_behind_condition.hpp"

#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "nav2_util/robot_utils.hpp"
#include "sighthound_navigation/goal_behind.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sighthound_navigation
{

GoalCondition::GoalCondition(const std::string & name, const BT::NodeConfiguration & conf)
    : BT::ConditionNode(name, conf)
{
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    node_->get_parameter("transform_tolerance", transform_tolerance_s_);
    global_frame_ = BT::deconflictPortAndParamFrame<std::string>(node_, "global_frame", this);
    robot_base_frame_ =
        BT::deconflictPortAndParamFrame<std::string>(node_, "robot_base_frame", this);
}

std::optional<RobotAndGoal> GoalCondition::robotAndGoal()
{
    geometry_msgs::msg::PoseStamped goal;
    geometry_msgs::msg::PoseStamped goal_global;
    geometry_msgs::msg::PoseStamped robot;
    if (!getInput("goal", goal)
        || !nav2_util::transformPoseInTargetFrame(
            goal, goal_global, *tf_, global_frame_, transform_tolerance_s_)
        || !nav2_util::getCurrentPose(
            robot, *tf_, global_frame_, robot_base_frame_, transform_tolerance_s_))
    {
        return std::nullopt;
    }
    return RobotAndGoal{
        .robot =
            {.x_m = robot.pose.position.x,
             .y_m = robot.pose.position.y,
             .yaw_rad = tf2::getYaw(robot.pose.orientation)},
        .goal_x_m = goal_global.pose.position.x,
        .goal_y_m = goal_global.pose.position.y,
    };
}

BT::NodeStatus IsGoalBehindCondition::tick()
{
    const auto seen = robotAndGoal();
    if (!seen)
    {
        return BT::NodeStatus::FAILURE;
    }
    BehindLimits limits;
    getInput("max_distance", limits.max_distance_m);
    getInput("min_distance", limits.min_distance_m);
    getInput("min_bearing", limits.min_bearing_rad);
    const auto back = backDistance(seen->robot, seen->goal_x_m, seen->goal_y_m, limits);
    if (!back)
    {
        return BT::NodeStatus::FAILURE;
    }
    return setOutput("back_distance", -*back) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::NodeStatus IsGoalNearCondition::tick()
{
    const auto seen = robotAndGoal();
    double max_distance_m = 1.0;
    getInput("max_distance", max_distance_m);
    if (!seen)
    {
        return BT::NodeStatus::FAILURE;
    }
    const double distance =
        std::hypot(seen->goal_x_m - seen->robot.x_m, seen->goal_y_m - seen->robot.y_m);
    return std::isfinite(distance) && distance <= max_distance_m ? BT::NodeStatus::SUCCESS
                                                                 : BT::NodeStatus::FAILURE;
}

}  // namespace sighthound_navigation

BT_REGISTER_NODES(factory)
{
    factory.registerNodeType<sighthound_navigation::IsGoalBehindCondition>("IsGoalBehind");
    factory.registerNodeType<sighthound_navigation::IsGoalNearCondition>("IsGoalNear");
}
