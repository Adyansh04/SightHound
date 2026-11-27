#ifndef SIGHTHOUND_ORCHESTRATION_SKILLS_NAVIGATE_TO_POSE_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILLS_NAVIGATE_TO_POSE_HPP

/**
 * @file navigate_to_pose.hpp
 * @brief BT leaf that drives the base to a pose through Nav2.
 */

#include <cstdint>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <string>

#include "sighthound_orchestration/port_types.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"

namespace sighthound_orchestration
{

/**
 * @brief Why Nav2 did not reach a goal, from the planner's or controller's code the navigator
 * passes on; empty for a code it has no words for.
 */
std::string describeNavigationCode(std::uint16_t code);

/**
 * @brief Drives the base to a pose through Nav2.
 *
 * Not a SkillActionNode: Nav2's result holds only a code, worded by describeNavigationCode().
 */
class NavigateToPose : public RosActionNode<nav2_msgs::action::NavigateToPose>
{
public:
    NavigateToPose(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();

protected:
    bool fillGoal(Goal & goal) override;
    BT::NodeStatus judgeResult(const WrappedResult & result) override;
    /// True when the robot already stands within `arrived_within_m` of the goal's position.
    bool nothingLeft() override;
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_SKILLS_NAVIGATE_TO_POSE_HPP
