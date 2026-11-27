#ifndef SIGHTHOUND_ORCHESTRATION_SKILLS_SET_POSTURE_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILLS_SET_POSTURE_HPP

/**
 * @file set_posture.hpp
 * @brief BT leaf that holds the standing B2's body at a preset attitude.
 */

#include <sighthound_msgs/action/set_posture.hpp>
#include <string>

#include "sighthound_orchestration/ros_action_node.hpp"

namespace sighthound_orchestration
{

/**
 * @brief Tilts the body to a preset (neutral, look_up, look_down) so the cameras see higher or
 * lower, through the adapter's `SetPosture` action.
 *
 * Not a SkillActionNode: the result has `settled`, not `success`. The leaf succeeds only when the
 * adapter reports the measured attitude settled; a refused goal (the robot is walking, or lying
 * down) fails it with the adapter's message.
 */
class SetPosture : public RosActionNode<sighthound_msgs::action::SetPosture>
{
public:
    SetPosture(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();

protected:
    bool fillGoal(Goal & goal) override;
    BT::NodeStatus judgeResult(const WrappedResult & result) override;
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_SKILLS_SET_POSTURE_HPP
