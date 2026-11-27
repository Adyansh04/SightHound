/**
 * @file set_posture.cpp
 * @brief Ports, goal and result judgement for the SetPosture leaf.
 */

#include "sighthound_orchestration/skills/set_posture.hpp"

#include <string>
#include <utility>

#include "sighthound_orchestration/ros_action_node.hpp"

namespace sighthound_orchestration
{

SetPosture::SetPosture(const std::string & name, const BT::NodeConfig & config, RosContext context)
    : RosActionNode(name, config, std::move(context), "/adapter/set_posture")
{}

BT::PortsList SetPosture::providedPorts()
{
    return providedBasicPorts({
        BT::InputPort<std::string>(
            "preset",
            "neutral",
            "A preset of the adapter's config: neutral, look_up or look_down."),
    });
}

bool SetPosture::fillGoal(Goal & goal)
{
    goal.preset = getInput<std::string>("preset").value_or("neutral");
    return true;
}

BT::NodeStatus SetPosture::judgeResult(const WrappedResult & result)
{
    const bool answered = result.result != nullptr;
    const std::string said = answered ? result.result->message : std::string{};
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED && answered && result.result->settled)
    {
        RCLCPP_INFO(node_->get_logger(), "[%s] settled", name().c_str());
        return BT::NodeStatus::SUCCESS;
    }
    const std::string reason = said.empty() ? describeResultCode(result.code) : said;
    RCLCPP_ERROR(node_->get_logger(), "[%s] posture not held: %s", name().c_str(), reason.c_str());
    setFailureText("the posture was not held: " + reason);
    return BT::NodeStatus::FAILURE;
}

}  // namespace sighthound_orchestration
