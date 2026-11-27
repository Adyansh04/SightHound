#ifndef SIGHTHOUND_ORCHESTRATION_SKILLS_WAIT_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILLS_WAIT_HPP

/**
 * @file wait.hpp
 * @brief BT leaf that waits, as a gesture holds a pose or a skill gives a person time.
 */

#include <behaviortree_cpp/action_node.h>

#include <atomic>
#include <chrono>
#include <string>

#include "sighthound_orchestration/leaf_report.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"

namespace sighthound_orchestration
{

/**
 * @brief Succeeds once `seconds` have gone by; fails at once when the mission winds down.
 *        Ticked like any leaf, so it never blocks the tree. A pause holds it before it starts.
 */
class Wait : public BT::StatefulActionNode, public LeafReport
{
public:
    /// The longest a wait may be: longer is a pause, which the operator gives.
    static constexpr double kMaxSeconds = 60.0;

    Wait(const std::string & name, const BT::NodeConfig & config, const RosContext & context);
    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override {}

private:
    using Clock = std::chrono::steady_clock;

    /// Starts the wait once no pause holds it: checks `seconds` and sets when it ends.
    BT::NodeStatus begin();

    const std::atomic<bool> * stop_;
    const PauseGate * pause_;
    bool waiting_ = false;  ///< Held by a pause before it began.
    Clock::time_point until_;
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_SKILLS_WAIT_HPP
