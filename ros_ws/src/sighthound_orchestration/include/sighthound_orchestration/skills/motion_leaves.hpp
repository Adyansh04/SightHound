#ifndef SIGHTHOUND_ORCHESTRATION_SKILLS_MOTION_LEAVES_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILLS_MOTION_LEAVES_HPP

/**
 * @file motion_leaves.hpp
 * @brief BT leaves that turn the robot on the spot through Nav2's behavior server.
 *
 * Nav2's spin projects each command ahead on the local costmap and stops on a predicted
 * collision, which a raw velocity command would not.
 */

#include <atomic>
#include <memory>
#include <nav2_msgs/action/spin.hpp>
#include <optional>
#include <string>

#include "sighthound_orchestration/ros_action_node.hpp"

namespace tf2_ros
{
class Buffer;
}  // namespace tf2_ros

namespace sighthound_orchestration
{

/**
 * @brief The one TF buffer of the process's leaves, listening from the first call on.
 * @param[in] node The tree's node, whose clock the buffer keeps.
 * @return The buffer, which lives until rclcpp shuts down.
 */
std::shared_ptr<tf2_ros::Buffer> sharedTf(const rclcpp::Node::SharedPtr & node);

/**
 * @brief Turns on the spot by an angle relative to where the robot faces, with Nav2's spin.
 *
 * Unlike TurnTo it needs no TF: the angle is relative. Halted by a pause, it keeps how far it
 * turned, and turns only the rest once resumed.
 */
class TurnBy : public RosActionNode<nav2_msgs::action::Spin>
{
public:
    TurnBy(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();

protected:
    bool fillGoal(Goal & goal) override;
    BT::NodeStatus judgeResult(const WrappedResult & result) override;
    void onFeedback(const Feedback & feedback) override;
    void onHaltedWithGoal(bool pausing, bool finished) override;
    bool nothingLeft() override;

private:
    /// Degrees turned by goals a pause cut short, and by the running goal so far.
    double done_deg_ = 0.0;
    std::atomic<double> goal_deg_{0.0};
};

/**
 * @brief Turns in place to a map-frame heading, or to face a ladder, with Nav2's spin behavior.
 *
 * The spin is relative, so the robot's pose is read from TF when the goal is sent: after a
 * NavigateToPose the robot can stand up to 0.5 rad off the goal's yaw and 0.4 m off its position.
 * Facing a ladder (`ladder`, `along_m`) takes the position in and the ladder's newest fit: from
 * wherever the robot stopped it turns to the part of the ladder its station looks at, where a
 * heading set for the station would miss it by the stop's error and by every refit since.
 */
class TurnTo : public RosActionNode<nav2_msgs::action::Spin>
{
public:
    TurnTo(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();

protected:
    bool fillGoal(Goal & goal) override;
    BT::NodeStatus judgeResult(const WrappedResult & result) override;
    /// True when the robot already faces the target within 3 deg: a spin that small only
    /// overshoots.
    bool nothingLeft() override;

private:
    /**
     * @brief The turn left to the target, rad in [-pi, pi], from the robot's pose in TF.
     * @return The turn, or nullopt with the failure text set when TF or the ports give none.
     */
    std::optional<double> turnLeft();

    std::string aim_;  // what the last turnLeft() faced, for the log
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_SKILLS_MOTION_LEAVES_HPP
