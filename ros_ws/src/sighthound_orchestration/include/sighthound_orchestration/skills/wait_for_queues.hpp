#ifndef SIGHTHOUND_ORCHESTRATION_SKILLS_WAIT_FOR_QUEUES_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILLS_WAIT_FOR_QUEUES_HPP

/**
 * @file wait_for_queues.hpp
 * @brief BT leaf that waits until the detectors have worked off their keyframe queues.
 */

#include <behaviortree_cpp/action_node.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <string>
#include <vector>

#include "sighthound_orchestration/leaf_report.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"

namespace sighthound_orchestration
{

/**
 * @brief Succeeds once every listed `std_msgs/UInt32` topic reads 0; fails after `timeout_s`.
 *
 * Canopy's detectors publish how many keyframes still wait for segmentation on a latched
 * topic (transient local, reliable). A topic with no reading yet counts as not empty. Ticked like
 * any leaf, so it never blocks the tree; the subscriptions live only while it runs.
 */
class WaitForQueues : public BT::StatefulActionNode, public LeafReport
{
public:
    WaitForQueues(
        const std::string & name, const BT::NodeConfig & config, const RosContext & context);
    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    using Clock = std::chrono::steady_clock;

    /// The latest reading of each topic, shared with the subscriptions' callbacks.
    struct Readings
    {
        std::mutex mutex;
        std::map<std::string, std::uint32_t> latest;
    };

    /// Adds every detector queue on the graph that topics_ does not hold yet.
    void discover();

    /// Subscribes to the topics in topics_ that have no subscription yet.
    void subscribe();

    /// Drops the subscriptions and the readings.
    void stop();

    rclcpp::Node::SharedPtr node_;
    const std::atomic<bool> * stop_flag_;
    std::shared_ptr<Readings> readings_;
    std::vector<std::string> topics_;
    std::vector<rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr> subscriptions_;
    Clock::time_point deadline_;
    /// Whether topics_ comes from the graph, and until when to look for the first.
    bool discover_ = false;
    Clock::time_point discover_deadline_;
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_SKILLS_WAIT_FOR_QUEUES_HPP
