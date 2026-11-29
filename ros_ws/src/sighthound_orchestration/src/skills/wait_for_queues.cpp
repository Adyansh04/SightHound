/**
 * @file wait_for_queues.cpp
 * @brief The WaitForQueues leaf.
 */

#include "sighthound_orchestration/skills/wait_for_queues.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <format>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>

#include "sighthound_orchestration/ros_action_node.hpp"

namespace sighthound_orchestration
{

namespace
{

/// @p text without the spaces around it.
std::string trimmed(std::string_view text)
{
    const auto first = text.find_first_not_of(" \t");
    if (first == std::string_view::npos)
    {
        return {};
    }
    return std::string(text.substr(first, text.find_last_not_of(" \t") - first + 1));
}

}  // namespace

WaitForQueues::WaitForQueues(
    const std::string & name, const BT::NodeConfig & config, const RosContext & context)
    : BT::StatefulActionNode(name, config), node_(context.node), stop_flag_(context.stop)
{}

BT::PortsList WaitForQueues::providedPorts()
{
    return {
        BT::InputPort<std::string>(
            "topics",
            "",
            "std_msgs/UInt32 topics, separated by ';', each the number of keyframes a detector "
            "still has to segment; empty for every /detector_<camera>/queue on the graph."),
        BT::InputPort<double>(
            "timeout_s", 300.0, "How long to wait for every queue to read 0 before failing."),
        BT::InputPort<double>(
            "discover_s",
            10.0,
            "With topics empty: how long to look for a detector queue on the graph before "
            "failing."),
    };
}

BT::NodeStatus WaitForQueues::onStart()
{
    setFailureText({});
    topics_.clear();
    const std::string list = getInput<std::string>("topics").value_or("");
    const double timeout_s = getInput<double>("timeout_s").value_or(300.0);
    const double discover_s = getInput<double>("discover_s").value_or(10.0);
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0 || !std::isfinite(discover_s)
        || discover_s < 0.0)
    {
        setFailureText("timeout_s must be a positive number and discover_s at least 0");
        return BT::NodeStatus::FAILURE;
    }
    for (const BT::StringView part : BT::splitString(list, ';'))
    {
        if (std::string topic = trimmed(part); !topic.empty())
        {
            topics_.push_back(std::move(topic));
        }
    }
    discover_ = trimmed(list).empty();
    readings_ = std::make_shared<Readings>();
    const auto start = Clock::now();
    deadline_ =
        start
        + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout_s));
    discover_deadline_ =
        start
        + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(discover_s));
    return onRunning();
}

void WaitForQueues::discover()
{
    for (const auto & [topic, types] : node_->get_topic_names_and_types())
    {
        if (topic.starts_with("/detector_") && topic.ends_with("/queue")
            && std::ranges::find(topics_, topic) == topics_.end())
        {
            topics_.push_back(topic);
        }
    }
}

void WaitForQueues::subscribe()
{
    // The queues are latched, so a subscriber that joins late still gets the last count.
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    for (std::size_t i = subscriptions_.size(); i < topics_.size(); ++i)
    {
        RCLCPP_INFO(
            node_->get_logger(), "[%s] waiting for queue %s", name().c_str(), topics_[i].c_str());
        // Held by the callback, so one that fires after a halt does not touch a freed leaf.
        subscriptions_.push_back(node_->create_subscription<std_msgs::msg::UInt32>(
            topics_[i],
            qos,
            [readings = readings_, topic = topics_[i]](const std_msgs::msg::UInt32 & msg) {
                const std::lock_guard<std::mutex> lock(readings->mutex);
                readings->latest[topic] = msg.data;
            }));
    }
}

BT::NodeStatus WaitForQueues::onRunning()
{
    if (windingDown(stop_flag_))
    {
        setFailureText("stopped");
        stop();
        return BT::NodeStatus::FAILURE;
    }
    // No list: every detector's queue on the graph, looked up again each tick so a detector that
    // starts late still counts; none at all is a failure, not an empty queue.
    if (discover_)
    {
        discover();
        if (topics_.empty())
        {
            if (Clock::now() < discover_deadline_)
            {
                return BT::NodeStatus::RUNNING;
            }
            setFailureText("no /detector_<camera>/queue on the graph: is a detector running?");
            RCLCPP_ERROR(node_->get_logger(), "[%s] %s", name().c_str(), failureText().c_str());
            stop();
            return BT::NodeStatus::FAILURE;
        }
    }
    subscribe();

    std::string waiting;
    {
        const std::lock_guard<std::mutex> lock(readings_->mutex);
        for (const std::string & topic : topics_)
        {
            const auto reading = readings_->latest.find(topic);
            if (reading != readings_->latest.end() && reading->second == 0U)
            {
                continue;
            }
            waiting += std::format(
                "{}{} ({})",
                waiting.empty() ? "" : ", ",
                topic,
                reading == readings_->latest.end() ? "no reading"
                                                   : std::to_string(reading->second));
        }
    }
    if (waiting.empty())
    {
        RCLCPP_INFO(node_->get_logger(), "[%s] every queue is empty", name().c_str());
        stop();
        return BT::NodeStatus::SUCCESS;
    }
    if (Clock::now() >= deadline_)
    {
        setFailureText("queues not empty in time: " + waiting);
        RCLCPP_ERROR(node_->get_logger(), "[%s] %s", name().c_str(), failureText().c_str());
        stop();
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
}

void WaitForQueues::onHalted()
{
    stop();
}

void WaitForQueues::stop()
{
    subscriptions_.clear();
    readings_.reset();
}

}  // namespace sighthound_orchestration
