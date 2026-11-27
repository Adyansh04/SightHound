/**
 * @file world_model_leaves.cpp
 * @brief Ports and ticks for the world model leaves.
 */

#include "sighthound_orchestration/skills/world_model_leaves.hpp"

#include <behaviortree_cpp/decorators/loop_node.h>

#include <algorithm>
#include <canopy_msgs/srv/get_approach_pose.hpp>
#include <canopy_msgs/srv/next_viewpoint.hpp>
#include <canopy_msgs/srv/report_viewpoint.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <sighthound_msgs/srv/ladder_approach.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <thread>
#include <utility>

#include "sighthound_orchestration/port_types.hpp"
#include "sighthound_orchestration/ports.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"
#include "sighthound_orchestration/service_leaf.hpp"
#include "sighthound_orchestration/yaw.hpp"

namespace sighthound_orchestration
{

namespace
{

constexpr const char * kWorldModel = "/canopy";

}  // namespace

// --- NextViewpoint --------------------------------------------------------------------------

NextViewpoint::NextViewpoint(
    const std::string & name, const BT::NodeConfig & config, RosContext context)
    : ServiceLeaf(name, config, std::move(context))
{}

BT::PortsList NextViewpoint::providedPorts()
{
    return {
        ports::serviceTimeout(30.0, "How long to wait for a map and a pose before giving up."),
        BT::InputPort<double>(
            "retry_s",
            1.0,
            "Seconds between asks while the world model is unavailable; at least 0.1."),
        BT::InputPort<std::string>(
            "mode",
            "coverage",
            "'frontier' to close the map, 'coverage' to make the camera see it."),
        BT::InputPort<std::string>(
            "service", std::string(kWorldModel) + "/next_viewpoint", "The world model's service."),
        BT::OutputPort<Station>("goal", "Where to stand, facing the first heading."),
        BT::OutputPort<BT::SharedQueue<double>>("headings", "Map-frame yaws to face, in order."),
        BT::OutputPort<int>("viewpoint_id", "For ReportViewpoint."),
        BT::OutputPort<std::string>("room_id", "The room the viewpoint stands in."),
        BT::OutputPort<std::string>("outcome", "'viewpoint', 'stuck', 'done' or 'error'."),
    };
}

BT::NodeStatus NextViewpoint::call()
{
    using Service = canopy_msgs::srv::NextViewpoint;

    const double timeout_s = getInput<double>("timeout_s").value_or(30.0);
    // Floored so a zero or NaN does not spin on the service.
    const double retry_s = std::max(0.1, getInput<double>("retry_s").value_or(1.0));
    auto request = std::make_shared<Service::Request>();
    request->mode = getInput<std::string>("mode").value_or("coverage");
    const std::string service =
        getInput<std::string>("service").value_or(std::string(kWorldModel) + "/next_viewpoint");

    auto client = makeClientNode("sighthound_next_viewpoint_client");
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    for (;;)
    {
        const auto response = callService<Service>(client, service, request, timeout_s, stopFlag());
        if (response == nullptr)
        {
            setOutput("outcome", std::string("error"));
            return BT::NodeStatus::FAILURE;
        }
        if (response->status == Service::Response::STATUS_DONE)
        {
            RCLCPP_INFO(
                node_->get_logger(), "[%s] done: %s", name().c_str(), response->message.c_str());
            setOutput("outcome", std::string("done"));
            return BT::NodeStatus::FAILURE;
        }
        if (response->status == Service::Response::STATUS_VIEWPOINT)
        {
            const auto & pose = response->pose.pose;
            setOutput("goal", Station{pose.position.x, pose.position.y, yawOf(pose.orientation)});
            auto headings = std::make_shared<std::deque<double>>(
                response->headings.begin(), response->headings.end());
            setOutput("headings", headings);
            setOutput("viewpoint_id", static_cast<int>(response->viewpoint_id));
            setOutput("room_id", response->room_id);
            setOutput("outcome", std::string("viewpoint"));
            return BT::NodeStatus::SUCCESS;
        }
        if (response->status == Service::Response::STATUS_STUCK)
        {
            RCLCPP_WARN(node_->get_logger(), "[%s] %s", name().c_str(), response->message.c_str());
            setOutput("outcome", std::string("stuck"));
            return BT::NodeStatus::SUCCESS;
        }
        // Unavailable: no map or pose yet, or SLAM catching up. Worth waiting for.
        if (std::chrono::steady_clock::now() >= deadline)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "[%s] world model unavailable: %s",
                name().c_str(),
                response->message.c_str());
            setOutput("outcome", std::string("error"));
            return BT::NodeStatus::FAILURE;
        }
        // In slices, so a stop ends the wait for the world model within one.
        const auto retry_at =
            std::chrono::steady_clock::now() + std::chrono::duration<double>(retry_s);
        while (std::chrono::steady_clock::now() < retry_at && !windingDown(stopFlag()))
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        if (windingDown(stopFlag()))
        {
            setFailureText("stopped");
            setOutput("outcome", std::string("error"));
            return BT::NodeStatus::FAILURE;
        }
    }
}

// --- ReportViewpoint ------------------------------------------------------------------------

ReportViewpoint::ReportViewpoint(
    const std::string & name, const BT::NodeConfig & config, RosContext context)
    : ServiceLeaf(name, config, std::move(context))
{}

BT::PortsList ReportViewpoint::providedPorts()
{
    return {
        ports::serviceTimeout(5.0, "Service budget."),
        BT::InputPort<int>("viewpoint_id", "From NextViewpoint."),
        BT::InputPort<bool>("reached", true, "Whether navigation got there."),
        BT::InputPort<std::string>(
            "service",
            std::string(kWorldModel) + "/report_viewpoint",
            "The world model's service."),
    };
}

BT::NodeStatus ReportViewpoint::call()
{
    using Service = canopy_msgs::srv::ReportViewpoint;
    const auto id = getInput<int>("viewpoint_id");
    if (!id || *id < 0)
    {
        setFailureText("viewpoint_id is missing: wire it from NextViewpoint");
        return BT::NodeStatus::FAILURE;
    }
    auto request = std::make_shared<Service::Request>();
    request->viewpoint_id = static_cast<std::uint32_t>(*id);
    request->reached = getInput<bool>("reached").value_or(true);
    const auto response = callService<Service>(
        makeClientNode("sighthound_report_viewpoint_client"),
        getInput<std::string>("service").value_or(std::string(kWorldModel) + "/report_viewpoint"),
        request,
        getInput<double>("timeout_s").value_or(5.0),
        stopFlag());
    // Best effort: a lost report costs the world model a hint, not the exploration its walk.
    if (response == nullptr)
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] report not delivered", name().c_str());
    }
    return BT::NodeStatus::SUCCESS;
}

// --- ResolveTarget --------------------------------------------------------------------------

LadderApproach::LadderApproach(
    const std::string & name, const BT::NodeConfig & config, RosContext context)
    : ServiceLeaf(name, config, std::move(context))
{}

BT::PortsList LadderApproach::providedPorts()
{
    return {
        ports::serviceTimeout(10.0, "Service budget."),
        BT::InputPort<std::string>("ladder", "A ladder's id on /ladders, such as L3."),
        BT::InputPort<double>(
            "standoff", 0.0, "Distance from the ladder's footprint, m; 0 sets it from its height."),
        BT::InputPort<std::string>("service", "/ladders/approach", "The ladder index's service."),
        BT::OutputPort<Station>("goal", "A reachable pose facing the ladder."),
        BT::OutputPort<double>(
            "yaw",
            "The goal's heading, map frame, for a TurnTo after the walk: Nav2 stops short of it."),
    };
}

BT::NodeStatus LadderApproach::call()
{
    using Service = sighthound_msgs::srv::LadderApproach;
    auto request = std::make_shared<Service::Request>();
    const auto ladder = getInput<std::string>("ladder");
    if (!ladder || ladder->empty())
    {
        RCLCPP_ERROR(node_->get_logger(), "[%s] no ladder given", name().c_str());
        setFailureText("no ladder was given");
        return BT::NodeStatus::FAILURE;
    }
    request->id = *ladder;
    request->standoff = static_cast<float>(getInput<double>("standoff").value_or(0.0));
    const auto response = callService<Service>(
        makeClientNode("sighthound_ladder_approach_client"),
        getInput<std::string>("service").value_or("/ladders/approach"),
        request,
        getInput<double>("timeout_s").value_or(10.0),
        stopFlag());
    if (response == nullptr || !response->success)
    {
        const std::string why =
            response == nullptr ? "the ladder index did not answer" : response->message;
        RCLCPP_ERROR(
            node_->get_logger(),
            "[%s] no approach to %s: %s",
            name().c_str(),
            ladder->c_str(),
            why.c_str());
        setFailureText("no approach to " + *ladder + ": " + why);
        return BT::NodeStatus::FAILURE;
    }
    const auto & pose = response->pose.pose;
    const double yaw = yawOf(pose.orientation);
    setOutput("goal", Station{pose.position.x, pose.position.y, yaw});
    setOutput("yaw", yaw);
    RCLCPP_INFO(
        node_->get_logger(),
        "[%s] %s: stand at (%.2f, %.2f), %.1f m off",
        name().c_str(),
        ladder->c_str(),
        pose.position.x,
        pose.position.y,
        response->standoff);
    return BT::NodeStatus::SUCCESS;
}

ResolveTarget::ResolveTarget(
    const std::string & name, const BT::NodeConfig & config, RosContext context)
    : ServiceLeaf(name, config, std::move(context))
{}

BT::PortsList ResolveTarget::providedPorts()
{
    return {
        ports::serviceTimeout(10.0, "Service budget."),
        BT::InputPort<std::string>("target", "An object id, a room, or a label to search for."),
        BT::InputPort<std::string>("room", "", "Narrows a label search to one room."),
        BT::InputPort<double>(
            "standoff", 0.0, "Distance from the target's footprint, m; 0 for the default."),
        BT::InputPort<std::string>(
            "service",
            std::string(kWorldModel) + "/get_approach_pose",
            "The world model's service."),
        BT::OutputPort<Station>("goal", "A reachable pose facing the target."),
        BT::OutputPort<double>(
            "yaw",
            "The goal's heading, map frame, for a TurnTo after the walk: Nav2 stops short of it."),
        BT::OutputPort<std::string>("target_id", "What it resolved to."),
    };
}

BT::NodeStatus ResolveTarget::call()
{
    using Service = canopy_msgs::srv::GetApproachPose;
    auto request = std::make_shared<Service::Request>();
    const auto target = getInput<std::string>("target");
    if (!target || target->empty())
    {
        RCLCPP_ERROR(node_->get_logger(), "[%s] no target given", name().c_str());
        setFailureText("no target was given");
        return BT::NodeStatus::FAILURE;
    }
    request->target = *target;
    request->room = getInput<std::string>("room").value_or("");
    request->standoff = static_cast<float>(getInput<double>("standoff").value_or(0.0));
    const auto response = callService<Service>(
        makeClientNode("sighthound_resolve_target_client"),
        getInput<std::string>("service").value_or(std::string(kWorldModel) + "/get_approach_pose"),
        request,
        getInput<double>("timeout_s").value_or(10.0),
        stopFlag());
    if (response == nullptr || !response->success)
    {
        const std::string why =
            response == nullptr ? "the world model did not answer" : response->message;
        RCLCPP_ERROR(
            node_->get_logger(),
            "[%s] cannot resolve '%s': %s",
            name().c_str(),
            target->c_str(),
            why.c_str());
        setFailureText("cannot resolve '" + *target + "': " + why);
        return BT::NodeStatus::FAILURE;
    }
    const auto & pose = response->pose.pose;
    const double yaw = yawOf(pose.orientation);
    setOutput("goal", Station{pose.position.x, pose.position.y, yaw});
    setOutput("yaw", yaw);
    setOutput("target_id", response->target_id);
    RCLCPP_INFO(
        node_->get_logger(),
        "[%s] '%s' -> %s at (%.2f, %.2f)",
        name().c_str(),
        target->c_str(),
        response->message.c_str(),
        pose.position.x,
        pose.position.y);
    return BT::NodeStatus::SUCCESS;
}

// --- SaveWorld ------------------------------------------------------------------------------

SaveWorld::SaveWorld(const std::string & name, const BT::NodeConfig & config, RosContext context)
    : ServiceLeaf(name, config, std::move(context))
{}

BT::PortsList SaveWorld::providedPorts()
{
    return {
        ports::serviceTimeout(20.0, "Service budget."),
        BT::InputPort<std::string>(
            "service", std::string(kWorldModel) + "/save", "The world model's service."),
    };
}

BT::PortsList CleanUpWorld::providedPorts()
{
    return {
        ports::serviceTimeout(20.0, "Service budget."),
        BT::InputPort<std::string>(
            "service", std::string(kWorldModel) + "/clean_up", "The world model's service."),
    };
}

BT::NodeStatus SaveWorld::call()
{
    using Service = std_srvs::srv::Trigger;
    const auto response = callService<Service>(
        makeClientNode("sighthound_save_world_client"),
        getInput<std::string>("service").value_or(std::string(kWorldModel) + "/save"),
        std::make_shared<Service::Request>(),
        getInput<double>("timeout_s").value_or(20.0),
        stopFlag());
    if (response == nullptr || !response->success)
    {
        const std::string why = response == nullptr ? "no answer" : response->message;
        RCLCPP_ERROR(node_->get_logger(), "[%s] %s", name().c_str(), why.c_str());
        setFailureText(why);
        return BT::NodeStatus::FAILURE;
    }
    RCLCPP_INFO(node_->get_logger(), "[%s] %s", name().c_str(), response->message.c_str());
    return BT::NodeStatus::SUCCESS;
}

}  // namespace sighthound_orchestration
