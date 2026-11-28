/**
 * @file ladder_leaves.cpp
 * @brief Ports, goals and results of the ladder inspection leaves.
 */

#include "sighthound_orchestration/skills/ladder_leaves.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <sighthound_msgs/msg/ladder.hpp>
#include <sighthound_msgs/srv/ladder_viewpoints.hpp>
#include <string>
#include <utility>

#include "sighthound_orchestration/port_types.hpp"
#include "sighthound_orchestration/ports.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"
#include "sighthound_orchestration/service_leaf.hpp"
#include "sighthound_orchestration/skill_action_node.hpp"
#include "sighthound_orchestration/view_target.hpp"
#include "sighthound_orchestration/yaw.hpp"

namespace sighthound_orchestration
{

namespace
{

/// A stance as the leaves hand it on.
const char * stanceName(std::uint8_t stance)
{
    using sighthound_msgs::msg::Ladder;
    switch (stance)
    {
        case Ladder::STANCE_UPRIGHT:
            return "upright";
        case Ladder::STANCE_LYING:
            return "lying";
        default:
            return "unknown";
    }
}

/// A footprint as the ladder index reads it: the length along the yaw, whichever side of the box
/// held it.
LadderAxis axisOf(const sighthound_msgs::msg::Ladder & ladder)
{
    const double yaw = yawOf(ladder.pose.orientation);
    const bool along_x = ladder.size.x >= ladder.size.y;
    return LadderAxis{
        .x_m = ladder.pose.position.x,
        .y_m = ladder.pose.position.y,
        .yaw_rad = along_x ? yaw : yaw + (std::numbers::pi / 2.0)};
}

}  // namespace

void LadderAxes::update(const sighthound_msgs::msg::LadderArray & ladders)
{
    std::map<std::string, LadderAxis> axes;
    for (const auto & ladder : ladders.ladders)
    {
        axes[ladder.id] = axisOf(ladder);
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    axes_ = std::move(axes);
}

void LadderAxes::put(const sighthound_msgs::msg::Ladder & ladder)
{
    const LadderAxis axis = axisOf(ladder);
    const std::lock_guard<std::mutex> lock(mutex_);
    axes_[ladder.id] = axis;
}

std::optional<LadderAxis> LadderAxes::find(const std::string & id) const
{
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto it = axes_.find(id);
    return it == axes_.end() ? std::nullopt : std::optional<LadderAxis>(it->second);
}

std::shared_ptr<LadderAxes> sharedLadderAxes(const rclcpp::Node::SharedPtr & node)
{
    static std::mutex mutex;
    static std::shared_ptr<LadderAxes> axes;
    static rclcpp::Subscription<sighthound_msgs::msg::LadderArray>::SharedPtr subscription;
    const std::lock_guard<std::mutex> lock(mutex);
    if (axes == nullptr)
    {
        axes = std::make_shared<LadderAxes>();
        // /ladders is latched: the newest list arrives at once, then each refit's.
        subscription = node->create_subscription<sighthound_msgs::msg::LadderArray>(
            "/ladders",
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
            [held = axes](const sighthound_msgs::msg::LadderArray::ConstSharedPtr & ladders) {
                held->update(*ladders);
            });
        node->get_node_base_interface()->get_context()->add_pre_shutdown_callback([] {
            const std::lock_guard<std::mutex> release(mutex);
            subscription.reset();
        });
    }
    return axes;
}

ObserveLadder::ObserveLadder(
    const std::string & name, const BT::NodeConfig & config, RosContext context)
    : SkillActionNode(name, config, std::move(context), "/ladders/observe")
{}

BT::PortsList ObserveLadder::providedPorts()
{
    return providedBasicPorts({
        BT::InputPort<std::string>("ladder", "A ladder's id on /ladders, such as L3."),
        BT::InputPort<bool>("reset", false, "True starts the ladder's fit over."),
        BT::OutputPort<std::string>(
            "stance", "What the fit says: 'upright', 'lying' or 'unknown'."),
        BT::OutputPort<bool>("converged", "The view left the fit (nearly) unchanged."),
    });
}

bool ObserveLadder::fillGoal(Goal & goal)
{
    const auto ladder = getInput<std::string>("ladder");
    if (!ladder || ladder->empty())
    {
        setFailureText("no ladder was given");
        return false;
    }
    goal.id = *ladder;
    goal.reset = getInput<bool>("reset").value_or(false);
    return true;
}

BT::NodeStatus ObserveLadder::judgeResult(const WrappedResult & result)
{
    const BT::NodeStatus status = SkillActionNode::judgeResult(result);
    if (status == BT::NodeStatus::SUCCESS)
    {
        const auto & ladder = result.result->ladder;
        // /ladders lists this fit only once the ladder index has merged it: without it here,
        // the turn right after a refit aims at the fit before it.
        if (!ladder.id.empty())
        {
            sharedLadderAxes(node_)->put(ladder);
        }
        setOutput("stance", std::string(stanceName(ladder.stance)));
        setOutput("converged", static_cast<bool>(ladder.converged));
    }
    return status;
}

NextStation::NextStation(
    const std::string & name, const BT::NodeConfig & config, RosContext context)
    : ServiceLeaf(name, config, std::move(context))
{}

BT::PortsList NextStation::providedPorts()
{
    return {
        ports::serviceTimeout(10.0, "Service budget."),
        BT::InputPort<std::string>("ladder", "A ladder's id on /ladders, such as L3."),
        BT::InputPort<double>(
            "stations_max",
            0.0,
            "At most this many stations; 0 for all the ladder's stance needs."),
        BT::InputPort<std::string>("service", "/ladders/viewpoints", "The ladder index's service."),
        BT::InputPort<bool>(
            "reached",
            "Whether the robot reached the station handed on last; a view whose station was not "
            "reached gets its second choice later in the loop. Unset: none is handed on."),
        BT::InputPort<bool>(
            "finished",
            "Whether the tree finished with the station handed on last (looked from it or gave it "
            "up); false after a pause halted it, which hands it on again. Unset counts as true."),
        BT::OutputPort<Station>("goal", "Where to stand, facing the ladder."),
        BT::OutputPort<double>(
            "yaw", "The station's heading, map frame, for a TurnTo after the walk."),
        BT::OutputPort<double>(
            "along_m",
            "How far along the ladder's long side from its centre the station looks, m, for "
            "TurnTo's along_m: 0 for the centre."),
        BT::OutputPort<std::string>(
            "postures", "The postures to take a view in there, separated by ';'."),
        BT::OutputPort<int>("station", "The station's index round the ladder, from 0."),
        BT::OutputPort<std::string>(
            "purpose",
            "Why its views are taken, for CaptureEvidence: 'label' for the close view of the "
            "ladder's label, else 'ring'."),
        BT::OutputPort<std::string>("outcome", "'station', 'done' or 'error'."),
    };
}

BT::NodeStatus NextStation::call()
{
    const auto ladder = getInput<std::string>("ladder");
    if (!ladder || ladder->empty())
    {
        setOutput("outcome", std::string("error"));
        setFailureText("no ladder was given");
        return BT::NodeStatus::FAILURE;
    }
    if (!fetched_ || *ladder != ladder_)
    {
        if (!fetch(*ladder))
        {
            return BT::NodeStatus::FAILURE;
        }
    }
    else
    {
        recordLast();
    }
    const bool reports = static_cast<bool>(getInput<bool>("reached"));
    while (next_ < stations_.size() && stations_[next_].alternate
           && (!reports || served_.at(stations_[next_].target)))
    {
        ++next_;
    }
    if (next_ >= stations_.size() && !label_handed_ && !label_asked_)
    {
        label_asked_ = true;
        fetchLabel();
    }
    if (next_ >= stations_.size())
    {
        return finish();
    }
    handOn();
    ++next_;
    return BT::NodeStatus::SUCCESS;
}

std::shared_ptr<sighthound_msgs::srv::LadderViewpoints::Response> NextStation::ask(
    const std::string & ladder)
{
    using Service = sighthound_msgs::srv::LadderViewpoints;
    auto request = std::make_shared<Service::Request>();
    request->id = ladder;
    // A mission writes numbers as decimals ("3.0").
    const double wanted = getInput<double>("stations_max").value_or(0.0);
    request->max_stations = static_cast<std::uint8_t>(std::clamp(std::lround(wanted), 0L, 255L));
    return callService<Service>(
        makeClientNode("sighthound_ladder_viewpoints_client"),
        getInput<std::string>("service").value_or("/ladders/viewpoints"),
        request,
        getInput<double>("timeout_s").value_or(10.0),
        stopFlag());
}

void NextStation::fetchLabel()
{
    const auto response = ask(ladder_);
    if (response == nullptr)
    {
        return;
    }
    const auto label = std::ranges::find_if(
        response->stations, [](const auto & station) { return static_cast<bool>(station.label); });
    if (label == response->stations.end())
    {
        return;
    }
    RCLCPP_INFO(
        node_->get_logger(),
        "[%s] %s: its label became known during the ring: a close view of it last",
        name().c_str(),
        ladder_.c_str());
    stations_.push_back(*label);
}

bool NextStation::fetch(const std::string & ladder)
{
    const auto response = ask(ladder);
    if (response == nullptr || response->stations.empty())
    {
        const std::string why =
            response == nullptr ? "the ladder index did not answer" : response->message;
        RCLCPP_ERROR(
            node_->get_logger(),
            "[%s] no stations round %s: %s",
            name().c_str(),
            ladder.c_str(),
            why.c_str());
        setOutput("outcome", std::string("error"));
        setFailureText(std::format("no stations round {}: {}", ladder, why));
        return false;
    }
    RCLCPP_INFO(
        node_->get_logger(),
        "[%s] %s: %s",
        name().c_str(),
        ladder.c_str(),
        response->message.c_str());
    ladder_ = ladder;
    stations_ = response->stations;
    next_ = 0;
    fetched_ = true;
    served_.assign(256, false);
    label_handed_ = false;
    label_asked_ = false;
    return true;
}

void NextStation::recordLast()
{
    if (next_ == 0)
    {
        return;
    }
    if (const auto finished = getInput<bool>("finished"); finished && !*finished)
    {
        // A pause halted the station handed on last: the step starts afresh, and so does it.
        --next_;
        return;
    }
    // What became of the station handed on last; no report counts as reached.
    const auto reached = getInput<bool>("reached");
    if (!reached || *reached)
    {
        served_.at(stations_[next_ - 1].target) = true;
    }
}

BT::NodeStatus NextStation::finish()
{
    // Asked afresh next time: the macro may run again for the same ladder.
    fetched_ = false;
    setOutput("outcome", std::string("done"));
    std::string missed;
    for (const auto & s : stations_)
    {
        if (!s.alternate && !served_.at(s.target))
        {
            missed += std::format(
                "{}{} at bearing {:.0f} deg",
                missed.empty() ? "" : ", ",
                s.top_in_view ? "the top view" : "a view",
                s.bearing_rad * 180.0 / std::numbers::pi);
        }
    }
    if (!missed.empty())
    {
        RCLCPP_WARN(
            node_->get_logger(),
            "[%s] %s: never reached %s",
            name().c_str(),
            ladder_.c_str(),
            missed.c_str());
    }
    setFailureText(
        missed.empty() ? "every station was handed on"
                       : "every station was handed on; never reached " + missed);
    return BT::NodeStatus::FAILURE;
}

void NextStation::handOn()
{
    const auto & station = stations_[next_];
    const auto & pose = station.pose.pose;
    const double yaw = yawOf(pose.orientation);
    std::string postures;
    for (const auto & posture : station.postures)
    {
        postures += (postures.empty() ? "" : ";") + posture;
    }
    setOutput("goal", Station{pose.position.x, pose.position.y, yaw});
    setOutput("yaw", yaw);
    setOutput("along_m", static_cast<double>(station.along_m));
    setOutput("postures", postures);
    setOutput("station", static_cast<int>(next_));
    setOutput("purpose", std::string(station.label ? "label" : "ring"));
    label_handed_ = label_handed_ || station.label;
    setOutput("outcome", std::string("station"));
}

CaptureEvidence::CaptureEvidence(
    const std::string & name, const BT::NodeConfig & config, RosContext context)
    : SkillActionNode(name, config, std::move(context), "/inspection/capture")
{}

BT::PortsList CaptureEvidence::providedPorts()
{
    return providedBasicPorts({
        BT::InputPort<std::string>("ladder", "A ladder's id on /ladders, such as L3."),
        BT::InputPort<int>("station", 0, "The station's index round the ladder."),
        BT::InputPort<std::string>("posture", "neutral", "The posture the view is taken in."),
        BT::InputPort<std::string>("purpose", "ring", "Why: 'ring', 'approach' or another word."),
        BT::InputPort<bool>(
            "log_only", false, "True logs the ladder as not inspected (the event says so)."),
        BT::OutputPort<bool>("code_found", "A readable label code was among the frames."),
    });
}

bool CaptureEvidence::fillGoal(Goal & goal)
{
    const auto ladder = getInput<std::string>("ladder");
    if (!ladder || ladder->empty())
    {
        setFailureText("no ladder was given");
        return false;
    }
    goal.ladder_id = *ladder;
    goal.station = static_cast<std::uint32_t>(std::max(0, getInput<int>("station").value_or(0)));
    goal.posture = getInput<std::string>("posture").value_or("neutral");
    goal.purpose = getInput<std::string>("purpose").value_or("ring");
    goal.log_only = getInput<bool>("log_only").value_or(false);
    return true;
}

BT::NodeStatus CaptureEvidence::judgeResult(const WrappedResult & result)
{
    const BT::NodeStatus status = SkillActionNode::judgeResult(result);
    if (status == BT::NodeStatus::SUCCESS)
    {
        setOutput("code_found", static_cast<bool>(result.result->code_found));
    }
    return status;
}

}  // namespace sighthound_orchestration
