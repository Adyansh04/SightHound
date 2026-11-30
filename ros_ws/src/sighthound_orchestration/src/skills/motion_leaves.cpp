/**
 * @file motion_leaves.cpp
 * @brief Ports, goals and results for the TurnTo and TurnBy leaves.
 */

#include "sighthound_orchestration/skills/motion_leaves.hpp"

#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <format>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <utility>

#include "sighthound_orchestration/ros_action_node.hpp"
#include "sighthound_orchestration/skills/ladder_leaves.hpp"
#include "sighthound_orchestration/view_target.hpp"
#include "sighthound_orchestration/yaw.hpp"

namespace sighthound_orchestration
{

// The listener goes at rclcpp::shutdown: left to the static destructors, some middlewares abort
// the process at exit.
std::shared_ptr<tf2_ros::Buffer> sharedTf(const rclcpp::Node::SharedPtr & node)
{
    static std::mutex mutex;
    static std::shared_ptr<tf2_ros::Buffer> buffer;
    static std::shared_ptr<tf2_ros::TransformListener> listener;
    const std::lock_guard<std::mutex> lock(mutex);
    if (buffer == nullptr)
    {
        buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
        listener = std::make_shared<tf2_ros::TransformListener>(*buffer);
        node->get_node_base_interface()->get_context()->add_pre_shutdown_callback([] {
            const std::lock_guard<std::mutex> release(mutex);
            listener.reset();
        });
    }
    return buffer;
}

namespace
{

// The catalog bounds the argument; this repeats it for trees that bypass the validator.
constexpr double kMaxTurnDeg = 180.0;
/// Less than this left of a turn, after a pause or before TurnTo starts, and it counts as done.
constexpr double kNothingLeftDeg = 3.0;
/// A ladder point nearer than this, m, gives too unsteady a heading: TurnTo uses `yaw` then.
constexpr double kMinFaceM = 0.3;
/// The ports' defaults that size a spin's time allowance: the yaw rate the gait holds, rad/s, and
/// the seconds the turn gets to start and settle.
constexpr double kYawRateRadps = 0.4;
constexpr double kSlackS = 8.0;
/// Floor under the yaw rate, so a zero, negative or NaN port cannot make the allowance infinite
/// or negative, rad/s.
constexpr double kMinYawRateRadps = 0.05;

/// The time Nav2's spin may take to turn @p turn_rad, from @p leaf's `yaw_rate` and `slack_s`.
rclcpp::Duration spinAllowance(const BT::TreeNode & leaf, double turn_rad)
{
    const double rate =
        std::max(kMinYawRateRadps, leaf.getInput<double>("yaw_rate").value_or(kYawRateRadps));
    const double slack = std::max(0.0, leaf.getInput<double>("slack_s").value_or(kSlackS));
    return rclcpp::Duration::from_seconds(slack + (std::abs(turn_rad) / rate));
}

}  // namespace

TurnBy::TurnBy(const std::string & name, const BT::NodeConfig & config, RosContext context)
    : RosActionNode(name, config, std::move(context), "/spin")
{}

BT::PortsList TurnBy::providedPorts()
{
    return providedBasicPorts({
        BT::InputPort<double>("degrees", "How far to turn, from -180 to 180; positive is left."),
        BT::InputPort<double>(
            "yaw_rate",
            kYawRateRadps,
            "Yaw rate, rad/s, the gait holds while turning. Sizes the time allowance."),
        BT::InputPort<double>(
            "slack_s", kSlackS, "Seconds the allowance adds for the turn to start and settle."),
    });
}

bool TurnBy::fillGoal(Goal & goal)
{
    const auto degrees = getInput<double>("degrees");
    if (!degrees || !std::isfinite(*degrees) || std::abs(*degrees) > kMaxTurnDeg)
    {
        setFailureText(std::format("a turn needs an angle from -{0} to {0} degrees", kMaxTurnDeg));
        return false;
    }
    // After a pause, only what is left of the angle.
    const double radians =
        std::copysign(std::abs(*degrees) - done_deg_, *degrees) * std::numbers::pi / 180.0;
    goal.target_yaw = static_cast<float>(radians);
    goal.time_allowance = spinAllowance(*this, radians);
    goal_deg_ = 0.0;
    return true;
}

void TurnBy::onFeedback(const Feedback & feedback)
{
    goal_deg_ = std::abs(static_cast<double>(feedback.angular_distance_traveled)) * 180.0
                / std::numbers::pi;
}

void TurnBy::onHaltedWithGoal(bool pausing, bool finished)
{
    if (!pausing)
    {
        done_deg_ = 0.0;
        return;
    }
    const double degrees = std::abs(getInput<double>("degrees").value_or(0.0));
    done_deg_ = finished ? degrees : std::min(degrees, done_deg_ + goal_deg_);
}

bool TurnBy::nothingLeft()
{
    if (done_deg_ > 0.0
        && std::abs(getInput<double>("degrees").value_or(0.0)) - done_deg_ < kNothingLeftDeg)
    {
        done_deg_ = 0.0;
        return true;
    }
    return false;
}

BT::NodeStatus TurnBy::judgeResult(const WrappedResult & result)
{
    done_deg_ = 0.0;
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
    {
        return BT::NodeStatus::SUCCESS;
    }
    using Result = nav2_msgs::action::Spin::Result;
    switch (result.result ? result.result->error_code : Result::UNKNOWN)
    {
        case Result::COLLISION_AHEAD:
            setFailureText(
                "something is within 0.45 m of the robot's centre, so it would not turn");
            break;
        case Result::TIMEOUT:
            setFailureText("the turn did not finish in time");
            break;
        case Result::TF_ERROR:
            setFailureText("the turn had no heading to measure by");
            break;
        default:
            setFailureText("the turn did not finish: " + describeResultCode(result.code));
    }
    RCLCPP_WARN(node_->get_logger(), "[%s] %s", name().c_str(), failureText().c_str());
    return BT::NodeStatus::FAILURE;
}

TurnTo::TurnTo(const std::string & name, const BT::NodeConfig & config, RosContext context)
    : RosActionNode(name, config, std::move(context), "/spin")
{
    sharedTf(node_);
    sharedLadderAxes(node_);
}

BT::PortsList TurnTo::providedPorts()
{
    return providedBasicPorts({
        BT::InputPort<double>("yaw", "Heading to face, rad, in `frame`."),
        BT::InputPort<std::string>(
            "ladder",
            "",
            "A ladder to face (an id on /ladders, such as L3): its point `along_m` from its "
            "centre on its newest fit, from wherever the robot stands; wins over `yaw` once "
            "/ladders lists it and while it is 0.3 m away or more. Empty: `yaw`."),
        BT::InputPort<double>(
            "along_m",
            0.0,
            "With `ladder`: how far along its long side from its centre, m (NextStation's)."),
        BT::InputPort<std::string>("frame", "map", "Frame of `yaw` and of /ladders."),
        BT::InputPort<std::string>("base_frame", "base_footprint", "The robot's base frame."),
        BT::InputPort<double>(
            "yaw_rate",
            kYawRateRadps,
            "Yaw rate, rad/s, the gait holds while turning: below what the spin asks for, since "
            "the controller caps it. Sizes the spin's time allowance."),
        BT::InputPort<double>(
            "slack_s", kSlackS, "Seconds the allowance adds for the turn to start and settle."),
    });
}

std::optional<double> TurnTo::turnLeft()
{
    const std::string frame = getInput<std::string>("frame").value_or("map");
    const std::string base = getInput<std::string>("base_frame").value_or("base_footprint");
    geometry_msgs::msg::TransformStamped robot;
    try
    {
        robot = sharedTf(node_)->lookupTransform(frame, base, tf2::TimePointZero);
    }
    catch (const tf2::TransformException & error)
    {
        setFailureText(std::format("no {} -> {}: {}", frame, base, error.what()));
        return std::nullopt;
    }
    const auto & at = robot.transform.translation;
    std::optional<double> target;
    const std::string ladder = getInput<std::string>("ladder").value_or("");
    if (const auto axis = ladder.empty() ? std::nullopt : sharedLadderAxes(node_)->find(ladder))
    {
        // The newest fit: the views at this station may just have moved it.
        const auto point = pointAlong(*axis, getInput<double>("along_m").value_or(0.0), at.x, at.y);
        target = headingTo(at.x, at.y, point[0], point[1], kMinFaceM);
        aim_ = std::format("{}'s fit at ({:.2f}, {:.2f})", ladder, point[0], point[1]);
    }
    if (!target)
    {
        const auto yaw = getInput<double>("yaw");
        // A NaN or infinite yaw would make the target and the time allowed NaN too.
        if (!yaw || !std::isfinite(*yaw))
        {
            setFailureText("nothing to face: no ladder on /ladders to face and no finite yaw");
            return std::nullopt;
        }
        target = *yaw;
        aim_ = std::format("yaw {:.2f} rad{}", *yaw, ladder.empty() ? "" : ", no fit of " + ladder);
    }
    return std::remainder(*target - yawOf(robot.transform.rotation), 2.0 * std::numbers::pi);
}

bool TurnTo::fillGoal(Goal & goal)
{
    const auto turn = turnLeft();
    if (!turn)
    {
        RCLCPP_ERROR(node_->get_logger(), "[%s] %s", name().c_str(), failureText().c_str());
        return false;
    }
    goal.target_yaw = static_cast<float>(*turn);
    RCLCPP_INFO(
        node_->get_logger(),
        "[%s] faces %s from where it stands: turns %.0f deg",
        name().c_str(),
        aim_.c_str(),
        *turn * 180.0 / std::numbers::pi);
    goal.time_allowance = spinAllowance(*this, *turn);
    return true;
}

bool TurnTo::nothingLeft()
{
    // fillGoal says what is wrong when there is no turn to judge.
    const auto turn = turnLeft();
    const bool done = turn && std::abs(*turn) < kNothingLeftDeg * std::numbers::pi / 180.0;
    if (done)
    {
        RCLCPP_INFO(
            node_->get_logger(),
            "[%s] faces %s within %.0f deg: no turn",
            name().c_str(),
            aim_.c_str(),
            kNothingLeftDeg);
    }
    return done;
}

BT::NodeStatus TurnTo::judgeResult(const WrappedResult & result)
{
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED)
    {
        RCLCPP_WARN(node_->get_logger(), "[%s] spin did not finish", name().c_str());
        const bool said = result.result && !result.result->error_msg.empty();
        setFailureText(
            said ? "the turn did not finish: " + result.result->error_msg
                 : "the turn did not finish: " + describeResultCode(result.code));
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
}

}  // namespace sighthound_orchestration
