/**
 * @file nervros_executor.cpp
 * @brief The mission executor: goals in, ticks, state and stops.
 */

#include "sighthound_orchestration/nervros_executor.hpp"

#include <behaviortree_cpp/actions/test_node.h>
#include <behaviortree_cpp/control_node.h>
#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_cpp/decorators/subtree_node.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/contrib/json.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "sighthound_orchestration/catalog.hpp"
#include "sighthound_orchestration/macro_library.hpp"
#include "sighthound_orchestration/mission_observer.hpp"
#include "sighthound_orchestration/mission_validator.hpp"
#include "sighthound_orchestration/registration.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"
#include "sighthound_orchestration/server_fleet.hpp"
#include "sighthound_orchestration/text_values.hpp"

namespace sighthound_orchestration
{

namespace
{

using Seconds = std::chrono::duration<double>;
using Clock = std::chrono::steady_clock;

constexpr const char * kPackage = "sighthound_orchestration";

/// What a mission goal is told once the executor is shutting down.
Diagnostic shuttingDownDiagnostic()
{
    return {
        code::kShuttingDown, 0, "", "The executor is shutting down and takes no more missions."};
}

/// What the steps handed on before the mission ended, by key, as a JSON object of text.
std::string outputsJson(const BT::Blackboard & blackboard, const std::set<std::string> & keys)
{
    nlohmann::json out = nlohmann::json::object();
    for (const std::string & key : keys)
    {
        // An entry a step never wrote, or not as text, hands nothing on.
        const auto any = blackboard.getAnyLocked(key);
        if (!any || any->empty())
        {
            continue;
        }
        if (const auto value = any->tryCast<std::string>())
        {
            out[key] = *value;
        }
    }
    return out.dump();
}

std::filesystem::path resolve(const std::string & configured)
{
    const std::filesystem::path path(configured);
    return path.is_absolute()
               ? path
               : std::filesystem::path(ament_index_cpp::get_package_share_directory(kPackage))
                     / path;
}

double positive(double value, const char * name)
{
    if (!std::isfinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(
            std::format("{} must be positive and finite, got {}", name, value));
    }
    return value;
}

Clock::duration inClockUnits(double seconds)
{
    return std::chrono::duration_cast<Clock::duration>(Seconds(seconds));
}

MissionObserver::Level parseLevel(const std::string & level)
{
    if (level == "steps")
    {
        return MissionObserver::Level::kSteps;
    }
    if (level == "all")
    {
        return MissionObserver::Level::kAll;
    }
    throw std::invalid_argument("event_level must be 'steps' or 'all', got '" + level + "'");
}

/// The registration IDs of the leaves this package provides, which are the ones that do things.
std::set<std::string> skillLeavesOf(const BT::BehaviorTreeFactory & factory)
{
    std::set<std::string> leaves;
    for (const auto & [id, manifest] : factory.manifests())
    {
        if (!factory.builtinNodes().contains(id))
        {
            leaves.insert(id);
        }
    }
    return leaves;
}

/// A step as the tree holds it: its SubTree node, and the outermost node that is the step's
/// alone, the decorators wrapped around it up to the Sequence or Fallback that holds it.
struct StepNodes
{
    BT::TreeNode * top = nullptr;
    BT::SubTreeNode * subtree = nullptr;
};

/// Step @p name under @p node, which is @p top's or the top of a step itself; with no name, the
/// step that runs.
// The mission tree's depth is capped by the validator, so the recursion is bounded.
// NOLINTNEXTLINE(misc-no-recursion)
StepNodes findStep(BT::TreeNode * node, BT::TreeNode * top, std::string_view name)
{
    if (node == nullptr)
    {
        return {};
    }
    if (auto * subtree = dynamic_cast<BT::SubTreeNode *>(node))
    {
        const bool wanted =
            name.empty() ? subtree->status() == BT::NodeStatus::RUNNING : subtree->name() == name;
        return wanted ? StepNodes{top, subtree} : StepNodes{};
    }
    if (auto * control = dynamic_cast<BT::ControlNode *>(node))
    {
        for (BT::TreeNode * child : control->children())
        {
            if (StepNodes found = findStep(child, child, name); found.subtree != nullptr)
            {
                return found;
            }
        }
        return {};
    }
    if (auto * decorator = dynamic_cast<BT::DecoratorNode *>(node))
    {
        return findStep(decorator->child(), top, name);
    }
    return {};
}

/// What the leaves of @p step begin their paths with, which the pause gate goes by: its name, or
/// for a SubTree without one, the instance name BT.CPP gives it.
std::string pathOf(const BT::TreeNode & step)
{
    std::string prefix;
    BT::applyRecursiveVisitor(&step, [&prefix](const BT::TreeNode * node) {
        const std::string & path = node->fullPath();
        if (const auto slash = path.find('/'); prefix.empty() && slash != std::string::npos)
        {
            prefix = path.substr(0, slash);
        }
    });
    return prefix.empty() ? step.name() : prefix;
}

/// The cause a rejection's code names: NONE for a problem of the plan's own.
std::uint8_t causeOf(std::string_view code)
{
    using Result = nervros_interfaces::action::ExecuteMission::Result;
    if (code == code::kShuttingDown)
    {
        return Result::CAUSE_SHUTDOWN;
    }
    if (code == code::kBusy)
    {
        return Result::CAUSE_BUSY;
    }
    return Result::CAUSE_NONE;
}

}  // namespace

MissionExecutor::MissionExecutor(const rclcpp::NodeOptions & options)
    : rclcpp::Node("nervros_executor", options)
{
    tick_rate_hz_ = positive(declare_parameter<double>("tick_rate_hz", 10.0), "tick_rate_hz");
    max_duration_cap_s_ =
        positive(declare_parameter<double>("max_duration_cap_s", 3600.0), "max_duration_cap_s");
    groot2_port_ = static_cast<int>(declare_parameter<int>("groot2_port", 0));
    duration_factor_ =
        positive(declare_parameter<double>("watchdog_factor", 1.2), "watchdog_factor");
    dry_run_time_scale_ =
        positive(declare_parameter<double>("dry_run_time_scale", 0.02), "dry_run_time_scale");
    dry_run_min_leaf_s_ =
        positive(declare_parameter<double>("dry_run_min_leaf_s", 0.05), "dry_run_min_leaf_s");
    feedback_period_s_ =
        positive(declare_parameter<double>("feedback_period_s", 0.25), "feedback_period_s");
    cancel_settle_s_ =
        positive(declare_parameter<double>("cancel_settle_s", 0.5), "cancel_settle_s");
    stop_wait_s_ = positive(declare_parameter<double>("stop_wait_s", 3.0), "stop_wait_s");
    server_discovery_s_ =
        positive(declare_parameter<double>("server_discovery_s", 30.0), "server_discovery_s");
    max_pause_s_ = positive(declare_parameter<double>("max_pause_s", 600.0), "max_pause_s");
    event_level_ = parseLevel(declare_parameter<std::string>("event_level", "steps"));
    max_heartbeat_timeout_s_ = positive(
        declare_parameter<double>("max_heartbeat_timeout_s", 10.0), "max_heartbeat_timeout_s");
    const double deadman_hz =
        positive(declare_parameter<double>("deadman_check_hz", 10.0), "deadman_check_hz");

    Limits limits;
    // A limit of zero or less would turn its check off: a negative byte cap wraps to no cap.
    const auto above_zero = [this](const char * name, std::int64_t fallback) {
        const std::int64_t value = declare_parameter<std::int64_t>(name, fallback);
        if (value <= 0)
        {
            throw std::invalid_argument(std::string(name) + " must be above 0");
        }
        return value;
    };
    limits.max_depth = static_cast<int>(above_zero("max_tree_depth", limits.max_depth));
    limits.max_nodes = static_cast<int>(above_zero("max_tree_nodes", limits.max_nodes));
    limits.max_steps = static_cast<int>(above_zero("max_tree_steps", limits.max_steps));
    limits.max_bytes = static_cast<std::size_t>(
        above_zero("max_xml_bytes", static_cast<std::int64_t>(limits.max_bytes)));
    limits.max_duration_s = max_duration_cap_s_;

    const std::string catalog_file =
        declare_parameter<std::string>("catalog_file", "config/catalog.yaml");
    const std::string macros_dir = declare_parameter<std::string>("macros_dir", "trees/library");
    Catalog catalog = Catalog::load(resolve(catalog_file));
    MacroLibrary library = MacroLibrary::load(resolve(macros_dir));

    // The palette a planner or Groot2 may import: the leaves, then the skills built from them. The
    // catalog's version covers it, so a leaf whose ports change is a different catalog.
    {
        BT::BehaviorTreeFactory scratch;
        registerSkillNodes(scratch, RosContext{});
        palette_xml_ = library.withModelsIn(nodeModelXml(scratch));
    }
    catalog.bindPalette(palette_xml_);
    catalog_json_ = catalog.json();
    validator_ =
        std::make_unique<const MissionValidator>(std::move(catalog), std::move(library), limits);

    action_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    stop_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    query_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    state_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    status_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // The leaves' node follows this one's clock, which the launch file sets for this node alone.
    rclcpp::NodeOptions skills_options;
    skills_options.parameter_overrides(
        {rclcpp::Parameter("use_sim_time", get_parameter("use_sim_time").as_bool())});
    skills_node_ = std::make_shared<rclcpp::Node>("nervros_executor_skills", skills_options);
    skills_executor_.add_node(skills_node_);

    const auto stop_servers = declare_parameter<std::vector<std::string>>(
        "stop_action_servers", std::vector<std::string>{});
    const auto agent_servers = declare_parameter<std::vector<std::string>>(
        "agent_action_servers", std::vector<std::string>{});
    if (stop_servers.empty())
    {
        RCLCPP_WARN(
            get_logger(),
            "stop_action_servers is empty: StopAll will only cancel what this executor's own "
            "mission sent");
    }
    // The agent's own motions are stopped with the mission's: StopAll means every motion.
    std::vector<std::string> stopped = stop_servers;
    stopped.insert(stopped.end(), agent_servers.begin(), agent_servers.end());
    servers_ = std::make_unique<ServerFleet>(*this, stopped, status_group_);

    state_pub_ =
        create_publisher<RobotState>("~/robot_state", rclcpp::QoS(1).reliable().transient_local());
    state_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        [this] {
            watchdog();
            pushState();
        },
        state_group_);

    rclcpp::SubscriptionOptions heartbeat_options;
    heartbeat_options.callback_group = state_group_;
    // Best effort: a late heartbeat is of no use, and the timeout spans several of them.
    heartbeat_sub_ = create_subscription<nervros_interfaces::msg::Heartbeat>(
        "~/heartbeat",
        rclcpp::QoS(1).best_effort(),
        [this](const nervros_interfaces::msg::Heartbeat::ConstSharedPtr & beat) {
            const std::lock_guard<std::mutex> lock(heartbeat_mutex_);
            if (heartbeat_client_.empty() || beat->client == heartbeat_client_)
            {
                heartbeat_ticks_ = Clock::now().time_since_epoch().count();
            }
        },
        heartbeat_options);
    deadman_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / deadman_hz), [this] { deadman(); }, state_group_);

    action_server_ = rclcpp_action::create_server<ExecuteMission>(
        this,
        "~/execute_mission",
        [](const rclcpp_action::GoalUUID & uuid,
           const std::shared_ptr<const ExecuteMission::Goal> & goal) {
            return handleGoal(uuid, goal);
        },
        [this](const std::shared_ptr<GoalHandle> & handle) { return handleCancel(handle); },
        [this](const std::shared_ptr<GoalHandle> & handle) { handleAccepted(handle); },
        rcl_action_server_get_default_options(),
        action_group_);
    using ValidateSrv = nervros_interfaces::srv::ValidateMission;
    using CatalogSrv = nervros_interfaces::srv::GetCatalog;
    using StopSrv = nervros_interfaces::srv::StopAll;
    using PauseSrv = nervros_interfaces::srv::PauseMission;
    validate_service_ = create_service<ValidateSrv>(
        "~/validate_mission",
        [this](
            const ValidateSrv::Request::SharedPtr & request,
            const ValidateSrv::Response::SharedPtr & response) { onValidate(request, response); },
        rclcpp::ServicesQoS(),
        query_group_);
    catalog_service_ = create_service<CatalogSrv>(
        "~/get_catalog",
        [this](
            const CatalogSrv::Request::SharedPtr & request,
            const CatalogSrv::Response::SharedPtr & response) { onCatalog(request, response); },
        rclcpp::ServicesQoS(),
        query_group_);
    stop_service_ = create_service<StopSrv>(
        "~/stop_all",
        [this](
            const StopSrv::Request::SharedPtr & request,
            const StopSrv::Response::SharedPtr & response) { onStopAll(request, response); },
        rclcpp::ServicesQoS(),
        stop_group_);
    // With StopAll, so a pause and a stop are taken one at a time.
    pause_service_ = create_service<PauseSrv>(
        "~/pause_mission",
        [this](
            const PauseSrv::Request::SharedPtr & request,
            const PauseSrv::Response::SharedPtr & response) { onPause(request, response); },
        rclcpp::ServicesQoS(),
        stop_group_);

    pushState();
    RCLCPP_INFO(
        get_logger(),
        "ready: %zu skills (catalog %s), stop covers %zu action servers",
        validator_->catalog().skills().size(),
        validator_->catalog().version().c_str(),
        servers_->size());
}

MissionExecutor::~MissionExecutor()
{
    shutting_down_ = true;
}

double MissionExecutor::watchdogLimitS(
    double requested_s, double worst_case_s, double factor, double cap_s)
{
    double limit_s = requested_s;
    if (!std::isfinite(limit_s) || limit_s <= 0.0)
    {
        limit_s = factor * worst_case_s;
    }
    return limit_s > 0.0 ? std::min(limit_s, cap_s) : cap_s;
}

void MissionExecutor::shutdown()
{
    {
        const std::lock_guard<std::mutex> lock(stop_mutex_);
        shutting_down_ = true;
        halting_ = true;
    }
    const std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_.joinable())
    {
        worker_.join();
    }
}

// --- ROS surface -------------------------------------------------------------------------------

rclcpp_action::GoalResponse MissionExecutor::handleGoal(
    const rclcpp_action::GoalUUID & /*uuid*/,
    const std::shared_ptr<const ExecuteMission::Goal> & /*goal*/)
{
    // Every goal is accepted, so the client gets a result that says why when it is turned away:
    // a refusal at this stage cannot carry a reason.
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MissionExecutor::handleCancel(
    const std::shared_ptr<GoalHandle> & handle)
{
    // The leaves are told to wind down now, since the tick loop may be inside a long tick; it sees
    // the cancel itself the moment the tick returns.
    const std::lock_guard<std::mutex> lock(stop_mutex_);
    if (running_ && handle->get_goal_id() == goal_id_)
    {
        halting_ = true;
    }
    return rclcpp_action::CancelResponse::ACCEPT;
}

void MissionExecutor::handleAccepted(const std::shared_ptr<GoalHandle> & handle)
{
    std::string what;
    try
    {
        startMission(handle);
        return;
    }
    catch (const std::exception & e)
    {
        what = e.what();
    }
    catch (...)
    {
        what = "unknown error";
    }
    RCLCPP_ERROR(get_logger(), "could not start a mission: %s", what.c_str());
    try
    {
        auto result = std::make_shared<ExecuteMission::Result>();
        result->outcome = ExecuteMission::Result::OUTCOME_ERROR;
        result->failure_reason = "the executor could not start the mission: " + what;
        result->cause = ExecuteMission::Result::CAUSE_EXECUTOR;
        handle->abort(result);
    }
    catch (...)
    {
        RCLCPP_ERROR(get_logger(), "and could not tell the client so");
    }
}

void MissionExecutor::startMission(const std::shared_ptr<GoalHandle> & handle)
{
    const std::lock_guard<std::mutex> worker_lock(worker_mutex_);
    enum class Refusal : std::uint8_t
    {
        kNone,
        kShuttingDown,
        kBusy,
    };
    Refusal refusal = Refusal::kNone;
    {
        // The check and the claim are one step, and the stop flags are cleared with the claim: a
        // stop that comes later is for this mission, and one that came earlier was not.
        const std::lock_guard<std::mutex> lock(stop_mutex_);
        if (shutting_down_)
        {
            refusal = Refusal::kShuttingDown;
        }
        else if (running_)
        {
            refusal = Refusal::kBusy;
        }
        else
        {
            running_ = true;
            goal_id_ = handle->get_goal_id();
            stop_requested_ = false;
            halting_ = false;
            pause_wanted_ = false;
            // With running_, or a stop landing between them would find the mission halted.
            const std::lock_guard<std::mutex> halted_lock(halted_mutex_);
            halted_ = false;
        }
    }
    switch (refusal)
    {
        case Refusal::kShuttingDown:
            rejectGoal(handle, shuttingDownDiagnostic(), "the executor is shutting down");
            return;
        case Refusal::kBusy:
        {
            std::string current;
            {
                const std::lock_guard<std::mutex> lock(live_mutex_);
                current = mission_id_;
            }
            rejectGoal(
                handle,
                {code::kBusy,
                 0,
                 current,
                 "A mission is already running. Wait for it to finish, or stop it, before "
                 "sending another."},
                "a mission is already running (" + current + "); the executor runs one at a time");
            return;
        }
        case Refusal::kNone:
            break;
    }
    try
    {
        if (worker_.joinable())
        {
            worker_.join();
        }
        worker_ = std::jthread([this, handle] { run(handle); });
    }
    catch (...)
    {
        {
            const std::lock_guard<std::mutex> lock(halted_mutex_);
            halted_ = true;
        }
        halted_cv_.notify_all();
        const std::lock_guard<std::mutex> lock(stop_mutex_);
        running_ = false;
        throw;
    }
}

void MissionExecutor::rejectGoal(
    const std::shared_ptr<GoalHandle> & handle,
    const Diagnostic & diagnostic,
    const std::string & reason)
{
    auto result = std::make_shared<ExecuteMission::Result>();
    result->outcome = ExecuteMission::Result::OUTCOME_REJECTED;
    result->failure_reason = reason;
    result->diagnostics_json = diagnosticsJson({diagnostic});
    result->cause = causeOf(diagnostic.code);
    RCLCPP_WARN(
        get_logger(),
        "rejecting goal %s: %s",
        handle->get_goal()->mission_id.c_str(),
        reason.c_str());
    handle->abort(result);
}

void MissionExecutor::onValidate(
    const std::shared_ptr<nervros_interfaces::srv::ValidateMission::Request> & request,
    const std::shared_ptr<nervros_interfaces::srv::ValidateMission::Response> & response)
{
    // Nothing may escape a service callback: it would end the executor's thread and the process.
    try
    {
        Validation validation = validator_->validate(request->tree_xml);
        if (validation.ok())
        {
            BT::BehaviorTreeFactory factory = makeFactory(/*dry_run=*/true, validation);
            BT::Tree tree;
            if (auto problem = load(factory, request->tree_xml, BT::Blackboard::create(), tree))
            {
                validation.diagnostics.push_back(std::move(*problem));
            }
        }
        response->ok = validation.ok();
        response->diagnostics_json = diagnosticsJson(validation.diagnostics);
        response->tree_sha256 = validation.sha256;
        response->worst_case_duration_s = static_cast<float>(validation.worst_case_s);
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(get_logger(), "could not check a mission: %s", e.what());
        response->ok = false;
        response->diagnostics_json = diagnosticsJson(
            {{code::kLoadError,
              0,
              "",
              std::string("The robot could not check the mission: ") + e.what()}});
        response->worst_case_duration_s = 0.0F;
    }
}

void MissionExecutor::onCatalog(
    const std::shared_ptr<nervros_interfaces::srv::GetCatalog::Request> & /*request*/,
    const std::shared_ptr<nervros_interfaces::srv::GetCatalog::Response> & response)
{
    response->catalog_json = catalog_json_;
    response->tree_nodes_model_xml = palette_xml_;
    response->bt_cpp_version = BT::LibraryVersionString();
    response->catalog_version = validator_->catalog().version();
}

void MissionExecutor::onStopAll(
    const std::shared_ptr<nervros_interfaces::srv::StopAll::Request> & request,
    const std::shared_ptr<nervros_interfaces::srv::StopAll::Response> & response)
{
    *response = stopEverything(request->reason, ExecuteMission::Result::CAUSE_NONE);
}

nervros_interfaces::srv::StopAll::Response MissionExecutor::stopEverything(
    const std::string & reason, std::uint8_t cause)
{
    nervros_interfaces::srv::StopAll::Response response;
    // Nothing may escape: this runs in a service callback and in a timer. A stop that fails part
    // way still says what it knows.
    try
    {
        const auto deadline = Clock::now() + inClockUnits(stop_wait_s_);
        const auto remaining = [&deadline] {
            return Seconds(std::max(0.0, Seconds(deadline - Clock::now()).count()));
        };
        RCLCPP_WARN(get_logger(), "stop requested: %s", reason.c_str());
        {
            const std::lock_guard<std::mutex> lock(live_mutex_);
            stopping_ = true;
        }
        pushState();

        // (1) The tree halts on its own thread, which cancels its leaves' goals. Whether a mission
        // runs, and the flags for it, are one step: a stop cannot land on the next mission.
        bool mission = false;
        {
            const std::lock_guard<std::mutex> lock(stop_mutex_);
            mission = running_;
            // The first stop says why: a later one, as the operator's after a deadman, does not
            // rename it.
            if (mission && !stop_requested_)
            {
                stop_reason_ = reason;
                stop_cause_ = cause;
            }
            if (mission)
            {
                stop_requested_ = true;
                halting_ = true;
            }
        }
        // (2) Every goal on every server the leaves use, whoever sent it.
        std::size_t asked = servers_->cancelAll();

        // (3) Wait for the tree to be halted, ask again for any goal accepted since, and wait for
        // the servers to go quiet.
        bool halted = true;
        if (mission)
        {
            std::unique_lock<std::mutex> lock(halted_mutex_);
            halted = halted_cv_.wait_until(lock, deadline, [this] { return halted_; });
        }
        asked = std::max(asked, servers_->cancelAll());
        // One that could not be asked may still run a goal (a server not yet discovered after a
        // restart): asked again until the deadline.
        const auto discovery = Seconds(server_discovery_s_);
        while (!servers_->unreached(discovery).empty() && Clock::now() < deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            asked = std::max(asked, servers_->cancelAll());
        }
        const std::vector<std::string> missed = servers_->unreached(discovery);
        const std::vector<std::string> busy = servers_->settle(remaining());

        {
            const std::lock_guard<std::mutex> lock(live_mutex_);
            stopped_ = true;
            stopping_ = false;
        }
        pushState();

        // Following no action servers, a stop cannot say the robot is still.
        response.ok = halted && busy.empty() && missed.empty() && servers_->size() > 0;
        response.state_after = "holding posture";
        response.message = describeStop(mission, halted, asked, busy);
        if (!missed.empty())
        {
            response.message += "; could not reach " + join(missed) + ", which may still move";
        }
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(get_logger(), "the stop failed part way: %s", e.what());
        {
            const std::lock_guard<std::mutex> lock(live_mutex_);
            stopping_ = false;
        }
        response.ok = false;
        response.message = std::string("the stop failed part way: ") + e.what();
        response.state_after = "unknown";
    }
    return response;
}

void MissionExecutor::deadman()
{
    if (!running_ || deadman_fired_)
    {
        return;
    }
    const Clock::rep timeout = heartbeat_timeout_ticks_.load();
    const Clock::rep silent = Clock::now().time_since_epoch().count() - heartbeat_ticks_.load();
    if (timeout == 0 || silent < timeout || deadman_fired_.exchange(true))
    {
        return;
    }
    const std::string reason = std::format(
        "deadman: no heartbeat from the agent for {:.1f} s",
        Seconds(Clock::duration(silent)).count());
    RCLCPP_ERROR(get_logger(), "%s; stopping the mission", reason.c_str());
    stopEverything(reason, ExecuteMission::Result::CAUSE_DEADMAN);
}

void MissionExecutor::onPause(
    const std::shared_ptr<nervros_interfaces::srv::PauseMission::Request> & request,
    const std::shared_ptr<nervros_interfaces::srv::PauseMission::Response> & response)
{
    // The mission thread does the halting between ticks; the claim and the flags are one step, as
    // for a stop, so a pause lands on the mission that was running or on none.
    const std::lock_guard<std::mutex> lock(stop_mutex_);
    if (!running_)
    {
        response->ok = false;
        response->message = "no mission is running";
        return;
    }
    response->ok = true;
    if (request->pause == pause_wanted_.load())
    {
        response->message = request->pause ? "already paused, or pausing" : "not paused";
        return;
    }
    pause_wanted_ = request->pause;
    RCLCPP_INFO(
        get_logger(),
        "%s requested: %s",
        request->pause ? "pause" : "resume",
        request->reason.c_str());
    response->message = request->pause ? "pausing: the running step halts now"
                                       : "resuming: the halted step starts again";
}

std::string MissionExecutor::describeStop(
    bool mission,
    bool halted,
    std::size_t servers_asked,
    const std::vector<std::string> & busy) const
{
    std::string text = "the mission thread has not halted yet";
    if (!mission)
    {
        text = "no mission was running";
    }
    else if (halted)
    {
        text = "the mission was halted";
    }
    text += servers_->size() == 0
                ? "; no action servers are followed, so none was asked to cancel"
                : std::format(
                      "; cancel sent to {} of {} action servers", servers_asked, servers_->size());
    if (!busy.empty())
    {
        text += "; still winding down: " + join(busy);
    }
    return text;
}

// --- one mission -------------------------------------------------------------------------------

void MissionExecutor::run(const std::shared_ptr<GoalHandle> & handle)
{
    const auto begin = Clock::now();
    const std::shared_ptr<const ExecuteMission::Goal> goal = handle->get_goal();

    Outcome outcome;
    try
    {
        outcome = execute(*goal, handle);
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(get_logger(), "mission %s aborted: %s", goal->mission_id.c_str(), e.what());
        outcome.code = ExecuteMission::Result::OUTCOME_ERROR;
        outcome.reason = e.what();
        outcome.cause = ExecuteMission::Result::CAUSE_EXECUTOR;
    }

    // The state is idle before the result is out, so a client that acts on the result sees the
    // robot as it is.
    paused_ = false;
    pause_gate_.open();
    try
    {
        finish();
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(get_logger(), "could not settle the state after a mission: %s", e.what());
    }

    auto result = std::make_shared<ExecuteMission::Result>();
    result->outcome = outcome.code;
    result->failed_node = outcome.failed_node;
    result->failed_step_id = outcome.failed_step;
    result->failure_reason = outcome.reason;
    result->diagnostics_json = outcome.diagnostics;
    result->cause = outcome.cause;
    result->outputs_json = outcome.outputs;
    result->elapsed_s = static_cast<float>(Seconds(Clock::now() - begin).count());
    RCLCPP_INFO(
        get_logger(),
        "mission %s finished: outcome %u in %.1f s%s%s",
        goal->mission_id.c_str(),
        static_cast<unsigned>(outcome.code),
        static_cast<double>(result->elapsed_s),
        outcome.reason.empty() ? "" : ": ",
        outcome.reason.c_str());

    {
        const std::lock_guard<std::mutex> lock(halted_mutex_);
        halted_ = true;
    }
    halted_cv_.notify_all();
    deadline_ticks_ = 0;
    heartbeat_timeout_ticks_ = 0;
    {
        // Before the result goes out, or a client that sends the next goal at once is told we are
        // busy. Under the mutex a stop lands on this mission or on none, and the flags do not
        // outlive it.
        const std::lock_guard<std::mutex> lock(stop_mutex_);
        stop_requested_ = false;
        halting_ = false;
        running_ = false;
        pause_wanted_ = false;
    }

    // This thread is not an executor's, so an exception here would end the process: the client of
    // a goal that cannot be answered any more has left, and nothing more is to be done for it.
    try
    {
        if (outcome.code == ExecuteMission::Result::OUTCOME_SUCCESS)
        {
            handle->succeed(result);
        }
        else if (outcome.code == ExecuteMission::Result::OUTCOME_CANCELED && handle->is_canceling())
        {
            handle->canceled(result);
        }
        else
        {
            handle->abort(result);
        }
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(
            get_logger(),
            "the result of mission %s could not be sent: %s",
            goal->mission_id.c_str(),
            e.what());
    }
}

MissionExecutor::Outcome MissionExecutor::rejected(const std::vector<Diagnostic> & diagnostics)
{
    Outcome outcome;
    outcome.code = ExecuteMission::Result::OUTCOME_REJECTED;
    outcome.reason = diagnostics.empty() ? "rejected" : diagnostics.front().message;
    outcome.diagnostics = diagnosticsJson(diagnostics);
    outcome.cause = diagnostics.empty() ? outcome.cause : causeOf(diagnostics.front().code);
    return outcome;
}

BT::BehaviorTreeFactory MissionExecutor::makeFactory(bool dry_run, const Validation & validation)
{
    BT::BehaviorTreeFactory factory;
    if (!dry_run)
    {
        registerSkillNodes(
            factory, RosContext{.node = skills_node_, .stop = &halting_, .pause = &pause_gate_});
    }
    else
    {
        // Each leaf becomes a TestNode that only waits, for a share of its skill's catalog time,
        // so a dry run walks the tree's shape and timing and moves nothing. Registered under the
        // leaves' own IDs rather than as substitution rules, which match by name and path and
        // would also replace a control node a planner happened to name like a leaf.
        BT::BehaviorTreeFactory scratch;
        registerSkillNodes(scratch, RosContext{});
        const std::set<std::string> leaves = skillLeavesOf(scratch);

        auto delays =
            std::make_shared<std::map<std::string, std::shared_ptr<BT::TestNodeConfig>>>();
        for (const auto & [step, macro_id] : validation.steps)
        {
            const Macro * macro = validator_->library().find(macro_id);
            const Skill * skill = validator_->catalog().findByMacro(macro_id);
            if (macro == nullptr || skill == nullptr)
            {
                continue;
            }
            const auto count = std::max<std::ptrdiff_t>(
                1, std::ranges::count_if(macro->tags, [&leaves](const std::string & tag) {
                    return leaves.contains(tag);
                }));
            const double each_s = std::max(
                dry_run_min_leaf_s_,
                skill->max_duration_s * dry_run_time_scale_ / static_cast<double>(count));
            auto config = std::make_shared<BT::TestNodeConfig>();
            config->async_delay = std::chrono::milliseconds(std::llround(each_s * 1000.0));
            (*delays)[step] = std::move(config);
        }
        auto fallback = std::make_shared<BT::TestNodeConfig>();
        fallback->async_delay =
            std::chrono::milliseconds(std::llround(dry_run_min_leaf_s_ * 1000.0));

        for (const std::string & id : leaves)
        {
            factory.registerBuilder(
                scratch.manifests().at(id),
                [delays, fallback](const std::string & name, const BT::NodeConfig & config) {
                    const std::string step = config.path.substr(0, config.path.find('/'));
                    const auto found = delays->find(step);
                    return std::make_unique<BT::TestNode>(
                        name, config, found != delays->end() ? found->second : fallback);
                });
        }
    }
    for (const std::string & id : validation.macros)
    {
        factory.registerBehaviorTreeFromText(validator_->library().find(id)->xml);
    }
    return factory;
}

std::optional<Diagnostic> MissionExecutor::load(
    BT::BehaviorTreeFactory & factory,
    const std::string & xml,
    const BT::Blackboard::Ptr & blackboard,
    BT::Tree & tree) const
{
    try
    {
        tree =
            factory.createTreeFromText(withDecimalNumbers(xml, validator_->catalog()), blackboard);
        return std::nullopt;
    }
    catch (const std::exception & e)
    {
        return Diagnostic{
            code::kLoadError,
            0,
            "",
            std::string("The robot could not load the mission: ") + e.what()};
    }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity): a mission's phases in order
MissionExecutor::Outcome MissionExecutor::execute(
    const ExecuteMission::Goal & goal, const std::shared_ptr<GoalHandle> & handle)
{
    if (shutting_down_)
    {
        return rejected({shuttingDownDiagnostic()});
    }
    if (goal.mode > ExecuteMission::Goal::MODE_DRY_RUN)
    {
        return rejected(
            {{code::kBadMode, 0, "", "mode must be 0 (execute), 1 (validate) or 2 (dry run)."}});
    }
    const bool execute_mode = goal.mode == ExecuteMission::Goal::MODE_EXECUTE;
    // The deadman's clock starts at acceptance. The agent asks for its timeout, but a long one
    // would be no deadman at all.
    if (execute_mode)
    {
        {
            const std::lock_guard<std::mutex> lock(heartbeat_mutex_);
            heartbeat_client_ = goal.heartbeat_client;
        }
        deadman_fired_ = false;
        heartbeat_ticks_ = Clock::now().time_since_epoch().count();
    }
    // A goal without a usable timeout gets the longest: no mission runs without a deadman.
    const auto asked_s = static_cast<double>(goal.heartbeat_timeout_s);
    heartbeat_timeout_ticks_ = execute_mode ? inClockUnits(
                                                  std::isfinite(asked_s) && asked_s > 0.0
                                                      ? std::min(asked_s, max_heartbeat_timeout_s_)
                                                      : max_heartbeat_timeout_s_)
                                                  .count()
                                            : 0;

    const std::string & version = validator_->catalog().version();
    if (!goal.catalog_version.empty() && goal.catalog_version != version)
    {
        return rejected({Diagnostic{
            code::kCatalogChanged,
            0,
            "",
            std::format(
                "the robot's skills changed since the plan was approved (catalog {}, now {}): "
                "plan it again",
                goal.catalog_version,
                version)}});
    }
    const Validation validation = validator_->validate(goal.tree_xml, goal.tree_sha256);
    if (!validation.ok())
    {
        return rejected(validation.diagnostics);
    }
    if (goal.mode == ExecuteMission::Goal::MODE_DRY_RUN)
    {
        // A stand-in leaf never fails, so a loop that ends on a failure would run to its timeout.
        for (const std::string & id : validation.macros)
        {
            const Macro * macro = validator_->library().find(id);
            if (macro != nullptr
                && (std::ranges::find(macro->tags, "KeepRunningUntilFailure") != macro->tags.end()
                    || std::ranges::find(macro->tags, "Repeat") != macro->tags.end()))
            {
                return rejected(
                    {{code::kBadMode,
                      0,
                      "",
                      id
                          + " loops until a leaf fails, which a dry run's stand-ins never do. "
                            "Validate it instead."}});
            }
        }
    }
    BT::BehaviorTreeFactory factory = makeFactory(!execute_mode, validation);
    BT::Tree tree;
    const auto blackboard = BT::Blackboard::create();
    if (!execute_mode)
    {
        // A dry run's stand-ins hand nothing on, and the macros' scripts read what a later step
        // takes: each output gets its key's name as a value.
        for (const std::string & key : validation.outputs)
        {
            blackboard->set<std::string>(key, key);
        }
    }
    if (auto problem = load(factory, goal.tree_xml, blackboard, tree))
    {
        return rejected({std::move(*problem)});
    }
    if (goal.mode == ExecuteMission::Goal::MODE_VALIDATE)
    {
        return {};
    }

    bool base = false;
    for (const std::string & id : validation.macros)
    {
        if (const Skill * skill = validator_->catalog().findByMacro(id))
        {
            base = base
                   || std::ranges::find(skill->resources, kBaseResource) != skill->resources.end();
        }
    }
    {
        const std::lock_guard<std::mutex> lock(live_mutex_);
        mission_id_ = goal.mission_id;
        mission_step_.clear();
        base_held_ = base && execute_mode;
        dry_running_ = !execute_mode;
        if (execute_mode)
        {
            stopped_ = false;
        }
    }
    pushState();

    // A stop while the mission was being checked ends it before the tree runs.
    const auto stopped = [this] {
        Outcome out;
        out.code = ExecuteMission::Result::OUTCOME_CANCELED;
        const std::lock_guard<std::mutex> lock(stop_mutex_);
        out.reason = "stopped: " + stop_reason_;
        out.cause = stop_cause_;
        return out;
    };
    if (shutting_down_)
    {
        return rejected({shuttingDownDiagnostic()});
    }
    if (stop_requested_)
    {
        return stopped();
    }

    const double limit_s = watchdogLimitS(
        static_cast<double>(goal.max_duration_s),
        validation.worst_case_s,
        duration_factor_,
        max_duration_cap_s_);

    std::optional<BT::Groot2Publisher> groot2;
    if (execute_mode && groot2_port_ > 0)
    {
        try
        {
            groot2.emplace(tree, static_cast<unsigned>(groot2_port_));
        }
        catch (const std::exception & e)
        {
            RCLCPP_WARN(
                get_logger(), "Groot2 cannot monitor on port %d: %s", groot2_port_, e.what());
        }
    }

    auto observer = std::make_unique<MissionObserver>(
        tree.rootNode(),
        get_clock(),
        event_level_,
        skillLeavesOf(factory),
        [this](const std::string & step) {
            {
                const std::lock_guard<std::mutex> lock(live_mutex_);
                mission_step_ = step;
            }
            pushState();
        });

    const auto begin = Clock::now();
    BT::NodeStatus status = BT::NodeStatus::IDLE;
    Ended ended = Ended::kDone;
    std::string thrown;
    deadline_ticks_ = (begin + inClockUnits(limit_s)).time_since_epoch().count();
    try
    {
        ended = tickLoop(tree, *observer, handle, limit_s, begin, status);
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(get_logger(), "the tree threw: %s", e.what());
        thrown = e.what();
        ended = Ended::kShutdown;
    }

    Outcome outcome;
    // A dry run fills each output with its own key; only a real run hands anything on.
    if (execute_mode)
    {
        outcome.outputs = outputsJson(*blackboard, validation.outputs);
    }
    // Where the mission was, taken before the halt clears it.
    const std::string step = observer->currentStep();
    std::string winding_down;
    if (ended != Ended::kDone || status != BT::NodeStatus::SUCCESS)
    {
        winding_down = halt(tree);
    }
    // As it stands: a mission stopped while paused has not gone on.
    sendFeedback(handle, *observer, begin, paused_);
    const std::optional<Failure> failure = observer->failure();
    observer.reset();
    groot2.reset();

    const auto running_step = [&](Outcome & out) {
        out.failed_node = step;
        out.failed_step = stepIdOf(step);
    };
    const std::string tail = winding_down.empty() ? "" : "; " + winding_down;
    if (!thrown.empty())
    {
        outcome.code = ExecuteMission::Result::OUTCOME_ERROR;
        outcome.reason = "the tree threw: " + thrown;
        outcome.cause = ExecuteMission::Result::CAUSE_EXECUTOR;
        return outcome;
    }
    switch (ended)
    {
        case Ended::kDone:
            break;
        case Ended::kCanceled:
            outcome.code = ExecuteMission::Result::OUTCOME_CANCELED;
            outcome.reason = "cancelled" + tail;
            running_step(outcome);
            return outcome;
        case Ended::kStopped:
        {
            const std::lock_guard<std::mutex> lock(stop_mutex_);
            outcome.code = ExecuteMission::Result::OUTCOME_CANCELED;
            outcome.reason = "stopped: " + stop_reason_ + tail;
            outcome.cause = stop_cause_;
            running_step(outcome);
            return outcome;
        }
        case Ended::kTimeout:
            outcome.code = ExecuteMission::Result::OUTCOME_TIMEOUT;
            outcome.reason = std::format("the mission ran past its {:.0f} s limit", limit_s) + tail;
            running_step(outcome);
            return outcome;
        case Ended::kShutdown:
            outcome.code = ExecuteMission::Result::OUTCOME_CANCELED;
            outcome.reason = "the executor is shutting down" + tail;
            outcome.cause = ExecuteMission::Result::CAUSE_SHUTDOWN;
            running_step(outcome);
            return outcome;
        case Ended::kPausedTooLong:
            outcome.code = ExecuteMission::Result::OUTCOME_CANCELED;
            outcome.reason = std::format("paused for longer than {:.0f} s", max_pause_s_) + tail;
            outcome.cause = ExecuteMission::Result::CAUSE_EXECUTOR;
            running_step(outcome);
            return outcome;
    }

    if (status == BT::NodeStatus::SUCCESS)
    {
        return outcome;
    }
    outcome.code = failure && failure->timed_out ? ExecuteMission::Result::OUTCOME_TIMEOUT
                                                 : ExecuteMission::Result::OUTCOME_FAILURE;
    if (failure)
    {
        outcome.failed_node = failure->path;
        outcome.failed_step = failure->step;
        outcome.reason = failure->reason + tail;
        if (failure->server_missing)
        {
            outcome.cause = ExecuteMission::Result::CAUSE_NO_SERVER;
        }
    }
    else
    {
        outcome.reason = "the mission tree returned FAILURE" + tail;
    }
    return outcome;
}

std::optional<MissionExecutor::Ended> MissionExecutor::interruption(
    const std::shared_ptr<GoalHandle> & handle, Clock::time_point deadline) const
{
    if (shutting_down_)
    {
        return Ended::kShutdown;
    }
    if (stop_requested_)
    {
        return Ended::kStopped;
    }
    if (handle->is_canceling())
    {
        return Ended::kCanceled;
    }
    if (Clock::now() >= deadline)
    {
        return Ended::kTimeout;
    }
    return std::nullopt;
}

void MissionExecutor::watchdog()
{
    const Clock::rep deadline = deadline_ticks_.load();
    if (deadline != 0 && Clock::now().time_since_epoch().count() >= deadline)
    {
        halting_ = true;
    }
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity): stop, pause and watchdog in one loop
MissionExecutor::Ended MissionExecutor::tickLoop(
    BT::Tree & tree,
    MissionObserver & observer,
    const std::shared_ptr<GoalHandle> & handle,
    double limit_s,
    Clock::time_point begin,
    BT::NodeStatus & status)
{
    const auto period = inClockUnits(1.0 / tick_rate_hz_);
    auto next_report = begin;
    auto deadline = begin + inClockUnits(limit_s);
    Pausing pausing;
    for (;;)
    {
        // While paused the watchdog waits: its limit is for running, and a pause has its own.
        if (const auto why =
                interruption(handle, pausing.since ? Clock::time_point::max() : deadline))
        {
            return *why;
        }
        if (pausing.since && Clock::now() - *pausing.since >= inClockUnits(max_pause_s_))
        {
            return Ended::kPausedTooLong;
        }
        const auto tick_start = Clock::now();

        const bool tick = followPause(tree, observer, pausing, deadline);
        if (tick)
        {
            status = tree.tickOnce();
        }
        if (tick_start >= next_report || (tick && status != BT::NodeStatus::RUNNING))
        {
            sendFeedback(handle, observer, begin, paused_);
            next_report = tick_start + inClockUnits(feedback_period_s_);
        }
        if (tick && status != BT::NodeStatus::RUNNING)
        {
            // Once the mission is told to wind down the leaves refuse to start anything, and a
            // tree that then fails has failed for that, not for anything it did.
            if (status == BT::NodeStatus::FAILURE)
            {
                if (const auto why = interruption(handle, deadline))
                {
                    return *why;
                }
            }
            return Ended::kDone;
        }

        // Until the next tick, serve the leaves' callbacks, but leave at once for a stop.
        const auto next_tick = tick_start + period;
        while (Clock::now() < next_tick)
        {
            skills_executor_.spin_once(
                std::min<Clock::duration>(next_tick - Clock::now(), std::chrono::milliseconds(10)));
            if (stop_requested_ || shutting_down_ || handle->is_canceling())
            {
                break;
            }
        }
    }
}

bool MissionExecutor::followPause(
    BT::Tree & tree,
    const MissionObserver & observer,
    Pausing & pausing,
    Clock::time_point & deadline)
{
    if (!pause_wanted_)
    {
        if (pausing.since)
        {
            // The limit is for running: the pause, and what the halted step does again, are
            // given back.
            deadline += Clock::now() - *pausing.since + pausing.redone;
            deadline_ticks_ = deadline.time_since_epoch().count();
            pausing = {};
            pause_gate_.open();
            paused_ = false;
            RCLCPP_INFO(get_logger(), "resumed");
            pushState();
        }
        return true;
    }
    if (pausing.since)
    {
        return false;
    }
    // The running step by its name, or one named otherwise by what runs.
    std::string step = observer.currentStep();
    StepNodes nodes = findStep(tree.rootNode(), tree.rootNode(), step);
    const bool by_name =
        nodes.subtree != nullptr && nodes.subtree->status() == BT::NodeStatus::RUNNING;
    if (!by_name)
    {
        nodes = findStep(tree.rootNode(), tree.rootNode(), {});
        step = nodes.subtree != nullptr ? pathOf(*nodes.subtree) : std::string();
    }
    const bool busy = nodes.subtree != nullptr;
    // Halted from its top, the step starts afresh on resume: its timeout and retries too. The
    // watchdog stands down first: tripped during the halt, it would stop the mission for good.
    deadline_ticks_ = 0;
    pause_gate_.close();
    if (busy && nodes.top != nullptr)
    {
        if (by_name)
        {
            pausing.redone = Clock::now() - observer.stepStarted();
        }
        nodes.top->haltNode();
        spinLeaves(Seconds(cancel_settle_s_));
        if (const std::vector<std::string> left = sweepAfterHalt(); !left.empty())
        {
            RCLCPP_WARN(get_logger(), "still winding down after the pause: %s", join(left).c_str());
        }
    }
    pausing.since = Clock::now();
    paused_ = true;
    RCLCPP_INFO(get_logger(), "paused%s%s", busy ? " during " : "", busy ? step.c_str() : "");
    pushState();
    return false;
}

void MissionExecutor::sendFeedback(
    const std::shared_ptr<GoalHandle> & handle,
    MissionObserver & observer,
    Clock::time_point begin,
    bool paused)
{
    auto feedback = std::make_shared<ExecuteMission::Feedback>();
    feedback->elapsed_s = static_cast<float>(Seconds(Clock::now() - begin).count());
    feedback->running_nodes = observer.running();
    feedback->events = observer.takeEvents();
    feedback->paused = paused;
    handle->publish_feedback(feedback);
}

void MissionExecutor::spinLeaves(Seconds span)
{
    const auto end = Clock::now() + std::chrono::duration_cast<Clock::duration>(span);
    while (Clock::now() < end)
    {
        skills_executor_.spin_once(
            std::min<Clock::duration>(end - Clock::now(), std::chrono::milliseconds(10)));
    }
}

std::vector<std::string> MissionExecutor::sweepAfterHalt()
{
    // A goal sent just before the halt can have been accepted only after it, when the leaf no
    // longer had a handle to cancel it by: whatever is still in flight now is asked to stop, even
    // if no status has said so yet. A dry run sent none, and sweeping after it would stop a motion
    // NervROS runs itself.
    {
        const std::lock_guard<std::mutex> lock(live_mutex_);
        if (dry_running_)
        {
            return {};
        }
    }
    (void)servers_->cancelAll();
    const auto deadline = Clock::now() + inClockUnits(stop_wait_s_);
    return servers_->settle(Seconds(std::max(0.0, Seconds(deadline - Clock::now()).count())));
}

std::string MissionExecutor::halt(BT::Tree & tree)
{
    // haltTree cancels each leaf's goal; the spin lets those requests reach their servers and the
    // answers come back while the leaves still exist to receive them.
    tree.haltTree();
    spinLeaves(Seconds(cancel_settle_s_));
    {
        const std::lock_guard<std::mutex> lock(halted_mutex_);
        halted_ = true;
    }
    halted_cv_.notify_all();
    const std::vector<std::string> busy = sweepAfterHalt();
    if (busy.empty())
    {
        return {};
    }
    RCLCPP_WARN(get_logger(), "goals still winding down after the halt: %s", join(busy).c_str());
    return "still winding down: " + join(busy);
}

void MissionExecutor::finish()
{
    {
        const std::lock_guard<std::mutex> lock(live_mutex_);
        mission_id_.clear();
        mission_step_.clear();
        base_held_ = false;
        dry_running_ = false;
    }
    pushState();
}

void MissionExecutor::pushState()
{
    // Called from the mission thread too, and from a timer at shutdown: a publish that throws
    // must not take either down.
    try
    {
        const std::lock_guard<std::mutex> lock(live_mutex_);
        RobotState state;
        state.stamp = now();
        state.boot_id = boot_id_;
        state.mission_id = mission_id_;
        state.mission_step = mission_step_;
        if (base_held_)
        {
            state.resources_held.emplace_back(kBaseResource);
        }
        // Not able to take a mission only while a stop is under way: after it the robot is
        // standing still and the next mission clears the stop.
        state.can_move = !stopping_;
        state.cannot_move_reason = stopping_ ? "a stop is under way" : "";
        state.tilt_deg = std::numeric_limits<float>::quiet_NaN();
        state.stopped = stopped_;
        state.paused = paused_;
        if (stopping_)
        {
            state.message = "stopping";
        }
        else if (paused_)
        {
            state.message = "paused" + (mission_step_.empty() ? "" : " during " + mission_step_);
        }
        else if (stopped_)
        {
            state.message = "holding posture";
        }
        else if (!mission_id_.empty())
        {
            state.message = "running" + (mission_step_.empty() ? "" : " " + mission_step_);
        }
        else
        {
            state.message = "idle";
        }
        state_pub_->publish(state);
    }
    catch (const std::exception & e)
    {
        RCLCPP_DEBUG(get_logger(), "the robot state was not published: %s", e.what());
    }
}

}  // namespace sighthound_orchestration
