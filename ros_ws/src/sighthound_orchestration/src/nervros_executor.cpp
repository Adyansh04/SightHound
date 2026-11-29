/**
 * @file nervros_executor.cpp
 * @brief The mission executor's node: parameters, services, stops, the deadman and the state.
 */

#include "sighthound_orchestration/nervros_executor.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "nervros_executor_support.hpp"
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

using detail::causeOf;
using detail::Clock;
using detail::inClockUnits;
using detail::Seconds;
using detail::shuttingDownDiagnostic;

constexpr const char * kPackage = "sighthound_orchestration";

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
