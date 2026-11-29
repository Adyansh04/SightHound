/**
 * @file nervros_mission.cpp
 * @brief One mission of the executor: loading, ticking, pausing, halting and the result.
 */

#include <behaviortree_cpp/actions/test_node.h>
#include <behaviortree_cpp/control_node.h>
#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_cpp/decorators/subtree_node.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>

#include <algorithm>
#include <behaviortree_cpp/contrib/json.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <format>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "nervros_executor_support.hpp"
#include "sighthound_orchestration/catalog.hpp"
#include "sighthound_orchestration/macro_library.hpp"
#include "sighthound_orchestration/mission_observer.hpp"
#include "sighthound_orchestration/mission_validator.hpp"
#include "sighthound_orchestration/nervros_executor.hpp"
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

}  // namespace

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

}  // namespace sighthound_orchestration
