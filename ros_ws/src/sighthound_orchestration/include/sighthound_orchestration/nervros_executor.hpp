#ifndef SIGHTHOUND_ORCHESTRATION_NERVROS_EXECUTOR_HPP
#define SIGHTHOUND_ORCHESTRATION_NERVROS_EXECUTOR_HPP

/**
 * @file nervros_executor.hpp
 * @brief Runs the behavior trees a NervROS agent sends, one mission at a time.
 *
 * The agent compiles a plan to a tree of catalog skills. This node checks it (MissionValidator),
 * loads it against the library macros with a factory of its own, ticks it while reporting what
 * changes, and ends it with an outcome the agent can act on.
 *
 * Threads: the action server, the services and the state publisher run on a multi-threaded
 * executor, so StopAll and ValidateMission answer while a mission runs. The mission runs on a
 * thread of its own, and that thread also spins the node the leaves use, between ticks, so leaf
 * callbacks and tree destruction never overlap. A tick can still take long, in a blocking call,
 * so a stop, a cancel or the watchdog also sets a flag the leaves look at before they start
 * anything (RosContext::stop).
 *
 * A pause halts the running step and holds every leaf that would start something (PauseGate), so
 * the base stops where it is. Resuming runs the halted step again from its start.
 */

#include <behaviortree_cpp/bt_factory.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <format>
#include <memory>
#include <mutex>
#include <nervros_interfaces/action/execute_mission.hpp>
#include <nervros_interfaces/msg/heartbeat.hpp>
#include <nervros_interfaces/msg/robot_state.hpp>
#include <nervros_interfaces/srv/get_catalog.hpp>
#include <nervros_interfaces/srv/pause_mission.hpp>
#include <nervros_interfaces/srv/stop_all.hpp>
#include <nervros_interfaces/srv/validate_mission.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <thread>
#include <vector>

#include "sighthound_orchestration/mission_observer.hpp"
#include "sighthound_orchestration/mission_validator.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"
#include "sighthound_orchestration/server_fleet.hpp"

namespace sighthound_orchestration
{

/// The node a NervROS agent sends missions to: execute, validate, catalog, stop, pause and state.
class MissionExecutor : public rclcpp::Node
{
public:
    using ExecuteMission = nervros_interfaces::action::ExecuteMission;
    using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteMission>;
    using RobotState = nervros_interfaces::msg::RobotState;

    /**
     * @param options Node options; tests use them to override parameters.
     * @throws std::exception If a parameter is unusable or the catalog or macros cannot be read.
     */
    explicit MissionExecutor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

    ~MissionExecutor() override;

    MissionExecutor(const MissionExecutor &) = delete;
    MissionExecutor & operator=(const MissionExecutor &) = delete;
    MissionExecutor(MissionExecutor &&) = delete;
    MissionExecutor & operator=(MissionExecutor &&) = delete;

    /**
     * @brief Ends the mission if one runs and waits for it to wind down.
     *
     * Call it once, while the executor is still spinning, before shutting ROS down.
     */
    void shutdown();

    /**
     * @brief How long a mission may run before the watchdog ends it.
     *
     * @param requested_s What the goal asked for; not positive, or not finite, means no limit.
     * @param worst_case_s The mission's worst case, in seconds.
     * @param factor The margin over the worst case when no limit was asked for.
     * @param cap_s The most any mission may run.
     * @return @p requested_s, else the worst case times @p factor, and never more than @p cap_s.
     */
    [[nodiscard]] static double watchdogLimitS(
        double requested_s, double worst_case_s, double factor, double cap_s);

private:
    /// What one mission ended with, before it is shaped into a result.
    struct Outcome
    {
        std::uint8_t code = ExecuteMission::Result::OUTCOME_SUCCESS;
        std::string failed_node;
        std::string failed_step;
        std::string reason;
        std::string diagnostics = "[]";
        /// What the steps handed on, as a JSON object by key.
        std::string outputs = "{}";
        /// Set when the robot or the executor ended the mission, not the plan.
        std::uint8_t cause = ExecuteMission::Result::CAUSE_NONE;
    };

    /// Why the tick loop stopped.
    enum class Ended : std::uint8_t
    {
        kDone,
        kCanceled,
        kStopped,
        kTimeout,
        kShutdown,
        kPausedTooLong,
    };

    /// Where a pause stands, on the mission thread.
    struct Pausing
    {
        /// When the running step was halted, once it has been.
        std::optional<std::chrono::steady_clock::time_point> since;
        /// How long the halted step had run: it does that again, so the watchdog gives it back.
        std::chrono::steady_clock::duration redone{};
    };

    // --- ROS surface -------------------------------------------------------------------------
    static rclcpp_action::GoalResponse handleGoal(
        const rclcpp_action::GoalUUID & uuid,
        const std::shared_ptr<const ExecuteMission::Goal> & goal);
    rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle> & handle);
    /// Starts the mission, or turns the goal away. Nothing escapes it: a callback that threw would
    /// take the executor's thread, and the process, with it.
    void handleAccepted(const std::shared_ptr<GoalHandle> & handle);
    void startMission(const std::shared_ptr<GoalHandle> & handle);
    void rejectGoal(
        const std::shared_ptr<GoalHandle> & handle,
        const Diagnostic & diagnostic,
        const std::string & reason);
    void onValidate(
        const std::shared_ptr<nervros_interfaces::srv::ValidateMission::Request> & request,
        const std::shared_ptr<nervros_interfaces::srv::ValidateMission::Response> & response);
    void onCatalog(
        const std::shared_ptr<nervros_interfaces::srv::GetCatalog::Request> & request,
        const std::shared_ptr<nervros_interfaces::srv::GetCatalog::Response> & response);
    void onStopAll(
        const std::shared_ptr<nervros_interfaces::srv::StopAll::Request> & request,
        const std::shared_ptr<nervros_interfaces::srv::StopAll::Response> & response);
    void onPause(
        const std::shared_ptr<nervros_interfaces::srv::PauseMission::Request> & request,
        const std::shared_ptr<nervros_interfaces::srv::PauseMission::Response> & response);
    /// StopAll's work, for the service and for the deadman: halt, cancel, wait. @p cause goes
    /// into the stopped mission's result.
    nervros_interfaces::srv::StopAll::Response stopEverything(
        const std::string & reason, std::uint8_t cause);
    /// Stops the running mission once its agent has been silent past its heartbeat timeout.
    void deadman();

    // --- one mission -------------------------------------------------------------------------
    void run(const std::shared_ptr<GoalHandle> & handle);
    Outcome execute(const ExecuteMission::Goal & goal, const std::shared_ptr<GoalHandle> & handle);
    static Outcome rejected(const std::vector<Diagnostic> & diagnostics);

    /// A factory with the real leaves, or with stand-ins that only wait, and the macros
    /// @p validation names.
    BT::BehaviorTreeFactory makeFactory(bool dry_run, const Validation & validation);
    /// Loads @p xml into @p tree, its number arguments written as decimals, or says why not.
    std::optional<Diagnostic> load(
        BT::BehaviorTreeFactory & factory,
        const std::string & xml,
        const BT::Blackboard::Ptr & blackboard,
        BT::Tree & tree) const;

    Ended tickLoop(
        BT::Tree & tree,
        MissionObserver & observer,
        const std::shared_ptr<GoalHandle> & handle,
        double limit_s,
        std::chrono::steady_clock::time_point begin,
        BT::NodeStatus & status);
    /// Why the mission has to end now, if it does: shutdown, a stop, a cancel or the watchdog.
    [[nodiscard]] std::optional<Ended> interruption(
        const std::shared_ptr<GoalHandle> & handle,
        std::chrono::steady_clock::time_point deadline) const;
    /**
     * @brief Follows the operator's last pause or resume: holds the leaves and halts the running
     *        step, or lets the mission go on.
     *
     * @param deadline The watchdog's, moved on by the time a pause took.
     * @return Whether to tick the tree.
     */
    bool followPause(
        BT::Tree & tree,
        const MissionObserver & observer,
        Pausing & pausing,
        std::chrono::steady_clock::time_point & deadline);
    /// Raises the stop flag once the running mission is past its limit, even inside a long tick.
    void watchdog();
    static void sendFeedback(
        const std::shared_ptr<GoalHandle> & handle,
        MissionObserver & observer,
        std::chrono::steady_clock::time_point begin,
        bool paused);
    /// Halts the tree and spins until its cancels have gone out and the servers are quiet.
    std::string halt(BT::Tree & tree);
    /// After a halt: asks again for the goals still in flight, then waits for the servers to go
    /// quiet; those that did not. Nothing after a dry run, which sent no goals.
    std::vector<std::string> sweepAfterHalt();
    /// What StopAll tells the caller, from what actually happened.
    [[nodiscard]] std::string describeStop(
        bool mission,
        bool halted,
        std::size_t servers_asked,
        const std::vector<std::string> & busy) const;
    void spinLeaves(std::chrono::duration<double> span);
    void finish();

    void pushState();

    // --- parameters and parts ----------------------------------------------------------------
    double tick_rate_hz_;
    double max_duration_cap_s_;
    int groot2_port_;
    double duration_factor_;
    double dry_run_time_scale_;
    double dry_run_min_leaf_s_;
    double feedback_period_s_;
    double cancel_settle_s_;
    double stop_wait_s_;
    double server_discovery_s_;
    double max_pause_s_;
    double max_heartbeat_timeout_s_;
    MissionObserver::Level event_level_;

    /// Immutable once built, so the service threads and the mission thread share it.
    std::unique_ptr<const MissionValidator> validator_;
    /// GetCatalog's JSON and `<TreeNodesModel>`, built once with the validator.
    std::string catalog_json_;
    std::string palette_xml_;

    rclcpp::CallbackGroup::SharedPtr action_group_;
    rclcpp::CallbackGroup::SharedPtr stop_group_;
    rclcpp::CallbackGroup::SharedPtr query_group_;
    rclcpp::CallbackGroup::SharedPtr state_group_;
    /// The servers' clients and status subscriptions: mutually exclusive, so that status messages
    /// are handled in order and the newest is the one that stays.
    rclcpp::CallbackGroup::SharedPtr status_group_;

    /// The node the leaves use, spun by the mission thread and by nothing else.
    rclcpp::Node::SharedPtr skills_node_;
    rclcpp::executors::SingleThreadedExecutor skills_executor_;

    /// The servers the leaves send goals to, and those NervROS's own motions use.
    std::unique_ptr<ServerFleet> servers_;

    rclcpp_action::Server<ExecuteMission>::SharedPtr action_server_;
    rclcpp::Service<nervros_interfaces::srv::ValidateMission>::SharedPtr validate_service_;
    rclcpp::Service<nervros_interfaces::srv::GetCatalog>::SharedPtr catalog_service_;
    rclcpp::Service<nervros_interfaces::srv::StopAll>::SharedPtr stop_service_;
    rclcpp::Service<nervros_interfaces::srv::PauseMission>::SharedPtr pause_service_;
    rclcpp::Publisher<RobotState>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr state_timer_;
    rclcpp::Subscription<nervros_interfaces::msg::Heartbeat>::SharedPtr heartbeat_sub_;
    rclcpp::TimerBase::SharedPtr deadman_timer_;
    /// RobotState's boot_id: when this executor started, in nanoseconds since the epoch.
    const std::string boot_id_ =
        std::format("{:x}", std::chrono::system_clock::now().time_since_epoch().count());

    // --- shared between the mission thread, StopAll and the state publisher ------------------
    std::mutex live_mutex_;
    std::string mission_id_;
    std::string mission_step_;
    bool base_held_ = false;
    /// True after a stop until the next mission starts.
    bool stopped_ = false;
    /// True while a stop is under way: the robot cannot take a mission until it is done.
    bool stopping_ = false;
    /// True while a dry run or a validation stands in for a mission: it sent no goals.
    bool dry_running_ = false;

    // A mission starts and ends, and a stop lands, under stop_mutex_: a stop is then always
    // for the mission that was running when it was asked for, and cannot end the next one.
    std::mutex stop_mutex_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stop_requested_{false};
    std::string stop_reason_;
    std::uint8_t stop_cause_ = ExecuteMission::Result::CAUSE_NONE;
    rclcpp_action::GoalUUID goal_id_{};
    /// Set by a stop, a cancel, the watchdog or a shutdown: what the leaves look at.
    std::atomic<bool> halting_{false};
    /// The operator's last word: true to pause the running mission, false to go on with it.
    std::atomic<bool> pause_wanted_{false};
    /// True from a pause until the resume.
    std::atomic<bool> paused_{false};
    /// Closed while paused: a leaf about to start something waits instead.
    PauseGate pause_gate_;
    /// When the watchdog fires, in steady-clock ticks; 0 when no mission runs.
    std::atomic<std::chrono::steady_clock::rep> deadline_ticks_{0};
    /// The running mission's heartbeat timeout in steady-clock ticks; 0 for none.
    std::atomic<std::chrono::steady_clock::rep> heartbeat_timeout_ticks_{0};
    /// When the last heartbeat came, in steady-clock ticks.
    std::atomic<std::chrono::steady_clock::rep> heartbeat_ticks_{0};
    /// Set once the deadman has stopped the running mission, so it stops it once.
    std::atomic<bool> deadman_fired_{false};
    /// The client whose heartbeats count for the running mission; empty counts any.
    std::mutex heartbeat_mutex_;
    std::string heartbeat_client_;
    std::atomic<bool> shutting_down_{false};
    std::mutex halted_mutex_;
    std::condition_variable halted_cv_;
    bool halted_ = true;

    /// Guards worker_, which the action callback and shutdown() both touch.
    std::mutex worker_mutex_;
    /// Last, so it joins before anything it uses is destroyed.
    std::jthread worker_;
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_NERVROS_EXECUTOR_HPP
