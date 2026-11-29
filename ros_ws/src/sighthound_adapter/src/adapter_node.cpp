/**
 * @file adapter_node.cpp
 * @brief The robot adapter: the only client of the B2's sport API. Turns `cmd_vel` into Move
 *        with limits and a watchdog, holds body postures on request, and republishes the robot's
 *        state as standard messages (`/imu`, `/joint_states`, sport-mode odometry).
 */

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <format>
#include <initializer_list>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sighthound_adapter/sport_logic.hpp"
#include "sighthound_msgs/action/set_posture.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "unitree_api/msg/request.hpp"
#include "unitree_api/msg/response.hpp"
#include "unitree_go/msg/low_state.hpp"
#include "unitree_go/msg/sport_mode_state.hpp"
#include "unitree_go/msg/wireless_controller.hpp"

namespace sighthound_adapter
{

/// The motion switcher's CheckMode and SelectMode (unitree_sdk2's b2/motion_switcher_api.hpp).
constexpr std::int64_t kCheckModeApi = 1001;
constexpr std::int64_t kSelectModeApi = 1002;

/// How often the motion switcher is asked for the running controller, seconds. Discovery takes a
/// moment, an operator may select the mode while the adapter waits, and a switch later must stop
/// our commands.
constexpr double kCheckModePeriodS = 1.0;
/// BalanceStand is asked for at most this often while the robot stays in joint lock, seconds.
constexpr double kBalanceRetryS = 1.0;
/// Time DDS gets to send the shutdown StopMove before the process exits, milliseconds.
constexpr int kShutdownFlushMs = 100;
/// Requests awaiting an answer; the oldest is dropped beyond it so a silent robot cannot grow
/// the map.
constexpr std::size_t kMaxPendingRequests = 256;
/// LowState's IMU covariances (diagonal): orientation and gyroscope, accelerometer.
constexpr double kImuAngleCovariance = 1e-4;
constexpr double kImuAccelCovariance = 1e-3;

/**
 * @brief The B2's sport API behind standard ROS 2 interfaces.
 * @details Every callback runs on the node's default group under a single-threaded executor; only
 *          the shutdown stop runs on rclcpp's signal thread, so what it touches (the request
 *          publisher, ids, the gate's flags) is guarded by send_mutex_ or atomic.
 */
class Adapter : public rclcpp::Node
{
public:
    using SetPosture = sighthound_msgs::action::SetPosture;
    using GoalHandle = rclcpp_action::ServerGoalHandle<SetPosture>;

    explicit Adapter(const rclcpp::NodeOptions & options) : rclcpp::Node("adapter", options)
    {
        limits_.vx_max_mps = declare_parameter<double>("velocity.vx_max_mps", 0.4);
        limits_.vy_max_mps = declare_parameter<double>("velocity.vy_max_mps", 0.4);
        limits_.vyaw_max_rps = declare_parameter<double>("velocity.vyaw_max_rps", 0.6);
        limits_.vx_zero_below_mps = declare_parameter<double>("velocity.vx_zero_below_mps", 0.02);
        limits_.vyaw_zero_below_rps =
            declare_parameter<double>("velocity.vyaw_zero_below_rps", 0.05);
        limits_.vx_min_mps = declare_parameter<double>("velocity.vx_min_mps", 0.1);
        limits_.vyaw_min_rps = declare_parameter<double>("velocity.vyaw_min_rps", 0.15);
        limits_.vyaw_start_rps = declare_parameter<double>("velocity.vyaw_start_rps", 0.02);
        command_timeout_s_ = declare_parameter<double>("velocity.command_timeout_s", 0.25);
        command_timeout_wall_s_ = declare_parameter<double>("velocity.command_timeout_wall_s", 0.5);
        imu_check_samples_ = declare_parameter<int>("imu_check.samples", 500);
        imu_check_still_rps_ = declare_parameter<double>("imu_check.still_rps", 0.05);
        imu_check_max_axis_error_rad_ =
            declare_parameter<double>("imu_check.max_axis_error_rad", 0.17);
        imu_check_accel_tolerance_mps2_ =
            declare_parameter<double>("imu_check.accel_tolerance_mps2", 1.0);
        lowstate_gap_s_ = declare_parameter<double>("lowstate_gap_s", 0.05);
        robot_state_timeout_s_ = declare_parameter<double>("robot_state_timeout_s", 0.5);
        posture_.roll_max_rad = declare_parameter<double>("posture.roll_max_rad", 0.2);
        posture_.pitch_max_rad = declare_parameter<double>("posture.pitch_max_rad", 0.3);
        posture_.yaw_max_rad = declare_parameter<double>("posture.yaw_max_rad", 0.3);
        posture_.height_min_m = declare_parameter<double>("posture.height_min_m", -0.10);
        posture_.height_max_m = declare_parameter<double>("posture.height_max_m", 0.05);
        posture_.angle_rate_rps = declare_parameter<double>("posture.angle_rate_rps", 0.4);
        posture_.height_rate_mps = declare_parameter<double>("posture.height_rate_mps", 0.1);
        settle_tolerance_rad_ = declare_parameter<double>("posture.settle_tolerance_rad", 0.05);
        settle_hold_s_ = declare_parameter<double>("posture.settle_hold_s", 0.3);
        settle_timeout_s_ = declare_parameter<double>("posture.settle_timeout_s", 5.0);
        still_speed_mps_ = declare_parameter<double>("posture.still_speed_mps", 0.05);
        still_time_s_ = declare_parameter<double>("posture.still_time_s", 0.5);
        for (const std::string & name :
             declare_parameter<std::vector<std::string>>("posture.preset_names", {"neutral"}))
        {
            const std::string key = std::format("posture.presets.{}", name);
            const auto v = declare_parameter<std::vector<double>>(key, {});
            if (v.size() != 4)
            {
                throw std::invalid_argument(std::format(
                    "{} is missing or has {} values; it needs [roll_rad, pitch_rad, yaw_rad, "
                    "height_offset_m]",
                    key,
                    v.size()));
            }
            presets_[name] = Attitude{v[0], v[1], v[2], v[3]};
        }
        imu_frame_id_ = declare_parameter<std::string>("imu_frame_id", "imu_link");
        const double control_hz = declare_parameter<double>("control_rate_hz", 20.0);
        const double joint_state_hz = declare_parameter<double>("joint_state_rate_hz", 50.0);
        const double sport_odom_hz = declare_parameter<double>("sport_odom_rate_hz", 50.0);
        motion_mode_ = declare_parameter<std::string>("motion_mode", "");
        posture_api_ = postureApiFor(motion_mode_);
        const auto estop = declare_parameter<std::string>("remote.estop", "R1+R2");
        const auto resume = declare_parameter<std::string>("remote.resume", "R2+A");
        try
        {
            estop_mask_ = remoteMask(estop);
        }
        catch (const std::invalid_argument & e)
        {
            throw std::invalid_argument(std::format("remote.estop: {}", e.what()));
        }
        try
        {
            resume_mask_ = remoteMask(resume);
        }
        catch (const std::invalid_argument & e)
        {
            throw std::invalid_argument(std::format("remote.resume: {}", e.what()));
        }
        if ((resume_mask_ & estop_mask_) == estop_mask_)
        {
            throw std::invalid_argument(std::format(
                "remote.resume '{}' holds every button of remote.estop '{}', so it would only stop",
                resume,
                estop));
        }
        remote_combos_ = std::format("{} stops the robot, {} resumes", estop, resume);
        // A NaN maximum would pass every clamp, a negative one makes std::clamp undefined, and a
        // NaN threshold never trips. The velocity and angle bounds are Unitree's B2 Move and
        // Euler caps, the rest sanity bounds.
        const std::initializer_list<std::tuple<const char *, double, double, double>> ranges{
            {"velocity.vx_max_mps", limits_.vx_max_mps, 0.0, 0.6},
            {"velocity.vy_max_mps", limits_.vy_max_mps, 0.0, 0.4},
            {"velocity.vyaw_max_rps", limits_.vyaw_max_rps, 0.0, 0.8},
            {"velocity.vx_zero_below_mps", limits_.vx_zero_below_mps, 0.0, 0.1},
            {"velocity.vyaw_zero_below_rps", limits_.vyaw_zero_below_rps, 0.0, 0.2},
            {"velocity.vx_min_mps", limits_.vx_min_mps, 0.0, limits_.vx_max_mps},
            {"velocity.vyaw_min_rps", limits_.vyaw_min_rps, 0.0, limits_.vyaw_max_rps},
            {"velocity.vyaw_start_rps", limits_.vyaw_start_rps, 0.0, 0.2},
            {"velocity.command_timeout_s", command_timeout_s_, 0.01, 1.0},
            {"velocity.command_timeout_wall_s", command_timeout_wall_s_, 0.01, 2.0},
            {"posture.roll_max_rad", posture_.roll_max_rad, 0.0, 0.6},
            {"posture.pitch_max_rad", posture_.pitch_max_rad, 0.0, 0.6},
            {"posture.yaw_max_rad", posture_.yaw_max_rad, 0.0, 0.6},
            {"posture.height_min_m", posture_.height_min_m, -0.2, 0.0},
            {"posture.height_max_m", posture_.height_max_m, 0.0, 0.2},
            {"posture.angle_rate_rps", posture_.angle_rate_rps, 0.01, 1.0},
            {"posture.height_rate_mps", posture_.height_rate_mps, 0.01, 0.2},
            {"posture.settle_tolerance_rad", settle_tolerance_rad_, 0.005, 0.2},
            {"posture.settle_hold_s", settle_hold_s_, 0.0, 5.0},
            {"posture.settle_timeout_s", settle_timeout_s_, 0.5, 30.0},
            {"posture.still_speed_mps", still_speed_mps_, 0.0, 0.2},
            {"posture.still_time_s", still_time_s_, 0.0, 5.0},
            {"lowstate_gap_s", lowstate_gap_s_, 0.005, 1.0},
            {"robot_state_timeout_s", robot_state_timeout_s_, 0.05, 2.0},
            {"imu_check.samples", static_cast<double>(imu_check_samples_), 1.0, 10000.0},
            {"imu_check.still_rps", imu_check_still_rps_, 0.0, 1.0},
            {"imu_check.max_axis_error_rad", imu_check_max_axis_error_rad_, 0.0, 1.6},
            {"imu_check.accel_tolerance_mps2", imu_check_accel_tolerance_mps2_, 0.0, 5.0},
            {"joint_state_rate_hz", joint_state_hz, 1.0, 500.0},
            {"sport_odom_rate_hz", sport_odom_hz, 1.0, 500.0},
            {"control_rate_hz", control_hz, 5.0, 200.0},
        };
        for (const auto & [name, value, lo, hi] : ranges)
        {
            if (const auto error = rangeError(name, value, lo, hi))
            {
                throw std::invalid_argument(*error);
            }
        }
        control_dt_s_ = 1.0 / control_hz;
        joint_state_period_s_ = 1.0 / joint_state_hz;
        sport_odom_period_s_ = 1.0 / sport_odom_hz;

        // Unitree's request topic is reliable, like the SDK's client.
        request_pub_ =
            create_publisher<unitree_api::msg::Request>("/api/sport/request", rclcpp::QoS(10));
        response_sub_ = create_subscription<unitree_api::msg::Response>(
            "/api/sport/response",
            rclcpp::QoS(10),
            [this](const unitree_api::msg::Response::ConstSharedPtr & msg) { onResponse(*msg); });
        mode_request_pub_ = create_publisher<unitree_api::msg::Request>(
            "/api/motion_switcher/request", rclcpp::QoS(10));
        mode_response_sub_ = create_subscription<unitree_api::msg::Response>(
            "/api/motion_switcher/response",
            rclcpp::QoS(10),
            [this](const unitree_api::msg::Response::ConstSharedPtr & msg) {
                onModeResponse(*msg);
            });
        low_sub_ = create_subscription<unitree_go::msg::LowState>(
            "/lowstate",
            rclcpp::SensorDataQoS(),
            [this](const unitree_go::msg::LowState::ConstSharedPtr & msg) { onLowState(*msg); });
        sport_sub_ = create_subscription<unitree_go::msg::SportModeState>(
            "/sportmodestate",
            rclcpp::SensorDataQoS(),
            [this](const unitree_go::msg::SportModeState::ConstSharedPtr & msg) {
                onSportState(*msg);
            });
        // Depth 1: after a stalled link, a burst of queued old commands must not count as fresh.
        cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel",
            rclcpp::QoS(1),
            [this](const geometry_msgs::msg::Twist::ConstSharedPtr & msg) { onCommand(*msg); });
        // Unitree's remote, read here so its e-stop works whenever the adapter runs, whatever
        // else drives the robot. The B2 fills LowState's remote packet in every controller but
        // publishes /wirelesscontroller only in its ai one; the simulator publishes only the
        // latter. Once LowState carries the remote, this topic is ignored, so two sources at
        // different delays never mix (a late resume after an e-stop).
        remote_sub_ = create_subscription<unitree_go::msg::WirelessController>(
            "/wirelesscontroller",
            rclcpp::SensorDataQoS(),
            [this](const unitree_go::msg::WirelessController::ConstSharedPtr & msg) {
                if (!remote_in_lowstate_)
                {
                    onRemote(msg->keys, "/wirelesscontroller");
                }
            });
        // Reliable and deep: FAST-LIO's IMU subscription is reliable, samples come in bursts.
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu", rclcpp::QoS(400));
        joint_pub_ =
            create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::QoS(10));
        sport_odom_pub_ =
            create_publisher<nav_msgs::msg::Odometry>("~/sport_odom", rclcpp::QoS(10));
        state_pub_ =
            create_publisher<std_msgs::msg::String>("~/state", rclcpp::QoS(1).transient_local());

        posture_server_ = rclcpp_action::create_server<SetPosture>(
            this,
            "~/set_posture",
            [this](
                const rclcpp_action::GoalUUID &,
                const std::shared_ptr<const SetPosture::Goal> & goal) {
                return onPostureGoal(*goal);
            },
            [](const std::shared_ptr<GoalHandle> &) {
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this](const std::shared_ptr<GoalHandle> & goal) { onPostureAccepted(goal); });
        stand_up_srv_ = create_service<std_srvs::srv::Trigger>(
            "~/stand_up",
            [this](
                const std_srvs::srv::Trigger::Request::SharedPtr & /*request*/,
                const std_srvs::srv::Trigger::Response::SharedPtr & res) {
                if (stopped_)
                {
                    res->success = false;
                    res->message = kStoppedRefusal;
                    return;
                }
                if (walking_ || base_speed_mps_ > still_speed_mps_)
                {
                    res->success = false;
                    res->message = "Refused: the robot is moving";
                    return;
                }
                if (!mode_ok_)
                {
                    res->success = false;
                    res->message = notRunning();
                    return;
                }
                send(SportApi::kStandUp, "", false);
                res->success = true;
                res->message = "StandUp sent; the first motion command balances the robot";
            });
        stand_down_srv_ = create_service<std_srvs::srv::Trigger>(
            "~/stand_down",
            [this](
                const std_srvs::srv::Trigger::Request::SharedPtr & /*request*/,
                const std_srvs::srv::Trigger::Response::SharedPtr & res) {
                if (stopped_)
                {
                    res->success = false;
                    res->message = kStoppedRefusal;
                    return;
                }
                if (walking_ || postureHeld())
                {
                    res->success = false;
                    res->message = "Refused: stop walking and return to neutral first";
                    return;
                }
                if (!mode_ok_)
                {
                    res->success = false;
                    res->message = notRunning();
                    return;
                }
                send(SportApi::kStandDown, "", false);
                res->success = true;
                res->message = "StandDown sent";
            });
        for (const std::string name : {"normal", "ai"})
        {
            select_srvs_.push_back(create_service<std_srvs::srv::Trigger>(
                std::format("~/select_{}", name),
                [this, name](
                    const std_srvs::srv::Trigger::Request::SharedPtr & /*request*/,
                    const std_srvs::srv::Trigger::Response::SharedPtr & res) {
                    selectController(name, *res);
                }));
        }
        stop_srv_ = create_service<std_srvs::srv::Trigger>(
            "~/stop",
            [this](
                const std_srvs::srv::Trigger::Request::SharedPtr & /*request*/,
                const std_srvs::srv::Trigger::Response::SharedPtr & res) {
                stopMotion();
                res->success = true;
                res->message = "Stopped until ~/resume; any posture returns to neutral";
            });
        resume_srv_ = create_service<std_srvs::srv::Trigger>(
            "~/resume",
            [this](
                const std_srvs::srv::Trigger::Request::SharedPtr & /*request*/,
                const std_srvs::srv::Trigger::Response::SharedPtr & res) {
                resumeMotion();
                res->success = true;
                res->message = "Resumed: velocity and posture commands are obeyed again";
            });

        control_timer_ = create_wall_timer(
            std::chrono::duration<double>(control_dt_s_), [this] { onControl(); });
        if (!motion_mode_.empty())
        {
            mode_ok_ = false;
            mode_timer_ = create_wall_timer(
                std::chrono::duration<double>(kCheckModePeriodS), [this] { checkMode(); });
        }
        publishState("waiting for /sportmodestate");
        // Ctrl-C, SIGTERM or a callback that threw: the B2 keeps executing its last Move, so
        // StopMove goes out while the context can still publish. Registered last: nothing after
        // it can throw and leave the callback holding a half-built node.
        shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
            [this] { stopForShutdown(); });
    }

    ~Adapter() override
    {
        get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
    }

    Adapter(const Adapter &) = delete;
    Adapter & operator=(const Adapter &) = delete;
    Adapter(Adapter &&) = delete;
    Adapter & operator=(Adapter &&) = delete;

    /**
     * @brief Sends StopMove and blocks every later request but StopMove.
     * @details Safe from any thread (the shutdown runs on rclcpp's signal thread); sends it twice
     *          (it is idempotent and the request has no reply) and blocks for kShutdownFlushMs so
     *          DDS sends it before the process exits.
     */
    void stopForShutdown()
    {
        {
            const std::scoped_lock lock(send_mutex_);
            stopping_ = true;
        }
        send(SportApi::kStopMove, "", true);
        send(SportApi::kStopMove, "", true);
        std::this_thread::sleep_for(std::chrono::milliseconds(kShutdownFlushMs));
    }

private:
    /// Stops the robot at once (StopMove) and obeys no velocity or posture command until
    /// resumeMotion(); a held posture returns to neutral.
    void stopMotion()
    {
        stopped_ = true;
        have_command_ = false;
        sendStop();
        walking_ = false;
        target_ = Attitude{};
        abortPosture("stopped: returning to neutral");
        publishState("stopped");
    }

    /// Ends the running posture goal with @p message; the ramp to neutral is the caller's.
    void abortPosture(const std::string & message)
    {
        if (!posture_goal_)
        {
            return;
        }
        auto result = std::make_shared<SetPosture::Result>();
        result->message = message;
        posture_goal_->abort(result);
        posture_goal_.reset();
    }

    /// A fresh StopMove, with its refusals counted from zero.
    void sendStop()
    {
        stop_retries_ = 0;
        send(SportApi::kStopMove, "", false);
    }

    void resumeMotion()
    {
        stopped_ = false;
        // Only a command sent after the resume moves the robot.
        have_command_ = false;
        publishState(postureHeld() ? "posture" : "standing");
    }

    // The e-stop combination wins over the resume one while both are held.
    void onRemote(std::uint16_t keys, std::string_view source)
    {
        if (!remote_seen_)
        {
            remote_seen_ = true;
            RCLCPP_INFO(
                get_logger(),
                "Remote seen on %.*s: %s",
                static_cast<int>(source.size()),
                source.data(),
                remote_combos_.c_str());
        }
        if (comboWentDown(remote_keys_, keys, estop_mask_))
        {
            RCLCPP_WARN(
                get_logger(),
                "E-stop on the remote: stopped (%s, or ~/resume)",
                remote_combos_.c_str());
            stopMotion();
        }
        else if (
            stopped_ && (keys & estop_mask_) != estop_mask_
            && comboWentDown(remote_keys_, keys, resume_mask_))
        {
            RCLCPP_WARN(get_logger(), "Resumed on the remote");
            resumeMotion();
        }
        remote_keys_ = keys;
    }

    void onCommand(const geometry_msgs::msg::Twist & msg)
    {
        command_ = Velocity{msg.linear.x, msg.linear.y, msg.angular.z};
        command_stamp_ = now();
        command_wall_stamp_ = steady_clock_.now();
        have_command_ = true;
    }

    // Fresh on both clocks: the ROS clock follows the simulator, the steady one still runs when
    // the ROS clock is frozen or never started (use_sim_time without /clock).
    bool commandFresh(const rclcpp::Time & t)
    {
        return have_command_ && !stopped_ && (t - command_stamp_).seconds() <= command_timeout_s_
               && (steady_clock_.now() - command_wall_stamp_).seconds() <= command_timeout_wall_s_;
    }

    void onResponse(const unitree_api::msg::Response & msg)
    {
        std::int64_t api = 0;
        {
            const std::scoped_lock lock(send_mutex_);
            const auto it = pending_.find(msg.header.identity.id);
            if (it == pending_.end())
            {
                return;
            }
            api = it->second;
            pending_.erase(it);
        }
        const std::int32_t code = msg.header.status.code;
        if (code != 0)
        {
            RCLCPP_WARN(
                get_logger(),
                "Sport API %ld answered %d (0 is success, -1 refused in this mode)",
                static_cast<long>(api),
                code);
        }
        if (api == static_cast<std::int64_t>(SportApi::kStopMove))
        {
            onStopResponse(code);
        }
        if (code == kApiNotImplemented)
        {
            onApiNotImplemented(api);
        }
    }

    /// A refused StopMove is the one refusal that matters: it is sent again, a few times.
    void onStopResponse(std::int32_t code)
    {
        if (code == 0)
        {
            stop_retries_ = 0;
            return;
        }
        RCLCPP_ERROR(get_logger(), "StopMove answered %d: the robot may still be moving", code);
        if (stopNeedsRetry(code, stop_retries_))
        {
            ++stop_retries_;
            send(SportApi::kStopMove, "", false);
        }
    }

    /// A posture call the robot's controller lacks: the posture ends at once, not at the settle
    /// timeout, and later goals are refused with the reason.
    void onApiNotImplemented(std::int64_t api)
    {
        if (api == static_cast<std::int64_t>(SportApi::kBodyHeight))
        {
            if (!height_unsupported_)
            {
                RCLCPP_WARN(
                    get_logger(),
                    "The '%s' controller has no BodyHeight: postures keep the standing height",
                    motion_mode_.c_str());
            }
            height_unsupported_ = true;
            target_.height_offset_m = 0.0;
            commanded_.height_offset_m = 0.0;
            return;
        }
        if (api != static_cast<std::int64_t>(posture_api_.euler)
            && api != static_cast<std::int64_t>(SportApi::kPose)
            && api != static_cast<std::int64_t>(SportApi::kSwitchEulerMode))
        {
            return;
        }
        if (!euler_unsupported_)
        {
            RCLCPP_ERROR(
                get_logger(),
                "The '%s' controller does not implement sport API %ld: no postures on this robot",
                motion_mode_.c_str(),
                static_cast<long>(api));
        }
        euler_unsupported_ = true;
        pose_mode_on_ = false;
        // The robot never tilted: nothing is held.
        target_ = Attitude{};
        commanded_ = Attitude{};
        abortPosture(
            std::format("the '{}' controller does not implement sport API {}", motion_mode_, api));
    }

    void checkMode()
    {
        unitree_api::msg::Request req;
        req.header.identity.id = mode_request_id_++;
        req.header.identity.api_id = kCheckModeApi;
        mode_request_pub_->publish(req);
    }

    /// StopMove once and a posture goal's end when LowState or SportModeState stops arriving:
    /// the mode, the speed and the remote's e-stop all come from them.
    [[nodiscard]] bool robotStateLost()
    {
        const rclcpp::Time wall = steady_clock_.now();
        const bool lost = !have_imu_
                          || isStale((wall - last_lowstate_wall_).seconds(), robot_state_timeout_s_)
                          || isStale((wall - last_sport_wall_).seconds(), robot_state_timeout_s_);
        if (lost)
        {
            RCLCPP_ERROR_THROTTLE(
                get_logger(),
                steady_clock_,
                5000,
                "No fresh LowState and SportModeState for %.0f ms: motion stopped, and the "
                "remote's e-stop cannot be seen",
                robot_state_timeout_s_ * 1000.0);
            if (!state_lost_)
            {
                state_lost_ = true;
                haltWalking();
                abortPosture("robot state lost");
                target_ = Attitude{};
            }
        }
        else if (state_lost_)
        {
            state_lost_ = false;
            RCLCPP_INFO(get_logger(), "Robot state is back");
        }
        return lost;
    }

    /// StopMove when a Move is running (the watchdog's action).
    void haltWalking()
    {
        if (walking_)
        {
            sendStop();
            walking_ = false;
            publishState("standing");
        }
    }

    /// BalanceStand from joint lock, at most once per kBalanceRetryS.
    void balanceStandIfDue(const rclcpp::Time & t)
    {
        if ((t - last_balance_).seconds() >= kBalanceRetryS)
        {
            send(SportApi::kBalanceStand, "", false);
            last_balance_ = t;
        }
    }

    /// Selects a controller with the motion switcher, only while the robot lies on the ground (a
    /// switch makes a standing robot squat); commands wait until CheckMode reports it.
    void selectController(const std::string & name, std_srvs::srv::Trigger::Response & res)
    {
        if (motion_mode_.empty())
        {
            res.success = false;
            res.message = "Refused: no motion switcher (motion_mode is empty, as in the simulator)";
            return;
        }
        if (stopped_)
        {
            res.success = false;
            res.message = kStoppedRefusal;
            return;
        }
        if (!have_sport_ || !modeAllowsControllerSwitch(sport_mode_))
        {
            res.success = false;
            res.message = std::format(
                "Refused: lay the robot down first (sport mode {}); a switch makes a standing "
                "robot squat",
                static_cast<unsigned>(sport_mode_));
            return;
        }
        unitree_api::msg::Request req;
        req.header.identity.id = mode_request_id_++;
        req.header.identity.api_id = kSelectModeApi;
        req.parameter = std::format(R"({{"name":"{}"}})", name);
        mode_request_pub_->publish(req);
        mode_ok_ = false;
        motion_mode_ = name;
        posture_api_ = postureApiFor(name);
        euler_unsupported_ = false;
        height_unsupported_ = false;
        pose_mode_on_ = false;
        RCLCPP_WARN(
            get_logger(),
            "Selected the '%s' controller: only StopMove goes out until the robot reports it",
            name.c_str());
        res.success = true;
        res.message = std::format(
            "SelectMode '{}' sent; stand the robot up once it reports the controller", name);
    }

    static constexpr const char * kStoppedRefusal = "Refused: stopped; call ~/resume";

    [[nodiscard]] std::string notRunning() const
    {
        return std::format(
            "Refused: the robot does not run the '{}' controller (yet)", motion_mode_);
    }

    void onModeResponse(const unitree_api::msg::Response & msg)
    {
        if (msg.header.identity.api_id == kSelectModeApi)
        {
            RCLCPP_INFO(get_logger(), "SelectMode answered %d", msg.header.status.code);
            return;
        }
        if (msg.header.identity.api_id != kCheckModeApi)
        {
            return;
        }
        const auto name = motionModeName(msg.data);
        if (msg.header.status.code == 0 && name == motion_mode_)
        {
            if (!mode_ok_.exchange(true))
            {
                RCLCPP_INFO(
                    get_logger(), "The robot runs the '%s' controller", motion_mode_.c_str());
            }
            return;
        }
        if (mode_ok_.exchange(false))
        {
            // Switched under us (the robot squats): nothing of ours may follow, and the new
            // controller is not in pose mode.
            sendStop();
            pose_mode_on_ = false;
        }
        RCLCPP_ERROR_THROTTLE(
            get_logger(),
            steady_clock_,
            10000,
            "The robot's motion mode is '%s' (status %d), not '%s': only StopMove goes out until "
            "it is; ~/select_normal or ~/select_ai switches it while the robot lies down",
            name.value_or("?").c_str(),
            msg.header.status.code,
            motion_mode_.c_str());
    }

    void onLowState(const unitree_go::msg::LowState & msg)
    {
        const rclcpp::Time stamp = now();
        // LowState is the only IMU: a gap starves FAST-LIO's propagation and the posture check.
        if (have_imu_ && (stamp - last_lowstate_).seconds() > lowstate_gap_s_)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                steady_clock_,
                5000,
                "LowState gap of %.0f ms (limit %.0f ms): IMU samples lost on the way from the "
                "robot",
                (stamp - last_lowstate_).seconds() * 1000.0,
                lowstate_gap_s_ * 1000.0);
        }
        last_lowstate_ = stamp;
        last_lowstate_wall_ = steady_clock_.now();
        if (const auto keys = remoteKeys(msg.wireless_remote))
        {
            remote_in_lowstate_ = true;
            onRemote(*keys, "LowState");
        }
        // LowState has no header: stamped on receipt, on the clock the lidar driver uses.
        auto imu = std::make_unique<sensor_msgs::msg::Imu>();
        imu->header.stamp = stamp;
        imu->header.frame_id = imu_frame_id_;
        const auto & s = msg.imu_state;
        imu->orientation.w = s.quaternion[0];
        imu->orientation.x = s.quaternion[1];
        imu->orientation.y = s.quaternion[2];
        imu->orientation.z = s.quaternion[3];
        imu->angular_velocity.x = s.gyroscope[0];
        imu->angular_velocity.y = s.gyroscope[1];
        imu->angular_velocity.z = s.gyroscope[2];
        imu->linear_acceleration.x = s.accelerometer[0];
        imu->linear_acceleration.y = s.accelerometer[1];
        imu->linear_acceleration.z = s.accelerometer[2];
        for (const std::size_t i : {0U, 4U, 8U})
        {
            imu->orientation_covariance[i] = kImuAngleCovariance;
            imu->angular_velocity_covariance[i] = kImuAngleCovariance;
            imu->linear_acceleration_covariance[i] = kImuAccelCovariance;
        }
        imu_pub_->publish(std::move(imu));
        measured_.roll_rad = s.rpy[0];
        measured_.pitch_rad = s.rpy[1];
        have_imu_ = true;
        checkImuOnce(s.quaternion, s.gyroscope, s.accelerometer);

        if ((stamp - last_joint_state_).seconds() < joint_state_period_s_)
        {
            return;
        }
        last_joint_state_ = stamp;
        sensor_msgs::msg::JointState joints;
        joints.header.stamp = stamp;
        joints.name.reserve(kJointNames.size());
        joints.position.reserve(kJointNames.size());
        joints.velocity.reserve(kJointNames.size());
        joints.effort.reserve(kJointNames.size());
        for (std::size_t i = 0; i < kJointNames.size(); ++i)
        {
            joints.name.emplace_back(kJointNames[i]);
            joints.position.push_back(msg.motor_state[i].q);
            joints.velocity.push_back(msg.motor_state[i].dq);
            joints.effort.push_back(msg.motor_state[i].tau_est);
        }
        joint_pub_->publish(joints);
    }

    void onSportState(const unitree_go::msg::SportModeState & msg)
    {
        const rclcpp::Time stamp = now();
        last_sport_wall_ = steady_clock_.now();
        if (!have_sport_ || msg.mode != sport_mode_)
        {
            RCLCPP_INFO(get_logger(), "Sport mode %u", static_cast<unsigned>(msg.mode));
        }
        if (!have_sport_)
        {
            publishState(stopped_ ? "stopped" : "standing");
        }
        sport_mode_ = msg.mode;
        have_sport_ = true;
        base_speed_mps_ = std::hypot(msg.velocity[0], msg.velocity[1]);
        if (base_speed_mps_ > still_speed_mps_)
        {
            last_motion_ = stamp;
        }
        if ((stamp - last_sport_odom_).seconds() < sport_odom_period_s_)
        {
            return;
        }
        last_sport_odom_ = stamp;
        // Leg odometry: position and velocity in the sport frame, the trunk's attitude.
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = "sport_odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = msg.position[0];
        odom.pose.pose.position.y = msg.position[1];
        odom.pose.pose.position.z = msg.position[2];
        const auto & q = msg.imu_state.quaternion;
        odom.pose.pose.orientation.w = q[0];
        odom.pose.pose.orientation.x = q[1];
        odom.pose.pose.orientation.y = q[2];
        odom.pose.pose.orientation.z = q[3];
        // nav_msgs carries the twist in the child frame: rotate the world-frame velocity by yaw.
        const double yaw =
            std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
        odom.twist.twist.linear.x =
            (std::cos(yaw) * msg.velocity[0]) + (std::sin(yaw) * msg.velocity[1]);
        odom.twist.twist.linear.y =
            (-std::sin(yaw) * msg.velocity[0]) + (std::cos(yaw) * msg.velocity[1]);
        odom.twist.twist.angular.z = msg.yaw_speed;
        sport_odom_pub_->publish(odom);
    }

    rclcpp_action::GoalResponse onPostureGoal(const SetPosture::Goal & goal)
    {
        if (posture_goal_)
        {
            RCLCPP_WARN(get_logger(), "Posture refused: another posture is in progress");
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (!have_sport_ || !have_imu_)
        {
            RCLCPP_WARN(get_logger(), "Posture refused: no robot state yet");
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (!mode_ok_)
        {
            RCLCPP_WARN(get_logger(), "Posture %s", notRunning().c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (euler_unsupported_)
        {
            RCLCPP_WARN(
                get_logger(),
                "Posture refused: the '%s' controller has no attitude API (it answered %d)",
                motion_mode_.c_str(),
                kApiNotImplemented);
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (stopped_)
        {
            RCLCPP_WARN(get_logger(), "Posture %s", kStoppedRefusal);
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (!goal.preset.empty() && !presets_.contains(goal.preset))
        {
            RCLCPP_WARN(get_logger(), "Posture refused: no preset '%s'", goal.preset.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
        // Back to neutral needs no standstill but walking: right after a posture settles, the
        // trunk's own tilt reads as motion for about 0.5 s.
        const bool to_neutral = sameAttitude(goalAttitude(goal), Attitude{});
        if (walking_
            || (!to_neutral
                && (base_speed_mps_ > still_speed_mps_
                    || (now() - last_motion_).seconds() < still_time_s_)))
        {
            RCLCPP_WARN(get_logger(), "Posture refused: the robot is not standing still");
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (!modeAcceptsPosture(sport_mode_) && !modeAllowsBalanceStand(sport_mode_))
        {
            RCLCPP_WARN(
                get_logger(),
                "Posture refused: sport mode %u (lying, damped or recovering); call ~/stand_up "
                "first",
                static_cast<unsigned>(sport_mode_));
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    /// The goal's attitude: its preset's, or its own values without one.
    [[nodiscard]] Attitude goalAttitude(const SetPosture::Goal & g) const
    {
        return g.preset.empty() ? Attitude{g.roll_rad, g.pitch_rad, g.yaw_rad, g.height_offset_m}
                                : presets_.at(g.preset);
    }

    void onPostureAccepted(const std::shared_ptr<GoalHandle> & goal)
    {
        const Attitude wanted = goalAttitude(*goal->get_goal());
        // The stance: what the IMU reads with nothing commanded (on a slope, not level).
        if (!postureHeld())
        {
            stance_ = measured_;
        }
        target_ = clampAttitude(wanted, posture_);
        if (height_unsupported_)
        {
            target_.height_offset_m = 0.0;
        }
        clamped_ = !sameAttitude(wanted, target_);
        posture_goal_ = goal;
        posture_start_ = now();
        settled_since_.reset();
        RCLCPP_INFO(
            get_logger(),
            "Posture: roll %.3f, pitch %.3f, yaw %.3f rad, height %+.3f m",
            target_.roll_rad,
            target_.pitch_rad,
            target_.yaw_rad,
            target_.height_offset_m);
    }

    bool postureHeld() const
    {
        return !sameAttitude(commanded_, Attitude{});
    }

    void onControl()
    {
        if (!have_sport_)
        {
            return;
        }
        const rclcpp::Time t = now();
        if (rosClockStalled(get_clock()->ros_time_is_active(), t.nanoseconds()))
        {
            // Every ROS-time check (watchdog, settle, standing still) is frozen without a clock,
            // so a Move already running is stopped here.
            haltWalking();
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                steady_clock_,
                5000,
                "Motion refused: use_sim_time is set but no /clock arrived (on the robot, "
                "launch with sim:=false)");
            return;
        }
        if (robotStateLost())
        {
            return;
        }
        if (posture_goal_ || postureHeld() || !sameAttitude(target_, commanded_))
        {
            stepPosture(t);
            refuseMotion(t);
            return;
        }
        const bool fresh = commandFresh(t);
        vx_lift_armed_ = fresh ? vxLiftArmed(vx_lift_armed_, command_.vx_mps, limits_) : true;
        vyaw_lift_armed_ =
            fresh ? vyawLiftArmed(vyaw_lift_armed_, command_.vyaw_rps, limits_) : true;
        const Velocity v =
            fresh ? limitVelocity(command_, limits_, vx_lift_armed_, vyaw_lift_armed_) : Velocity{};
        if (stopped_ && have_command_ && !isZero(limitVelocity(command_, limits_)))
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), steady_clock_, 2000, "Velocity refused: stopped; call ~/resume");
        }
        if (!isZero(v))
        {
            if (!modeAcceptsMove(sport_mode_))
            {
                // StandUp leaves the joints locked; BalanceStand lets the robot walk.
                if (modeAllowsBalanceStand(sport_mode_))
                {
                    balanceStandIfDue(t);
                }
                else
                {
                    RCLCPP_WARN_THROTTLE(
                        get_logger(),
                        steady_clock_,
                        2000,
                        "Velocity refused: sport mode %u takes no Move (balance stand 1 and "
                        "locomotion 3 do; lying or damped needs ~/stand_up)",
                        static_cast<unsigned>(sport_mode_));
                }
                return;
            }
            if (send(SportApi::kMove, moveParameter(v), true))
            {
                if (!walking_)
                {
                    publishState("walking");
                }
                walking_ = true;
                last_motion_ = t;
            }
            else
            {
                RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    steady_clock_,
                    2000,
                    "Velocity not sent: waiting for the '%s' controller",
                    motion_mode_.c_str());
            }
        }
        else
        {
            // The watchdog: no fresh command, or a zero one, stops the robot at once.
            haltWalking();
        }
    }

    void checkImuOnce(
        const std::array<float, 4> & quat_wxyz,
        const std::array<float, 3> & gyro,
        const std::array<float, 3> & accel)
    {
        if (imu_checked_ || std::hypot(gyro[0], gyro[1], gyro[2]) > imu_check_still_rps_)
        {
            return;
        }
        for (std::size_t i = 0; i < 3; ++i)
        {
            imu_accel_sum_[i] += accel[i];
        }
        if (++imu_check_count_ < imu_check_samples_)
        {
            return;
        }
        imu_checked_ = true;
        std::array<float, 3> mean{};
        for (std::size_t i = 0; i < 3; ++i)
        {
            mean[i] = static_cast<float>(imu_accel_sum_[i] / imu_check_count_);
        }
        const ImuCheck check = checkImu(quat_wxyz, mean);
        if (check.axis_error_rad > imu_check_max_axis_error_rad_
            || std::abs(check.accel_norm_mps2 - 9.81) > imu_check_accel_tolerance_mps2_)
        {
            RCLCPP_ERROR(
                get_logger(),
                "IMU check failed: the accelerometer is %.1f deg off the up axis the quaternion "
                "gives, at %.2f m/s^2 (9.81 expected). Check LowState's quaternion order (w, x, y, "
                "z), its axes and the accelerometer's units before trusting FAST-LIO.",
                check.axis_error_rad * 180.0 / std::numbers::pi,
                check.accel_norm_mps2);
            return;
        }
        RCLCPP_INFO(
            get_logger(),
            "IMU check passed: accelerometer %.1f deg off the quaternion's up axis, %.2f m/s^2",
            check.axis_error_rad * 180.0 / std::numbers::pi,
            check.accel_norm_mps2);
    }

    void refuseMotion(const rclcpp::Time & t)
    {
        if (commandFresh(t) && !isZero(limitVelocity(command_, limits_)))
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                steady_clock_,
                2000,
                "Velocity refused: a posture is held; return to neutral first");
        }
    }

    /// Ramps the commanded attitude one step toward the target, or asks for the balance stand
    /// the ramp needs.
    void rampPosture(const rclcpp::Time & t)
    {
        // Euler and BodyHeight act only in balance stand: StandUp leaves the joints locked, so
        // the ramp waits for BalanceStand (the goal's settle timeout still runs).
        if (modeAcceptsPosture(sport_mode_))
        {
            const Attitude next = stepToward(commanded_, target_, posture_, control_dt_s_);
            const bool tilt = std::abs(next.roll_rad - commanded_.roll_rad) > 0.0
                              || std::abs(next.pitch_rad - commanded_.pitch_rad) > 0.0
                              || std::abs(next.yaw_rad - commanded_.yaw_rad) > 0.0;
            const bool lift = std::abs(next.height_offset_m - commanded_.height_offset_m) > 0.0;
            // The normal controller tilts only in its pose mode, and there its sticks set the
            // attitude (released, they bring it back level) unless Euler mode is on.
            bool sent = true;
            if (posture_api_.pose_mode && !pose_mode_on_ && (tilt || lift))
            {
                pose_mode_on_ = send(SportApi::kPose, flagParameter(true), false)
                                && send(SportApi::kSwitchEulerMode, flagParameter(true), false);
                sent = pose_mode_on_;
            }
            if (sent && tilt)
            {
                sent = send(posture_api_.euler, eulerParameter(next), false);
            }
            if (sent && lift && !height_unsupported_)
            {
                sent =
                    send(SportApi::kBodyHeight, bodyHeightParameter(next.height_offset_m), false);
            }
            if (!sent)
            {
                // The ramp does not advance past what the robot was told.
                RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    steady_clock_,
                    2000,
                    "Posture not sent: waiting for the '%s' controller",
                    motion_mode_.c_str());
                return;
            }
            commanded_ = next;
            if (pose_mode_on_ && sameAttitude(commanded_, Attitude{})
                && sameAttitude(target_, Attitude{}))
            {
                leavePoseMode();
            }
        }
        else if (modeAllowsBalanceStand(sport_mode_))
        {
            balanceStandIfDue(t);
        }
    }

    /// Back to the balance stand once the ramp is level again, in the reverse order of entering.
    /// No BalanceStand after it: Pose(false) already returns the B2 to its balance stand, and the
    /// normal controller refuses a BalanceStand then.
    void leavePoseMode()
    {
        send(SportApi::kSwitchEulerMode, flagParameter(false), false);
        send(SportApi::kPose, flagParameter(false), false);
        pose_mode_on_ = false;
    }

    void stepPosture(const rclcpp::Time & t)
    {
        if (posture_goal_ && posture_goal_->is_canceling())
        {
            target_ = Attitude{};
        }
        rampPosture(t);
        if (stopped_)
        {
            publishState("stopped");
        }
        else
        {
            publishState(postureHeld() ? "posture" : "standing");
        }
        if (!posture_goal_)
        {
            return;
        }

        const Attitude relative{
            measured_.roll_rad - stance_.roll_rad,
            measured_.pitch_rad - stance_.pitch_rad,
            0.0,
            0.0};
        const double error = attitudeError(relative, target_);
        auto feedback = std::make_shared<SetPosture::Feedback>();
        feedback->attitude_error_rad = static_cast<float>(error);
        posture_goal_->publish_feedback(feedback);

        auto result = std::make_shared<SetPosture::Result>();
        result->roll_rad = static_cast<float>(relative.roll_rad);
        result->pitch_rad = static_cast<float>(relative.pitch_rad);
        if (sameAttitude(commanded_, target_) && error <= settle_tolerance_rad_)
        {
            if (!settled_since_)
            {
                settled_since_ = t;
            }
            if ((t - *settled_since_).seconds() >= settle_hold_s_)
            {
                result->settled = true;
                result->message =
                    clamped_ ? "settled (the goal was clamped to the posture limits)" : "settled";
                if (posture_goal_->is_canceling())
                {
                    posture_goal_->canceled(result);
                }
                else
                {
                    posture_goal_->succeed(result);
                }
                posture_goal_.reset();
            }
            return;
        }
        settled_since_.reset();
        if ((t - posture_start_).seconds() > settle_timeout_s_)
        {
            result->settled = false;
            result->message = std::format(
                "did not settle within {:g} s; attitude error {:.3f} rad",
                settle_timeout_s_,
                error);
            posture_goal_->abort(result);
            posture_goal_.reset();
            // Ramp back rather than hold an unsettled tilt, under which velocity is refused.
            target_ = Attitude{};
        }
    }

    /// Publishes a sport request unless the gate refuses it (requestAllowed()).
    /// @return Whether it went out; a caller advances its own state only then.
    bool send(SportApi api, const std::string & parameter, bool noreply)
    {
        const std::scoped_lock lock(send_mutex_);
        if (!requestAllowed(api, RequestGate{stopping_, mode_ok_, stopped_}))
        {
            return false;
        }
        unitree_api::msg::Request req;
        req.header.identity.id = next_id_++;
        req.header.identity.api_id = static_cast<std::int64_t>(api);
        req.header.policy.noreply = noreply;
        req.parameter = parameter;
        if (!noreply)
        {
            pending_[req.header.identity.id] = req.header.identity.api_id;
            if (pending_.size() > kMaxPendingRequests)
            {
                pending_.erase(pending_.begin());
            }
        }
        request_pub_->publish(req);
        return true;
    }

    void publishState(const std::string & state)
    {
        if (state == last_state_)
        {
            return;
        }
        last_state_ = state;
        std_msgs::msg::String msg;
        msg.data = state;
        state_pub_->publish(msg);
    }

    VelocityLimits limits_;
    PostureLimits posture_;
    std::map<std::string, Attitude> presets_;
    double command_timeout_s_ = 0.25;
    double command_timeout_wall_s_ = 0.5;
    double control_dt_s_ = 0.05;
    double settle_tolerance_rad_ = 0.05;
    double settle_hold_s_ = 0.3;
    double settle_timeout_s_ = 5.0;
    double still_speed_mps_ = 0.05;
    double still_time_s_ = 0.5;
    double joint_state_period_s_ = 0.02;
    double sport_odom_period_s_ = 0.02;
    std::string imu_frame_id_;
    /// The controller the robot must run (CheckMode's name); empty: no check (the simulator).
    std::string motion_mode_;
    /// Whether the robot runs motion_mode_; read by send() on the shutdown thread too.
    std::atomic<bool> mode_ok_{true};
    std::int64_t mode_request_id_ = 1;

    Velocity command_;
    rclcpp::Time command_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time command_wall_stamp_{0, 0, RCL_STEADY_TIME};
    bool have_command_ = false;
    /// Set by ~/stop or the remote's e-stop, cleared by ~/resume or the remote's resume: no
    /// velocity or posture command is obeyed, and no stand up or down, meanwhile. Read by send()
    /// on the shutdown thread too.
    std::atomic<bool> stopped_{false};
    int stop_retries_ = 0;
    /// The last posture goal was beyond the posture limits and was clamped.
    bool clamped_ = false;
    /// The remote's combinations (remote.estop, remote.resume): their keys-word masks, and
    /// what they do in words for the log.
    std::uint16_t estop_mask_ = 0;
    std::uint16_t resume_mask_ = 0;
    std::string remote_combos_;
    /// The remote's buttons at its last message.
    std::uint16_t remote_keys_ = 0;
    bool remote_seen_ = false;
    bool remote_in_lowstate_ = false;
    /// The posture calls of the controller in motion_mode_.
    PostureApi posture_api_;
    /// The normal controller's pose mode, entered for a posture and left once level again.
    bool pose_mode_on_ = false;
    /// The controller answered a posture call with kApiNotImplemented.
    bool euler_unsupported_ = false;
    bool height_unsupported_ = false;
    /// Whether a forward command in the gait's deadband is raised (vxLiftArmed()).
    bool vx_lift_armed_ = true;
    /// Whether a small turn in place is raised to the turn's floor (vyawLiftArmed()).
    bool vyaw_lift_armed_ = true;
    bool walking_ = false;
    std::uint8_t sport_mode_ = 0;
    bool have_sport_ = false;
    bool have_imu_ = false;
    rclcpp::Time last_lowstate_{0, 0, RCL_ROS_TIME};
    double lowstate_gap_s_ = 0.05;
    double robot_state_timeout_s_ = 0.5;
    /// Steady-clock arrival of the last LowState and SportModeState.
    rclcpp::Time last_lowstate_wall_{0, 0, RCL_STEADY_TIME};
    rclcpp::Time last_sport_wall_{0, 0, RCL_STEADY_TIME};
    bool state_lost_ = false;
    // The one-time IMU check: its settings, and the still samples summed so far.
    int imu_check_samples_ = 500;
    double imu_check_still_rps_ = 0.05;
    double imu_check_max_axis_error_rad_ = 0.17;
    double imu_check_accel_tolerance_mps2_ = 1.0;
    bool imu_checked_ = false;
    int imu_check_count_ = 0;
    std::array<double, 3> imu_accel_sum_{};
    double base_speed_mps_ = 0.0;
    rclcpp::Time last_motion_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_balance_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_joint_state_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_sport_odom_{0, 0, RCL_ROS_TIME};
    /// IMU roll and pitch, radians.
    Attitude measured_;
    /// The measured attitude with no posture commanded.
    Attitude stance_;
    /// The posture last sent, and the one being ramped to.
    Attitude commanded_;
    Attitude target_;
    std::shared_ptr<GoalHandle> posture_goal_;
    rclcpp::Time posture_start_{0, 0, RCL_ROS_TIME};
    std::optional<rclcpp::Time> settled_since_;
    /// Guards next_id_, pending_, stopping_ and the request publisher: the shutdown stop runs
    /// on rclcpp's signal thread.
    std::mutex send_mutex_;
    bool stopping_ = false;
    std::int64_t next_id_ = 1;
    std::map<std::int64_t, std::int64_t> pending_;
    rclcpp::PreShutdownCallbackHandle shutdown_handle_;
    std::string last_state_;

    rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr request_pub_;
    rclcpp::Subscription<unitree_api::msg::Response>::SharedPtr response_sub_;
    rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr mode_request_pub_;
    rclcpp::Subscription<unitree_api::msg::Response>::SharedPtr mode_response_sub_;
    rclcpp::TimerBase::SharedPtr mode_timer_;
    rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr low_sub_;
    rclcpp::Subscription<unitree_go::msg::SportModeState>::SharedPtr sport_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<unitree_go::msg::WirelessController>::SharedPtr remote_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr sport_odom_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp_action::Server<SetPosture>::SharedPtr posture_server_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stand_up_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stand_down_srv_;
    std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> select_srvs_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    // The ROS clock freezes with the simulator; logs throttle on wall time.
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
};

}  // namespace sighthound_adapter

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    int code = 0;
    // Outlives rclcpp::shutdown(), whose pre-shutdown callback sends StopMove, also after a throw.
    std::shared_ptr<sighthound_adapter::Adapter> adapter;
    try
    {
        adapter = std::make_shared<sighthound_adapter::Adapter>(rclcpp::NodeOptions());
        rclcpp::spin(adapter);
    }
    catch (const std::exception & e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("adapter"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
