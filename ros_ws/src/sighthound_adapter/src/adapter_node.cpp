/**
 * @file adapter_node.cpp
 * @brief The robot adapter: the only client of the B2's sport API. Turns `cmd_vel` into Move
 *        with limits and a watchdog, holds body postures on request, and republishes the robot's
 *        state as standard messages (`/imu`, `/joint_states`, sport-mode odometry). The rules live
 *        in plain C++ (sport_logic, velocity_command, posture_ramp, ...); this is the ROS layer.
 */

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <format>
#include <memory>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sighthound_adapter/adapter_config.hpp"
#include "sighthound_adapter/imu_still_check.hpp"
#include "sighthound_adapter/posture_ramp.hpp"
#include "sighthound_adapter/remote_latch.hpp"
#include "sighthound_adapter/request_book.hpp"
#include "sighthound_adapter/robot_state.hpp"
#include "sighthound_adapter/sport_logic.hpp"
#include "sighthound_adapter/velocity_command.hpp"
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

namespace
{
/// Declares every parameter and reads it into the plain config. A missing preset throws here.
AdapterConfig readConfig(rclcpp::Node & node)
{
    AdapterConfig c;
    c.limits.vx_max_mps = node.declare_parameter<double>("velocity.vx_max_mps", 0.4);
    c.limits.vy_max_mps = node.declare_parameter<double>("velocity.vy_max_mps", 0.4);
    c.limits.vyaw_max_rps = node.declare_parameter<double>("velocity.vyaw_max_rps", 0.6);
    c.limits.vx_zero_below_mps = node.declare_parameter<double>("velocity.vx_zero_below_mps", 0.02);
    c.limits.vyaw_zero_below_rps =
        node.declare_parameter<double>("velocity.vyaw_zero_below_rps", 0.05);
    c.limits.vx_min_mps = node.declare_parameter<double>("velocity.vx_min_mps", 0.1);
    c.limits.vyaw_min_rps = node.declare_parameter<double>("velocity.vyaw_min_rps", 0.15);
    c.limits.vyaw_start_rps = node.declare_parameter<double>("velocity.vyaw_start_rps", 0.02);
    c.command_timeout_s = node.declare_parameter<double>("velocity.command_timeout_s", 0.25);
    c.command_timeout_wall_s =
        node.declare_parameter<double>("velocity.command_timeout_wall_s", 0.5);
    c.imu_check_samples = node.declare_parameter<int>("imu_check.samples", 500);
    c.imu_check_still_rps = node.declare_parameter<double>("imu_check.still_rps", 0.05);
    c.imu_check_max_axis_error_rad =
        node.declare_parameter<double>("imu_check.max_axis_error_rad", 0.17);
    c.imu_check_accel_tolerance_mps2 =
        node.declare_parameter<double>("imu_check.accel_tolerance_mps2", 1.0);
    c.lowstate_gap_s = node.declare_parameter<double>("lowstate_gap_s", 0.05);
    c.robot_state_timeout_s = node.declare_parameter<double>("robot_state_timeout_s", 0.5);
    c.posture.roll_max_rad = node.declare_parameter<double>("posture.roll_max_rad", 0.2);
    c.posture.pitch_max_rad = node.declare_parameter<double>("posture.pitch_max_rad", 0.3);
    c.posture.yaw_max_rad = node.declare_parameter<double>("posture.yaw_max_rad", 0.3);
    c.posture.height_min_m = node.declare_parameter<double>("posture.height_min_m", -0.10);
    c.posture.height_max_m = node.declare_parameter<double>("posture.height_max_m", 0.05);
    c.posture.angle_rate_rps = node.declare_parameter<double>("posture.angle_rate_rps", 0.4);
    c.posture.height_rate_mps = node.declare_parameter<double>("posture.height_rate_mps", 0.1);
    c.settle_tolerance_rad = node.declare_parameter<double>("posture.settle_tolerance_rad", 0.05);
    c.settle_hold_s = node.declare_parameter<double>("posture.settle_hold_s", 0.3);
    c.settle_timeout_s = node.declare_parameter<double>("posture.settle_timeout_s", 5.0);
    c.still_speed_mps = node.declare_parameter<double>("posture.still_speed_mps", 0.05);
    c.still_time_s = node.declare_parameter<double>("posture.still_time_s", 0.5);
    for (const std::string & name :
         node.declare_parameter<std::vector<std::string>>("posture.preset_names", {"neutral"}))
    {
        const std::string key = std::format("posture.presets.{}", name);
        const auto v = node.declare_parameter<std::vector<double>>(key, std::vector<double>{});
        if (v.size() != 4)
        {
            throw std::invalid_argument(std::format(
                "{} is missing or has {} values; it needs [roll_rad, pitch_rad, yaw_rad, "
                "height_offset_m]",
                key,
                v.size()));
        }
        c.presets[name] = Attitude{v[0], v[1], v[2], v[3]};
    }
    c.imu_frame_id = node.declare_parameter<std::string>("imu_frame_id", "imu_link");
    c.control_rate_hz = node.declare_parameter<double>("control_rate_hz", 20.0);
    c.joint_state_rate_hz = node.declare_parameter<double>("joint_state_rate_hz", 50.0);
    c.sport_odom_rate_hz = node.declare_parameter<double>("sport_odom_rate_hz", 50.0);
    c.motion_mode = node.declare_parameter<std::string>("motion_mode", "");
    c.remote_estop = node.declare_parameter<std::string>("remote.estop", "R1+R2");
    c.remote_resume = node.declare_parameter<std::string>("remote.resume", "R2+A");
    return c;
}
}  // namespace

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

    explicit Adapter(const rclcpp::NodeOptions & options)
        : rclcpp::Node("adapter", options)
        , config_(readConfig(*this))
        , combos_(parseRemoteCombos(config_.remote_estop, config_.remote_resume))
        , command_(config_.limits, config_.command_timeout_s, config_.command_timeout_wall_s)
        , remote_(combos_.estop_mask, combos_.resume_mask)
        , ramp_(config_.posture, 1.0 / config_.control_rate_hz)
        , settle_(SettleConfig{
              config_.settle_tolerance_rad, config_.settle_hold_s, config_.settle_timeout_s})
        , imu_check_(ImuStillConfig{
              config_.imu_check_samples,
              config_.imu_check_still_rps,
              config_.imu_check_max_axis_error_rad,
              config_.imu_check_accel_tolerance_mps2})
        , motion_mode_(config_.motion_mode)
    {
        ramp_.selectApi(postureApiFor(motion_mode_));
        validateRanges(config_);
        control_dt_s_ = 1.0 / config_.control_rate_hz;
        joint_state_period_s_ = 1.0 / config_.joint_state_rate_hz;
        sport_odom_period_s_ = 1.0 / config_.sport_odom_rate_hz;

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
                if (walking_ || base_speed_mps_ > config_.still_speed_mps)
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
                if (walking_ || ramp_.held())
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
        command_.clear();
        sendStop();
        walking_ = false;
        ramp_.returnToNeutral();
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
        command_.clear();
        publishState(ramp_.held() ? "posture" : "standing");
    }

    void onRemote(std::uint16_t keys, std::string_view source)
    {
        const RemoteEvent event = remote_.onKeys(keys, stopped_);
        if (event.first)
        {
            RCLCPP_INFO(
                get_logger(),
                "Remote seen on %.*s: %s",
                static_cast<int>(source.size()),
                source.data(),
                combos_.description.c_str());
        }
        if (event.action == RemoteAction::kStop)
        {
            RCLCPP_WARN(
                get_logger(),
                "E-stop on the remote: stopped (%s, or ~/resume)",
                combos_.description.c_str());
            stopMotion();
        }
        else if (event.action == RemoteAction::kResume)
        {
            RCLCPP_WARN(get_logger(), "Resumed on the remote");
            resumeMotion();
        }
    }

    void onCommand(const geometry_msgs::msg::Twist & msg)
    {
        command_.set(
            Velocity{msg.linear.x, msg.linear.y, msg.angular.z},
            now().nanoseconds(),
            steady_clock_.now().nanoseconds());
    }

    [[nodiscard]] bool commandFresh(const rclcpp::Time & t)
    {
        return command_.fresh(stopped_, t.nanoseconds(), steady_clock_.now().nanoseconds());
    }

    void onResponse(const unitree_api::msg::Response & msg)
    {
        std::int64_t api = 0;
        {
            const std::scoped_lock lock(send_mutex_);
            const auto taken = requests_.take(msg.header.identity.id);
            if (!taken)
            {
                return;
            }
            api = *taken;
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
            if (ramp_.markHeightUnsupported())
            {
                RCLCPP_WARN(
                    get_logger(),
                    "The '%s' controller has no BodyHeight: postures keep the standing height",
                    motion_mode_.c_str());
            }
            return;
        }
        if (api != static_cast<std::int64_t>(ramp_.api().euler)
            && api != static_cast<std::int64_t>(SportApi::kPose)
            && api != static_cast<std::int64_t>(SportApi::kSwitchEulerMode))
        {
            return;
        }
        // The robot never tilted: nothing is held.
        if (ramp_.markEulerUnsupported())
        {
            RCLCPP_ERROR(
                get_logger(),
                "The '%s' controller does not implement sport API %ld: no postures on this robot",
                motion_mode_.c_str(),
                static_cast<long>(api));
        }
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
        const bool lost =
            !have_imu_
            || isStale((wall - last_lowstate_wall_).seconds(), config_.robot_state_timeout_s)
            || isStale((wall - last_sport_wall_).seconds(), config_.robot_state_timeout_s);
        if (lost)
        {
            RCLCPP_ERROR_THROTTLE(
                get_logger(),
                steady_clock_,
                5000,
                "No fresh LowState and SportModeState for %.0f ms: motion stopped, and the "
                "remote's e-stop cannot be seen",
                config_.robot_state_timeout_s * 1000.0);
            if (!state_lost_)
            {
                state_lost_ = true;
                haltWalking();
                abortPosture("robot state lost");
                ramp_.returnToNeutral();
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
        ramp_.selectApi(postureApiFor(name));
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
            ramp_.forgetPoseMode();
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
        if (have_imu_ && (stamp - last_lowstate_).seconds() > config_.lowstate_gap_s)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                steady_clock_,
                5000,
                "LowState gap of %.0f ms (limit %.0f ms): IMU samples lost on the way from the "
                "robot",
                (stamp - last_lowstate_).seconds() * 1000.0,
                config_.lowstate_gap_s * 1000.0);
        }
        last_lowstate_ = stamp;
        last_lowstate_wall_ = steady_clock_.now();
        if (const auto keys = remoteKeys(msg.wireless_remote))
        {
            remote_in_lowstate_ = true;
            onRemote(*keys, "LowState");
        }
        // LowState has no header: stamped on receipt, on the clock the lidar driver uses.
        imu_pub_->publish(makeImu(msg, stamp, config_.imu_frame_id));
        const auto & s = msg.imu_state;
        measured_.roll_rad = s.rpy[0];
        measured_.pitch_rad = s.rpy[1];
        have_imu_ = true;
        checkImuOnce(s.quaternion, s.gyroscope, s.accelerometer);

        if ((stamp - last_joint_state_).seconds() < joint_state_period_s_)
        {
            return;
        }
        last_joint_state_ = stamp;
        joint_pub_->publish(makeJointState(msg, stamp));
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
        if (base_speed_mps_ > config_.still_speed_mps)
        {
            last_motion_ = stamp;
        }
        if ((stamp - last_sport_odom_).seconds() < sport_odom_period_s_)
        {
            return;
        }
        last_sport_odom_ = stamp;
        sport_odom_pub_->publish(makeSportOdometry(msg, stamp));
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
        if (ramp_.eulerUnsupported())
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
        if (!goal.preset.empty() && !config_.presets.contains(goal.preset))
        {
            RCLCPP_WARN(get_logger(), "Posture refused: no preset '%s'", goal.preset.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
        // Back to neutral needs no standstill but walking: right after a posture settles, the
        // trunk's own tilt reads as motion for about 0.5 s.
        const bool to_neutral = sameAttitude(goalAttitude(goal), Attitude{});
        if (walking_
            || (!to_neutral
                && (base_speed_mps_ > config_.still_speed_mps
                    || (now() - last_motion_).seconds() < config_.still_time_s)))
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
                                : config_.presets.at(g.preset);
    }

    void onPostureAccepted(const std::shared_ptr<GoalHandle> & goal)
    {
        const Attitude wanted = goalAttitude(*goal->get_goal());
        // The stance: what the IMU reads with nothing commanded (on a slope, not level).
        if (!ramp_.held())
        {
            stance_ = measured_;
        }
        ramp_.setTarget(wanted);
        clamped_ = !sameAttitude(wanted, ramp_.target());
        posture_goal_ = goal;
        settle_.start(now().nanoseconds());
        const Attitude & target = ramp_.target();
        RCLCPP_INFO(
            get_logger(),
            "Posture: roll %.3f, pitch %.3f, yaw %.3f rad, height %+.3f m",
            target.roll_rad,
            target.pitch_rad,
            target.yaw_rad,
            target.height_offset_m);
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
        if (posture_goal_ || ramp_.active())
        {
            stepPosture(t);
            refuseMotion(t);
            return;
        }
        const Velocity v = command_.shape(commandFresh(t));
        if (stopped_ && command_.has() && command_.wouldMove())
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
        const auto verdict = imu_check_.add(quat_wxyz, gyro, accel);
        if (!verdict)
        {
            return;
        }
        const ImuCheck & check = verdict->check;
        if (!verdict->passed)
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
        if (commandFresh(t) && command_.wouldMove())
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
        switch (ramp_.step(sport_mode_, [this](SportApi api, const std::string & parameter) {
            return send(api, parameter, false);
        }))
        {
            case RampStep::kNotSent:
                RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    steady_clock_,
                    2000,
                    "Posture not sent: waiting for the '%s' controller",
                    motion_mode_.c_str());
                break;
            case RampStep::kNeedsBalanceStand:
                balanceStandIfDue(t);
                break;
            case RampStep::kAdvanced:
            case RampStep::kIdle:
                break;
        }
    }

    void stepPosture(const rclcpp::Time & t)
    {
        if (posture_goal_ && posture_goal_->is_canceling())
        {
            ramp_.returnToNeutral();
        }
        rampPosture(t);
        if (stopped_)
        {
            publishState("stopped");
        }
        else
        {
            publishState(ramp_.held() ? "posture" : "standing");
        }
        if (!posture_goal_)
        {
            return;
        }

        const SettleStatus status = settle_.evaluate(
            t.nanoseconds(), ramp_.commanded(), ramp_.target(), measured_, stance_);
        auto feedback = std::make_shared<SetPosture::Feedback>();
        feedback->attitude_error_rad = static_cast<float>(status.error_rad);
        posture_goal_->publish_feedback(feedback);

        auto result = std::make_shared<SetPosture::Result>();
        result->roll_rad = static_cast<float>(status.relative.roll_rad);
        result->pitch_rad = static_cast<float>(status.relative.pitch_rad);
        if (status.outcome == SettleOutcome::kSettled)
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
        else if (status.outcome == SettleOutcome::kTimedOut)
        {
            result->settled = false;
            result->message = std::format(
                "did not settle within {:g} s; attitude error {:.3f} rad",
                config_.settle_timeout_s,
                status.error_rad);
            posture_goal_->abort(result);
            posture_goal_.reset();
            // Ramp back rather than hold an unsettled tilt, under which velocity is refused.
            ramp_.returnToNeutral();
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
        req.header.identity.id = requests_.issue(api, noreply);
        req.header.identity.api_id = static_cast<std::int64_t>(api);
        req.header.policy.noreply = noreply;
        req.parameter = parameter;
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

    AdapterConfig config_;
    RemoteCombos combos_;
    VelocityCommand command_;
    RemoteLatch remote_;
    PostureRamp ramp_;
    SettleMonitor settle_;
    ImuStillCheck imu_check_;
    double control_dt_s_ = 0.05;
    double joint_state_period_s_ = 0.02;
    double sport_odom_period_s_ = 0.02;
    /// The controller the robot must run (CheckMode's name); empty: no check (the simulator).
    std::string motion_mode_;
    /// Whether the robot runs motion_mode_; read by send() on the shutdown thread too.
    std::atomic<bool> mode_ok_{true};
    std::int64_t mode_request_id_ = 1;

    /// Set by ~/stop or the remote's e-stop, cleared by ~/resume or the remote's resume: no
    /// velocity or posture command is obeyed, and no stand up or down, meanwhile. Read by send()
    /// on the shutdown thread too.
    std::atomic<bool> stopped_{false};
    int stop_retries_ = 0;
    /// The last posture goal was beyond the posture limits and was clamped.
    bool clamped_ = false;
    bool remote_in_lowstate_ = false;
    bool walking_ = false;
    std::uint8_t sport_mode_ = 0;
    bool have_sport_ = false;
    bool have_imu_ = false;
    rclcpp::Time last_lowstate_{0, 0, RCL_ROS_TIME};
    /// Steady-clock arrival of the last LowState and SportModeState.
    rclcpp::Time last_lowstate_wall_{0, 0, RCL_STEADY_TIME};
    rclcpp::Time last_sport_wall_{0, 0, RCL_STEADY_TIME};
    bool state_lost_ = false;
    double base_speed_mps_ = 0.0;
    rclcpp::Time last_motion_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_balance_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_joint_state_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_sport_odom_{0, 0, RCL_ROS_TIME};
    /// IMU roll and pitch, radians.
    Attitude measured_;
    /// The measured attitude with no posture commanded.
    Attitude stance_;
    std::shared_ptr<GoalHandle> posture_goal_;
    /// Guards requests_, stopping_ and the request publisher: the shutdown stop runs on rclcpp's
    /// signal thread.
    std::mutex send_mutex_;
    bool stopping_ = false;
    RequestBook requests_;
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
