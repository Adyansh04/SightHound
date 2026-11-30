#ifndef SIGHTHOUND_ADAPTER_SPORT_LOGIC_HPP
#define SIGHTHOUND_ADAPTER_SPORT_LOGIC_HPP

/**
 * @file sport_logic.hpp
 * @brief The adapter's rules for the B2's sport API, free of ROS so they test alone: velocity
 *        limits and deadband, posture limits and ramps, the request parameters, the joint order.
 */

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace sighthound_adapter
{

/**
 * @brief Sport API ids the adapter calls (Unitree's B2 sport service).
 * @details The B2 runs one of two controllers (the motion switcher's `ai` or `normal`) with two
 *          API sets: the ai one in unitree_sdk2's b2/sport/sport_api.hpp (and in the simulator),
 *          the normal one in unitree_sdk2_python's 2024 b2/sport/sport_api.py, which the B2's
 *          normal controller still serves. They share the ids below 1013 and Move.
 */
enum class SportApi : std::uint16_t
{
    kBalanceStand = 1002,
    kStopMove = 1003,
    kStandUp = 1004,
    kStandDown = 1005,
    /// Euler(roll, pitch, yaw) of the normal controller; acts in its pose mode.
    kNormalEuler = 1007,
    kMove = 1008,
    kBodyHeight = 1013,
    /// Pose(flag) of the normal controller: its pose mode (SportModeState mode 2) on or off.
    kPose = 1028,
    /// SwitchEulerMode(flag) of the normal controller: in pose mode, Euler commands rather than the
    /// remote's sticks set the attitude.
    kSwitchEulerMode = 1037,
    /// Euler(roll, pitch, yaw) of the ai controller (SportModeState mode 20).
    kAiEuler = 1051,
};

/// How often StopMove is sent again after the robot refuses it, before the refusal is left to the
/// operator.
inline constexpr int kMaxStopRetries = 3;

/// The answer of a sport service that has no such API (unitree_sdk2's internal_error.hpp:
/// UT_ROBOT_ERR_SERVER_API_NOT_IMPL).
inline constexpr std::int32_t kApiNotImplemented = 3203;

/**
 * @brief How a controller takes a body attitude.
 */
struct PostureApi
{
    /// The Euler call.
    SportApi euler = SportApi::kAiEuler;
    /// Whether Euler acts only in pose mode, entered with Pose(true) and SwitchEulerMode(true) and
    /// left with SwitchEulerMode(false) and Pose(false), as Unitree's 2024 B2 client and the
    /// organisers' FSM do.
    bool pose_mode = false;
};

/**
 * @brief The posture calls for the controller the adapter waits for (`motion_mode`).
 * @return The normal controller's calls for `normal`; the ai controller's otherwise (`ai`, and the
 *         simulator's empty name).
 */
[[nodiscard]] constexpr PostureApi postureApiFor(std::string_view motion_mode)
{
    return motion_mode == "normal" ? PostureApi{SportApi::kNormalEuler, true} : PostureApi{};
}

/**
 * @brief A body-frame velocity command.
 */
struct Velocity
{
    double vx_mps = 0.0;
    double vy_mps = 0.0;
    double vyaw_rps = 0.0;
};

/**
 * @brief What the adapter lets through to Move.
 */
struct VelocityLimits
{
    /// Largest magnitudes passed on, m/s and rad/s.
    double vx_max_mps = 0.4;
    double vy_max_mps = 0.0;
    double vyaw_max_rps = 0.6;
    /// Below these the command is zero (noise around a stop), m/s and rad/s; the yaw one only
    /// for a turn in place.
    double vx_zero_below_mps = 0.02;
    double vyaw_zero_below_rps = 0.05;
    /// Between zero_below and these, the command is raised to them: the gait does not walk
    /// slower (its deadband), m/s and rad/s; the yaw one only for a turn in place.
    double vx_min_mps = 0.0;
    double vyaw_min_rps = 0.0;
    /// From a stop, a turn in place from this up is raised to vyaw_min_rps too, rad/s; 0 turns
    /// this off (see vyawLiftArmed()).
    double vyaw_start_rps = 0.0;
};

/**
 * @brief Clamps a command to the limits, zeroes noise and lifts small commands out of the
 *        gait's deadband, each axis on its own and keeping its sign.
 * @details The planar speed (forward and sideways together) is capped at vx_max_mps. Yaw is
 *          zeroed and lifted only for a turn in place: walking (forward or sideways), the gait
 *          follows small yaw rates, and a path controller's fine steering must reach it
 *          unchanged.
 *
 * @param in       The requested velocity.
 * @param limits   The limits; a zero vx_max_mps stops all planar motion (it caps the planar
 *                 speed), a zero vyaw_max_rps stops turning.
 * @param lift_vx  Whether a forward command in the deadband is raised to vx_min_mps; otherwise
 *                 it is zero (see vxLiftArmed()).
 * @param start_vyaw Whether a turn in place from vyaw_start_rps up, below vyaw_zero_below_rps,
 *                 is raised to vyaw_min_rps too (see vyawLiftArmed()).
 * @return The velocity to send; non-finite inputs give zero on that axis.
 */
[[nodiscard]] Velocity limitVelocity(
    const Velocity & in,
    const VelocityLimits & limits,
    bool lift_vx = true,
    bool start_vyaw = false);

/**
 * @brief Whether the forward deadband lift stays armed after the command @p vx_mps.
 * @details A stop command (below vx_zero_below_mps) arms it and a command at or above
 *          vx_min_mps disarms it; one in between keeps the state. A start from a stop is lifted,
 *          while a walking command that falls into the deadband (the collision monitor slowing
 *          for an obstacle) stops the robot instead of being raised back to the gait's floor.
 */
[[nodiscard]] bool vxLiftArmed(bool armed, double vx_mps, const VelocityLimits & limits);

/**
 * @brief Whether a small turn in place is raised to the turn's floor after the command
 *        @p vyaw_rps.
 * @details A command below vyaw_start_rps (no turn) arms it and one at or above vyaw_min_rps
 *          disarms it; one in between keeps the state. A controller that ramps a turn up from the
 *          measured yaw rate asks for a few hundredths of a rad/s first, which the gait standing
 *          still never follows, so the measured rate and the ramp would stay there; armed, that
 *          first step starts the turn. The end of a turn, which falls through the same small
 *          rates, is not raised: it stops below vyaw_zero_below_rps.
 */
[[nodiscard]] bool vyawLiftArmed(bool armed, double vyaw_rps, const VelocityLimits & limits);

/**
 * @brief Whether a velocity is exactly zero on every axis.
 */
[[nodiscard]] bool isZero(const Velocity & v);

/**
 * @brief A body attitude and height offset for the standing robot.
 */
struct Attitude
{
    double roll_rad = 0.0;
    double pitch_rad = 0.0;
    double yaw_rad = 0.0;
    double height_offset_m = 0.0;
};

/**
 * @brief Limits of the posture the adapter commands: conservative until measured on the B2.
 */
struct PostureLimits
{
    double roll_max_rad = 0.2;
    double pitch_max_rad = 0.3;
    double yaw_max_rad = 0.3;
    double height_min_m = -0.10;
    double height_max_m = 0.05;
    /// Ramp rates, rad/s and m/s.
    double angle_rate_rps = 0.4;
    double height_rate_mps = 0.1;
};

/**
 * @brief Clamps an attitude to the limits; non-finite values become zero.
 */
[[nodiscard]] Attitude clampAttitude(const Attitude & in, const PostureLimits & limits);

/**
 * @brief One ramp step from @p current towards @p target, each value limited to its rate.
 *
 * @param dt_s  The step's duration, seconds.
 */
[[nodiscard]] Attitude stepToward(
    const Attitude & current, const Attitude & target, const PostureLimits & limits, double dt_s);

/**
 * @brief Largest angle difference between two attitudes (roll and pitch; yaw and height are
 *        not measured by the IMU relative to the stance), radians.
 */
[[nodiscard]] double attitudeError(const Attitude & a, const Attitude & b);

/**
 * @brief Whether @p a equals @p b on every value within 1e-6.
 */
[[nodiscard]] bool sameAttitude(const Attitude & a, const Attitude & b);

/**
 * @brief Move's parameter: `{"x":vx,"y":vy,"z":vyaw}`.
 */
[[nodiscard]] std::string moveParameter(const Velocity & v);

/**
 * @brief Euler's parameter: `{"x":roll,"y":pitch,"z":yaw}`, radians.
 */
[[nodiscard]] std::string eulerParameter(const Attitude & a);

/**
 * @brief BodyHeight's parameter: `{"data":offset}`, metres.
 */
[[nodiscard]] std::string bodyHeightParameter(double offset_m);

/**
 * @brief A switch's parameter, as Pose and SwitchEulerMode take it: `{"data":true}` or `false`.
 */
[[nodiscard]] std::string flagParameter(bool on);

/**
 * @brief The URDF's joint names in Unitree's motor order (FR, FL, RR, RL; hip, thigh, calf).
 */
inline constexpr std::array<std::string_view, 12> kJointNames = {
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
};

/**
 * @brief What a still robot's IMU says about its own conventions.
 */
struct ImuCheck
{
    /// Angle between the measured specific force and the up axis the quaternion implies, rad.
    double axis_error_rad = 0.0;
    /// Magnitude of the measured specific force, m/s^2 (9.81 when it is in m/s^2 and still).
    double accel_norm_mps2 = 0.0;
};

/**
 * @brief Compares a still IMU's accelerometer with its attitude.
 * @details At rest the accelerometer reads +9.81 m/s^2 along the body's up axis, which the
 *          attitude quaternion gives as R^T e_z. A large angle means the quaternion's order or
 *          the axes are not what the IMU message assumes; a norm near 1 means the
 *          accelerometer reports g, not m/s^2.
 * @param quat_wxyz  Attitude, body to world, as (w, x, y, z).
 * @param accel      Accelerometer, body frame.
 */
[[nodiscard]] ImuCheck checkImu(
    const std::array<float, 4> & quat_wxyz, const std::array<float, 3> & accel);

/**
 * @brief SportModeState modes in which Move is accepted (balance stand, the B2's pose mode it
 *        rests in after a posture, locomotion).
 */
[[nodiscard]] bool modeAcceptsMove(std::uint8_t mode);

/**
 * @brief SportModeState modes in which Euler and BodyHeight are accepted: balance stand, the
 *        normal controller's pose mode (2) and the ai controller's Euler pose (20).
 */
[[nodiscard]] bool modeAcceptsPosture(std::uint8_t mode);

/**
 * @brief Whether a velocity command may switch the robot to BalanceStand from this mode.
 * @details Only from joint lock, where StandUp leaves a standing robot. A damped, lying or
 *          recovering robot is never stood up by a velocity command: that takes ~/stand_up.
 */
[[nodiscard]] bool modeAllowsBalanceStand(std::uint8_t mode);

/**
 * @brief Whether the motion switcher may change the controller in this mode: lying (5) or damped
 *        (7), on the ground. A switch makes a standing robot squat.
 */
[[nodiscard]] bool modeAllowsControllerSwitch(std::uint8_t mode);

/**
 * @brief Reads the controller's name from the motion switcher's CheckMode reply.
 * @param[in] data The reply's data, JSON such as `{"form":"0","name":"ai"}`.
 * @return The name (`ai`, `normal`, or empty while no controller is selected), or std::nullopt
 *         when the reply carries no name.
 */
[[nodiscard]] std::optional<std::string> motionModeName(std::string_view data);

/**
 * @brief The keys-word mask of a combination of Unitree's remote buttons, such as `R1+R2`.
 * @details `unitree_go/msg/WirelessController` carries the buttons in `keys`, bit 0 first: R1,
 *          L1, start, select, R2, L2, F1, F2, A, B, X, Y, up, right, down, left (unitree_sdk2's
 *          unitree_joystick.hpp).
 * @throws std::invalid_argument If the combination is empty, names something that is no button,
 *         or uses one the B2's firmware acts on (Unitree's B2 remote page: L1, L2, start and the
 *         arrows damp the robot, lie it down or change the gait or speed; select enters pose
 *         mode; X starts visual walking).
 */
[[nodiscard]] std::uint16_t remoteMask(std::string_view combo);

/**
 * @brief Whether every button of a combination is held now and was not at the last reading: the
 *        moment it completes, in whatever order its buttons went down.
 */
[[nodiscard]] constexpr bool comboWentDown(
    std::uint16_t before, std::uint16_t now, std::uint16_t mask)
{
    return (now & mask) == mask && (before & mask) != mask;
}

/**
 * @brief The keys word of Unitree's remote packet in `LowState::wireless_remote`: bytes 2 and 3,
 *        little-endian, after the 0x55 0x51 header, with the bits of `WirelessController::keys`.
 * @return The keys, or std::nullopt for a packet without the header (the simulator leaves it zero).
 */
[[nodiscard]] constexpr std::optional<std::uint16_t> remoteKeys(
    std::span<const std::uint8_t> packet)
{
    if (packet.size() < 4 || packet[0] != 0x55 || packet[1] != 0x51)
    {
        return std::nullopt;
    }
    return static_cast<std::uint16_t>(packet[2] | (packet[3] << 8));
}

/**
 * @brief What decides whether a sport request may go out.
 */
struct RequestGate
{
    /// The adapter is shutting down.
    bool stopping = false;
    /// The robot runs the controller the adapter waits for.
    bool mode_ok = true;
    /// ~/stop or the remote's e-stop latched the stop.
    bool stopped = false;
};

/**
 * @brief Whether a request may go out under the gate.
 * @details StopMove always. While shutting down, or while the controller is not the expected one,
 *          nothing else. While stopped, nothing that moves the robot or stands it up (Move,
 *          StandUp, StandDown, BalanceStand); the posture calls stay, since they return a held
 *          posture to neutral and no new posture is accepted.
 */
[[nodiscard]] bool requestAllowed(SportApi api, const RequestGate & gate);

/**
 * @brief Whether a message of age @p age_s is too old for @p timeout_s; a NaN age is too old.
 */
[[nodiscard]] bool isStale(double age_s, double timeout_s);

/**
 * @brief Whether the ROS clock is active but has not started (use_sim_time without /clock), so
 *        every ROS-time check is frozen.
 */
[[nodiscard]] constexpr bool rosClockStalled(bool ros_time_active, std::int64_t now_ns)
{
    return ros_time_active && now_ns == 0;
}

/**
 * @brief Whether a refused StopMove is sent again: any status but 0 (success) and
 *        kApiNotImplemented (resending cannot help), up to kMaxStopRetries times in a row.
 */
[[nodiscard]] constexpr bool stopNeedsRetry(std::int32_t status, int retries_done)
{
    return status != 0 && status != kApiNotImplemented && retries_done < kMaxStopRetries;
}

/**
 * @brief The reason a parameter is outside [lo, hi] (or NaN), naming it; std::nullopt when it is in.
 */
[[nodiscard]] std::optional<std::string> rangeError(
    std::string_view name, double value, double lo, double hi);

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_SPORT_LOGIC_HPP
