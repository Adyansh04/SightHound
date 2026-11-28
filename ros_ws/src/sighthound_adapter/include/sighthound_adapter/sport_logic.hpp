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
#include <string>
#include <string_view>

namespace sighthound_adapter
{

/**
 * @brief Sport API ids the adapter calls (Unitree's B2 sport client).
 */
enum class SportApi : std::uint16_t
{
    kDamp = 1001,
    kBalanceStand = 1002,
    kStopMove = 1003,
    kStandUp = 1004,
    kStandDown = 1005,
    kRecoveryStand = 1006,
    kMove = 1008,
    kBodyHeight = 1013,
    kEuler = 1051,
};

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
 * @param limits   The limits; a zero maximum disables that axis.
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
 *          rates, is not raised: it stops below vyaw_zero_below_rps as before.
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
 * @brief SportModeState modes in which Move is accepted (balance stand, locomotion).
 */
[[nodiscard]] bool modeAcceptsMove(std::uint8_t mode);

/**
 * @brief SportModeState modes in which Euler and BodyHeight are accepted (balance stand, and the
 *        Euler pose a held posture reports).
 */
[[nodiscard]] bool modeAcceptsPosture(std::uint8_t mode);

/**
 * @brief Whether a velocity command may switch the robot to BalanceStand from this mode.
 * @details Only from joint lock, where StandUp leaves a standing robot. A damped, lying or
 *          recovering robot is never stood up by a velocity command: that takes ~/stand_up.
 */
[[nodiscard]] bool modeAllowsBalanceStand(std::uint8_t mode);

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
 *         or uses one the B2's firmware acts on (L1, L2, start, the arrows: its combinations damp
 *         the robot, lie it down or change the gait).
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

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_SPORT_LOGIC_HPP
