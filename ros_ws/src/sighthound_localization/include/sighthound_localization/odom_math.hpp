#ifndef SIGHTHOUND_LOCALIZATION_ODOM_MATH_HPP
#define SIGHTHOUND_LOCALIZATION_ODOM_MATH_HPP

/**
 * @file odom_math.hpp
 * @brief Frame and staleness math for the odom -> base publisher, ROS-free so it tests alone.
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace sighthound_localization
{

/**
 * @brief Where the base pose comes from. Anything else is a configuration error.
 */
enum class OdometrySource : std::uint8_t
{
    kGroundTruth,  ///< Exact base state out of the simulator (/sim/ground_truth/odom). Sim-only.
    kFastLio,      ///< LiDAR-inertial odometry; runs in the simulator and on the robot.
    kSportMode,    ///< The B2's own leg odometry from sport mode, through the adapter.
};

/**
 * @brief Parses the `odometry_source` parameter.
 *
 * @param name  Parameter value, expected `ground_truth`, `fast_lio` or `sport_mode`.
 * @return The source, or nothing for an unrecognised name, so configure fails instead of falling
 *         back.
 */
[[nodiscard]] std::optional<OdometrySource> parseOdometrySource(std::string_view name);

/// A quaternion whose squared norm is below this is rejected, not normalised: tf2 turns a
/// near-zero one into NaN. It admits an unnormalised quaternion but not the all-zero default.
inline constexpr double kMinQuaternionNorm2 = 0.5;

/// The shortest interval a twist or a jump rate is computed over, seconds: closer stamps are the
/// same sample read twice.
inline constexpr double kMinTwistDtS = 0.005;

/**
 * @brief Planar pose of the base frame in the odom frame.
 */
struct PlanarPose
{
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

/**
 * @brief Planar twist. Frame depends on context, see toBodyTwist().
 */
struct PlanarTwist
{
    double vx = 0.0;
    double vy = 0.0;
    double omega = 0.0;
};

/**
 * @brief Quaternion, w-last to match geometry_msgs.
 */
struct Quaternion
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

/**
 * @brief A rigid transform, in the same plain types as the rest of this header.
 */
struct Pose3d
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    Quaternion q;
};

/**
 * @brief Whether a pose can become a transform.
 *
 * Finite translation, and a quaternion far enough from zero to normalise; a diverged scan match
 * reports NaN.
 */
[[nodiscard]] bool isUsablePose(const Pose3d & pose);

/**
 * @brief The transform you get by applying @p b and then @p a.
 *
 * Reads left-to-right as frames: composePose(a_from_b, b_from_c) is a_from_c.
 */
Pose3d composePose(const Pose3d & a, const Pose3d & b);

/**
 * @brief The inverse transform: invertPose(a_from_b) is b_from_a.
 */
Pose3d invertPose(const Pose3d & pose);

/**
 * @brief Yaw to a quaternion about +z.
 *
 * @param yaw  Rotation about +z, in radians.
 */
Quaternion yawToQuaternion(double yaw);

/**
 * @brief Heading about +z: the ZYX yaw, valid under roll and pitch, wrapped to (-pi, pi].
 *
 * Round-trip inverse of yawToQuaternion(). `2*atan2(z, w)` is exact only with no roll or pitch.
 */
double quaternionToYaw(const Quaternion & q);

/**
 * @brief Angle between the body's +z and the world's +z, in radians.
 *
 * Roll and pitch together, for the heading guard. Conservative: pure roll counts too, although
 * yaw stays well-conditioned there.
 */
double tiltFromVertical(const Quaternion & q);

/**
 * @brief A 6-DoF pose split into its REP-105 ground projection and the residual.
 *
 * Published as one chain, odom -> footprint -> body, so the two edges cannot disagree.
 */
struct GroundSplit
{
    /// odom -> footprint. Gravity-aligned by construction, so z is always 0.
    PlanarPose footprint;
    /// footprint -> body translation. Purely vertical: the yaw rotation cancels the x/y.
    double child_z = 0.0;
    /// footprint -> body rotation, Rz(-yaw) * q. Carries roll and pitch, no heading.
    Quaternion tilt;
};

/**
 * @brief Splits a pose about a given heading.
 *
 * @param x,y,z  Body origin in the parent frame.
 * @param q      Body orientation in the parent frame.
 * @param yaw    Heading to project about. Normally quaternionToYaw(q); passed separately so a
 *               caller mid-fall can hold the last well-conditioned heading instead.
 */
GroundSplit splitGroundProjection(double x, double y, double z, const Quaternion & q, double yaw);

/**
 * @brief The body's height above the floor from its feet: the lower foot is the one on the floor.
 *
 * @param feet_in_body       Each foot frame's pose in the body frame, metres.
 * @param tilt               The body's roll and pitch (no heading), which levels the feet.
 * @param sole_below_foot_m  How far the sole sits below a foot frame's origin, metres.
 * @return The height in metres, or nothing when no foot is given.
 */
[[nodiscard]] std::optional<double> heightFromFeet(
    std::span<const Pose3d> feet_in_body, const Quaternion & tilt, double sole_below_foot_m);

/**
 * @brief Recombines a heading with a tilt, the inverse of splitGroundProjection().
 *
 * composeAttitude(yaw, splitGroundProjection(..., q, yaw).tilt) reproduces q. The two parts may
 * come from different sources.
 */
Quaternion composeAttitude(double yaw, const Quaternion & tilt);

/**
 * @brief @p a composed with @p b: the rotation you get by applying @p b and then @p a.
 */
Quaternion composeRotation(const Quaternion & a, const Quaternion & b);

/**
 * @brief The inverse rotation. Assumes a unit quaternion, which everything here maintains.
 */
Quaternion invertRotation(const Quaternion & q);

/**
 * @brief Moves @p from a fraction @p t of the way toward @p to along the shorter arc.
 *
 * t is clamped to [0, 1].
 */
Quaternion slerp(const Quaternion & from, const Quaternion & to, double t);

/**
 * @brief Wraps an angle to (-pi, pi].
 */
double wrapAngle(double angle);

/**
 * @brief Rotates a world-frame planar twist into the base frame.
 *
 * nav_msgs/Odometry carries `twist` in the child frame, not the header frame.
 *
 * @param world_twist  Twist expressed in the odom frame.
 * @param yaw          Current base yaw in the odom frame.
 */
PlanarTwist toBodyTwist(const PlanarTwist & world_twist, double yaw);

/**
 * @brief Whether the source is too old to keep publishing transforms from.
 *
 * A sample exactly at the timeout is not yet stale; a NaN elapsed time is.
 *
 * @param elapsed_s    Seconds since the last accepted sample.
 * @param timeout_s    Configured tolerance, positive.
 */
[[nodiscard]] bool isStale(double elapsed_s, double timeout_s);

/**
 * @brief Watches the odometry source's stamps against two budgets, each on its own clock.
 *
 * The source budget runs on the ROS clock (simulated time in the simulator, so a slow simulator
 * is not stale); the wall budget runs on the steady clock, which still runs when the ROS clock
 * stops. Either one exceeded makes the source stale. A repeated stamp is not a new sample.
 */
class SourceWatchdog
{
public:
    /**
     * @param source_timeout_s  ROS-clock budget, seconds.
     * @param wall_timeout_s    Steady-clock budget, seconds.
     * @throws std::invalid_argument If a budget is not finite and positive.
     */
    explicit SourceWatchdog(double source_timeout_s = 0.5, double wall_timeout_s = 2.0);

    /**
     * @brief Records a sample's stamp; only a stamp that differs from the last restarts the budgets.
     */
    void onSample(std::int64_t stamp_ns, double ros_s, double wall_s);

    /// Whether either budget is exceeded, or no sample has arrived.
    [[nodiscard]] bool stale(double ros_s, double wall_s) const;

    /// Seconds on each clock since the stamp last changed.
    [[nodiscard]] double rosElapsed(double ros_s) const;
    [[nodiscard]] double wallElapsed(double wall_s) const;

    /// Whether a stamp has arrived that markPublished() has not yet covered.
    [[nodiscard]] bool hasNewStamp() const;
    void markPublished();

    /// Forgets every sample.
    void reset();

private:
    double source_timeout_s_;
    double wall_timeout_s_;
    bool have_sample_ = false;
    bool new_stamp_ = false;
    std::int64_t stamp_ns_ = 0;
    double advance_ros_s_ = 0.0;
    double advance_wall_s_ = 0.0;
};

/**
 * @brief The planar speed and yaw rate that two poses imply over an interval.
 */
struct ImpliedRates
{
    double speed_mps = 0.0;
    double yaw_rate_rps = 0.0;
};

/**
 * @brief The rates implied by moving from @p previous to @p next in @p dt_s.
 * @param dt_s  The interval, seconds; floored at kMinTwistDtS.
 */
[[nodiscard]] ImpliedRates impliedRates(
    const PlanarPose & previous, const PlanarPose & next, double dt_s);

/**
 * @brief Whether rates are beyond what a gait reaches, so the sample is a diverged match. A NaN
 *        rate is a jump.
 */
[[nodiscard]] bool isJump(
    const ImpliedRates & rates, double max_speed_mps, double max_yaw_rate_rps);

/**
 * @brief The reason a parameter is outside [lo, hi] (or NaN), naming it; nothing when it is in.
 */
[[nodiscard]] std::optional<std::string> rangeError(
    std::string_view name, double value, double lo, double hi);

/**
 * @brief Fills a 6x6 row-major covariance with a single value on the diagonal.
 *
 * All-zero covariance is a known Nav2 pitfall, so even exact sources publish a small diagonal.
 *
 * @param value  Written to all six diagonal entries; off-diagonals are zeroed.
 */
[[nodiscard]] std::array<double, 36> diagonalCovariance(double value);

}  // namespace sighthound_localization

#endif  // SIGHTHOUND_LOCALIZATION_ODOM_MATH_HPP
