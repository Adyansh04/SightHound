#ifndef SIGHTHOUND_ADAPTER_POSTURE_RAMP_HPP
#define SIGHTHOUND_ADAPTER_POSTURE_RAMP_HPP

/**
 * @file posture_ramp.hpp
 * @brief The posture's ramp towards its target as sport requests, and the decision that it has
 *        settled.
 */

#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{

/// Sends a sport request without waiting for an answer to its call; true if it went out.
using SendRequest = std::function<bool(SportApi api, const std::string & parameter)>;

/**
 * @brief What one ramp step did.
 */
enum class RampStep : std::uint8_t
{
    /// The commanded attitude moved on (or stayed, at the target).
    kAdvanced,
    /// A request was refused: the ramp stays where the robot was last told.
    kNotSent,
    /// The robot is in joint lock: it needs a BalanceStand before it takes a posture.
    kNeedsBalanceStand,
    /// The mode takes no posture and no BalanceStand.
    kIdle,
};

/**
 * @brief The attitude being commanded, its target, and the controller's posture calls.
 */
class PostureRamp
{
public:
    PostureRamp(const PostureLimits & limits, double dt_s);

    /// The posture calls of the controller now running; forgets pose mode and unsupported calls.
    void selectApi(const PostureApi & api);

    /// The posture last sent.
    [[nodiscard]] const Attitude & commanded() const;
    /// The posture being ramped to.
    [[nodiscard]] const Attitude & target() const;
    /// Whether a posture is commanded (not neutral).
    [[nodiscard]] bool held() const;
    /// Whether the ramp has work: a held posture or a target away from the commanded one.
    [[nodiscard]] bool active() const;

    /// Sets the target, with the height offset zero if the controller has no BodyHeight.
    void setTarget(const Attitude & wanted);
    /// Ramps back to neutral.
    void returnToNeutral();
    /// Forgets any posture: the robot never tilted.
    void clear();

    /**
     * @brief Sends one ramp step.
     * @details Euler and BodyHeight act only in balance stand. The normal controller tilts only
     *          in its pose mode, entered here (Pose, then SwitchEulerMode) before the first tilt
     *          and left, in reverse order, once the ramp is level again.
     * @param sport_mode  The latest SportModeState mode.
     * @param send        Sends one request; its false stops the step.
     */
    [[nodiscard]] RampStep step(std::uint8_t sport_mode, const SendRequest & send);

    /// Whether the controller answered a posture call with kApiNotImplemented.
    [[nodiscard]] bool eulerUnsupported() const;
    /// Whether the controller answered BodyHeight with kApiNotImplemented.
    [[nodiscard]] bool heightUnsupported() const;
    /**
     * @brief Records that BodyHeight is not implemented; postures keep the standing height.
     * @return Whether this is news.
     */
    bool markHeightUnsupported();
    /**
     * @brief Records that the attitude API is not implemented and clears the posture.
     * @return Whether this is news.
     */
    bool markEulerUnsupported();
    /// The posture calls in use.
    [[nodiscard]] const PostureApi & api() const;
    /// Forgets that pose mode is on (the controller was switched under us).
    void forgetPoseMode();

private:
    void leavePoseMode(const SendRequest & send);

    PostureLimits limits_;
    double dt_s_;
    PostureApi api_;
    Attitude commanded_;
    Attitude target_;
    bool pose_mode_on_ = false;
    bool euler_unsupported_ = false;
    bool height_unsupported_ = false;
};

/**
 * @brief The settle rule of a posture goal.
 */
struct SettleConfig
{
    /// Largest attitude error that counts as settled, rad.
    double tolerance_rad = 0.05;
    /// Time the error stays within it, s.
    double hold_s = 0.3;
    /// Time after which the goal gives up, s.
    double timeout_s = 5.0;
};

/**
 * @brief How a goal stands.
 */
enum class SettleOutcome : std::uint8_t
{
    kRunning,
    kSettled,
    kTimedOut,
};

/**
 * @brief One evaluation of a goal.
 */
struct SettleStatus
{
    SettleOutcome outcome = SettleOutcome::kRunning;
    /// Roll and pitch relative to the stance (yaw and height zero).
    Attitude relative;
    /// Largest roll or pitch difference between the relative attitude and the target, rad.
    double error_rad = 0.0;
};

/**
 * @brief Decides when a posture goal has settled or must give up.
 */
class SettleMonitor
{
public:
    explicit SettleMonitor(const SettleConfig & config);

    /// Starts timing a goal at @p now_ns (nanoseconds on the ROS clock).
    void start(std::int64_t now_ns);

    /**
     * @brief Judges the goal.
     * @details Settled once the commanded attitude equals the target and the error stays within
     *          the tolerance for the hold time; timed out when it is outside the tolerance past
     *          the timeout.
     * @param measured  The IMU's roll and pitch.
     * @param stance    The measured attitude with nothing commanded.
     */
    [[nodiscard]] SettleStatus evaluate(
        std::int64_t now_ns,
        const Attitude & commanded,
        const Attitude & target,
        const Attitude & measured,
        const Attitude & stance);

private:
    SettleConfig config_;
    std::int64_t start_ns_ = 0;
    std::optional<std::int64_t> settled_since_ns_;
};

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_POSTURE_RAMP_HPP
