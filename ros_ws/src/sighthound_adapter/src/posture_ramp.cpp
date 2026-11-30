#include "sighthound_adapter/posture_ramp.hpp"

#include <cmath>

namespace sighthound_adapter
{

PostureRamp::PostureRamp(const PostureLimits & limits, double dt_s) : limits_(limits), dt_s_(dt_s)
{}

void PostureRamp::selectApi(const PostureApi & api)
{
    api_ = api;
    euler_unsupported_ = false;
    height_unsupported_ = false;
    pose_mode_on_ = false;
}

const Attitude & PostureRamp::commanded() const
{
    return commanded_;
}

const Attitude & PostureRamp::target() const
{
    return target_;
}

bool PostureRamp::held() const
{
    return !sameAttitude(commanded_, Attitude{});
}

bool PostureRamp::active() const
{
    return held() || !sameAttitude(target_, commanded_);
}

void PostureRamp::setTarget(const Attitude & wanted)
{
    target_ = clampAttitude(wanted, limits_);
    if (height_unsupported_)
    {
        target_.height_offset_m = 0.0;
    }
}

void PostureRamp::returnToNeutral()
{
    target_ = Attitude{};
}

void PostureRamp::clear()
{
    target_ = Attitude{};
    commanded_ = Attitude{};
}

RampStep PostureRamp::step(std::uint8_t sport_mode, const SendRequest & send)
{
    if (modeAcceptsPosture(sport_mode))
    {
        const Attitude next = stepToward(commanded_, target_, limits_, dt_s_);
        const bool tilt = std::abs(next.roll_rad - commanded_.roll_rad) > 0.0
                          || std::abs(next.pitch_rad - commanded_.pitch_rad) > 0.0
                          || std::abs(next.yaw_rad - commanded_.yaw_rad) > 0.0;
        const bool lift = std::abs(next.height_offset_m - commanded_.height_offset_m) > 0.0;
        // The normal controller tilts only in its pose mode, and there its sticks set the
        // attitude (released, they bring it back level) unless Euler mode is on.
        bool sent = true;
        if (api_.pose_mode && !pose_mode_on_ && (tilt || lift))
        {
            pose_mode_on_ = send(SportApi::kPose, flagParameter(true))
                            && send(SportApi::kSwitchEulerMode, flagParameter(true));
            sent = pose_mode_on_;
        }
        if (sent && tilt)
        {
            sent = send(api_.euler, eulerParameter(next));
        }
        if (sent && lift && !height_unsupported_)
        {
            sent = send(SportApi::kBodyHeight, bodyHeightParameter(next.height_offset_m));
        }
        if (!sent)
        {
            // The ramp does not advance past what the robot was told.
            return RampStep::kNotSent;
        }
        commanded_ = next;
        if (pose_mode_on_ && sameAttitude(commanded_, Attitude{})
            && sameAttitude(target_, Attitude{}))
        {
            leavePoseMode(send);
        }
        return RampStep::kAdvanced;
    }
    if (modeAllowsBalanceStand(sport_mode))
    {
        return RampStep::kNeedsBalanceStand;
    }
    return RampStep::kIdle;
}

void PostureRamp::leavePoseMode(const SendRequest & send)
{
    // Back to the balance stand in the reverse order of entering. No BalanceStand after it:
    // Pose(false) already returns the B2 to its balance stand, and the normal controller refuses
    // a BalanceStand then.
    send(SportApi::kSwitchEulerMode, flagParameter(false));
    send(SportApi::kPose, flagParameter(false));
    pose_mode_on_ = false;
}

bool PostureRamp::eulerUnsupported() const
{
    return euler_unsupported_;
}

bool PostureRamp::heightUnsupported() const
{
    return height_unsupported_;
}

bool PostureRamp::markHeightUnsupported()
{
    const bool news = !height_unsupported_;
    height_unsupported_ = true;
    target_.height_offset_m = 0.0;
    commanded_.height_offset_m = 0.0;
    return news;
}

bool PostureRamp::markEulerUnsupported()
{
    const bool news = !euler_unsupported_;
    euler_unsupported_ = true;
    pose_mode_on_ = false;
    clear();
    return news;
}

const PostureApi & PostureRamp::api() const
{
    return api_;
}

void PostureRamp::forgetPoseMode()
{
    pose_mode_on_ = false;
}

SettleMonitor::SettleMonitor(const SettleConfig & config) : config_(config) {}

void SettleMonitor::start(std::int64_t now_ns)
{
    start_ns_ = now_ns;
    settled_since_ns_.reset();
}

SettleStatus SettleMonitor::evaluate(
    std::int64_t now_ns,
    const Attitude & commanded,
    const Attitude & target,
    const Attitude & measured,
    const Attitude & stance)
{
    constexpr double kNsPerS = 1e9;
    SettleStatus status;
    status.relative = Attitude{
        measured.roll_rad - stance.roll_rad, measured.pitch_rad - stance.pitch_rad, 0.0, 0.0};
    status.error_rad = attitudeError(status.relative, target);
    if (sameAttitude(commanded, target) && status.error_rad <= config_.tolerance_rad)
    {
        if (!settled_since_ns_)
        {
            settled_since_ns_ = now_ns;
        }
        if (static_cast<double>(now_ns - *settled_since_ns_) / kNsPerS >= config_.hold_s)
        {
            status.outcome = SettleOutcome::kSettled;
        }
        return status;
    }
    settled_since_ns_.reset();
    if (static_cast<double>(now_ns - start_ns_) / kNsPerS > config_.timeout_s)
    {
        status.outcome = SettleOutcome::kTimedOut;
    }
    return status;
}

}  // namespace sighthound_adapter
