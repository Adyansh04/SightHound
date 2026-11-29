/**
 * @file sport_logic.cpp
 * @brief The adapter's rules for the B2's sport API.
 */

#include "sighthound_adapter/sport_logic.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iterator>
#include <numbers>
#include <optional>
#include <ranges>
#include <stdexcept>
#include <string>
#include <string_view>

namespace sighthound_adapter
{

namespace
{
// One axis: zero, clamp, then lift out of the deadband, keeping the sign.
double limitAxis(double value, double max_abs, double zero_below, double min_abs)
{
    if (!std::isfinite(value) || max_abs <= 0.0 || std::abs(value) < zero_below)
    {
        return 0.0;
    }
    const double magnitude = std::clamp(std::abs(value), std::min(min_abs, max_abs), max_abs);
    return std::copysign(magnitude, value);
}

double finiteOr0(double value)
{
    return std::isfinite(value) ? value : 0.0;
}

double stepAxis(double current, double target, double max_step)
{
    return current + std::clamp(target - current, -max_step, max_step);
}
}  // namespace

Velocity limitVelocity(
    const Velocity & in, const VelocityLimits & limits, bool lift_vx, bool start_vyaw)
{
    double vx =
        lift_vx
            ? limitAxis(in.vx_mps, limits.vx_max_mps, limits.vx_zero_below_mps, limits.vx_min_mps)
            : limitAxis(
                  in.vx_mps,
                  limits.vx_max_mps,
                  std::max(limits.vx_zero_below_mps, limits.vx_min_mps),
                  0.0);
    // No deadband lift sideways: the B2 strafes or it does not (vy_max 0).
    double vy = limitAxis(in.vy_mps, limits.vy_max_mps, limits.vx_zero_below_mps, 0.0);
    // One planar cap, whatever the direction: FAST-LIO's speed limit is not per axis.
    const double planar = std::hypot(vx, vy);
    if (planar > limits.vx_max_mps)
    {
        const double scale = limits.vx_max_mps / planar;
        vx *= scale;
        vy *= scale;
    }
    // Walking, yaw is only clamped: lifting a path controller's small corrections to the turn's
    // deadband made a bang-bang steering that rocked the trunk left and right.
    const bool walking = vx != 0.0 || vy != 0.0;
    const double turn_zero_below = start_vyaw && limits.vyaw_start_rps > 0.0
                                       ? std::min(limits.vyaw_start_rps, limits.vyaw_zero_below_rps)
                                       : limits.vyaw_zero_below_rps;
    return Velocity{
        .vx_mps = vx,
        .vy_mps = vy,
        .vyaw_rps = limitAxis(
            in.vyaw_rps,
            limits.vyaw_max_rps,
            walking ? 0.0 : turn_zero_below,
            walking ? 0.0 : limits.vyaw_min_rps),
    };
}

bool vxLiftArmed(bool armed, double vx_mps, const VelocityLimits & limits)
{
    const double magnitude = std::isfinite(vx_mps) ? std::abs(vx_mps) : 0.0;
    if (magnitude < limits.vx_zero_below_mps)
    {
        return true;
    }
    if (magnitude >= limits.vx_min_mps)
    {
        return false;
    }
    return armed;
}

bool vyawLiftArmed(bool armed, double vyaw_rps, const VelocityLimits & limits)
{
    const double magnitude = std::isfinite(vyaw_rps) ? std::abs(vyaw_rps) : 0.0;
    if (magnitude < limits.vyaw_start_rps)
    {
        return true;
    }
    if (magnitude >= limits.vyaw_min_rps)
    {
        return false;
    }
    return armed;
}

bool isZero(const Velocity & v)
{
    return v.vx_mps == 0.0 && v.vy_mps == 0.0 && v.vyaw_rps == 0.0;
}

Attitude clampAttitude(const Attitude & in, const PostureLimits & limits)
{
    return Attitude{
        .roll_rad = std::clamp(finiteOr0(in.roll_rad), -limits.roll_max_rad, limits.roll_max_rad),
        .pitch_rad =
            std::clamp(finiteOr0(in.pitch_rad), -limits.pitch_max_rad, limits.pitch_max_rad),
        .yaw_rad = std::clamp(finiteOr0(in.yaw_rad), -limits.yaw_max_rad, limits.yaw_max_rad),
        .height_offset_m =
            std::clamp(finiteOr0(in.height_offset_m), limits.height_min_m, limits.height_max_m),
    };
}

Attitude stepToward(
    const Attitude & current, const Attitude & target, const PostureLimits & limits, double dt_s)
{
    const double angle_step = std::max(0.0, limits.angle_rate_rps * dt_s);
    const double height_step = std::max(0.0, limits.height_rate_mps * dt_s);
    return Attitude{
        .roll_rad = stepAxis(current.roll_rad, target.roll_rad, angle_step),
        .pitch_rad = stepAxis(current.pitch_rad, target.pitch_rad, angle_step),
        .yaw_rad = stepAxis(current.yaw_rad, target.yaw_rad, angle_step),
        .height_offset_m = stepAxis(current.height_offset_m, target.height_offset_m, height_step),
    };
}

double attitudeError(const Attitude & a, const Attitude & b)
{
    return std::max(std::abs(a.roll_rad - b.roll_rad), std::abs(a.pitch_rad - b.pitch_rad));
}

bool sameAttitude(const Attitude & a, const Attitude & b)
{
    constexpr double kTolerance = 1e-6;
    return std::abs(a.roll_rad - b.roll_rad) < kTolerance
           && std::abs(a.pitch_rad - b.pitch_rad) < kTolerance
           && std::abs(a.yaw_rad - b.yaw_rad) < kTolerance
           && std::abs(a.height_offset_m - b.height_offset_m) < kTolerance;
}

std::string moveParameter(const Velocity & v)
{
    return std::format(R"({{"x":{:.4f},"y":{:.4f},"z":{:.4f}}})", v.vx_mps, v.vy_mps, v.vyaw_rps);
}

std::string eulerParameter(const Attitude & a)
{
    return std::format(
        R"({{"x":{:.4f},"y":{:.4f},"z":{:.4f}}})", a.roll_rad, a.pitch_rad, a.yaw_rad);
}

std::string bodyHeightParameter(double offset_m)
{
    return std::format(R"({{"data":{:.4f}}})", offset_m);
}

std::string flagParameter(bool on)
{
    return on ? R"({"data":true})" : R"({"data":false})";
}

std::optional<std::string> motionModeName(std::string_view data)
{
    // The reply is flat JSON of strings without escapes: the value after "name" and a colon.
    constexpr std::string_view kKey = R"("name")";
    const auto key = data.find(kKey);
    if (key == std::string_view::npos)
    {
        return std::nullopt;
    }
    const auto rest = data.substr(key + kKey.size());
    const auto colon = rest.find(':');
    const auto open = rest.find('"');
    if (colon == std::string_view::npos || open == std::string_view::npos || open < colon)
    {
        return std::nullopt;
    }
    const auto close = rest.find('"', open + 1);
    if (close == std::string_view::npos)
    {
        return std::nullopt;
    }
    return std::string(rest.substr(open + 1, close - open - 1));
}

std::uint16_t remoteMask(std::string_view combo)
{
    // Bit 0 first (unitree_sdk2's unitree_joystick.hpp).
    static constexpr std::array<std::string_view, 16> kButtons{
        "R1",
        "L1",
        "start",
        "select",
        "R2",
        "L2",
        "F1",
        "F2",
        "A",
        "B",
        "X",
        "Y",
        "up",
        "right",
        "down",
        "left"};
    // L1, start, select, L2, X and the four arrows (Unitree's B2 remote page: select enters pose
    // mode, X visual walking; L1, L2, start and the arrows damp, lie down, change gait or speed).
    constexpr std::uint16_t kFirmware = 0xF42E;
    std::uint16_t mask = 0;
    for (const auto part : std::views::split(combo, '+'))
    {
        const std::string_view name(part.begin(), part.end());
        const auto * const it = std::ranges::find(kButtons, name);
        if (it == kButtons.end())
        {
            throw std::invalid_argument(
                std::format("'{}' in '{}' is not a button of Unitree's remote", name, combo));
        }
        mask |= static_cast<std::uint16_t>(
            1U << static_cast<unsigned>(std::distance(kButtons.begin(), it)));
    }
    if (mask == 0)
    {
        throw std::invalid_argument("an empty combination of the remote's buttons");
    }
    if ((mask & kFirmware) != 0)
    {
        throw std::invalid_argument(std::format(
            "'{}' uses a button the B2's firmware acts on (L1, L2, start, select, X, the arrows)",
            combo));
    }
    return mask;
}

ImuCheck checkImu(const std::array<float, 4> & quat_wxyz, const std::array<float, 3> & accel)
{
    const double w = quat_wxyz[0];
    const double x = quat_wxyz[1];
    const double y = quat_wxyz[2];
    const double z = quat_wxyz[3];
    // The third row of the body-to-world rotation: the world's up axis in the body frame.
    const std::array<double, 3> up{
        2.0 * ((x * z) - (w * y)), 2.0 * ((y * z) + (w * x)), 1.0 - (2.0 * ((x * x) + (y * y)))};
    const double up_norm = std::hypot(up[0], up[1], up[2]);
    ImuCheck check;
    check.accel_norm_mps2 = std::hypot(accel[0], accel[1], accel[2]);
    if (up_norm <= 0.0 || check.accel_norm_mps2 <= 0.0)
    {
        check.axis_error_rad = std::numbers::pi;
        return check;
    }
    const double cosine = ((up[0] * accel[0]) + (up[1] * accel[1]) + (up[2] * accel[2]))
                          / (up_norm * check.accel_norm_mps2);
    check.axis_error_rad = std::acos(std::clamp(cosine, -1.0, 1.0));
    return check;
}

bool modeAcceptsMove(std::uint8_t mode)
{
    // 1 balance stand, 3 locomotion (Unitree's SportModeState.mode), and 2: the B2's normal
    // controller stays in pose mode after Pose(false). Velocity is refused while a
    // posture is held whatever the mode.
    return mode == 1 || mode == 2 || mode == 3;
}

bool modeAcceptsPosture(std::uint8_t mode)
{
    // 1 balance stand, 2 the normal controller's pose mode (entered by Pose or the remote's
    // select), 20 the ai controller's Euler pose (Unitree's B2 AI Motion doc).
    return mode == 1 || mode == 2 || mode == 20;
}

bool modeAllowsBalanceStand(std::uint8_t mode)
{
    // 6 joint lock (Unitree's SportModeState.mode); not 5 lying, 7 damping or 8 recovery.
    return mode == 6;
}

bool modeAllowsControllerSwitch(std::uint8_t mode)
{
    // 5 lying, 7 damping (Unitree's SportModeState.mode): the robot is on the ground.
    return mode == 5 || mode == 7;
}

bool requestAllowed(SportApi api, const RequestGate & gate)
{
    if (api == SportApi::kStopMove)
    {
        return true;
    }
    if (gate.stopping || !gate.mode_ok)
    {
        return false;
    }
    if (!gate.stopped)
    {
        return true;
    }
    return api != SportApi::kMove && api != SportApi::kStandUp && api != SportApi::kStandDown
           && api != SportApi::kBalanceStand;
}

bool isStale(double age_s, double timeout_s)
{
    return !(age_s <= timeout_s);
}

std::optional<std::string> rangeError(std::string_view name, double value, double lo, double hi)
{
    if (std::isnan(value) || value < lo || value > hi)
    {
        return std::format("{} is {}; it must lie in [{}, {}]", name, value, lo, hi);
    }
    return std::nullopt;
}

}  // namespace sighthound_adapter
