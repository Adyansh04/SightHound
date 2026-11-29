/**
 * @file odom_math.cpp
 * @brief Frame and staleness math for the odom -> base publisher.
 */

#include "sighthound_localization/odom_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

namespace sighthound_localization
{

std::optional<OdometrySource> parseOdometrySource(std::string_view name)
{
    if (name == "ground_truth")
    {
        return OdometrySource::kGroundTruth;
    }
    if (name == "fast_lio")
    {
        return OdometrySource::kFastLio;
    }
    if (name == "sport_mode")
    {
        return OdometrySource::kSportMode;
    }
    return std::nullopt;
}

bool isUsablePose(const Pose3d & pose)
{
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z))
    {
        return false;
    }
    const double norm2 =
        pose.q.w * pose.q.w + pose.q.x * pose.q.x + pose.q.y * pose.q.y + pose.q.z * pose.q.z;
    return std::isfinite(norm2) && norm2 >= kMinQuaternionNorm2;
}

namespace
{
Quaternion multiply(const Quaternion & a, const Quaternion & b)
{
    return Quaternion{
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

/// q * (0, v) * q^-1, for a unit q.
void rotate(const Quaternion & q, double & x, double & y, double & z)
{
    // v' = v + w t + q_vec x t, with t = 2 (q_vec x v).
    const double tx = 2.0 * (q.y * z - q.z * y);
    const double ty = 2.0 * (q.z * x - q.x * z);
    const double tz = 2.0 * (q.x * y - q.y * x);

    const double rx = x + q.w * tx + q.y * tz - q.z * ty;
    const double ry = y + q.w * ty + q.z * tx - q.x * tz;
    const double rz = z + q.w * tz + q.x * ty - q.y * tx;
    x = rx;
    y = ry;
    z = rz;
}
}  // namespace

Pose3d composePose(const Pose3d & a, const Pose3d & b)
{
    Pose3d out;
    out.x = b.x;
    out.y = b.y;
    out.z = b.z;
    rotate(a.q, out.x, out.y, out.z);
    out.x += a.x;
    out.y += a.y;
    out.z += a.z;
    out.q = multiply(a.q, b.q);
    return out;
}

Pose3d invertPose(const Pose3d & pose)
{
    Pose3d out;
    // Conjugate, which is the inverse for the unit quaternions this deals in.
    out.q = Quaternion{-pose.q.x, -pose.q.y, -pose.q.z, pose.q.w};
    out.x = -pose.x;
    out.y = -pose.y;
    out.z = -pose.z;
    rotate(out.q, out.x, out.y, out.z);
    return out;
}

Quaternion yawToQuaternion(double yaw)
{
    Quaternion q;
    q.z = std::sin(yaw * 0.5);
    q.w = std::cos(yaw * 0.5);
    return q;
}

double quaternionToYaw(const Quaternion & q)
{
    return wrapAngle(
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
}

double tiltFromVertical(const Quaternion & q)
{
    // R22 of the rotation matrix is the body +z projected onto the world +z.
    const double cos_tilt = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    return std::acos(std::clamp(cos_tilt, -1.0, 1.0));
}

GroundSplit splitGroundProjection(double x, double y, double z, const Quaternion & q, double yaw)
{
    GroundSplit out;
    out.footprint.x = x;
    out.footprint.y = y;
    out.footprint.yaw = yaw;
    // Not a rotated offset: the footprint sits directly beneath the body, so only z remains.
    out.child_z = z;

    // Rz(-yaw) * q. A pure -z left operand collapses the Hamilton product to these four terms.
    const double s = std::sin(-yaw * 0.5);
    const double c = std::cos(-yaw * 0.5);
    out.tilt.w = c * q.w - s * q.z;
    out.tilt.x = c * q.x - s * q.y;
    out.tilt.y = c * q.y + s * q.x;
    out.tilt.z = c * q.z + s * q.w;
    return out;
}

Quaternion composeAttitude(double yaw, const Quaternion & tilt)
{
    // Rz(yaw) * tilt, the exact inverse of the Rz(-yaw) * q that split it.
    return multiply(yawToQuaternion(yaw), tilt);
}

Quaternion composeRotation(const Quaternion & a, const Quaternion & b)
{
    return multiply(a, b);
}

Quaternion invertRotation(const Quaternion & q)
{
    return Quaternion{-q.x, -q.y, -q.z, q.w};
}

Quaternion slerp(const Quaternion & from, const Quaternion & to, double t)
{
    t = std::clamp(t, 0.0, 1.0);

    double dot = from.x * to.x + from.y * to.y + from.z * to.z + from.w * to.w;
    // q and -q are the same rotation; flip so the interpolation takes the short way.
    Quaternion end = to;
    if (dot < 0.0)
    {
        end = Quaternion{-to.x, -to.y, -to.z, -to.w};
        dot = -dot;
    }

    // Near-parallel, sin(theta) -> 0. Lerp is accurate there, and it is the common case.
    double scale_from = 1.0 - t;
    double scale_to = t;
    if (dot < 0.9995)
    {
        const double theta = std::acos(std::clamp(dot, -1.0, 1.0));
        const double sin_theta = std::sin(theta);
        scale_from = std::sin((1.0 - t) * theta) / sin_theta;
        scale_to = std::sin(t * theta) / sin_theta;
    }

    const Quaternion out{
        scale_from * from.x + scale_to * end.x,
        scale_from * from.y + scale_to * end.y,
        scale_from * from.z + scale_to * end.z,
        scale_from * from.w + scale_to * end.w};
    const double norm = std::sqrt(out.w * out.w + out.x * out.x + out.y * out.y + out.z * out.z);
    if (norm < 1e-9)
    {
        return from;
    }
    return Quaternion{out.x / norm, out.y / norm, out.z / norm, out.w / norm};
}

double wrapAngle(double angle)
{
    // remainder() gives [-pi, pi]; -pi maps to +pi so each angle has one representation.
    const double wrapped = std::remainder(angle, 2.0 * std::numbers::pi);
    return (wrapped <= -std::numbers::pi) ? wrapped + 2.0 * std::numbers::pi : wrapped;
}

PlanarTwist toBodyTwist(const PlanarTwist & world_twist, double yaw)
{
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    PlanarTwist body;
    body.vx = world_twist.vx * c + world_twist.vy * s;
    body.vy = -world_twist.vx * s + world_twist.vy * c;
    body.omega = world_twist.omega;
    return body;
}

bool isStale(double elapsed_s, double timeout_s)
{
    return !(elapsed_s <= timeout_s);
}

SourceWatchdog::SourceWatchdog(double source_timeout_s, double wall_timeout_s)
    : source_timeout_s_(source_timeout_s), wall_timeout_s_(wall_timeout_s)
{
    for (const double timeout_s : {source_timeout_s, wall_timeout_s})
    {
        if (!std::isfinite(timeout_s) || timeout_s <= 0.0)
        {
            throw std::invalid_argument(
                std::format("a staleness budget must be finite and positive, got {} s", timeout_s));
        }
    }
}

void SourceWatchdog::onSample(std::int64_t stamp_ns, double ros_s, double wall_s)
{
    if (!have_sample_ || stamp_ns != stamp_ns_)
    {
        advance_ros_s_ = ros_s;
        advance_wall_s_ = wall_s;
        new_stamp_ = true;
    }
    stamp_ns_ = stamp_ns;
    have_sample_ = true;
}

bool SourceWatchdog::stale(double ros_s, double wall_s) const
{
    return !have_sample_ || isStale(rosElapsed(ros_s), source_timeout_s_)
           || isStale(wallElapsed(wall_s), wall_timeout_s_);
}

double SourceWatchdog::rosElapsed(double ros_s) const
{
    return ros_s - advance_ros_s_;
}

double SourceWatchdog::wallElapsed(double wall_s) const
{
    return wall_s - advance_wall_s_;
}

bool SourceWatchdog::hasNewStamp() const
{
    return new_stamp_;
}

void SourceWatchdog::markPublished()
{
    new_stamp_ = false;
}

void SourceWatchdog::reset()
{
    have_sample_ = false;
    new_stamp_ = false;
}

ImpliedRates impliedRates(const PlanarPose & previous, const PlanarPose & next, double dt_s)
{
    const double span_s = std::max(dt_s, kMinTwistDtS);
    return ImpliedRates{
        .speed_mps = std::hypot(next.x - previous.x, next.y - previous.y) / span_s,
        .yaw_rate_rps = std::abs(wrapAngle(next.yaw - previous.yaw)) / span_s};
}

bool isJump(const ImpliedRates & rates, double max_speed_mps, double max_yaw_rate_rps)
{
    return !(rates.speed_mps <= max_speed_mps && rates.yaw_rate_rps <= max_yaw_rate_rps);
}

std::optional<std::string> rangeError(std::string_view name, double value, double lo, double hi)
{
    if (std::isnan(value) || value < lo || value > hi)
    {
        return std::format("{} is {}; it must lie in [{}, {}]", name, value, lo, hi);
    }
    return std::nullopt;
}

std::array<double, 36> diagonalCovariance(double value)
{
    std::array<double, 36> covariance{};
    for (std::size_t i = 0; i < 6; ++i)
    {
        covariance[i * 6 + i] = value;
    }
    return covariance;
}

std::optional<double> heightFromFeet(
    std::span<const Pose3d> feet_in_body, const Quaternion & tilt, double sole_below_foot_m)
{
    const Pose3d level{.x = 0.0, .y = 0.0, .z = 0.0, .q = tilt};
    std::optional<double> height;
    for (const Pose3d & foot : feet_in_body)
    {
        const double below = -composePose(level, foot).z;
        height = std::max(height.value_or(below), below);
    }
    if (height.has_value())
    {
        *height += sole_below_foot_m;
    }
    return height;
}

}  // namespace sighthound_localization
