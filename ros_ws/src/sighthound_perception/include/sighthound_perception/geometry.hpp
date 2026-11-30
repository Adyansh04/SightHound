/**
 * @file geometry.hpp
 * @brief Points, 3 x 3 rotations and angles shared by the fit, the shape match and the stations.
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace sighthound_perception
{

/// A point, m: in the map frame unless a function says otherwise.
struct Point3
{
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
};

using Vec3 = std::array<double, 3>;
using Mat3 = std::array<double, 9>;  ///< Row-major.

inline constexpr Mat3 kIdentity{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
inline constexpr double kDegToRad = std::numbers::pi / 180.0;

/// An angle taken into (-pi, pi].
[[nodiscard]] inline double wrapAngle(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

/// The smaller angle between two headings of a line (modulo pi), rad.
[[nodiscard]] inline double lineAngleBetween(double a, double b)
{
    const double d = std::fmod(std::abs(a - b), std::numbers::pi);
    return std::min(d, std::numbers::pi - d);
}

/// The heading about z of the orientation with these quaternion components, rad.
[[nodiscard]] inline double yawOf(double x, double y, double z, double w)
{
    return std::atan2(2.0 * ((w * z) + (x * y)), 1.0 - (2.0 * ((y * y) + (z * z))));
}

[[nodiscard]] inline Mat3 multiply(const Mat3 & a, const Mat3 & b)
{
    Mat3 out{};
    for (std::size_t r = 0; r < 3; ++r)
    {
        for (std::size_t c = 0; c < 3; ++c)
        {
            out[(r * 3) + c] =
                (a[r * 3] * b[c]) + (a[(r * 3) + 1] * b[3 + c]) + (a[(r * 3) + 2] * b[6 + c]);
        }
    }
    return out;
}

[[nodiscard]] inline Vec3 rotated(const Mat3 & m, const Vec3 & v)
{
    return {
        (m[0] * v[0]) + (m[1] * v[1]) + (m[2] * v[2]),
        (m[3] * v[0]) + (m[4] * v[1]) + (m[5] * v[2]),
        (m[6] * v[0]) + (m[7] * v[1]) + (m[8] * v[2])};
}

/// @p v turned by the inverse (the transpose) of @p m.
[[nodiscard]] inline Vec3 unrotated(const Mat3 & m, const Vec3 & v)
{
    return {
        (m[0] * v[0]) + (m[3] * v[1]) + (m[6] * v[2]),
        (m[1] * v[0]) + (m[4] * v[1]) + (m[7] * v[2]),
        (m[2] * v[0]) + (m[5] * v[1]) + (m[8] * v[2])};
}

[[nodiscard]] inline Mat3 aboutZ(double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0};
}

[[nodiscard]] inline Mat3 aboutX(double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c};
}

[[nodiscard]] inline Mat3 aboutY(double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c};
}

[[nodiscard]] inline Vec3 vec(const Point3 & p)
{
    return {p.x, p.y, p.z};
}

[[nodiscard]] inline Point3 point(const Vec3 & v)
{
    return {
        .x = static_cast<float>(v[0]),
        .y = static_cast<float>(v[1]),
        .z = static_cast<float>(v[2])};
}

[[nodiscard]] inline double separation(const Vec3 & a, const Vec3 & b)
{
    return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

}  // namespace sighthound_perception
