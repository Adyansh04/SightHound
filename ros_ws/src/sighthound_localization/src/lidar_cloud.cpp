/**
 * @file lidar_cloud.cpp
 * @brief Converts a lidar driver's cloud to FAST-LIO's Velodyne layout, without the body.
 */

#include "sighthound_localization/lidar_cloud.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string>

namespace sighthound_localization
{

namespace
{
using sensor_msgs::msg::PointField;

// The output layout: x, y, z, intensity (float32), ring (uint16), time (float32), 4-byte aligned.
constexpr std::uint32_t kOffsetX = 0;
constexpr std::uint32_t kOffsetY = 4;
constexpr std::uint32_t kOffsetZ = 8;
constexpr std::uint32_t kOffsetIntensity = 12;
constexpr std::uint32_t kOffsetRing = 16;
constexpr std::uint32_t kOffsetTime = 20;
constexpr std::uint32_t kPointStep = 24;

// Bytes readField() reads at the field's offset; zero for a datatype it does not know.
std::uint32_t readWidth(const PointField & field)
{
    // PointField has no 64-bit integer type: Isaac Sim's nanosecond timestamp comes as two uint32.
    if (field.count == 2 && field.datatype == PointField::UINT32)
    {
        return 8;
    }
    switch (field.datatype)
    {
        case PointField::INT8:
        case PointField::UINT8:
            return 1;
        case PointField::INT16:
        case PointField::UINT16:
            return 2;
        case PointField::INT32:
        case PointField::UINT32:
        case PointField::FLOAT32:
            return 4;
        case PointField::FLOAT64:
            return 8;
        default:
            return 0;
    }
}

// The field of that name, if every point holds all of it: a layout that puts it past the point's
// end would read into the next point, or past the buffer for the last one.
std::optional<PointField> findField(
    const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
    if (name.empty())
    {
        return std::nullopt;
    }
    for (const PointField & field : cloud.fields)
    {
        if (field.name == name)
        {
            const std::uint64_t end = std::uint64_t{field.offset} + readWidth(field);
            return end <= cloud.point_step ? std::optional<PointField>(field) : std::nullopt;
        }
    }
    return std::nullopt;
}

template <typename T>
double readAs(const std::uint8_t * at)
{
    T value{};
    std::memcpy(&value, at, sizeof(T));
    return static_cast<double>(value);
}

// One field of one point as a double, whatever its datatype; NaN for an unknown datatype.
double readField(const std::uint8_t * point, const PointField & field)
{
    const std::uint8_t * at = point + field.offset;
    if (field.count == 2 && field.datatype == PointField::UINT32)
    {
        return readAs<std::uint64_t>(at);
    }
    switch (field.datatype)
    {
        case PointField::INT8:
            return readAs<std::int8_t>(at);
        case PointField::UINT8:
            return readAs<std::uint8_t>(at);
        case PointField::INT16:
            return readAs<std::int16_t>(at);
        case PointField::UINT16:
            return readAs<std::uint16_t>(at);
        case PointField::INT32:
            return readAs<std::int32_t>(at);
        case PointField::UINT32:
            return readAs<std::uint32_t>(at);
        case PointField::FLOAT32:
            return readAs<float>(at);
        case PointField::FLOAT64:
            return readAs<double>(at);
        default:
            return std::numeric_limits<double>::quiet_NaN();
    }
}

PointField makeField(const char * name, std::uint32_t offset, std::uint8_t datatype)
{
    PointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = datatype;
    field.count = 1;
    return field;
}

template <typename T>
void write(std::uint8_t * at, T value)
{
    std::memcpy(at, &value, sizeof(T));
}

bool insideBox(const BodyBox & box, double x, double y, double z)
{
    const auto & r = box.rotation;
    const auto & t = box.translation_m;
    const double bx = (r[0] * x) + (r[1] * y) + (r[2] * z) + t[0];
    const double by = (r[3] * x) + (r[4] * y) + (r[5] * z) + t[1];
    const double bz = (r[6] * x) + (r[7] * y) + (r[8] * z) + t[2];
    return bx >= box.min_m[0] && bx <= box.max_m[0] && by >= box.min_m[1] && by <= box.max_m[1]
           && bz >= box.min_m[2] && bz <= box.max_m[2];
}
}  // namespace

// NOLINTNEXTLINE(readability-function-cognitive-complexity): one pass over the fields
CloudStats convertCloud(
    const sensor_msgs::msg::PointCloud2 & in,
    const CloudLayout & layout,
    const BodyBox & box,
    double min_range_m,
    double max_range_m,
    sensor_msgs::msg::PointCloud2 & out)
{
    CloudStats stats;
    const std::optional<PointField> fx = findField(in, "x");
    const std::optional<PointField> fy = findField(in, "y");
    const std::optional<PointField> fz = findField(in, "z");
    const std::optional<PointField> time = findField(in, layout.time_field);
    const std::optional<PointField> ring = findField(in, layout.ring_field);
    const std::optional<PointField> intensity = findField(in, layout.intensity_field);
    stats.have_time = time.has_value();
    stats.have_ring = ring.has_value();

    out.header = in.header;
    out.height = 1;
    out.is_bigendian = false;
    out.is_dense = true;
    out.point_step = kPointStep;
    out.width = 0;
    out.row_step = 0;
    out.data.clear();
    out.fields = {
        makeField("x", kOffsetX, PointField::FLOAT32),
        makeField("y", kOffsetY, PointField::FLOAT32),
        makeField("z", kOffsetZ, PointField::FLOAT32),
        makeField("intensity", kOffsetIntensity, PointField::FLOAT32),
        makeField("ring", kOffsetRing, PointField::UINT16),
        makeField("time", kOffsetTime, PointField::FLOAT32)};
    const std::size_t n = static_cast<std::size_t>(in.width) * in.height;
    // Checked before anything is allocated: a corrupt width must not size the output. Big-endian
    // data is not read: the fields are copied as the host's byte order.
    if (!fx || !fy || !fz || in.point_step == 0 || in.is_bigendian
        || in.data.size() / in.point_step < n)
    {
        return stats;
    }
    out.data.resize(n * kPointStep);

    // Absolute time: the earliest point is the scan start, which FAST-LIO reads as the stamp.
    double scan_start_s = 0.0;
    if (time && layout.time_is_absolute)
    {
        scan_start_s = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < n; ++i)
        {
            const double t = readField(&in.data[i * in.point_step], *time) * layout.time_scale_s;
            if (std::isfinite(t))
            {
                scan_start_s = std::min(scan_start_s, t);
            }
        }
        const double whole = std::floor(scan_start_s);
        // A time outside what the stamp holds (a mis-scaled field) leaves the header's stamp.
        if (std::isfinite(scan_start_s) && whole >= 0.0
            && whole <= static_cast<double>(std::numeric_limits<std::int32_t>::max()))
        {
            out.header.stamp.sec = static_cast<std::int32_t>(whole);
            out.header.stamp.nanosec = static_cast<std::uint32_t>((scan_start_s - whole) * 1e9);
        }
        else
        {
            scan_start_s = 0.0;
        }
    }

    const double min_range2 = min_range_m * min_range_m;
    const double max_range2 =
        max_range_m > 0.0 ? max_range_m * max_range_m : std::numeric_limits<double>::infinity();
    std::size_t kept = 0;
    for (std::size_t i = 0; i < n; ++i)
    {
        const std::uint8_t * point = &in.data[i * in.point_step];
        const double x = readField(point, *fx);
        const double y = readField(point, *fy);
        const double z = readField(point, *fz);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        {
            ++stats.invalid;
            continue;
        }
        const double range2 = (x * x) + (y * y) + (z * z);
        if (range2 < min_range2 || range2 > max_range2)
        {
            ++stats.range;
            continue;
        }
        if (box.enabled && insideBox(box, x, y, z))
        {
            ++stats.body;
            continue;
        }
        double t = time ? readField(point, *time) * layout.time_scale_s - scan_start_s : 0.0;
        if (!std::isfinite(t) || t < 0.0)
        {
            t = 0.0;
        }
        const double ring_value = ring ? readField(point, *ring) : 0.0;
        const double value = intensity ? readField(point, *intensity) : 0.0;

        std::uint8_t * to = &out.data[kept * kPointStep];
        write(to + kOffsetX, static_cast<float>(x));
        write(to + kOffsetY, static_cast<float>(y));
        write(to + kOffsetZ, static_cast<float>(z));
        write(to + kOffsetIntensity, static_cast<float>(std::isfinite(value) ? value : 0.0));
        const double ring_index = std::isfinite(ring_value) ? ring_value : 0.0;
        write(
            to + kOffsetRing,
            static_cast<std::uint16_t>(std::clamp(
                ring_index, 0.0, static_cast<double>(std::numeric_limits<std::uint16_t>::max()))));
        write(to + kOffsetTime, static_cast<float>(t));
        ++kept;
    }
    out.data.resize(kept * kPointStep);
    out.width = static_cast<std::uint32_t>(kept);
    out.row_step = static_cast<std::uint32_t>(kept * kPointStep);
    stats.kept = kept;
    return stats;
}

}  // namespace sighthound_localization
