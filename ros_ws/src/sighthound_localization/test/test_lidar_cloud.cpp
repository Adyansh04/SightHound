/**
 * @file test_lidar_cloud.cpp
 * @brief convertCloud(): layout, per-point time, the body box and invalid points.
 */

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "sighthound_localization/lidar_cloud.hpp"

namespace sighthound_localization
{
namespace
{
using sensor_msgs::msg::PointField;

struct RsPoint
{
    float x, y, z, intensity;
    std::uint16_t ring;
    double timestamp;
};

PointField field(const char * name, std::uint32_t offset, std::uint8_t type)
{
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    return f;
}

// rslidar_sdk's XYZIRT: float32 x y z intensity, uint16 ring, float64 absolute timestamp.
sensor_msgs::msg::PointCloud2 rslidarCloud(const std::vector<RsPoint> & points)
{
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "rslidar";
    cloud.height = 1;
    cloud.width = static_cast<std::uint32_t>(points.size());
    cloud.point_step = 32;
    cloud.fields = {
        field("x", 0, PointField::FLOAT32),
        field("y", 4, PointField::FLOAT32),
        field("z", 8, PointField::FLOAT32),
        field("intensity", 12, PointField::FLOAT32),
        field("ring", 16, PointField::UINT16),
        field("timestamp", 24, PointField::FLOAT64)};
    cloud.data.resize(points.size() * cloud.point_step);
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        std::uint8_t * at = &cloud.data[i * cloud.point_step];
        std::memcpy(at + 0, &points[i].x, 4);
        std::memcpy(at + 4, &points[i].y, 4);
        std::memcpy(at + 8, &points[i].z, 4);
        std::memcpy(at + 12, &points[i].intensity, 4);
        std::memcpy(at + 16, &points[i].ring, 2);
        std::memcpy(at + 24, &points[i].timestamp, 8);
    }
    cloud.row_step = cloud.width * cloud.point_step;
    return cloud;
}

template <typename T>
T readOut(const sensor_msgs::msg::PointCloud2 & cloud, std::size_t i, const char * name)
{
    for (const auto & f : cloud.fields)
    {
        if (f.name == name)
        {
            T value{};
            std::memcpy(&value, &cloud.data[(i * cloud.point_step) + f.offset], sizeof(T));
            return value;
        }
    }
    ADD_FAILURE() << "no field " << name;
    return T{};
}

// The B2's lidar 0.34 m ahead of and 0.27 m above base_link, unrotated.
BodyBox b2Box()
{
    BodyBox box;
    box.min_m = {-0.65, -0.35, -0.65};
    box.max_m = {0.65, 0.35, 0.25};
    box.translation_m = {0.342, 0.0, 0.27};
    box.enabled = true;
    return box;
}

TEST(ConvertCloud, KeepsTheSceneDropsTheBodyAndTimesFromTheFirstPoint)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const auto in = rslidarCloud({
        {5.0F, 1.0F, 0.0F, 40.0F, 7, 100.05},   // a wall: kept
        {0.0F, 0.2F, -0.5F, 9.0F, 30, 100.03},  // the front leg, inside the box: dropped
        {nan, 0.0F, 0.0F, 0.0F, 3, 100.04},     // no return: dropped
        {0.05F, 0.0F, 0.0F, 1.0F, 3, 100.04},   // at the sensor: dropped
        {-3.0F, 2.0F, 1.0F, 12.0F, 2, 100.02},  // kept, the earliest
    });
    sensor_msgs::msg::PointCloud2 out;
    const CloudStats stats = convertCloud(in, CloudLayout{}, b2Box(), 0.1, 0.0, out);

    EXPECT_EQ(stats.kept, 2U);
    EXPECT_EQ(stats.body, 1U);
    EXPECT_EQ(stats.invalid, 1U);
    EXPECT_EQ(stats.range, 1U);
    ASSERT_EQ(out.width, 2U);
    EXPECT_EQ(out.header.frame_id, "rslidar");
    EXPECT_EQ(out.header.stamp.sec, 100);
    EXPECT_NEAR(out.header.stamp.nanosec * 1e-9, 0.02, 1e-6);  // 1 us
    EXPECT_FLOAT_EQ(readOut<float>(out, 0, "x"), 5.0F);
    EXPECT_FLOAT_EQ(readOut<float>(out, 0, "intensity"), 40.0F);
    EXPECT_EQ(readOut<std::uint16_t>(out, 0, "ring"), 7);
    EXPECT_NEAR(readOut<float>(out, 0, "time"), 0.03, 1e-6);  // 1 us after the scan start
    EXPECT_NEAR(readOut<float>(out, 1, "time"), 0.0, 1e-6);
}

TEST(ConvertCloud, WithoutTimeAndRingWritesZeros)
{
    sensor_msgs::msg::PointCloud2 in;
    in.height = 1;
    in.width = 1;
    in.point_step = 12;
    in.fields = {
        field("x", 0, PointField::FLOAT32),
        field("y", 4, PointField::FLOAT32),
        field("z", 8, PointField::FLOAT32)};
    const std::array<float, 3> xyz{2.0F, 0.0F, 0.0F};
    in.data.resize(12);
    std::memcpy(in.data.data(), xyz.data(), 12);
    in.header.stamp.sec = 7;

    sensor_msgs::msg::PointCloud2 out;
    const CloudStats stats = convertCloud(in, CloudLayout{}, BodyBox{}, 0.1, 0.0, out);
    EXPECT_FALSE(stats.have_time);
    EXPECT_FALSE(stats.have_ring);
    ASSERT_EQ(out.width, 1U);
    EXPECT_EQ(out.header.stamp.sec, 7);  // no per-point time: the driver's stamp stands
    EXPECT_EQ(readOut<std::uint16_t>(out, 0, "ring"), 0);
    EXPECT_FLOAT_EQ(readOut<float>(out, 0, "time"), 0.0F);
}

TEST(ConvertCloud, RelativeTimeInNanosecondsAndARangeLimit)
{
    auto in = rslidarCloud({{5.0F, 0.0F, 0.0F, 1.0F, 0, 2.5e7}, {50.0F, 0.0F, 0.0F, 1.0F, 0, 0.0}});
    CloudLayout layout;
    layout.time_scale_s = 1e-9;
    layout.time_is_absolute = false;
    sensor_msgs::msg::PointCloud2 out;
    const CloudStats stats = convertCloud(in, layout, BodyBox{}, 0.1, 30.0, out);
    EXPECT_EQ(stats.range, 1U);  // 50 m is beyond the 30 m limit
    ASSERT_EQ(out.width, 1U);
    EXPECT_NEAR(readOut<float>(out, 0, "time"), 0.025, 1e-6);
}

TEST(ConvertCloud, ReadsIsaacsNanosecondTimestampSplitIntoTwoUint32)
{
    // Isaac Sim 6.2: x y z intensity (float32), timestamp (uint32 x 2: a uint64 of nanoseconds).
    sensor_msgs::msg::PointCloud2 in;
    in.height = 1;
    in.width = 2;
    in.point_step = 24;
    in.fields = {
        field("x", 0, PointField::FLOAT32),
        field("y", 4, PointField::FLOAT32),
        field("z", 8, PointField::FLOAT32),
        field("intensity", 12, PointField::FLOAT32),
        field("timestamp", 16, PointField::UINT32)};
    in.fields.back().count = 2;
    in.data.resize(48);
    const std::array<float, 4> xyz0{5.0F, 0.0F, 0.0F, 0.1F};
    const std::array<float, 4> xyz1{0.0F, 5.0F, 0.0F, 0.1F};
    const std::uint64_t t0 = 7'000'003'392ULL;  // 7.000003392 s
    const std::uint64_t t1 = 7'099'965'488ULL;  // 99.96 ms later
    std::memcpy(in.data.data(), xyz0.data(), 16);
    std::memcpy(in.data.data() + 16, &t0, 8);
    std::memcpy(in.data.data() + 24, xyz1.data(), 16);
    std::memcpy(in.data.data() + 40, &t1, 8);
    CloudLayout layout;
    layout.time_scale_s = 1e-9;
    layout.ring_field = "";
    sensor_msgs::msg::PointCloud2 out;
    const CloudStats stats = convertCloud(in, layout, BodyBox{}, 0.1, 0.0, out);
    EXPECT_TRUE(stats.have_time);
    ASSERT_EQ(out.width, 2U);
    EXPECT_EQ(out.header.stamp.sec, 7);
    EXPECT_NEAR(out.header.stamp.nanosec * 1e-9, 0.000003392, 1e-6);  // 1 us
    EXPECT_NEAR(readOut<float>(out, 1, "time"), 0.099962, 1e-5);      // 10 us
}

TEST(ConvertCloud, AnEmptyOrMalformedCloudGivesAnEmptyOne)
{
    sensor_msgs::msg::PointCloud2 out;
    EXPECT_EQ(
        convertCloud(sensor_msgs::msg::PointCloud2{}, CloudLayout{}, BodyBox{}, 0.1, 0.0, out).kept,
        0U);
    EXPECT_EQ(out.width, 0U);
    auto truncated = rslidarCloud({{5.0F, 0.0F, 0.0F, 1.0F, 0, 1.0}});
    truncated.data.resize(10);  // shorter than one point
    EXPECT_EQ(convertCloud(truncated, CloudLayout{}, BodyBox{}, 0.1, 0.0, out).kept, 0U);
}

TEST(ConvertCloud, AFieldPastThePointsEndIsMissingNotReadOutOfBounds)
{
    auto in = rslidarCloud({{5.0F, 1.0F, 0.0F, 40.0F, 7, 100.05}});
    in.point_step = 28;  // the timestamp (offset 24, 8 bytes) now ends past the point
    in.data.resize(28);
    in.row_step = 28;
    sensor_msgs::msg::PointCloud2 out;
    const CloudStats stats = convertCloud(in, CloudLayout{}, BodyBox{}, 0.1, 0.0, out);
    EXPECT_FALSE(stats.have_time);
    EXPECT_EQ(stats.kept, 1U);
}

TEST(ConvertCloud, AWidthBeyondTheDataGivesAnEmptyCloudWithoutAllocatingIt)
{
    auto in = rslidarCloud({{5.0F, 1.0F, 0.0F, 40.0F, 7, 100.05}});
    in.width = 0xFFFFFFFFU;
    sensor_msgs::msg::PointCloud2 out;
    const CloudStats stats = convertCloud(in, CloudLayout{}, BodyBox{}, 0.1, 0.0, out);
    EXPECT_EQ(stats.kept, 0U);
    EXPECT_EQ(out.width, 0U);
    EXPECT_TRUE(out.data.empty());
    EXPECT_EQ(out.data.capacity(), 0U);
}

TEST(ConvertCloud, BigEndianInputIsNotRead)
{
    auto in = rslidarCloud({{5.0F, 1.0F, 0.0F, 40.0F, 7, 100.05}});
    in.is_bigendian = true;
    sensor_msgs::msg::PointCloud2 out;
    EXPECT_EQ(convertCloud(in, CloudLayout{}, BodyBox{}, 0.1, 0.0, out).kept, 0U);
}

TEST(ConvertCloud, ARingOutsideUint16IsClampedNotUndefined)
{
    auto in = rslidarCloud({{5.0F, 1.0F, 0.0F, 40.0F, 7, 100.05}});
    in.fields[4] = field("ring", 16, PointField::FLOAT32);
    const float negative = -3.0F;
    std::memcpy(&in.data[16], &negative, 4);
    sensor_msgs::msg::PointCloud2 out;
    ASSERT_EQ(convertCloud(in, CloudLayout{}, BodyBox{}, 0.1, 0.0, out).kept, 1U);
    EXPECT_EQ(readOut<std::uint16_t>(out, 0, "ring"), 0);
    const float huge = 1.0e9F;
    std::memcpy(&in.data[16], &huge, 4);
    ASSERT_EQ(convertCloud(in, CloudLayout{}, BodyBox{}, 0.1, 0.0, out).kept, 1U);
    EXPECT_EQ(readOut<std::uint16_t>(out, 0, "ring"), 65535);
}

TEST(ConvertCloud, ATimeBeyondTheStampKeepsTheHeadersStamp)
{
    auto in = rslidarCloud({{5.0F, 1.0F, 0.0F, 40.0F, 7, 1.0e15}});
    in.header.stamp.sec = 12;
    sensor_msgs::msg::PointCloud2 out;
    ASSERT_EQ(convertCloud(in, CloudLayout{}, BodyBox{}, 0.1, 0.0, out).kept, 1U);
    EXPECT_EQ(out.header.stamp.sec, 12);
}

}  // namespace
}  // namespace sighthound_localization
