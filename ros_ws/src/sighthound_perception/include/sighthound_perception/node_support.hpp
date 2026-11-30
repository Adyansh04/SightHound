/**
 * @file node_support.hpp
 * @brief What the nodes share: checked parameters, message views and the xyz cloud.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <span>
#include <string>

#include "sighthound_perception/image_view.hpp"
#include "sighthound_perception/params.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

/// A count parameter; a negative value stops the node at start.
[[nodiscard]] inline std::size_t countParam(
    rclcpp::Node & node, const std::string & name, std::size_t fallback)
{
    return countOf(
        name, node.declare_parameter<std::int64_t>(name, static_cast<std::int64_t>(fallback)));
}

/// An int parameter within [min, max]; another value stops the node at start.
[[nodiscard]] inline int intParam(
    rclcpp::Node & node, const std::string & name, int fallback, int min, int max)
{
    return intWithin(name, node.declare_parameter<std::int64_t>(name, fallback), min, max);
}

/// A message's image as a checked view; the message must outlive it.
[[nodiscard]] inline ImageRef refOf(const sensor_msgs::msg::Image & image)
{
    return {
        .encoding = image.encoding,
        .width = image.width,
        .height = image.height,
        .step = image.step,
        .big_endian = image.is_bigendian != 0,
        .data = image.data};
}

/// A camera info's intrinsics and the size they were calibrated at.
[[nodiscard]] inline Pinhole intrinsicsOf(const sensor_msgs::msg::CameraInfo & info)
{
    return {
        .fx = info.k[0],
        .fy = info.k[4],
        .cx = info.k[2],
        .cy = info.k[5],
        .width = static_cast<int>(info.width),
        .height = static_cast<int>(info.height)};
}

/// The cloud's points as an unorganised xyz float cloud; the header is the caller's.
inline void fillXyz(
    sensor_msgs::msg::PointCloud2 & cloud, std::span<const std::array<float, 3>> points)
{
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): the ROS API takes the fields so
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    if (!points.empty())
    {
        std::memcpy(cloud.data.data(), points.data(), points.size() * sizeof(points[0]));
    }
}

}  // namespace sighthound_perception
