/**
 * @file tf_support.hpp
 * @brief TF lookups that report why a transform is missing instead of throwing.
 */

#pragma once

#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>

#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace sighthound_perception
{

/**
 * @brief The transform from @p source to @p target at @p stamp.
 * @param[in]  buffer    TF's buffer.
 * @param[in]  target    The frame the transform leads to.
 * @param[in]  source    The frame it leads from.
 * @param[in]  stamp     When.
 * @param[in]  timeout_s How long to wait for it, s.
 * @param[out] error     The reason when it is not there.
 * @return The transform, or none.
 */
[[nodiscard]] inline std::optional<tf2::Transform> lookupAt(
    const tf2_ros::Buffer & buffer,
    const std::string & target,
    const std::string & source,
    const rclcpp::Time & stamp,
    double timeout_s,
    std::string & error)
{
    try
    {
        tf2::Transform t;
        tf2::fromMsg(
            buffer.lookupTransform(target, source, stamp, rclcpp::Duration::from_seconds(timeout_s))
                .transform,
            t);
        return t;
    }
    catch (const tf2::TransformException & failure)
    {
        error = failure.what();
        return std::nullopt;
    }
}

/// As lookupAt(), for the newest transform, without waiting.
[[nodiscard]] inline std::optional<tf2::Transform> lookupLatest(
    const tf2_ros::Buffer & buffer,
    const std::string & target,
    const std::string & source,
    std::string & error)
{
    try
    {
        tf2::Transform t;
        tf2::fromMsg(buffer.lookupTransform(target, source, tf2::TimePointZero).transform, t);
        return t;
    }
    catch (const tf2::TransformException & failure)
    {
        error = failure.what();
        return std::nullopt;
    }
}

}  // namespace sighthound_perception
