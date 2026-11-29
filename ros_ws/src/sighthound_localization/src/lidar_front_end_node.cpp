/**
 * @file lidar_front_end_node.cpp
 * @brief Republishes the lidar driver's cloud in FAST-LIO's Velodyne layout, without the robot's
 *        own body, for every consumer of the cloud (FAST-LIO, the scan, the costmaps).
 */

#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sighthound_localization/lidar_cloud.hpp"
#include "sighthound_localization/odom_math.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace sighthound_localization
{

/**
 * @brief Converts each cloud on `cloud_in` with convertCloud() and publishes it on `cloud_out`.
 * @details The body box is tested in `base_frame_id`; clouds are dropped until the transform from
 *          the cloud's frame to it is known, so the body never reaches a map.
 */
class LidarFrontEnd : public rclcpp::Node
{
public:
    explicit LidarFrontEnd(const rclcpp::NodeOptions & options)
        : rclcpp::Node("lidar_front_end", options)
    {
        layout_.time_field = declare_parameter<std::string>("time_field", "timestamp");
        layout_.time_scale_s = declare_parameter<double>("time_scale_s", 1.0);
        layout_.time_is_absolute = declare_parameter<bool>("time_is_absolute", true);
        layout_.ring_field = declare_parameter<std::string>("ring_field", "ring");
        layout_.intensity_field = declare_parameter<std::string>("intensity_field", "intensity");
        base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_link");
        const auto box_min =
            declare_parameter<std::vector<double>>("body_box_min_m", {-0.65, -0.35, -0.65});
        const auto box_max =
            declare_parameter<std::vector<double>>("body_box_max_m", {0.65, 0.35, 0.25});
        min_range_m_ = declare_parameter<double>("min_range_m", 0.1);
        max_range_m_ = declare_parameter<double>("max_range_m", 0.0);
        max_stamp_lag_s_ = declare_parameter<double>("max_stamp_lag_s", 0.5);
        const std::initializer_list<std::tuple<const char *, double, double, double>> ranges{
            {"min_range_m", min_range_m_, 0.0, 100.0},
            {"max_range_m", max_range_m_, 0.0, 1000.0},
            {"time_scale_s", layout_.time_scale_s, 1e-12, 1.0},
            {"max_stamp_lag_s", max_stamp_lag_s_, 0.0, 60.0},
        };
        for (const auto & [name, value, lo, hi] : ranges)
        {
            if (const auto error = rangeError(name, value, lo, hi))
            {
                throw std::invalid_argument(*error);
            }
        }
        if (box_min.size() != 3 || box_max.size() != 3)
        {
            throw std::invalid_argument("body_box_min_m and body_box_max_m need three values each");
        }
        for (std::size_t i = 0; i < 3; ++i)
        {
            if (box_min[i] >= box_max[i])
            {
                throw std::invalid_argument(
                    "body_box_min_m must be below body_box_max_m on each axis");
            }
            box_.min_m[i] = box_min[i];
            box_.max_m[i] = box_max[i];
        }

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
        pub_ =
            create_publisher<sensor_msgs::msg::PointCloud2>("cloud_out", rclcpp::SensorDataQoS());
        sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "cloud_in",
            rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg) { onCloud(*msg); });
    }

private:
    void onCloud(const sensor_msgs::msg::PointCloud2 & msg)
    {
        // The lidar is rigid on the trunk: one lookup, then the box rides in the lidar frame.
        if (!box_.enabled && !lookUpMount(msg.header.frame_id))
        {
            return;
        }
        auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
        const CloudStats stats = convertCloud(msg, layout_, box_, min_range_m_, max_range_m_, *out);
        // A lidar on its own clock puts every scan seconds off the IMU and TF: FAST-LIO
        // diverges and the collision monitor holds the robot as if the lidar were gone.
        const double lag_s =
            (now() - rclcpp::Time(out->header.stamp, get_clock()->get_clock_type())).seconds();
        if (std::abs(lag_s) > max_stamp_lag_s_)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                steady_clock_,
                5000,
                "Cloud stamped %.3f s %s this host's clock (limit %.2f s): the lidar is on a "
                "clock of its own. Stamp with the host's (rslidar_sdk use_lidar_clock: false) or "
                "sync it (PTP).",
                std::abs(lag_s),
                lag_s > 0.0 ? "behind" : "ahead of",
                max_stamp_lag_s_);
        }
        RCLCPP_INFO_THROTTLE(
            get_logger(),
            steady_clock_,
            10000,
            "Cloud: kept %zu, body %zu, out of range %zu, invalid %zu; time %s, ring %s",
            stats.kept,
            stats.body,
            stats.range,
            stats.invalid,
            stats.have_time ? "per point" : "missing (FAST-LIO estimates it)",
            stats.have_ring ? "present" : "missing");
        pub_->publish(std::move(out));
    }

    bool lookUpMount(const std::string & cloud_frame)
    {
        if (!tf_buffer_->canTransform(base_frame_id_, cloud_frame, tf2::TimePointZero))
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                steady_clock_,
                5000,
                "Waiting for %s -> %s; dropping clouds until the body box can be placed",
                base_frame_id_.c_str(),
                cloud_frame.c_str());
            return false;
        }
        geometry_msgs::msg::TransformStamped tf;
        try
        {
            tf = tf_buffer_->lookupTransform(base_frame_id_, cloud_frame, tf2::TimePointZero);
        }
        catch (const tf2::TransformException & e)
        {
            // The transform can drop out of the buffer between the check and the lookup.
            RCLCPP_WARN_THROTTLE(
                get_logger(), steady_clock_, 5000, "Body box not placed: %s", e.what());
            return false;
        }
        const auto & q = tf.transform.rotation;
        const double xx = q.x * q.x;
        const double yy = q.y * q.y;
        const double zz = q.z * q.z;
        box_.rotation = {
            1.0 - 2.0 * (yy + zz),
            2.0 * (q.x * q.y - q.z * q.w),
            2.0 * (q.x * q.z + q.y * q.w),
            2.0 * (q.x * q.y + q.z * q.w),
            1.0 - 2.0 * (xx + zz),
            2.0 * (q.y * q.z - q.x * q.w),
            2.0 * (q.x * q.z - q.y * q.w),
            2.0 * (q.y * q.z + q.x * q.w),
            1.0 - 2.0 * (xx + yy)};
        box_.translation_m = {
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z};
        box_.enabled = true;
        RCLCPP_INFO(
            get_logger(),
            "Body box placed: %s in %s at (%.3f, %.3f, %.3f) m",
            cloud_frame.c_str(),
            base_frame_id_.c_str(),
            box_.translation_m[0],
            box_.translation_m[1],
            box_.translation_m[2]);
        return true;
    }

    CloudLayout layout_;
    BodyBox box_;
    std::string base_frame_id_;
    double min_range_m_ = 0.1;
    double max_range_m_ = 0.0;
    double max_stamp_lag_s_ = 0.5;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
    // The ROS clock freezes with the simulator; logs throttle on wall time.
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
};

}  // namespace sighthound_localization

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    int code = 0;
    try
    {
        rclcpp::spin(
            std::make_shared<sighthound_localization::LidarFrontEnd>(rclcpp::NodeOptions()));
    }
    catch (const std::exception & e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("lidar_front_end"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
