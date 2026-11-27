/**
 * @file lidar_depth_node.cpp
 * @brief A depth image for a colour camera without depth, from the lidar: each cloud projected into
 *        the camera, published as the RealSense driver names aligned depth, so canopy maps with it.
 */

#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <utility>
#include <vector>

#include "sighthound_perception/lidar_depth.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;

/**
 * @class LidarDepthNode
 * @brief Projects each lidar cloud into one camera and publishes it as that camera's depth.
 */
class LidarDepthNode : public rclcpp::Node
{
public:
    explicit LidarDepthNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
        : rclcpp::Node("lidar_depth", options), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
    {
        rule_.half_px = static_cast<int>(declare_parameter<int>("splat_half_px", rule_.half_px));
        rule_.min_m = static_cast<float>(declare_parameter<double>("min_depth_m", rule_.min_m));
        rule_.max_m = static_cast<float>(declare_parameter<double>("max_depth_m", rule_.max_m));
        period_s_ = declare_parameter<double>("period_s", period_s_);
        // Relative names: the launch file remaps them to the camera's and the lidar's topics.
        depth_pub_ = create_publisher<Image>("depth/image_raw", rclcpp::SensorDataQoS());
        info_pub_ = create_publisher<CameraInfo>("depth/camera_info", rclcpp::SensorDataQoS());
        info_sub_ = create_subscription<CameraInfo>(
            "color/camera_info",
            rclcpp::SensorDataQoS(),
            [this](const CameraInfo::ConstSharedPtr & info) { info_ = info; });
        cloud_sub_ = create_subscription<PointCloud2>(
            "points", rclcpp::SensorDataQoS(), [this](const PointCloud2::ConstSharedPtr & cloud) {
                onCloud(*cloud);
            });
    }

private:
    void onCloud(const PointCloud2 & cloud)
    {
        if (info_ == nullptr || info_->k[0] <= 0.0 || depth_pub_->get_subscription_count() == 0)
        {
            return;
        }
        // Only every period_s: the world model needs depth beside a keyframe, not each cloud.
        const rclcpp::Time stamp(cloud.header.stamp, get_clock()->get_clock_type());
        if (last_ && (stamp - *last_).seconds() < period_s_)
        {
            return;
        }
        last_ = stamp;
        // The lidar and the camera ride on the trunk: their transform is static.
        if (!mount_ || mount_frame_ != cloud.header.frame_id)
        {
            try
            {
                tf2::fromMsg(
                    tf_buffer_
                        .lookupTransform(
                            info_->header.frame_id, cloud.header.frame_id, tf2::TimePointZero)
                        .transform,
                    mount_.emplace());
                mount_frame_ = cloud.header.frame_id;
            }
            catch (const tf2::TransformException & error)
            {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 5000, "No camera mount yet: %s", error.what());
                mount_.reset();
                return;
            }
        }
        points_.clear();
        points_.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
        for (sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"),
             y(cloud, "y"),
             z(cloud, "z");
             x != x.end();
             ++x, ++y, ++z)
        {
            const tf2::Vector3 in_camera = *mount_ * tf2::Vector3(*x, *y, *z);
            points_.push_back(
                {static_cast<float>(in_camera.x()),
                 static_cast<float>(in_camera.y()),
                 static_cast<float>(in_camera.z())});
        }
        const Pinhole camera{
            .fx = info_->k[0],
            .fy = info_->k[4],
            .cx = info_->k[2],
            .cy = info_->k[5],
            .width = static_cast<int>(info_->width),
            .height = static_cast<int>(info_->height)};
        const std::vector<float> depth = lidarDepth(points_, camera, rule_);

        auto image = std::make_unique<Image>();
        image->header.stamp = cloud.header.stamp;
        image->header.frame_id = info_->header.frame_id;
        image->height = info_->height;
        image->width = info_->width;
        // 16UC1 in millimetres, 0 where no point fell: as a RealSense sends it, at half the bytes.
        image->encoding = "16UC1";
        image->step = info_->width * sizeof(std::uint16_t);
        image->data.resize(depth.size() * sizeof(std::uint16_t));
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the image's bytes as uint16
        auto * out = reinterpret_cast<std::uint16_t *>(image->data.data());
        for (std::size_t i = 0; i < depth.size(); ++i)
        {
            out[i] = std::isnan(depth[i])
                         ? std::uint16_t{0}
                         : static_cast<std::uint16_t>(std::lround(depth[i] * 1000.0F));
        }
        CameraInfo info = *info_;
        info.header.stamp = cloud.header.stamp;
        depth_pub_->publish(std::move(image));
        info_pub_->publish(info);
    }

    SplatRule rule_;
    double period_s_ = 0.3;  // Seconds between depth images.
    std::optional<rclcpp::Time> last_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    CameraInfo::ConstSharedPtr info_;
    std::optional<tf2::Transform> mount_;  // The lidar's frame in the camera's.
    std::string mount_frame_;
    std::vector<std::array<float, 3>> points_;  // Reused between clouds.
    rclcpp::Publisher<Image>::SharedPtr depth_pub_;
    rclcpp::Publisher<CameraInfo>::SharedPtr info_pub_;
    rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
    rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
};

}  // namespace sighthound_perception

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sighthound_perception::LidarDepthNode>());
    rclcpp::shutdown();
    return 0;
}
