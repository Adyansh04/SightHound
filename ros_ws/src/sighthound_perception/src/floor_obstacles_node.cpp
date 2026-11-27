/**
 * @file floor_obstacles_node.cpp
 * @brief Low obstacles from the depth cameras, for the costmaps: each depth image taken into
 *        base_footprint with TF at its own stamp (where the camera was as the gait shook the
 *        trunk), the floor fitted in that image, what stands on it kept once enough images saw
 *        it in odom (~/<camera>/obstacles), and the floor's points to clear with
 *        (~/<camera>/floor), both in base_footprint.
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <format>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "sighthound_perception/floor_obstacles.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{
namespace
{

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;

/// A transform as backProject() takes it: row-major rotation, then translation.
std::array<double, 12> rowMajor(const tf2::Transform & t)
{
    const tf2::Matrix3x3 & r = t.getBasis();
    const tf2::Vector3 & p = t.getOrigin();
    return {
        r[0][0],
        r[0][1],
        r[0][2],
        p.x(),
        r[1][0],
        r[1][1],
        r[1][2],
        p.y(),
        r[2][0],
        r[2][1],
        r[2][2],
        p.z()};
}

PointCloud2 cloudOf(
    std::span<const Point3f> points, const std::string & frame, const rclcpp::Time & stamp)
{
    PointCloud2 cloud;
    cloud.header.frame_id = frame;
    cloud.header.stamp = stamp;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): the ROS API takes the fields so
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const Point3f & p : points)
    {
        *x = p[0];
        *y = p[1];
        *z = p[2];
        ++x;
        ++y;
        ++z;
    }
    return cloud;
}

}  // namespace

/// One depth camera's streams and history.
struct DepthCamera
{
    std::string name;
    CameraInfo::ConstSharedPtr info;
    std::optional<rclcpp::Time> last;
    Persistence persistence;
    rclcpp::Subscription<Image>::SharedPtr depth_sub;
    rclcpp::Subscription<CameraInfo>::SharedPtr info_sub;
    rclcpp::Publisher<PointCloud2>::SharedPtr obstacles_pub;
    rclcpp::Publisher<PointCloud2>::SharedPtr floor_pub;
};

class FloorObstaclesNode : public rclcpp::Node
{
public:
    FloorObstaclesNode()
        : Node("floor_obstacles"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
    {
        rule_.stride_px = static_cast<int>(declare_parameter<int>("stride_px", rule_.stride_px));
        rule_.min_range_m = declare_parameter<double>("min_range_m", rule_.min_range_m);
        rule_.max_range_m = declare_parameter<double>("max_range_m", rule_.max_range_m);
        const auto body = declare_parameter<std::vector<double>>("body_m", {0.65, 0.35});
        if (body.size() != 2)
        {
            throw std::invalid_argument("body_m is [half length, half width] in m");
        }
        rule_.body_m = {body[0], body[1]};
        rule_.floor_band_m = declare_parameter<double>("floor_band_m", rule_.floor_band_m);
        rule_.inlier_m = declare_parameter<double>("inlier_m", rule_.inlier_m);
        rule_.iterations = static_cast<int>(declare_parameter<int>("iterations", rule_.iterations));
        rule_.min_inlier_share =
            declare_parameter<double>("min_inlier_share", rule_.min_inlier_share);
        rule_.min_floor_points =
            static_cast<int>(declare_parameter<int>("min_floor_points", rule_.min_floor_points));
        rule_.max_tilt_rad = declare_parameter<double>("max_tilt_rad", rule_.max_tilt_rad);
        rule_.min_height_m = declare_parameter<double>("min_height_m", rule_.min_height_m);
        rule_.max_height_m = declare_parameter<double>("max_height_m", rule_.max_height_m);
        base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
        fixed_frame_ = declare_parameter<std::string>("fixed_frame", "odom");
        period_s_ = declare_parameter<double>("period_s", period_s_);
        tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", tf_timeout_s_);
        const double voxel_m = declare_parameter<double>("voxel_m", 0.05);
        const auto window = static_cast<std::size_t>(declare_parameter<int>("window_images", 5));
        const auto min_images = static_cast<std::size_t>(declare_parameter<int>("min_images", 3));
        const auto depth_topic =
            declare_parameter<std::string>("depth_topic", "aligned_depth_to_color/image_raw");
        const auto info_topic = declare_parameter<std::string>("info_topic", "color/camera_info");
        const auto names = declare_parameter<std::vector<std::string>>("cameras", {});
        cameras_.reserve(names.size());
        for (const std::string & name : names)
        {
            const auto ns = declare_parameter<std::string>(name + ".namespace", "/" + name);
            auto & camera = cameras_.emplace_back(std::make_unique<DepthCamera>(DepthCamera{
                .name = name,
                .info = nullptr,
                .last = std::nullopt,
                .persistence = Persistence(voxel_m, window, min_images),
                .depth_sub = nullptr,
                .info_sub = nullptr,
                .obstacles_pub = nullptr,
                .floor_pub = nullptr}));
            DepthCamera * self = camera.get();
            camera->info_sub = create_subscription<CameraInfo>(
                std::format("{}/{}", ns, info_topic),
                rclcpp::SensorDataQoS(),
                [self](const CameraInfo::ConstSharedPtr & info) { self->info = info; });
            camera->depth_sub = create_subscription<Image>(
                std::format("{}/{}", ns, depth_topic),
                rclcpp::SensorDataQoS(),
                [this, self](const Image::ConstSharedPtr & image) { onDepth(*self, *image); });
            camera->obstacles_pub = create_publisher<PointCloud2>(
                std::format("~/{}/obstacles", name), rclcpp::SensorDataQoS());
            camera->floor_pub = create_publisher<PointCloud2>(
                std::format("~/{}/floor", name), rclcpp::SensorDataQoS());
        }
    }

private:
    /// The transform from @p source to @p target at @p stamp, or none when TF does not have it.
    std::optional<tf2::Transform> transform(
        const std::string & target, const std::string & source, const rclcpp::Time & stamp)
    {
        try
        {
            tf2::Transform t;
            tf2::fromMsg(
                tf_buffer_
                    .lookupTransform(
                        target, source, stamp, rclcpp::Duration::from_seconds(tf_timeout_s_))
                    .transform,
                t);
            return t;
        }
        catch (const tf2::TransformException & error)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                5000,
                "%s not placed: %s",
                source.c_str(),
                error.what());
            return std::nullopt;
        }
    }

    void onDepth(DepthCamera & camera, const Image & image)
    {
        if (camera.info == nullptr || image.encoding != "16UC1" || image.is_bigendian != 0
            || image.step != image.width * sizeof(std::uint16_t))
        {
            return;
        }
        const rclcpp::Time stamp(image.header.stamp, get_clock()->get_clock_type());
        if (camera.last && (stamp - *camera.last).seconds() < period_s_)
        {
            return;
        }
        camera.last = stamp;
        // Where the camera was at this image's own stamp: the trunk's attitude with it.
        const auto base_from_camera = transform(base_frame_, image.header.frame_id, stamp);
        const auto fixed_from_base = transform(fixed_frame_, base_frame_, stamp);
        if (!base_from_camera || !fixed_from_base)
        {
            return;
        }
        const Pinhole pinhole{
            .fx = camera.info->k[0],
            .fy = camera.info->k[4],
            .cx = camera.info->k[2],
            .cy = camera.info->k[5],
            .width = static_cast<int>(image.width),
            .height = static_cast<int>(image.height)};
        const std::span<const std::uint16_t> depth(
            // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the image's bytes as uint16
            reinterpret_cast<const std::uint16_t *>(image.data.data()),
            image.data.size() / sizeof(std::uint16_t));
        const std::vector<Point3f> points =
            backProject(depth, pinhole, rowMajor(*base_from_camera), rule_);
        const std::optional<Plane> floor = fitFloor(points, rule_, seed_++);
        if (!floor)
        {
            // Looking at a wall or too little floor in view: nothing to tell an obstacle by.
            return;
        }
        const FloorSplit split = splitByFloor(points, *floor, rule_);
        std::vector<Point3f> fixed;
        fixed.reserve(split.obstacles.size());
        for (const Point3f & p : split.obstacles)
        {
            const tf2::Vector3 q = *fixed_from_base * tf2::Vector3(p[0], p[1], p[2]);
            fixed.push_back(
                {static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z())});
        }
        camera.persistence.add(fixed);
        // Back on the robot: Nav2 measures a cloud's ranges from its frame's origin.
        const tf2::Transform base_from_fixed = fixed_from_base->inverse();
        std::vector<Point3f> kept = camera.persistence.kept();
        for (Point3f & p : kept)
        {
            const tf2::Vector3 q = base_from_fixed * tf2::Vector3(p[0], p[1], p[2]);
            p = {static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z())};
        }
        camera.obstacles_pub->publish(cloudOf(kept, base_frame_, stamp));
        camera.floor_pub->publish(cloudOf(split.floor, base_frame_, stamp));
    }

    FloorRule rule_;
    std::string base_frame_;
    std::string fixed_frame_;
    double period_s_ = 0.2;  // Seconds between a camera's images taken in.
    // How long to wait for TF at an image's stamp, s: the listener's own thread fills the buffer.
    double tf_timeout_s_ = 0.05;
    std::uint32_t seed_ = 1;  // The floor fits' random tries, replayable from a bag.
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    std::vector<std::unique_ptr<DepthCamera>> cameras_;
};

}  // namespace sighthound_perception

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sighthound_perception::FloorObstaclesNode>());
    rclcpp::shutdown();
    return 0;
}
