/**
 * @file semantic_masks_node.cpp
 * @brief What SAM 3.1 names in the RGB-D cameras, for Nav2's semantic segmentation layer: every
 *        period each camera's newest colour image goes to /segment_objects with the prompts, and
 *        its instances come back as a label mask (~/<camera>/label_mask, mono8, one class per
 *        prompt) and the aligned depth's points on the same grid (~/<camera>/points, organised),
 *        both with the image's stamp; ~/label_info names the classes.
 */

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <format>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sam3_inference_msgs/srv/segment_objects.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vision_msgs/msg/label_info.hpp>
#include <vision_msgs/msg/vision_class.hpp>

#include "sighthound_perception/floor_obstacles.hpp"
#include "sighthound_perception/image_view.hpp"
#include "sighthound_perception/node_support.hpp"
#include "sighthound_perception/pending_requests.hpp"
#include "sighthound_perception/pinhole.hpp"
#include "sighthound_perception/semantic_mask.hpp"

namespace sighthound_perception
{

using sam3_inference_msgs::srv::SegmentObjects;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;
using vision_msgs::msg::LabelInfo;

/// One RGB-D camera's newest frames and its outputs.
struct SemanticCamera
{
    std::string name;
    CameraInfo::ConstSharedPtr info;
    Image::ConstSharedPtr color;
    std::deque<Image::ConstSharedPtr> depths;  // the newest few, to pair with a colour image
    std::optional<std::int64_t> request;       // the request that is out, if any
    rclcpp::Subscription<CameraInfo>::SharedPtr info_sub;
    rclcpp::Subscription<Image>::SharedPtr color_sub;
    rclcpp::Subscription<Image>::SharedPtr depth_sub;
    rclcpp::Publisher<Image>::SharedPtr mask_pub;
    rclcpp::Publisher<PointCloud2>::SharedPtr points_pub;
};

class SemanticMasksNode : public rclcpp::Node
{
public:
    SemanticMasksNode() : Node("semantic_masks")
    {
        prompts_ =
            declare_parameter<std::vector<std::string>>("prompts", std::vector<std::string>{});
        if (prompts_.empty() || prompts_.size() > 254)
        {
            throw std::invalid_argument("prompts: 1 to 254 phrases, one class each");
        }
        stride_ = intParam(*this, "stride_px", stride_, 1, 1000);
        min_score_ = static_cast<float>(declare_parameter<double>("min_score", 0.4));
        min_range_m_ = declare_parameter<double>("min_range_m", min_range_m_);
        max_range_m_ = declare_parameter<double>("max_range_m", max_range_m_);
        segment_timeout_s_ = declare_parameter<double>("segment_timeout_s", segment_timeout_s_);
        const std::size_t depth_history = countParam(*this, "depth_history", 8);
        const double period_s = declare_parameter<double>("period_s", 0.3);
        if (min_score_ < 0.0F || min_score_ > 1.0F || min_range_m_ < 0.0
            || max_range_m_ <= min_range_m_ || segment_timeout_s_ <= 0.0 || period_s <= 0.0
            || depth_history < 1)
        {
            throw std::invalid_argument(
                "semantic_masks: min_score in [0, 1], 0 <= min_range_m < max_range_m, positive "
                "period_s and segment_timeout_s, depth_history of at least 1");
        }
        const auto color_topic = declare_parameter<std::string>("color_topic", "color/image_raw");
        const auto depth_topic =
            declare_parameter<std::string>("depth_topic", "aligned_depth_to_color/image_raw");
        const auto info_topic = declare_parameter<std::string>("info_topic", "color/camera_info");
        segment_client_ = create_client<SegmentObjects>(
            declare_parameter<std::string>("segment_service", "/segment_objects"));
        const auto latched = rclcpp::QoS(1).reliable().transient_local();
        label_info_pub_ = create_publisher<LabelInfo>("~/label_info", latched);
        label_info_pub_->publish(labelInfo());
        for (const std::string & name :
             declare_parameter<std::vector<std::string>>("cameras", std::vector<std::string>{}))
        {
            const auto ns = declare_parameter<std::string>(name + ".namespace", "/" + name);
            auto & camera = cameras_.emplace_back(std::make_unique<SemanticCamera>());
            SemanticCamera * self = camera.get();
            self->name = name;
            self->info_sub = create_subscription<CameraInfo>(
                std::format("{}/{}", ns, info_topic),
                rclcpp::SensorDataQoS(),
                [self](const CameraInfo::ConstSharedPtr & info) { self->info = info; });
            self->color_sub = create_subscription<Image>(
                std::format("{}/{}", ns, color_topic),
                rclcpp::SensorDataQoS(),
                [self](const Image::ConstSharedPtr & image) { self->color = image; });
            self->depth_sub = create_subscription<Image>(
                std::format("{}/{}", ns, depth_topic),
                rclcpp::SensorDataQoS(),
                [self, depth_history](const Image::ConstSharedPtr & image) {
                    self->depths.push_back(image);
                    while (self->depths.size() > depth_history)
                    {
                        self->depths.pop_front();
                    }
                });
            // Reliable: it reaches a reliable subscriber and a best-effort one alike.
            self->mask_pub = create_publisher<Image>(std::format("~/{}/label_mask", name), 5);
            self->points_pub = create_publisher<PointCloud2>(std::format("~/{}/points", name), 5);
        }
        timer_ =
            create_wall_timer(std::chrono::duration<double>(period_s), [this] { segmentEach(); });
    }

private:
    /// Class 0 is the background, then one class per prompt in its order.
    LabelInfo labelInfo() const
    {
        LabelInfo info;
        info.header.stamp = now();
        vision_msgs::msg::VisionClass background;
        background.class_id = 0;
        background.class_name = "background";
        info.class_map.push_back(background);
        for (std::size_t k = 0; k < prompts_.size(); ++k)
        {
            vision_msgs::msg::VisionClass named;
            named.class_id = static_cast<std::uint16_t>(k + 1);
            named.class_name = prompts_[k];
            info.class_map.push_back(named);
        }
        info.threshold = min_score_;
        return info;
    }

    /// Gives up on requests that have waited past segment_timeout_s: a restarted SAM server never
    /// answers them, and the camera would wait for ever.
    void dropLate()
    {
        for (const std::int64_t id : pending_.takeExpired(steadySeconds(), segment_timeout_s_))
        {
            segment_client_->remove_pending_request(id);
            for (const auto & camera : cameras_)
            {
                if (camera->request == id)
                {
                    camera->request.reset();
                    RCLCPP_WARN(
                        get_logger(),
                        "%s: SAM 3.1 did not answer within %.1f s",
                        camera->name.c_str(),
                        segment_timeout_s_);
                }
            }
        }
    }

    static double steadySeconds()
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    void segmentEach()
    {
        dropLate();
        if (!segment_client_->service_is_ready())
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 10000, "SAM 3.1's segment service is not up");
            return;
        }
        for (const auto & camera : cameras_)
        {
            if (camera->request || camera->color == nullptr || camera->info == nullptr)
            {
                continue;
            }
            // The aligned depth shares the colour image's stamp.
            Image::ConstSharedPtr depth;
            for (const Image::ConstSharedPtr & d : camera->depths)
            {
                if (d->header.stamp == camera->color->header.stamp)
                {
                    depth = d;
                }
            }
            if (depth == nullptr || depth->width != camera->color->width
                || depth->height != camera->color->height)
            {
                continue;
            }
            auto request = std::make_shared<SegmentObjects::Request>();
            request->image = *camera->color;
            request->prompts = prompts_;
            request->min_score = min_score_;
            SemanticCamera * self = camera.get();
            const Image::ConstSharedPtr color = camera->color;
            const auto sent = segment_client_->async_send_request(
                request,
                [this, self, color, depth](
                    // NOLINTNEXTLINE(performance-unnecessary-value-param): rclcpp's signature
                    rclcpp::Client<SegmentObjects>::SharedFuture future) {
                    if (self->request)
                    {
                        pending_.remove(*self->request);
                    }
                    self->request.reset();
                    publish(*self, *color, *depth, *future.get());
                });
            camera->request = sent.request_id;
            pending_.add(sent.request_id, steadySeconds());
            camera->color.reset();  // each image once
        }
    }

    void publish(
        const SemanticCamera & camera,
        const Image & color,
        const Image & depth,
        const SegmentObjects::Response & answer)
    {
        if (!answer.success)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                10000,
                "%s: %s",
                camera.name.c_str(),
                answer.message.c_str());
            return;
        }
        std::vector<std::vector<std::uint8_t>> crops;  // each mask's rows packed
        std::vector<Instance> instances;
        crops.reserve(answer.segments.size());
        for (const auto & segment : answer.segments)
        {
            std::size_t k = 0;
            while (k < prompts_.size() && prompts_[k] != segment.label)
            {
                ++k;
            }
            const auto & mask = segment.mask;
            if (k == prompts_.size() || !isMask(refOf(mask)))
            {
                continue;
            }
            auto & crop = crops.emplace_back();
            crop.reserve(static_cast<std::size_t>(mask.width) * mask.height);
            for (std::uint32_t row = 0; row < mask.height; ++row)
            {
                const auto begin =
                    mask.data.begin()
                    + (static_cast<std::ptrdiff_t>(row) * static_cast<std::ptrdiff_t>(mask.step));
                crop.insert(crop.end(), begin, begin + mask.width);
            }
            instances.push_back(
                {.class_id = static_cast<std::uint8_t>(k + 1),
                 .score = segment.score,
                 .x = static_cast<int>(segment.roi.x_offset),
                 .y = static_cast<int>(segment.roi.y_offset),
                 .width = static_cast<int>(mask.width),
                 .height = static_cast<int>(mask.height),
                 .mask = crop});
        }
        const auto width = static_cast<int>(color.width);
        const auto height = static_cast<int>(color.height);
        const std::vector<std::uint8_t> labels = labelMask(width, height, stride_, instances);
        const std::optional<Pinhole> pinhole =
            pinholeFor(intrinsicsOf(*camera.info), color.width, color.height);
        const std::optional<std::span<const std::uint16_t>> depth_mm =
            depthMillimetres(refOf(depth));
        if (!pinhole || !depth_mm)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                10000,
                "%s: camera info or depth image unusable (16UC1 of the image's size expected)",
                camera.name.c_str());
            return;
        }
        const std::vector<Point3f> points =
            organisedPoints(*depth_mm, *pinhole, stride_, min_range_m_, max_range_m_);
        const auto cols = static_cast<std::uint32_t>(width / stride_);
        const auto rows = static_cast<std::uint32_t>(height / stride_);

        Image mask;
        mask.header = color.header;
        mask.width = cols;
        mask.height = rows;
        mask.encoding = "mono8";
        mask.step = cols;
        mask.data = labels;
        camera.mask_pub->publish(mask);

        PointCloud2 cloud;
        cloud.header = color.header;
        fillXyz(cloud, points);
        cloud.height = rows;
        cloud.width = cols;
        cloud.row_step = cols * cloud.point_step;
        cloud.is_dense = false;
        camera.points_pub->publish(cloud);
    }

    std::vector<std::string> prompts_;
    int stride_ = 4;                   // Every n-th pixel: 212 x 120 cells of an 848 x 480 image.
    float min_score_ = 0.4F;           // SAM 3.1's score below which an instance is left out.
    double min_range_m_ = 0.4;         // The RealSense's nearest depth, m.
    double max_range_m_ = 3.0;         // Farther depth is too coarse to place a class on, m.
    double segment_timeout_s_ = 10.0;  // A request waits this long for SAM 3.1, s.
    PendingRequests pending_;
    rclcpp::Client<SegmentObjects>::SharedPtr segment_client_;
    rclcpp::Publisher<LabelInfo>::SharedPtr label_info_pub_;
    std::vector<std::unique_ptr<SemanticCamera>> cameras_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sighthound_perception

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sighthound_perception::SemanticMasksNode>());
    rclcpp::shutdown();
    return 0;
}
