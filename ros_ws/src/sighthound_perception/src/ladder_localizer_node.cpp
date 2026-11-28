/**
 * @file ladder_localizer_node.cpp
 * @brief The local fit of a ladder from close by: ObserveLadder adds one view per goal (SAM 3.1's
 *        masks in the front cameras, their depth and the masks' tops) to the ladder's fit, and
 *        /ladders/local carries every fitted ladder for ladder_index.
 */

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <format>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <opencv2/core.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sam3_inference_msgs/srv/segment_objects.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sighthound_msgs/action/observe_ladder.hpp>
#include <sighthound_msgs/msg/ladder.hpp>
#include <sighthound_msgs/msg/ladder_array.hpp>
#include <sighthound_msgs/msg/ladder_crop.hpp>
#include <stdexcept>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>
#include <utility>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/ladder_merge.hpp"
#include "sighthound_perception/masked_view.hpp"
#include "sighthound_perception/model_match.hpp"
#include "sighthound_perception/pinhole.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{

using sam3_inference_msgs::srv::SegmentObjects;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sighthound_msgs::action::ObserveLadder;
using sighthound_msgs::msg::Ladder;
using sighthound_msgs::msg::LadderArray;
using sighthound_msgs::msg::LadderCrop;
using GoalHandle = rclcpp_action::ServerGoalHandle<ObserveLadder>;
using SteadyClock = std::chrono::steady_clock;

namespace
{

/// The pixels of an image message as a cv::Mat, no copy; empty for another type or a short buffer.
cv::Mat pixelsOf(const Image & image, int type, const char * encoding)
{
    const auto row_bytes =
        static_cast<std::size_t>(image.width) * static_cast<std::size_t>(CV_ELEM_SIZE(type));
    if (image.encoding != encoding || image.height == 0 || image.step < row_bytes
        || image.data.size() < static_cast<std::size_t>(image.step) * image.height)
    {
        return {};
    }
    // cv::Mat has no read-only view; the message outlives the Mat and is only read through it.
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast)
    auto * pixels = const_cast<std::uint8_t *>(image.data.data());
    return {
        static_cast<int>(image.height), static_cast<int>(image.width), type, pixels, image.step};
}

/// Depth in metres from a 16UC1 (millimetres, as RealSense and lidar_depth send it) or 32FC1
/// (metres) image; empty for any other encoding.
cv::Mat depthMetres(const Image & depth)
{
    cv::Mat metres = pixelsOf(depth, CV_32FC1, "32FC1");
    if (!metres.empty())
    {
        return metres;
    }
    const cv::Mat millimetres = pixelsOf(depth, CV_16UC1, "16UC1");
    cv::Mat converted;
    if (!millimetres.empty())
    {
        millimetres.convertTo(converted, CV_32FC1, 0.001);
    }
    return converted;
}

Pinhole pinholeOf(const CameraInfo & info)
{
    return {
        .fx = info.k[0],
        .fy = info.k[4],
        .cx = info.k[2],
        .cy = info.k[5],
        .width = static_cast<int>(info.width),
        .height = static_cast<int>(info.height)};
}

Point3 toPoint(const tf2::Vector3 & v)
{
    return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

tf2::Vector3 toVector(const Point3 & p)
{
    return {p.x, p.y, p.z};
}

/// The region of an image round a box widened by @p margin of its size on each side, clipped to
/// the image, in the image's own encoding; none for a box off the image or a short buffer.
std::optional<Image> cropOf(const Image & image, const cv::Rect & box, double margin)
{
    const auto dx = static_cast<int>(std::lround(box.width * margin));
    const auto dy = static_cast<int>(std::lround(box.height * margin));
    const cv::Rect region =
        cv::Rect(box.x - dx, box.y - dy, box.width + (2 * dx), box.height + (2 * dy))
        & cv::Rect(0, 0, static_cast<int>(image.width), static_cast<int>(image.height));
    if (region.empty() || image.width == 0
        || image.data.size() < static_cast<std::size_t>(image.step) * image.height)
    {
        return std::nullopt;
    }
    const std::size_t pixel_bytes = image.step / image.width;
    Image crop;
    crop.header = image.header;
    crop.encoding = image.encoding;
    crop.is_bigendian = image.is_bigendian;
    crop.width = static_cast<std::uint32_t>(region.width);
    crop.height = static_cast<std::uint32_t>(region.height);
    crop.step = static_cast<std::uint32_t>(static_cast<std::size_t>(region.width) * pixel_bytes);
    crop.data.resize(static_cast<std::size_t>(crop.step) * crop.height);
    for (int r = 0; r < region.height; ++r)
    {
        const std::size_t from = (static_cast<std::size_t>(region.y + r) * image.step)
                                 + (static_cast<std::size_t>(region.x) * pixel_bytes);
        std::copy_n(
            image.data.begin() + static_cast<std::ptrdiff_t>(from),
            crop.step,
            crop.data.begin()
                + static_cast<std::ptrdiff_t>(static_cast<std::size_t>(r) * crop.step));
    }
    return crop;
}

bool newer(const Image::ConstSharedPtr & image, const rclcpp::Time & since)
{
    return image != nullptr && rclcpp::Time(image->header.stamp, since.get_clock_type()) >= since;
}

}  // namespace

/// One camera the localizer looks through.
struct LocalizerCamera
{
    std::string name;
    bool height_from_top = false;  ///< Its mask's top gives the ladder's height (a level camera).
    DepthWindow window;
    Image::ConstSharedPtr color;      ///< Newest colour frame; guarded by the node's frames_mutex_.
    Image::ConstSharedPtr depth;      ///< Newest depth aligned to it; guarded likewise.
    CameraInfo::ConstSharedPtr info;  ///< Its intrinsics; guarded likewise.
};

/// The mask a view picked as the ladder's in one camera.
struct ChosenMask
{
    std::size_t camera = 0;
    cv::Rect roi;
    Image::ConstSharedPtr color;
};

/// One camera's frames for one view, and where the camera was in the map.
struct CameraView
{
    std::size_t camera = 0;
    Image::ConstSharedPtr color;
    Image::ConstSharedPtr depth;
    CameraInfo::ConstSharedPtr info;
    tf2::Transform map_from_camera = tf2::Transform::getIdentity();
    SegmentObjects::Response::SharedPtr segments;
};

/**
 * @class LadderLocalizerNode
 * @brief Serves ObserveLadder, one view of one ladder per goal, and publishes the fits.
 * @details A goal runs on a worker thread of its own, one at a time. It waits for frames taken
 *          after the robot settled, asks SAM 3.1 for each camera's masks, picks the mask of the
 *          ladder, lifts its depth into the map and adds the view to the ladder's LadderFit.
 */
class LadderLocalizerNode : public rclcpp::Node
{
public:
    explicit LadderLocalizerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
        : rclcpp::Node("ladder_localizer", options)
        , tf_buffer_(get_clock())
        , tf_listener_(tf_buffer_)
    {
        loadFitParameters();
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        floor_frame_ = declare_parameter<std::string>("floor_frame", "base_footprint");
        prompts_ = declare_parameter<std::vector<std::string>>(
            "prompts", {"ladder", "step ladder", "stepladder", "extension ladder"});
        min_score_ = static_cast<float>(declare_parameter<double>("min_score", 0.6));
        settle_s_ = declare_parameter<double>("settle_s", 0.5);
        frame_timeout_s_ = declare_parameter<double>("frame_timeout_s", 3.0);
        segment_timeout_s_ = declare_parameter<double>("segment_timeout_s", 10.0);
        tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.5);
        erode_px_ = static_cast<int>(declare_parameter<int>("mask_erode_px", 3));
        top_band_px_ = static_cast<int>(declare_parameter<int>("top_band_px", 2));
        top_edge_px_ = static_cast<int>(declare_parameter<int>("top_edge_px", 2));
        if (prompts_.empty() || frame_timeout_s_ <= 0.0 || segment_timeout_s_ <= 0.0
            || erode_px_ < 0 || top_band_px_ < 0 || top_edge_px_ < 0)
        {
            throw std::invalid_argument(
                "ladder_localizer: prompts must not be empty, timeouts must be positive and "
                "pixel counts must not be negative");
        }

        frames_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        client_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        action_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        subscribeCameras();

        const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
        rclcpp::SubscriptionOptions frames_options;
        frames_options.callback_group = frames_group_;
        ladders_topic_ = declare_parameter<std::string>("ladders_topic", "/ladders");
        ladders_sub_ = create_subscription<LadderArray>(
            ladders_topic_,
            latched,
            [this](const LadderArray::ConstSharedPtr & ladders) {
                const std::lock_guard<std::mutex> lock(frames_mutex_);
                ladders_ = ladders;
            },
            frames_options);
        local_pub_ = create_publisher<LadderArray>(
            declare_parameter<std::string>("local_topic", "/ladders/local"), latched);
        crop_margin_ = declare_parameter<double>("crop_margin", crop_margin_);
        crops_pub_ = create_publisher<LadderCrop>(
            declare_parameter<std::string>("crops_topic", "/ladders/crops"),
            rclcpp::QoS(10).reliable());
        segment_client_ = create_client<SegmentObjects>(
            declare_parameter<std::string>("segment_service", "/segment_objects"),
            rclcpp::ServicesQoS(),
            client_group_);
        action_server_ = rclcpp_action::create_server<ObserveLadder>(
            this,
            declare_parameter<std::string>("action_name", "/ladders/observe"),
            [this](
                const rclcpp_action::GoalUUID &,
                const std::shared_ptr<const ObserveLadder::Goal> & goal) {
                return handleGoal(*goal);
            },
            [](const std::shared_ptr<GoalHandle> &) {
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this](const std::shared_ptr<GoalHandle> & handle) { handleAccepted(handle); },
            rcl_action_server_get_default_options(),
            action_group_);
    }

private:
    void loadFitParameters()
    {
        constexpr double kDegToRad = std::numbers::pi / 180.0;
        fit_.front_band_m = declare_parameter<double>("front_band_m", fit_.front_band_m);
        fit_.front_band_percentile =
            declare_parameter<double>("front_band_percentile", fit_.front_band_percentile);
        fit_.floor_clearance_m =
            declare_parameter<double>("floor_clearance_m", fit_.floor_clearance_m);
        fit_.prior_gate_m = declare_parameter<double>("prior_gate_m", fit_.prior_gate_m);
        fit_.prior_gate_pad_m =
            declare_parameter<double>("prior_gate_pad_m", fit_.prior_gate_pad_m);
        fit_.low_band_m = declare_parameter<double>("low_band_m", fit_.low_band_m);
        fit_.trim_percent = declare_parameter<double>("trim_percent", fit_.trim_percent);
        fit_.yaw_step_rad = kDegToRad * declare_parameter<double>("yaw_step_deg", 2.0);
        fit_.min_points = static_cast<std::size_t>(declare_parameter<int>("min_points", 30));
        fit_.converged_centre_m =
            declare_parameter<double>("converged_centre_m", fit_.converged_centre_m);
        fit_.converged_yaw_rad = kDegToRad * declare_parameter<double>("converged_yaw_deg", 5.0);
        fit_.converged_size_ratio =
            declare_parameter<double>("converged_size_ratio", fit_.converged_size_ratio);
        fit_.converged_min_move_m =
            declare_parameter<double>("converged_min_move_m", fit_.converged_min_move_m);
        fit_.converged_steps = static_cast<std::size_t>(
            declare_parameter<int>("converged_steps", static_cast<int>(fit_.converged_steps)));
        fit_.unconfirmed_after =
            static_cast<std::size_t>(declare_parameter<int>("unconfirmed_after_views", 2));
        fit_.phantom_max_m = declare_parameter<double>("phantom_max_m", fit_.phantom_max_m);
        fit_.two_ladders_width_m =
            declare_parameter<double>("two_ladders_width_m", fit_.two_ladders_width_m);
        validate(fit_);
        stance_.upright_ratio = declare_parameter<double>("upright_ratio", stance_.upright_ratio);
        stance_.lying_ratio = declare_parameter<double>("lying_ratio", stance_.lying_ratio);
        stance_.lying_max_height_m =
            declare_parameter<double>("lying_max_height_m", stance_.lying_max_height_m);
        stance_.lying_min_length_m =
            declare_parameter<double>("lying_min_length_m", stance_.lying_min_length_m);
        stance_.min_observations =
            static_cast<std::uint32_t>(declare_parameter<int>("stance_min_views", 2));
        validate(stance_);
        loadMatchParameters();
    }

    /// The shape match's thresholds and the model library it matches against.
    void loadMatchParameters()
    {
        match_.voxel_m = declare_parameter<double>("match.voxel_m", match_.voxel_m);
        match_.reach_m = declare_parameter<double>("match.reach_m", match_.reach_m);
        match_.min_points = static_cast<std::size_t>(
            declare_parameter<int>("match.min_points", static_cast<int>(match_.min_points)));
        match_.max_points = static_cast<std::size_t>(
            declare_parameter<int>("match.max_points", static_cast<int>(match_.max_points)));
        match_.coarse_steps = static_cast<std::size_t>(
            declare_parameter<int>("match.coarse_steps", static_cast<int>(match_.coarse_steps)));
        match_.fine_steps = static_cast<std::size_t>(
            declare_parameter<int>("match.fine_steps", static_cast<int>(match_.fine_steps)));
        match_.pair_start_m = declare_parameter<double>("match.pair_start_m", match_.pair_start_m);
        match_.pair_end_m = declare_parameter<double>("match.pair_end_m", match_.pair_end_m);
        match_.trim = declare_parameter<double>("match.trim", match_.trim);
        match_.max_shift_z_m =
            declare_parameter<double>("match.max_shift_z_m", match_.max_shift_z_m);
        match_.score_cap_m = declare_parameter<double>("match.score_cap_m", match_.score_cap_m);
        match_.cover_m = declare_parameter<double>("match.cover_m", match_.cover_m);
        match_.cover_weight_m =
            declare_parameter<double>("match.cover_weight_m", match_.cover_weight_m);
        match_.low_band_m = fit_.low_band_m;
        match_.lean_max_deg = declare_parameter<double>("match.lean_max_deg", match_.lean_max_deg);
        match_.lean_step_deg =
            declare_parameter<double>("match.lean_step_deg", match_.lean_step_deg);
        match_.leaning_types = declare_parameter<std::vector<std::string>>(
            "match.leaning_types", match_.leaning_types);
        match_.max_error_m = declare_parameter<double>("match.max_error_m", match_.max_error_m);
        match_.min_margin_m = declare_parameter<double>("match.min_margin_m", match_.min_margin_m);
        match_.min_stations = static_cast<std::size_t>(
            declare_parameter<int>("match.min_stations", static_cast<int>(match_.min_stations)));
        match_.station_gap_m =
            declare_parameter<double>("match.station_gap_m", match_.station_gap_m);
        validate(match_);
        const auto dir =
            declare_parameter<std::string>("models_dir", "/sighthound/data/assets/ladders/models");
        std::vector<std::string> skipped;
        library_ = loadLibrary(dir, match_, skipped);
        for (const std::string & note : skipped)
        {
            RCLCPP_WARN(get_logger(), "Model library: %s", note.c_str());
        }
        RCLCPP_INFO(
            get_logger(), "Model library: %zu models from %s", library_.size(), dir.c_str());
    }

    /// Subscribes each camera's colour, aligned depth and intrinsics under its namespace.
    void subscribeCameras()
    {
        const auto names = declare_parameter<std::vector<std::string>>(
            "cameras", {"front_optical", "front_depth"});
        const auto color_topic = declare_parameter<std::string>("color_topic", "color/image_raw");
        const auto depth_topic =
            declare_parameter<std::string>("depth_topic", "aligned_depth_to_color/image_raw");
        const auto info_topic = declare_parameter<std::string>("info_topic", "color/camera_info");
        if (names.empty())
        {
            throw std::invalid_argument("ladder_localizer: cameras must name at least one camera");
        }
        cameras_.resize(names.size());
        rclcpp::SubscriptionOptions options;
        options.callback_group = frames_group_;
        for (std::size_t i = 0; i < names.size(); ++i)
        {
            LocalizerCamera & camera = cameras_[i];
            camera.name = names[i];
            const auto ns = declare_parameter<std::string>(names[i] + ".namespace", "");
            if (ns.empty())
            {
                throw std::invalid_argument(std::format(
                    "ladder_localizer: {}.namespace is not set (the launch file sets it from the "
                    "sensor profile)",
                    names[i]));
            }
            camera.height_from_top = declare_parameter<bool>(names[i] + ".height_from_top", false);
            camera.window.min_m = declare_parameter<double>(names[i] + ".min_depth_m", 0.28);
            camera.window.max_m = declare_parameter<double>(names[i] + ".max_depth_m", 3.0);
            // Best effort with a short queue: only the newest frame of each kind is kept.
            subscriptions_.push_back(create_subscription<Image>(
                std::format("{}/{}", ns, color_topic),
                rclcpp::SensorDataQoS(),
                [this, i](const Image::ConstSharedPtr & image) {
                    const std::lock_guard<std::mutex> lock(frames_mutex_);
                    cameras_[i].color = image;
                },
                options));
            subscriptions_.push_back(create_subscription<Image>(
                std::format("{}/{}", ns, depth_topic),
                rclcpp::SensorDataQoS(),
                [this, i](const Image::ConstSharedPtr & image) {
                    const std::lock_guard<std::mutex> lock(frames_mutex_);
                    cameras_[i].depth = image;
                },
                options));
            subscriptions_.push_back(create_subscription<CameraInfo>(
                std::format("{}/{}", ns, info_topic),
                rclcpp::SensorDataQoS(),
                [this, i](const CameraInfo::ConstSharedPtr & info) {
                    const std::lock_guard<std::mutex> lock(frames_mutex_);
                    cameras_[i].info = info;
                },
                options));
        }
    }

    rclcpp_action::GoalResponse handleGoal(const ObserveLadder::Goal & goal)
    {
        bool idle = false;
        if (goal.id.empty()
            || !busy_.compare_exchange_strong(idle, true, std::memory_order_acq_rel))
        {
            RCLCPP_WARN(
                get_logger(),
                "ObserveLadder for '%s' refused: %s",
                goal.id.c_str(),
                goal.id.empty() ? "no ladder id" : "a view is being taken");
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    void handleAccepted(const std::shared_ptr<GoalHandle> & handle)
    {
        // The previous goal has sent its result; its thread is at most finishing its log line.
        if (worker_.joinable())
        {
            worker_.join();
        }
        worker_ = std::jthread([this, handle] { run(handle); });
    }

    void run(const std::shared_ptr<GoalHandle> & handle)
    {
        auto result = std::make_shared<ObserveLadder::Result>();
        try
        {
            observe(handle, *result);
        }
        catch (const std::exception & error)
        {
            result->success = false;
            result->message = error.what();
        }
        const std::string id = handle->get_goal()->id;
        busy_.store(false, std::memory_order_release);
        if (handle->is_canceling())
        {
            result->success = false;
            result->message = "cancelled";
            handle->canceled(result);
        }
        else if (result->success)
        {
            handle->succeed(result);
        }
        else
        {
            handle->abort(result);
        }
        RCLCPP_INFO(get_logger(), "ObserveLadder %s: %s", id.c_str(), result->message.c_str());
    }

    static void feedback(const std::shared_ptr<GoalHandle> & handle, const char * stage)
    {
        auto message = std::make_shared<ObserveLadder::Feedback>();
        message->stage = stage;
        handle->publish_feedback(message);
    }

    /// One view of the goal's ladder; fills @p result, throws only on a broken invariant.
    void observe(const std::shared_ptr<GoalHandle> & handle, ObserveLadder::Result & result)
    {
        const ObserveLadder::Goal & goal = *handle->get_goal();
        const std::optional<Ladder> entry = mapEntry(goal.id);
        if (!entry)
        {
            result.message = std::format("no ladder {} on {}", goal.id, ladders_topic_);
            return;
        }
        LadderFit * fit = fitFor(*entry, goal.reset, result.message);
        if (fit == nullptr)
        {
            return;
        }
        const rclcpp::Time since = now() + rclcpp::Duration::from_seconds(settle_s_);
        feedback(handle, "waiting for frames");
        std::vector<CameraView> views = waitForFrames(handle, since);
        if (handle->is_canceling())
        {
            return;
        }
        if (views.empty())
        {
            result.message = std::format(
                "no camera frames newer than the goal within {} s (are the cameras and "
                "lidar_depth running?)",
                frame_timeout_s_);
            return;
        }
        std::vector<std::string> notes;
        for (std::size_t i = 0; i < cameras_.size(); ++i)
        {
            if (std::ranges::none_of(
                    views, [i](const CameraView & view) { return view.camera == i; }))
            {
                notes.push_back(std::format("{}: no frames", cameras_[i].name));
            }
        }
        locate(views, notes);
        if (views.empty())
        {
            result.message = std::format("no camera could be placed in the map: {}", notes.back());
            return;
        }
        feedback(handle, "segmenting");
        if (!segment(handle, views, result.message))
        {
            return;
        }
        feedback(handle, "fitting");
        std::vector<SensorPoints> cameras;
        std::vector<MaskTop> tops;
        std::vector<ChosenMask> chosen;
        for (const CameraView & view : views)
        {
            if (view.segments != nullptr)
            {
                lookThrough(view, *fit, cameras, tops, chosen, notes);
            }
        }
        const std::size_t before = fit->points();
        fit->addView(cameras, tops);
        const std::optional<ModelMatch> match = matchFor(goal.id, *fit, notes);
        const Ladder local = localEntry(*entry, *fit, match);
        publishLocal(local);
        publishCrop(goal.id, local, chosen);
        result.ladder = mergeLocal(*entry, local);
        result.points_added = static_cast<std::uint32_t>(fit->points() - before);
        result.success = true;
        result.message = summary(goal.id, *fit, notes);
    }

    /// The fit's points matched against the model library once it has a fit; a note says how.
    std::optional<ModelMatch> matchFor(
        const std::string & id, const LadderFit & fit, std::vector<std::string> & notes) const
    {
        const std::optional<LadderEstimate> & estimate = fit.estimate();
        if (!estimate || library_.empty())
        {
            return std::nullopt;
        }
        const auto started = std::chrono::steady_clock::now();
        const bool lying =
            static_cast<std::uint8_t>(estimate->stance.stance) == Ladder::STANCE_LYING;
        std::optional<ModelMatch> match = matchModel(
            fit.cloud(),
            fit.views(),
            estimate->footprint,
            estimate->floor_z,
            lying,
            library_,
            match_);
        if (!match)
        {
            notes.emplace_back("model: too few points");
            return match;
        }
        const ModelFit & best = match->ranked.front();
        notes.push_back(
            match->model.empty() ? std::format("no model: {}", match->reason)
                                 : std::format(
                                       "model {} ({:.1f} cm, margin {:.1f} cm)",
                                       match->model,
                                       100.0 * best.error_m,
                                       100.0 * match->margin_m));
        std::string ranking;
        for (std::size_t i = 0; i < std::min<std::size_t>(3, match->ranked.size()); ++i)
        {
            const ModelFit & f = match->ranked[i];
            ranking += std::format(
                " {} {:.3f} ({:.3f} m, {:.0f} %)", f.name, f.score, f.error_m, 100.0 * f.coverage);
        }
        RCLCPP_INFO(
            get_logger(),
            "%s shape match on %zu points in %.2f s:%s",
            id.c_str(),
            match->points,
            std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(),
            ranking.c_str());
        return match;
    }

    std::optional<Ladder> mapEntry(const std::string & id)
    {
        const std::lock_guard<std::mutex> lock(frames_mutex_);
        if (ladders_ != nullptr)
        {
            for (const Ladder & ladder : ladders_->ladders)
            {
                if (ladder.id == id)
                {
                    return ladder;
                }
            }
        }
        return std::nullopt;
    }

    /// The ladder's fit, started from its /ladders entry and the floor under the robot when it
    /// has none or @p reset; null with @p message set when the floor is unknown.
    LadderFit * fitFor(const Ladder & entry, bool reset, std::string & message)
    {
        const auto known = fits_.find(entry.id);
        if (known != fits_.end() && !reset)
        {
            return &known->second;
        }
        double floor_z = 0.0;
        try
        {
            // The newest: the robot stands still beside the ladder.
            floor_z = tf_buffer_.lookupTransform(map_frame_, floor_frame_, tf2::TimePointZero)
                          .transform.translation.z;
        }
        catch (const tf2::TransformException & error)
        {
            message = std::format("no floor height: {}", error.what());
            return nullptr;
        }
        const Prior prior{
            .centre = {entry.pose.position.x, entry.pose.position.y},
            .half_diagonal_m = 0.5 * std::hypot(entry.size.x, entry.size.y),
            .floor_z = floor_z};
        return &fits_.insert_or_assign(entry.id, LadderFit(prior, fit_, stance_)).first->second;
    }

    /// Each camera's newest frames taken after @p since, waiting up to frame_timeout_s.
    std::vector<CameraView> waitForFrames(
        const std::shared_ptr<GoalHandle> & handle, const rclcpp::Time & since)
    {
        const auto deadline = SteadyClock::now() + std::chrono::duration<double>(frame_timeout_s_);
        std::vector<CameraView> views;
        while (rclcpp::ok() && !handle->is_canceling())
        {
            views.clear();
            {
                const std::lock_guard<std::mutex> lock(frames_mutex_);
                for (std::size_t i = 0; i < cameras_.size(); ++i)
                {
                    const LocalizerCamera & camera = cameras_[i];
                    if (newer(camera.color, since) && newer(camera.depth, since)
                        && camera.info != nullptr)
                    {
                        views.push_back(
                            {.camera = i,
                             .color = camera.color,
                             .depth = camera.depth,
                             .info = camera.info,
                             .map_from_camera = tf2::Transform::getIdentity(),
                             .segments = nullptr});
                    }
                }
            }
            if (views.size() == cameras_.size() || SteadyClock::now() > deadline)
            {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        return views;
    }

    /// Each view's camera pose in the map at its colour frame's time; a view without one is
    /// dropped with a note.
    void locate(std::vector<CameraView> & views, std::vector<std::string> & notes)
    {
        std::erase_if(views, [this, &notes](CameraView & view) {
            try
            {
                tf2::fromMsg(
                    tf_buffer_
                        .lookupTransform(
                            map_frame_,
                            view.color->header.frame_id,
                            view.color->header.stamp,
                            rclcpp::Duration::from_seconds(tf_timeout_s_))
                        .transform,
                    view.map_from_camera);
                return false;
            }
            catch (const tf2::TransformException & error)
            {
                notes.push_back(std::format(
                    "{}: no pose in {} ({})",
                    cameras_[view.camera].name,
                    map_frame_,
                    error.what()));
                return true;
            }
        });
    }

    /// Asks SAM 3.1 for every view's masks at once; false with @p message when it cannot answer.
    bool segment(
        const std::shared_ptr<GoalHandle> & handle,
        std::vector<CameraView> & views,
        std::string & message)
    {
        if (!segment_client_->wait_for_service(std::chrono::seconds(1)))
        {
            message =
                std::format("SAM 3.1's {} is not available", segment_client_->get_service_name());
            return false;
        }
        std::vector<rclcpp::Client<SegmentObjects>::FutureAndRequestId> pending;
        for (const CameraView & view : views)
        {
            auto request = std::make_shared<SegmentObjects::Request>();
            request->image = *view.color;
            request->prompts = prompts_;
            request->min_score = min_score_;
            pending.push_back(segment_client_->async_send_request(request));
        }
        const auto deadline =
            SteadyClock::now() + std::chrono::duration<double>(segment_timeout_s_);
        for (std::size_t i = 0; i < pending.size(); ++i)
        {
            while (pending[i].wait_for(std::chrono::milliseconds(100)) != std::future_status::ready)
            {
                if (SteadyClock::now() > deadline || handle->is_canceling() || !rclcpp::ok())
                {
                    for (auto & request : pending)
                    {
                        segment_client_->remove_pending_request(request);
                    }
                    message = std::format("SAM 3.1 did not answer within {} s", segment_timeout_s_);
                    return false;
                }
            }
            const SegmentObjects::Response::SharedPtr response = pending[i].get();
            if (!response->success)
            {
                message = std::format("SAM 3.1 refused the frame: {}", response->message);
                return false;
            }
            views[i].segments = response;
        }
        return true;
    }

    /// Adds the ladder's points and mask top from one camera's view, noting what it found.
    void lookThrough(
        const CameraView & view,
        const LadderFit & fit,
        std::vector<SensorPoints> & cameras,
        std::vector<MaskTop> & tops,
        std::vector<ChosenMask> & chosen,
        std::vector<std::string> & notes) const
    {
        const LocalizerCamera & camera = cameras_[view.camera];
        const Pinhole pinhole = pinholeOf(*view.info);
        const cv::Mat depth = depthMetres(*view.depth);
        if (depth.empty() || depth.cols != pinhole.width || depth.rows != pinhole.height
            || view.color->width != view.info->width || view.color->height != view.info->height)
        {
            notes.push_back(std::format(
                "{}: depth ({}) not aligned to the colour frame",
                camera.name,
                view.depth->encoding));
            return;
        }
        const Point3 origin = toPoint(view.map_from_camera.getOrigin());
        const Point3 axis = toPoint(view.map_from_camera.getBasis() * tf2::Vector3(0.0, 0.0, 1.0));
        const double half_fov_rad = std::min(
            std::atan2(0.5 * pinhole.width, pinhole.fx),
            std::atan2(0.5 * pinhole.height, pinhole.fy));
        std::vector<SensorPoints> candidates;
        std::vector<InstanceMask> masks;
        for (const auto & segment : view.segments->segments)
        {
            InstanceMask mask{
                .roi = cv::Rect(
                    static_cast<int>(segment.roi.x_offset),
                    static_cast<int>(segment.roi.y_offset),
                    static_cast<int>(segment.roi.width),
                    static_cast<int>(segment.roi.height)),
                .mask = pixelsOf(segment.mask, CV_8UC1, "mono8")};
            if (mask.mask.empty())
            {
                continue;
            }
            std::vector<Point3> points =
                maskedPoints(mask, depth, pinhole, erode_px_, camera.window);
            for (Point3 & p : points)
            {
                p = toPoint(view.map_from_camera * toVector(p));
            }
            candidates.push_back(
                {.origin = origin,
                 .points = std::move(points),
                 .axis = axis,
                 .half_fov_rad = half_fov_rad,
                 .range_m = camera.window.max_m});
            masks.push_back(std::move(mask));
        }
        const std::optional<std::size_t> picked = fit.pick(candidates);
        if (!picked)
        {
            notes.push_back(std::format(
                "{}: no mask of the ladder ({} masks)",
                camera.name,
                view.segments->segments.size()));
            return;
        }
        std::string top_note;
        if (camera.height_from_top)
        {
            if (const auto ray = maskTop(masks[*picked], pinhole, top_band_px_, top_edge_px_))
            {
                tops.push_back(
                    {.origin = origin,
                     .direction =
                         toPoint(view.map_from_camera.getBasis() * toVector(ray->direction)),
                     .cut_by_frame = ray->cut_by_frame});
                top_note = ray->cut_by_frame ? ", top cut by the frame" : ", top seen";
            }
        }
        notes.push_back(std::format(
            "{}: {} points{}", camera.name, candidates[*picked].points.size(), top_note));
        chosen.push_back({.camera = view.camera, .roi = masks[*picked].roi, .color = view.color});
        cameras.push_back(std::move(candidates[*picked]));
    }

    /// The ladder as its local fit has it: the fit's pose, size, stance and model match once it
    /// has a fit, its views and doubts always.
    [[nodiscard]] static Ladder localEntry(
        const Ladder & entry, const LadderFit & fit, const std::optional<ModelMatch> & match)
    {
        Ladder local = entry;
        local.model.clear();
        local.model_error = 0.0F;
        local.model_margin = 0.0F;
        local.model_pose = geometry_msgs::msg::Pose();
        local.label_position = geometry_msgs::msg::Point();
        local.label_normal = geometry_msgs::msg::Vector3();
        local.local_flags = fit.flags();
        local.stance = Ladder::STANCE_UNKNOWN;
        local.stance_confidence = 0.0F;
        local.stance_source = Ladder::STANCE_FROM_SHAPE;
        local.pose_source = Ladder::POSE_MAP;
        local.local_views = 0;
        local.converged = false;
        const std::optional<LadderEstimate> & estimate = fit.estimate();
        if (!estimate)
        {
            return local;
        }
        const Footprint & footprint = estimate->footprint;
        local.pose.position.x = footprint.x;
        local.pose.position.y = footprint.y;
        local.pose.position.z = estimate->floor_z + (estimate->height_m / 2.0);
        tf2::Quaternion heading;
        heading.setRPY(0.0, 0.0, footprint.yaw);
        local.pose.orientation = tf2::toMsg(heading);
        local.size.x = footprint.length;
        local.size.y = footprint.width;
        local.size.z = estimate->height_m;
        local.pose_source = Ladder::POSE_LOCAL;
        local.local_views = static_cast<std::uint8_t>(std::min<std::size_t>(estimate->views, 255));
        local.converged = estimate->converged;
        local.height_is_lower_bound = estimate->height_is_lower_bound;
        local.stance = static_cast<std::uint8_t>(estimate->stance.stance);
        local.stance_confidence = static_cast<float>(estimate->stance.confidence);
        if (match)
        {
            // No rival with other facts: the margin is reported as 1 m.
            local.model = match->model;
            local.model_error = static_cast<float>(match->ranked.front().error_m);
            local.model_margin = static_cast<float>(std::min(match->margin_m, 1.0));
            if (!match->model.empty())
            {
                const Placement & pose = match->ranked.front().pose;
                const auto & r = pose.rotation;
                tf2::Quaternion rotation;
                tf2::Matrix3x3(r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8])
                    .getRotation(rotation);
                local.model_pose.position.x = pose.translation[0];
                local.model_pose.position.y = pose.translation[1];
                local.model_pose.position.z = pose.translation[2];
                local.model_pose.orientation = tf2::toMsg(rotation);
                if (match->label)
                {
                    local.label_position.x = match->label->centre.x;
                    local.label_position.y = match->label->centre.y;
                    local.label_position.z = match->label->centre.z;
                    local.label_normal.x = match->label->normal.x;
                    local.label_normal.y = match->label->normal.y;
                    local.label_normal.z = match->label->normal.z;
                }
            }
        }
        return local;
    }

    /// Publishes the view's crop round the ladder for the stance checker: from a camera that gives
    /// the height (the level one) when it found the ladder, else from the first that did.
    void publishCrop(
        const std::string & id, const Ladder & local, const std::vector<ChosenMask> & chosen)
    {
        const auto level = std::ranges::find_if(chosen, [this](const ChosenMask & mask) {
            return cameras_[mask.camera].height_from_top;
        });
        const auto best = level != chosen.end() ? level : chosen.begin();
        if (best == chosen.end())
        {
            return;
        }
        auto crop = cropOf(*best->color, best->roi, crop_margin_);
        if (!crop)
        {
            return;
        }
        auto message = std::make_unique<LadderCrop>();
        message->header = best->color->header;
        message->ladder_id = id;
        message->camera = cameras_[best->camera].name;
        message->image = std::move(*crop);
        message->stance = local.stance;
        message->views = local.local_views;
        crops_pub_->publish(std::move(message));
    }

    void publishLocal(const Ladder & local)
    {
        local_[local.id] = local;
        LadderArray out;
        out.header.stamp = now();
        out.header.frame_id = map_frame_;
        out.ladders.reserve(local_.size());
        for (const auto & entry : local_)
        {
            out.ladders.push_back(entry.second);
        }
        local_pub_->publish(out);
    }

    [[nodiscard]] static std::string summary(
        const std::string & id, const LadderFit & fit, const std::vector<std::string> & notes)
    {
        std::string text = std::format("{} view {}:", id, fit.attempts());
        for (const std::string & note : notes)
        {
            text += " " + note + ";";
        }
        const std::optional<LadderEstimate> & estimate = fit.estimate();
        if (!estimate)
        {
            return text + " no fit yet";
        }
        constexpr std::array<const char *, 3> kStances{"stance unknown", "upright", "lying"};
        const auto stance = static_cast<std::size_t>(estimate->stance.stance);
        text += std::format(
            " fit from {} views: centre ({:.2f}, {:.2f}), {:.2f} x {:.2f} m, {:.2f} m high{}, {}, "
            "{}",
            estimate->views,
            estimate->footprint.x,
            estimate->footprint.y,
            estimate->footprint.length,
            estimate->footprint.width,
            estimate->height_m,
            estimate->height_is_lower_bound ? " at least" : "",
            stance < kStances.size() ? kStances.at(stance) : "stance unknown",
            estimate->converged ? "converged" : "not converged");
        if ((fit.flags() & kFlagNotConfirmed) != 0)
        {
            text += ", NOT CONFIRMED";
        }
        if ((fit.flags() & kFlagPossiblyTwo) != 0)
        {
            text += ", POSSIBLY TWO LADDERS";
        }
        return text;
    }

    FitParams fit_;
    StanceRule stance_;
    MatchParams match_;
    std::vector<LibraryModel> library_;
    std::string map_frame_;
    std::string floor_frame_;
    std::string ladders_topic_;
    std::vector<std::string> prompts_;
    float min_score_ = 0.6F;
    double settle_s_ = 0.5;            // The robot sways this long after it stops, s.
    double frame_timeout_s_ = 3.0;     // Wait for fresh frames, s.
    double segment_timeout_s_ = 10.0;  // Wait for SAM 3.1, s.
    double tf_timeout_s_ = 0.5;        // Wait for a camera's pose, s.
    int erode_px_ = 3;
    int top_band_px_ = 2;
    int top_edge_px_ = 2;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    rclcpp::CallbackGroup::SharedPtr frames_group_;
    rclcpp::CallbackGroup::SharedPtr client_group_;
    rclcpp::CallbackGroup::SharedPtr action_group_;
    std::mutex frames_mutex_;  // Guards cameras_' frames and ladders_.
    std::vector<LocalizerCamera> cameras_;
    LadderArray::ConstSharedPtr ladders_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
    rclcpp::Subscription<LadderArray>::SharedPtr ladders_sub_;
    rclcpp::Publisher<LadderArray>::SharedPtr local_pub_;
    double crop_margin_ = 0.25;  // Each side of a crop round a mask, as a share of its size.
    rclcpp::Publisher<LadderCrop>::SharedPtr crops_pub_;
    rclcpp::Client<SegmentObjects>::SharedPtr segment_client_;
    rclcpp_action::Server<ObserveLadder>::SharedPtr action_server_;
    // Touched by the goal's worker only, one goal at a time.
    std::map<std::string, LadderFit> fits_;
    std::map<std::string, Ladder> local_;
    std::atomic<bool> busy_{false};
    // Last: destroyed (stopped and joined) before the members its goal uses.
    std::jthread worker_;
};

}  // namespace sighthound_perception

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    int status = 0;
    try
    {
        // Frames, SAM 3.1's answers and the goal each have a callback group: three threads.
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
        auto node = std::make_shared<sighthound_perception::LadderLocalizerNode>();
        executor.add_node(node);
        executor.spin();
    }
    catch (const std::exception & error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("ladder_localizer"), "%s", error.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
