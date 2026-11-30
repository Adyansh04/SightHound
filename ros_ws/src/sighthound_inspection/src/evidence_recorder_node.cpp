/**
 * @file evidence_recorder_node.cpp
 * @brief Evidence of a ladder's inspection: each CaptureEvidence goal saves the sharpest frame of
 *        a burst from each camera with a JSON sidecar (and its aligned depth), searches it for the
 *        label's code, places a readable code in the map with the camera's depth, rewrites the
 *        ladder's image index from /ladders, and reports on /inspection/events.
 */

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
#include <ctime>
#include <cv_bridge/cv_bridge.hpp>
#include <deque>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sighthound_msgs/action/capture_evidence.hpp>
#include <sighthound_msgs/msg/code_sighting.hpp>
#include <sighthound_msgs/msg/inspection_event.hpp>
#include <sighthound_msgs/msg/ladder.hpp>
#include <sighthound_msgs/msg/ladder_array.hpp>
#include <stdexcept>
#include <string>
#include <system_error>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "sighthound_inspection/evidence.hpp"
#include "sighthound_inspection/image_index.hpp"
#include "sighthound_inspection/markers.hpp"

namespace sighthound_inspection
{

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sighthound_msgs::action::CaptureEvidence;
using sighthound_msgs::msg::CodeSighting;
using sighthound_msgs::msg::InspectionEvent;
using sighthound_msgs::msg::Ladder;
using sighthound_msgs::msg::LadderArray;
using GoalHandle = rclcpp_action::ServerGoalHandle<CaptureEvidence>;
using SteadyClock = std::chrono::steady_clock;

namespace
{

/// The run's name from the wall clock when the node starts: "20261117_001500".
std::string startTime()
{
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    std::array<char, 32> text{};
    const std::size_t length = std::strftime(text.data(), text.size(), "%Y%m%d_%H%M%S", &local);
    return {text.data(), length};
}

/// Depth in metres from a 16UC1 (millimetres) or 32FC1 (metres) image; empty otherwise.
cv::Mat depthMetres(const Image::ConstSharedPtr & depth)
{
    cv::Mat metres;
    if (depth->encoding == "32FC1")
    {
        metres = cv_bridge::toCvShare(depth)->image;
    }
    else if (depth->encoding == "16UC1")
    {
        cv_bridge::toCvShare(depth)->image.convertTo(metres, CV_32FC1, 0.001);
    }
    return metres;
}

/// A point in front of a camera in the map, when both the camera's pose and the point are known.
std::optional<tf2::Vector3> inMap(
    const std::optional<tf2::Transform> & map_from_camera,
    const std::optional<std::array<double, 3>> & point)
{
    if (!map_from_camera || !point)
    {
        return std::nullopt;
    }
    return *map_from_camera * tf2::Vector3((*point)[0], (*point)[1], (*point)[2]);
}

/// A ladder's box and the review's flags for it, from its /ladders entry.
LadderBox ladderBox(const Ladder & ladder)
{
    const auto & q = ladder.pose.orientation;
    LadderBox box{
        .centre_m = {ladder.pose.position.x, ladder.pose.position.y, ladder.pose.position.z},
        .yaw_rad = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - (2.0 * (q.y * q.y + q.z * q.z))),
        .size_m = {ladder.size.x, ladder.size.y, ladder.size.z},
        .flags = {},
        .gaps = {},
        .model = std::nullopt};
    if (!ladder.model.empty())
    {
        const auto & p = ladder.model_pose.position;
        const auto & o = ladder.model_pose.orientation;
        box.model = MatchedModel{
            .name = ladder.model,
            .error_m = ladder.model_error,
            .margin_m = ladder.model_margin,
            .position_m = {p.x, p.y, p.z},
            .orientation_xyzw = {o.x, o.y, o.z, o.w}};
    }
    if (ladder.stance == Ladder::STANCE_LYING)
    {
        box.flags.emplace_back("lying");
    }
    if ((ladder.local_flags & Ladder::FLAG_NOT_CONFIRMED) != 0)
    {
        box.flags.emplace_back("not_confirmed");
    }
    if ((ladder.local_flags & Ladder::FLAG_POSSIBLY_TWO) != 0)
    {
        box.flags.emplace_back("possibly_two");
    }
    if (!ladder.converged)
    {
        box.flags.emplace_back("fit_not_converged");
    }
    if (ladder.height_is_lower_bound)
    {
        box.flags.emplace_back("height_lower_bound");
    }
    // Every station at one spot: the views are not independent, so the review cannot pass it.
    if (ladder.one_viewpoint)
    {
        box.flags.emplace_back("one_viewpoint");
    }
    for (const auto & gap : ladder.gaps)
    {
        box.gaps.push_back(
            {.side = gap.side, .top_in_view = gap.top_in_view, .reason = gap.reason});
    }
    return box;
}

/// Depth in metres as a 16-bit PNG in millimetres; holes, and depth beyond 65 m, are 0.
std::vector<std::uint8_t> depthPng(const cv::Mat & depth_m)
{
    cv::Mat metres = depth_m.clone();
    cv::patchNaNs(metres, 0.0);
    // Beyond 65 m (infinity too) does not fit in 16 bits of millimetres.
    metres.setTo(0.0F, (metres > 65.0F) | (metres < 0.0F));
    cv::Mat millimetres;
    metres.convertTo(millimetres, CV_16UC1, 1000.0);
    std::vector<std::uint8_t> png;
    if (!cv::imencode(".png", millimetres, png))
    {
        png.clear();
    }
    return png;
}

nlohmann::json poseJson(const std::optional<tf2::Transform> & pose)
{
    if (!pose)
    {
        return nullptr;
    }
    const tf2::Vector3 & p = pose->getOrigin();
    const tf2::Quaternion q = pose->getRotation();
    return {
        {"position", {p.x(), p.y(), p.z()}}, {"orientation_xyzw", {q.x(), q.y(), q.z(), q.w()}}};
}

}  // namespace

/// One camera the recorder saves frames from.
struct RecorderCamera
{
    std::string name;
    std::deque<Image::ConstSharedPtr> colour;  ///< The newest frames; guarded by frames_mutex_.
    Image::ConstSharedPtr depth;               ///< The newest depth aligned to them; likewise.
    CameraInfo::ConstSharedPtr info;           ///< Its intrinsics; likewise.
};

/// One camera's frames for one capture.
struct Burst
{
    std::size_t camera = 0;
    std::vector<Image::ConstSharedPtr> frames;
    Image::ConstSharedPtr depth;
    CameraInfo::ConstSharedPtr info;
};

/**
 * @class EvidenceRecorderNode
 * @brief Serves CaptureEvidence, one capture at a time on a worker thread of its own.
 */
class EvidenceRecorderNode : public rclcpp::Node
{
public:
    explicit EvidenceRecorderNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
        : rclcpp::Node("evidence_recorder", options)
        , detector_(loadSearch())
        , store_(evidenceDir())
        , tf_buffer_(get_clock())
        , tf_listener_(tf_buffer_)
    {
        burst_frames_ = static_cast<std::size_t>(declare_parameter<int>("burst_frames", 5));
        frame_timeout_s_ = declare_parameter<double>("frame_timeout_s", 3.0);
        max_depth_age_s_ = declare_parameter<double>("max_depth_age_s", 1.0);
        tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.3);
        jpeg_quality_ = static_cast<int>(declare_parameter<int>("jpeg_quality", 90));
        label_depth_half_px_ = static_cast<int>(declare_parameter<int>("label_depth_half_px", 3));
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        index_rule_.bottom_m = declare_parameter<double>("index_bottom_m", index_rule_.bottom_m);
        index_rule_.top_m = declare_parameter<double>("index_top_m", index_rule_.top_m);
        index_rule_.min_box_share =
            declare_parameter<double>("index_min_box_share", index_rule_.min_box_share);
        index_rule_.near_plane_m =
            declare_parameter<double>("index_near_plane_m", index_rule_.near_plane_m);
        index_rule_.code_box_margin_m =
            declare_parameter<double>("index_code_box_margin_m", index_rule_.code_box_margin_m);
        index_rule_.code_px_margin =
            declare_parameter<double>("index_code_px_margin", index_rule_.code_px_margin);
        index_rule_.overview_camera =
            declare_parameter<std::string>("index_overview_camera", index_rule_.overview_camera);
        code_frames_ = static_cast<std::size_t>(declare_parameter<int>("code_frames", 3));
        index_refresh_m_ = declare_parameter<double>("index_refresh_m", index_refresh_m_);
        index_refresh_rad_ = declare_parameter<double>("index_refresh_rad", index_refresh_rad_);
        if (burst_frames_ == 0 || code_frames_ == 0 || frame_timeout_s_ <= 0.0 || jpeg_quality_ < 1
            || jpeg_quality_ > 100)
        {
            throw std::invalid_argument(
                "evidence_recorder: burst_frames and frame_timeout_s must be positive, "
                "jpeg_quality 1 to 100");
        }
        frames_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        action_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        // File writes of the ladder list stay off the frames' thread.
        ladders_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        subscribeCameras();
        rclcpp::SubscriptionOptions ladder_options;
        ladder_options.callback_group = ladders_group_;
        ladders_sub_ = create_subscription<LadderArray>(
            declare_parameter<std::string>("ladders_topic", "/ladders"),
            // Latched: the newest list, even when it was published before this node started.
            rclcpp::QoS(1).reliable().transient_local(),
            [this](const LadderArray::ConstSharedPtr & ladders) {
                {
                    const std::lock_guard<std::mutex> lock(ladders_mutex_);
                    ladders_ = ladders;
                }
                writeFound(*ladders);
                refreshIndexes(*ladders);
            },
            ladder_options);
        events_pub_ = create_publisher<InspectionEvent>(
            declare_parameter<std::string>("events_topic", "/inspection/events"),
            // Latched, so a late reader (the agent, after a mission) still gets the newest views.
            rclcpp::QoS(50).reliable().transient_local());
        action_server_ = rclcpp_action::create_server<CaptureEvidence>(
            this,
            declare_parameter<std::string>("action_name", "/inspection/capture"),
            [this](
                const rclcpp_action::GoalUUID &,
                const std::shared_ptr<const CaptureEvidence::Goal> & goal) {
                return handleGoal(*goal);
            },
            [](const std::shared_ptr<GoalHandle> &) {
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this](const std::shared_ptr<GoalHandle> & handle) { handleAccepted(handle); },
            rcl_action_server_get_default_options(),
            action_group_);
        RCLCPP_INFO(get_logger(), "Evidence goes to %s", store_.root().c_str());
    }

private:
    MarkerSearch loadSearch()
    {
        MarkerSearch search;
        search.apriltag = declare_parameter<bool>("apriltag", search.apriltag);
        search.aruco = declare_parameter<bool>("aruco", search.aruco);
        search.qr = declare_parameter<bool>("qr", search.qr);
        search.min_px_per_cell_apriltag =
            declare_parameter<double>("min_px_per_cell_apriltag", search.min_px_per_cell_apriltag);
        search.min_px_per_cell_aruco =
            declare_parameter<double>("min_px_per_cell_aruco", search.min_px_per_cell_aruco);
        search.min_px_per_module_qr =
            declare_parameter<double>("min_px_per_module_qr", search.min_px_per_module_qr);
        search.qr_modules =
            static_cast<int>(declare_parameter<int>("qr_modules", search.qr_modules));
        search.max_skew_deg = declare_parameter<double>("max_skew_deg", search.max_skew_deg);
        return search;
    }

    /// <runs_dir>/<run name, or the start time when empty>/evidence.
    std::filesystem::path evidenceDir()
    {
        const auto runs = declare_parameter<std::string>("runs_dir", "/sighthound/data/runs");
        auto run = declare_parameter<std::string>("run_name", "");
        if (run.empty())
        {
            run = startTime();
        }
        if (!safeId(run))
        {
            throw std::invalid_argument(
                std::format("evidence_recorder: unsafe run_name '{}'", run));
        }
        return std::filesystem::path(runs) / run / "evidence";
    }

    void subscribeCameras()
    {
        const auto names =
            declare_parameter<std::vector<std::string>>("cameras", {"front_optical", "top_depth"});
        const auto color_topic = declare_parameter<std::string>("color_topic", "color/image_raw");
        const auto depth_topic =
            declare_parameter<std::string>("depth_topic", "aligned_depth_to_color/image_raw");
        const auto info_topic = declare_parameter<std::string>("info_topic", "color/camera_info");
        if (names.empty())
        {
            throw std::invalid_argument("evidence_recorder: cameras must name at least one camera");
        }
        cameras_.resize(names.size());
        rclcpp::SubscriptionOptions options;
        options.callback_group = frames_group_;
        for (std::size_t i = 0; i < names.size(); ++i)
        {
            cameras_[i].name = names[i];
            const auto ns = declare_parameter<std::string>(names[i] + ".namespace", "");
            if (ns.empty())
            {
                throw std::invalid_argument(std::format(
                    "evidence_recorder: {}.namespace is not set (the launch file sets it from the "
                    "sensor profile)",
                    names[i]));
            }
            subscriptions_.push_back(create_subscription<Image>(
                std::format("{}/{}", ns, color_topic),
                rclcpp::SensorDataQoS(),
                [this, i](const Image::ConstSharedPtr & image) {
                    const std::lock_guard<std::mutex> lock(frames_mutex_);
                    auto & colour = cameras_[i].colour;
                    colour.push_back(image);
                    while (colour.size() > burst_frames_)
                    {
                        colour.pop_front();
                    }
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

    rclcpp_action::GoalResponse handleGoal(const CaptureEvidence::Goal & goal)
    {
        bool idle = false;
        if (!safeId(goal.ladder_id)
            || !busy_.compare_exchange_strong(idle, true, std::memory_order_acq_rel))
        {
            RCLCPP_WARN(
                get_logger(),
                "CaptureEvidence for '%s' refused: %s",
                goal.ladder_id.c_str(),
                safeId(goal.ladder_id) ? "a capture is being taken" : "not a ladder id");
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    void handleAccepted(const std::shared_ptr<GoalHandle> & handle)
    {
        // The previous capture's thread is at most sending its result and finishing its log line.
        if (worker_.joinable())
        {
            worker_.join();
        }
        worker_ = std::jthread([this, handle] { run(handle); });
    }

    void run(const std::shared_ptr<GoalHandle> & handle)
    {
        auto result = std::make_shared<CaptureEvidence::Result>();
        try
        {
            capture(handle, *result);
        }
        catch (const std::exception & error)
        {
            result->success = false;
            result->message = error.what();
        }
        const std::string id = handle->get_goal()->ladder_id;
        busy_.store(false, std::memory_order_release);
        try
        {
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
        }
        catch (const std::exception & error)
        {
            // A cancel accepted between the check and the call leaves the goal canceling; an
            // exception out of this thread would end the process.
            RCLCPP_ERROR(
                get_logger(), "CaptureEvidence %s: result not sent: %s", id.c_str(), error.what());
        }
        RCLCPP_INFO(get_logger(), "CaptureEvidence %s: %s", id.c_str(), result->message.c_str());
    }

    static void feedback(const std::shared_ptr<GoalHandle> & handle, const char * stage)
    {
        auto message = std::make_shared<CaptureEvidence::Feedback>();
        message->stage = stage;
        handle->publish_feedback(message);
    }

    void capture(const std::shared_ptr<GoalHandle> & handle, CaptureEvidence::Result & result)
    {
        const CaptureEvidence::Goal & goal = *handle->get_goal();
        feedback(handle, "waiting for frames");
        const std::vector<Burst> bursts = waitForBursts(handle, now());
        if (handle->is_canceling())
        {
            return;
        }
        if (bursts.empty())
        {
            result.message =
                std::format("no camera gave frames within {} s of the goal", frame_timeout_s_);
            return;
        }
        feedback(handle, "searching");
        InspectionEvent event;
        std::vector<CodeHit> hits;
        std::vector<std::size_t> hit_sighting;  // Each hit's index in event.codes.
        std::string failure;
        for (const Burst & burst : bursts)
        {
            try
            {
                save(goal, burst, event, hits, hit_sighting);
            }
            catch (const std::exception & error)
            {
                // The other cameras' frames are still indexed and reported; the goal fails.
                failure = std::format(
                    "{}'s frame not saved: {}", cameras_[burst.camera].name, error.what());
            }
        }
        feedback(handle, "saving");
        if (std::optional<std::string> error = writeIndex(goal.ladder_id))
        {
            failure += (failure.empty() ? "" : "; ") + *error;
        }
        std::string missing;
        for (std::size_t i = 0; i < cameras_.size(); ++i)
        {
            if (std::ranges::none_of(bursts, [i](const Burst & b) { return b.camera == i; }))
            {
                missing += (missing.empty() ? "" : ", ") + cameras_[i].name;
            }
        }
        event.header.stamp = now();
        event.header.frame_id = map_frame_;
        event.ladder_id = goal.ladder_id;
        event.kind =
            goal.log_only ? InspectionEvent::KIND_NOT_INSPECTED : InspectionEvent::KIND_EVIDENCE;
        event.evidence_dir = store_.root().string();
        event.station = goal.station;
        event.posture = goal.posture;
        event.purpose = goal.purpose;
        const std::optional<std::size_t> best = bestHit(hits);
        result.evidence_ids = event.evidence_ids;
        result.code_found = best.has_value();
        if (best)
        {
            result.code = event.codes.at(hit_sighting.at(*best));
        }
        event.message = std::format(
            "{} frames of {} ({}){}{}",
            event.evidence_ids.size(),
            goal.ladder_id,
            goal.purpose,
            best ? std::format(", label {} {} readable", result.code.type, result.code.id) : "",
            goal.log_only ? ", logged without inspection" : "");
        if (!missing.empty())
        {
            event.message += "; no frames or camera_info from " + missing;
        }
        events_pub_->publish(event);
        result.success = failure.empty();
        result.message = failure.empty() ? event.message : event.message + "; " + failure;
    }

    /// Each camera's newest burst_frames colour frames taken after @p since, waiting up to
    /// frame_timeout_s; a camera with fewer gives what it has.
    std::vector<Burst> waitForBursts(
        const std::shared_ptr<GoalHandle> & handle, const rclcpp::Time & since)
    {
        const auto deadline = SteadyClock::now() + std::chrono::duration<double>(frame_timeout_s_);
        std::vector<Burst> bursts;
        while (rclcpp::ok() && !handle->is_canceling())
        {
            bursts.clear();
            bool complete = true;
            {
                const std::lock_guard<std::mutex> lock(frames_mutex_);
                for (std::size_t i = 0; i < cameras_.size(); ++i)
                {
                    Burst burst{
                        .camera = i,
                        .frames = {},
                        .depth = cameras_[i].depth,
                        .info = cameras_[i].info};
                    for (const auto & frame : cameras_[i].colour)
                    {
                        if (rclcpp::Time(frame->header.stamp, since.get_clock_type()) >= since)
                        {
                            burst.frames.push_back(frame);
                        }
                    }
                    complete = complete && burst.frames.size() >= burst_frames_;
                    if (!burst.frames.empty() && burst.info != nullptr)
                    {
                        bursts.push_back(std::move(burst));
                    }
                }
            }
            if (complete || SteadyClock::now() > deadline)
            {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        return bursts;
    }

    /// Rewrites a ladder's index.json from its sidecars and its newest /ladders entry; returns
    /// why it could not, which fails the capture (the review reads only the index).
    std::optional<std::string> writeIndex(const std::string & ladder_id)
    {
        // The newest box is taken inside the index lock: a refresh between the two would else be
        // overwritten by this older one.
        const std::lock_guard<std::mutex> lock(index_mutex_);
        std::optional<LadderBox> ladder;
        {
            const std::lock_guard<std::mutex> ladders_lock(ladders_mutex_);
            if (ladders_ != nullptr)
            {
                for (const Ladder & entry : ladders_->ladders)
                {
                    if (entry.id == ladder_id)
                    {
                        ladder = ladderBox(entry);
                    }
                }
            }
        }
        if (!ladder)
        {
            return std::format("{} is not on /ladders: its image index is not written", ladder_id);
        }
        const std::filesystem::path folder = store_.root() / ladder_id;
        try
        {
            writeImageIndex(folder, imageIndex(folder, ladder_id, *ladder, index_rule_));
        }
        catch (const std::exception & error)
        {
            return std::format("{}'s image index not written: {}", ladder_id, error.what());
        }
        indexed_[ladder_id] = *ladder;
        return std::nullopt;
    }

    /// Writes found.json, every ladder on /ladders with its box, so the protocol has a row for one
    /// the patrol never reached; only when the list changed.
    void writeFound(const LadderArray & ladders)
    {
        nlohmann::json objects = nlohmann::json::array();
        for (const Ladder & entry : ladders.ladders)
        {
            const LadderBox box = ladderBox(entry);
            objects.push_back(
                {{"id", entry.id},
                 {"pose", {box.centre_m[0], box.centre_m[1], box.centre_m[2], box.yaw_rad}},
                 {"size", box.size_m},
                 {"gaps", gapsJson(box.gaps)}});
        }
        const std::string text = nlohmann::json{{"objects", objects}}.dump(
            2, ' ', false, nlohmann::json::error_handler_t::replace);
        if (text == found_written_)
        {
            return;
        }
        std::error_code made;
        std::filesystem::create_directories(store_.root(), made);
        if (const auto error = writeFileAtomically(store_.root() / "found.json", text))
        {
            RCLCPP_WARN(get_logger(), "%s", error->c_str());
            return;
        }
        found_written_ = text;
    }

    /// Rewrites the index of every ladder that changed since its index was written: the
    /// projected boxes and bands follow the refined fit, and the flags and gaps the review reads
    /// are the newest, not those the views were taken with.
    void refreshIndexes(const LadderArray & ladders)
    {
        for (const Ladder & entry : ladders.ladders)
        {
            bool stale = false;
            {
                const std::lock_guard<std::mutex> lock(index_mutex_);
                const auto it = indexed_.find(entry.id);
                stale = it != indexed_.end()
                        && indexStale(
                            it->second, ladderBox(entry), index_refresh_m_, index_refresh_rad_);
            }
            if (!stale)
            {
                continue;
            }
            if (const std::optional<std::string> error = writeIndex(entry.id))
            {
                RCLCPP_WARN(get_logger(), "%s", error->c_str());
            }
            else
            {
                RCLCPP_INFO(
                    get_logger(), "%s's image index follows its newest fit", entry.id.c_str());
            }
        }
    }

    /// Saves a burst's sharpest frame with its sidecar and adds it and its codes to the event.
    void save(
        const CaptureEvidence::Goal & goal,
        const Burst & burst,
        InspectionEvent & event,
        std::vector<CodeHit> & hits,
        std::vector<std::size_t> & hit_sighting)
    {
        const RecorderCamera & camera = cameras_[burst.camera];
        // The burst's frames, sharpest first.
        std::vector<std::tuple<double, cv::Mat, Image::ConstSharedPtr>> ranked;
        ranked.reserve(burst.frames.size());
        for (const auto & frame : burst.frames)
        {
            const cv::Mat bgr = cv_bridge::toCvShare(frame, "bgr8")->image;
            cv::Mat grey;
            cv::cvtColor(bgr, grey, cv::COLOR_BGR2GRAY);
            ranked.emplace_back(sharpness(grey, {}), bgr, frame);
        }
        std::ranges::stable_sort(
            ranked, [](const auto & a, const auto & b) { return std::get<0>(a) > std::get<0>(b); });
        // A label the sharpest frame shows unreadable (a reflection, a gait sway) may read in the
        // next sharpest; that frame is then the one saved, so its sidecar describes what was read.
        const auto any_readable = [](const std::vector<CodeHit> & hits) {
            return std::ranges::any_of(hits, [](const CodeHit & h) { return h.readable; });
        };
        std::size_t chosen = 0;
        std::vector<CodeHit> found = detector_.detect(std::get<1>(ranked.front()));
        for (std::size_t k = 1; k < std::min(code_frames_, ranked.size()) && !any_readable(found);
             ++k)
        {
            std::vector<CodeHit> more = detector_.detect(std::get<1>(ranked[k]));
            if (any_readable(more))
            {
                found = std::move(more);
                chosen = k;
            }
        }
        const cv::Mat best = std::get<1>(ranked.at(chosen));
        const Image::ConstSharedPtr best_frame = std::get<2>(ranked.at(chosen));
        const double best_sharpness = std::get<0>(ranked.at(chosen));
        std::optional<tf2::Transform> map_from_camera;
        try
        {
            tf2::fromMsg(
                tf_buffer_
                    .lookupTransform(
                        map_frame_,
                        best_frame->header.frame_id,
                        best_frame->header.stamp,
                        rclcpp::Duration::from_seconds(tf_timeout_s_))
                    .transform,
                map_from_camera.emplace());
        }
        catch (const tf2::TransformException & error)
        {
            map_from_camera.reset();
            RCLCPP_WARN(
                get_logger(),
                "%s frame not placed in %s: %s",
                camera.name.c_str(),
                map_frame_.c_str(),
                error.what());
        }
        cv::Mat depth;
        if (burst.depth != nullptr
            && std::abs((rclcpp::Time(burst.depth->header.stamp)
                         - rclcpp::Time(best_frame->header.stamp))
                            .seconds())
                   <= max_depth_age_s_)
        {
            depth = depthMetres(burst.depth);
        }
        const CameraInfo & info = *burst.info;
        nlohmann::json codes = nlohmann::json::array();
        std::vector<CodeSighting> sightings;
        for (const CodeHit & hit : found)
        {
            CodeSighting sighting;
            sighting.type = std::string(nameOf(hit.type));
            sighting.id = hit.id;
            sighting.payload = hit.payload;
            sighting.px_per_cell = static_cast<float>(hit.px_per_cell);
            sighting.skew_deg = static_cast<float>(hit.skew_deg);
            sighting.readable = hit.readable;
            cv::Point2f centre;
            for (const cv::Point2f & corner : hit.corners)
            {
                centre += corner / 4.0F;
            }
            // The colour intrinsics place a depth pixel only when the two images align.
            const bool aligned = !depth.empty() && depth.size() == best.size();
            const auto point = !aligned || !map_from_camera ? std::nullopt
                                                            : pointAt(
                                                                  depth,
                                                                  info.k[0],
                                                                  info.k[4],
                                                                  info.k[2],
                                                                  info.k[5],
                                                                  centre,
                                                                  label_depth_half_px_);
            if (const auto in_map = inMap(map_from_camera, point))
            {
                sighting.has_position = true;
                sighting.position.x = in_map->x();
                sighting.position.y = in_map->y();
                sighting.position.z = in_map->z();
            }
            nlohmann::json corners = nlohmann::json::array();
            for (const cv::Point2f & corner : hit.corners)
            {
                corners.push_back({corner.x, corner.y});
            }
            codes.push_back(
                {{"type", sighting.type},
                 {"id", hit.id},
                 {"payload", hit.payload},
                 {"corners_px", corners},
                 {"px_per_cell", hit.px_per_cell},
                 {"skew_deg", hit.skew_deg},
                 {"sharpness", hit.sharpness},
                 {"readable", hit.readable},
                 {"position_map",
                  sighting.has_position
                      ? nlohmann::
                            json{sighting.position.x, sighting.position.y, sighting.position.z}
                      : nlohmann::json(nullptr)}});
            sightings.push_back(std::move(sighting));
        }
        std::vector<std::uint8_t> jpeg;
        if (!cv::imencode(".jpg", best, jpeg, {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_}))
        {
            throw std::runtime_error(std::format("could not encode {}'s frame", camera.name));
        }
        // Only depth aligned pixel for pixel with the frame is of use beside it.
        const std::vector<std::uint8_t> depth_png = depth.empty() || depth.size() != best.size()
                                                        ? std::vector<std::uint8_t>{}
                                                        : depthPng(depth);
        const std::string id = store_.save(
            goal.ladder_id,
            jpeg,
            {{"ladder_id", goal.ladder_id},
             {"camera", camera.name},
             {"frame_id", best_frame->header.frame_id},
             {"stamp",
              {{"sec", best_frame->header.stamp.sec},
               {"nanosec", best_frame->header.stamp.nanosec}}},
             {"station", goal.station},
             {"posture", goal.posture},
             {"purpose", goal.purpose},
             {"log_only", goal.log_only},
             {"burst_frames", burst.frames.size()},
             {"sharpness", best_sharpness},
             {"size_px", {best.cols, best.rows}},
             {"intrinsics",
              {{"fx", info.k[0]},
               {"fy", info.k[4]},
               {"cx", info.k[2]},
               {"cy", info.k[5]},
               {"width", best.cols},
               {"height", best.rows}}},
             {"camera_pose_map", poseJson(map_from_camera)},
             {"codes", codes}},
            depth_png);
        event.evidence_ids.push_back(id);
        for (std::size_t k = 0; k < found.size(); ++k)
        {
            sightings[k].evidence_id = id;
            hit_sighting.push_back(event.codes.size());
            event.codes.push_back(std::move(sightings[k]));
            hits.push_back(found[k]);
        }
    }

    MarkerDetector detector_;
    EvidenceStore store_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    std::size_t burst_frames_ = 5;     // Frames per camera per capture.
    double frame_timeout_s_ = 3.0;     // Wait for them, s.
    double max_depth_age_s_ = 1.0;     // Depth this far from the frame still places a code, s.
    double tf_timeout_s_ = 0.3;        // Wait for a camera's pose, s.
    int jpeg_quality_ = 90;            // 1 to 100.
    int label_depth_half_px_ = 3;      // The depth window round a code's centre, px.
    IndexRule index_rule_;             // The image index's bands and the box share a frame needs.
    std::size_t code_frames_ = 3;      // A burst's sharpest frames searched for a label, at most.
    double index_refresh_m_ = 0.05;    // A box moved this far rewrites its index, m.
    double index_refresh_rad_ = 0.05;  // Or turned this far, rad.
    std::mutex index_mutex_;           // Guards writing the indexes and indexed_.
    std::map<std::string, LadderBox> indexed_;  // The box each ladder's index was written with.
    std::string found_written_;                 // found.json as last written.
    std::string map_frame_;
    rclcpp::CallbackGroup::SharedPtr frames_group_;
    rclcpp::CallbackGroup::SharedPtr action_group_;
    rclcpp::CallbackGroup::SharedPtr ladders_group_;
    std::mutex frames_mutex_;  // Guards cameras_' frames.
    std::vector<RecorderCamera> cameras_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
    std::mutex ladders_mutex_;  // Guards ladders_.
    LadderArray::ConstSharedPtr ladders_;
    rclcpp::Subscription<LadderArray>::SharedPtr ladders_sub_;
    rclcpp::Publisher<InspectionEvent>::SharedPtr events_pub_;
    rclcpp_action::Server<CaptureEvidence>::SharedPtr action_server_;
    std::atomic<bool> busy_{false};
    // Last: destroyed (stopped and joined) before the members its goal uses.
    std::jthread worker_;
};

}  // namespace sighthound_inspection

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    int status = 0;
    try
    {
        // Frames, the goal and the ladder list each have a callback group: three threads.
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
        auto node = std::make_shared<sighthound_inspection::EvidenceRecorderNode>();
        executor.add_node(node);
        executor.spin();
    }
    catch (const std::exception & error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("evidence_recorder"), "%s", error.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
