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
#include "sighthound_inspection/frame_evidence.hpp"
#include "sighthound_inspection/image_index.hpp"
#include "sighthound_inspection/index_keeper.hpp"
#include "sighthound_inspection/ladder_box.hpp"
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
cv::Mat depthOf(const Image::ConstSharedPtr & depth)
{
    if (depth->encoding != "32FC1" && depth->encoding != "16UC1")
    {
        return {};
    }
    return depthMetres(cv_bridge::toCvShare(depth)->image, depth->encoding);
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
        IndexRule index_rule;
        index_rule.bottom_m = declare_parameter<double>("index_bottom_m", index_rule.bottom_m);
        index_rule.top_m = declare_parameter<double>("index_top_m", index_rule.top_m);
        index_rule.min_box_share =
            declare_parameter<double>("index_min_box_share", index_rule.min_box_share);
        index_rule.near_plane_m =
            declare_parameter<double>("index_near_plane_m", index_rule.near_plane_m);
        index_rule.code_box_margin_m =
            declare_parameter<double>("index_code_box_margin_m", index_rule.code_box_margin_m);
        index_rule.code_px_margin =
            declare_parameter<double>("index_code_px_margin", index_rule.code_px_margin);
        index_rule.overview_camera =
            declare_parameter<std::string>("index_overview_camera", index_rule.overview_camera);
        code_frames_ = static_cast<std::size_t>(declare_parameter<int>("code_frames", 3));
        const double index_refresh_m = declare_parameter<double>("index_refresh_m", 0.05);
        const double index_refresh_rad = declare_parameter<double>("index_refresh_rad", 0.05);
        if (burst_frames_ == 0 || code_frames_ == 0 || frame_timeout_s_ <= 0.0 || jpeg_quality_ < 1
            || jpeg_quality_ > 100)
        {
            throw std::invalid_argument(
                "evidence_recorder: burst_frames and frame_timeout_s must be positive, "
                "jpeg_quality 1 to 100");
        }
        keeper_ = std::make_unique<IndexKeeper>(
            store_.root(), index_rule, index_refresh_m, index_refresh_rad);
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
                onLadders(*ladders);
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

    /// A ladder's box from the newest /ladders list; none when it is not on it.
    std::optional<LadderBox> newestBox(const std::string & ladder_id)
    {
        const std::lock_guard<std::mutex> lock(ladders_mutex_);
        std::optional<LadderBox> ladder;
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
        return ladder;
    }

    std::optional<std::string> writeIndex(const std::string & ladder_id)
    {
        return keeper_->writeIndex(
            ladder_id, [this](const std::string & id) { return newestBox(id); });
    }

    /// Writes found.json and rewrites the index of every ladder whose state moved.
    void onLadders(const LadderArray & ladders)
    {
        std::vector<LadderEntry> entries;
        entries.reserve(ladders.ladders.size());
        for (const Ladder & entry : ladders.ladders)
        {
            entries.push_back({.id = entry.id, .box = ladderBox(entry)});
        }
        if (const std::optional<std::string> error = keeper_->writeFound(entries))
        {
            RCLCPP_WARN(get_logger(), "%s", error->c_str());
        }
        for (const RefreshResult & result : keeper_->refreshIndexes(
                 entries, [this](const std::string & id) { return newestBox(id); }))
        {
            if (result.error)
            {
                RCLCPP_WARN(get_logger(), "%s", result.error->c_str());
            }
            else
            {
                RCLCPP_INFO(
                    get_logger(),
                    "%s's image index follows its newest fit",
                    result.ladder_id.c_str());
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
        std::vector<cv::Mat> bgr_frames;
        bgr_frames.reserve(burst.frames.size());
        for (const auto & frame : burst.frames)
        {
            bgr_frames.push_back(cv_bridge::toCvShare(frame, "bgr8")->image);
        }
        const std::vector<RankedFrame> ranked = rankBySharpness(bgr_frames);
        const CodeSearch search = searchCodes(detector_, ranked, code_frames_);
        const RankedFrame & chosen = ranked.at(search.chosen);
        const cv::Mat best = chosen.bgr;
        const Image::ConstSharedPtr best_frame = burst.frames.at(chosen.source);
        const double best_sharpness = chosen.sharpness;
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
            depth = depthOf(burst.depth);
        }
        const CameraInfo & info = *burst.info;
        const Pinhole pinhole{.fx = info.k[0], .fy = info.k[4], .cx = info.k[2], .cy = info.k[5]};
        const std::vector<PlacedCode> placed = placeCodes(
            search.hits, depth, best.size(), pinhole, map_from_camera, label_depth_half_px_);
        nlohmann::json codes = nlohmann::json::array();
        std::vector<CodeSighting> sightings;
        for (const PlacedCode & code : placed)
        {
            const CodeHit & hit = code.hit;
            CodeSighting sighting;
            sighting.type = std::string(nameOf(hit.type));
            sighting.id = hit.id;
            sighting.payload = hit.payload;
            sighting.px_per_cell = static_cast<float>(hit.px_per_cell);
            sighting.skew_deg = static_cast<float>(hit.skew_deg);
            sighting.readable = hit.readable;
            if (code.position_map)
            {
                sighting.has_position = true;
                sighting.position.x = (*code.position_map)[0];
                sighting.position.y = (*code.position_map)[1];
                sighting.position.z = (*code.position_map)[2];
            }
            codes.push_back(code.json);
            sightings.push_back(std::move(sighting));
        }
        std::vector<std::uint8_t> jpeg;
        if (!cv::imencode(".jpg", best, jpeg, {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_}))
        {
            throw std::runtime_error(std::format("could not encode {}'s frame", camera.name));
        }
        // Only depth aligned pixel for pixel with the frame is of use beside it.
        const std::vector<std::uint8_t> depth_png = alignedDepthPng(depth, best.size());
        const std::string id = store_.save(
            goal.ladder_id,
            jpeg,
            sidecarJson(
                {.ladder_id = goal.ladder_id,
                 .camera = camera.name,
                 .frame_id = best_frame->header.frame_id,
                 .stamp_sec = best_frame->header.stamp.sec,
                 .stamp_nanosec = best_frame->header.stamp.nanosec,
                 .station = goal.station,
                 .posture = goal.posture,
                 .purpose = goal.purpose,
                 .log_only = goal.log_only,
                 .burst_frames = burst.frames.size(),
                 .sharpness = best_sharpness,
                 .size_px = best.size(),
                 .pinhole = pinhole,
                 .map_from_camera = map_from_camera},
                codes),
            depth_png);
        event.evidence_ids.push_back(id);
        for (std::size_t k = 0; k < search.hits.size(); ++k)
        {
            sightings[k].evidence_id = id;
            hit_sighting.push_back(event.codes.size());
            event.codes.push_back(std::move(sightings[k]));
            hits.push_back(search.hits[k]);
        }
    }

    MarkerDetector detector_;
    EvidenceStore store_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    std::size_t burst_frames_ = 5;  // Frames per camera per capture.
    double frame_timeout_s_ = 3.0;  // Wait for them, s.
    double max_depth_age_s_ = 1.0;  // Depth this far from the frame still places a code, s.
    double tf_timeout_s_ = 0.3;     // Wait for a camera's pose, s.
    int jpeg_quality_ = 90;         // 1 to 100.
    int label_depth_half_px_ = 3;   // The depth window round a code's centre, px.
    std::size_t code_frames_ = 3;   // A burst's sharpest frames searched for a label, at most.
    std::unique_ptr<IndexKeeper>
        keeper_;  // The indexes and found.json; made once the parameters are read.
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
