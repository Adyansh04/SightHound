/**
 * @file ladder_index_node.cpp
 * @brief /ladders from canopy's confirmed ladder objects, each with its stance and with the local
 *        fit (/ladders/local) over canopy's pose where one exists; /ladders/keepout: the floor
 *        ladders not known to stand cover; /ladders/approach: where to stand to inspect one; and
 *        /ladders/viewpoints: the stations round one, free in the global costmap.
 */

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <algorithm>
#include <array>
#include <canopy_msgs/msg/world_object_array.hpp>
#include <canopy_msgs/srv/get_approach_pose.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <iterator>
#include <map>
#include <memory>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <numbers>
#include <optional>
#include <ranges>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sighthound_msgs/msg/ladder_array.hpp>
#include <sighthound_msgs/msg/view_gap.hpp>
#include <sighthound_msgs/msg/viewpoint.hpp>
#include <sighthound_msgs/srv/ladder_approach.hpp>
#include <sighthound_msgs/srv/ladder_viewpoints.hpp>
#include <span>
#include <string>
#include <system_error>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <utility>
#include <vector>

#include "sighthound_perception/keepout.hpp"
#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/ladder_index.hpp"
#include "sighthound_perception/ladder_merge.hpp"
#include "sighthound_perception/stance.hpp"
#include "sighthound_perception/viewpoints.hpp"

namespace sighthound_perception
{

using canopy_msgs::msg::WorldObject;
using canopy_msgs::msg::WorldObjectArray;
using canopy_msgs::srv::GetApproachPose;
using nav_msgs::msg::OccupancyGrid;
using sensor_msgs::msg::PointCloud2;
using sighthound_msgs::msg::Ladder;
using sighthound_msgs::msg::LadderArray;
using sighthound_msgs::msg::ViewGap;
using sighthound_msgs::msg::Viewpoint;
using sighthound_msgs::srv::LadderApproach;
using sighthound_msgs::srv::LadderViewpoints;

namespace
{

/// The heading of a pose's orientation about z, rad.
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
    return std::atan2(2.0 * ((q.w * q.z) + (q.x * q.y)), 1.0 - (2.0 * ((q.y * q.y) + (q.z * q.z))));
}

/// A ladder's footprint on /ladders, length along its yaw: canopy's box may give the short side
/// as x, which would put a lying ladder's side stations at its ends.
Footprint footprintOf(const Ladder & ladder)
{
    const double yaw = yawOf(ladder.pose.orientation);
    if (ladder.size.x >= ladder.size.y)
    {
        return {
            .x = ladder.pose.position.x,
            .y = ladder.pose.position.y,
            .length = ladder.size.x,
            .width = ladder.size.y,
            .yaw = yaw};
    }
    return {
        .x = ladder.pose.position.x,
        .y = ladder.pose.position.y,
        .length = ladder.size.y,
        .width = ladder.size.x,
        .yaw = std::remainder(yaw + (std::numbers::pi / 2.0), 2.0 * std::numbers::pi)};
}

/// A stance as the viewpoint service's message says it.
const char * stanceWord(Stance stance)
{
    switch (stance)
    {
        case Stance::kLying:
            return "lying";
        case Stance::kUpright:
            return "upright";
        case Stance::kUnknown:
            break;
    }
    return "stance-unknown";
}

/// The adapter's preset for a posture.
const char * presetOf(Posture posture)
{
    switch (posture)
    {
        case Posture::kLookUp:
            return "look_up";
        case Posture::kLookDown:
            return "look_down";
        case Posture::kNeutral:
            break;
    }
    return "neutral";
}

}  // namespace

/**
 * @class LadderIndexNode
 * @brief Republishes canopy's ladders under stable ids and answers approach poses for them.
 */
class LadderIndexNode : public rclcpp::Node
{
public:
    explicit LadderIndexNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
        : rclcpp::Node("ladders", options)
        , label_(declare_parameter<std::string>("object_label", "ladder"))
        , tf_buffer_(get_clock())
        , tf_listener_(tf_buffer_)
    {
        rule_.camera_height_m = declare_parameter<double>("camera_height_m", rule_.camera_height_m);
        rule_.camera_ahead_m = declare_parameter<double>("camera_ahead_m", rule_.camera_ahead_m);
        rule_.reach_rad = declare_parameter<double>("reach_rad", rule_.reach_rad);
        rule_.min_m = declare_parameter<double>("min_standoff_m", rule_.min_m);
        rule_.max_m = declare_parameter<double>("max_standoff_m", rule_.max_m);
        min_extent_m_ = declare_parameter<double>("min_extent_m", min_extent_m_);
        duplicate_.centre_fraction =
            declare_parameter<double>("duplicate_centre_fraction", duplicate_.centre_fraction);
        duplicate_.yaw_rad = declare_parameter<double>("duplicate_yaw_rad", duplicate_.yaw_rad);
        stance_.upright_ratio = declare_parameter<double>("upright_ratio", stance_.upright_ratio);
        stance_.lying_ratio = declare_parameter<double>("lying_ratio", stance_.lying_ratio);
        stance_.lying_max_height_m =
            declare_parameter<double>("lying_max_height_m", stance_.lying_max_height_m);
        stance_.lying_min_length_m =
            declare_parameter<double>("lying_min_length_m", stance_.lying_min_length_m);
        stance_.min_observations = static_cast<std::uint32_t>(declare_parameter<int>(
            "stance_min_observations", static_cast<int>(stance_.min_observations)));
        validate(stance_);
        keepout_spacing_m_ = declare_parameter<double>("keepout_spacing_m", keepout_spacing_m_);
        keepout_height_m_ = declare_parameter<double>("keepout_height_m", keepout_height_m_);
        keepout_margin_m_ = declare_parameter<double>("keepout_margin_m", keepout_margin_m_);
        keepout_clear_m_ = declare_parameter<double>("keepout_clear_m", keepout_clear_m_);
        keepout_pub_ = create_publisher<PointCloud2>(
            declare_parameter<std::string>("keepout_topic", "~/keepout"),
            rclcpp::QoS(1).reliable());
        keepout_timer_ = create_wall_timer(
            std::chrono::duration<double>(declare_parameter<double>("keepout_period_s", 1.0)),
            [this] { publishKeepout(); });
        const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
        ladders_pub_ = create_publisher<LadderArray>("ladders", latched);
        objects_sub_ = create_subscription<WorldObjectArray>(
            declare_parameter<std::string>("objects_topic", "/canopy/objects"),
            latched,
            [this](const WorldObjectArray::ConstSharedPtr & objects) { onObjects(*objects); });
        local_sub_ = create_subscription<LadderArray>(
            declare_parameter<std::string>("local_topic", "/ladders/local"),
            latched,
            [this](const LadderArray::ConstSharedPtr & local) {
                // Merged by id: a restarted localizer republishes only what it has fit since.
                for (const Ladder & ladder : local->ladders)
                {
                    local_[ladder.id] = ladder;
                }
                publishLadders();
            });
        vlm_sub_ = create_subscription<LadderArray>(
            declare_parameter<std::string>("vlm_topic", "/ladders/vlm_stance"),
            latched,
            [this](const LadderArray::ConstSharedPtr & answers) {
                vlm_.clear();
                for (const Ladder & ladder : answers->ladders)
                {
                    vlm_[ladder.id] = ladder;
                }
                publishLadders();
            });
        approach_client_ = create_client<GetApproachPose>(
            declare_parameter<std::string>("approach_service", "/canopy/get_approach_pose"));
        view_rule_.near_gap_m = declare_parameter<double>("near_gap_m", view_rule_.near_gap_m);
        view_rule_.outer_gap_m = declare_parameter<double>("outer_gap_m", view_rule_.outer_gap_m);
        unsure_gap_m_ = declare_parameter<double>("unsure_gap_m", unsure_gap_m_);
        view_rule_.top = rule_;
        robot_length_m_ = declare_parameter<double>("robot_length_m", robot_length_m_);
        robot_width_m_ = declare_parameter<double>("robot_width_m", robot_width_m_);
        station_max_cost_ =
            static_cast<int>(declare_parameter<int>("station_max_cost", station_max_cost_));
        view_margin_m_ = declare_parameter<double>("view_margin_m", view_margin_m_);
        view_own_m_ = declare_parameter<double>("view_own_m", view_own_m_);
        view_max_cost_ = static_cast<int>(declare_parameter<int>("view_max_cost", view_max_cost_));
        unknown_is_free_ = declare_parameter<bool>("unknown_is_free", unknown_is_free_);
        reach_check_ = declare_parameter<bool>("reach_check", reach_check_);
        reach_max_cost_ =
            static_cast<int>(declare_parameter<int>("reach_max_cost", reach_max_cost_));
        reach_start_m_ = declare_parameter<double>("reach_start_m", reach_start_m_);
        reach_tolerance_m_ = declare_parameter<double>("reach_tolerance_m", reach_tolerance_m_);
        fill_rule_.fill_to = static_cast<std::size_t>(
            declare_parameter<int>("fill_to", static_cast<int>(fill_rule_.fill_to)));
        fill_rule_.spacing_m = declare_parameter<double>("fill_spacing_m", fill_rule_.spacing_m);
        fill_rule_.heading_rad =
            declare_parameter<double>("fill_heading_rad", fill_rule_.heading_rad);
        label_rule_.gap_m = declare_parameter<double>("label_gap_m", label_rule_.gap_m);
        label_rule_.camera_ahead_m =
            declare_parameter<double>("label_camera_ahead_m", label_rule_.camera_ahead_m);
        label_rule_.step_m = declare_parameter<double>("label_step_m", label_rule_.step_m);
        label_rule_.swing_rad = declare_parameter<double>("label_swing_rad", label_rule_.swing_rad);
        label_rule_.look_down_below_m =
            declare_parameter<double>("label_look_down_below_m", label_rule_.look_down_below_m);
        min_stations_ = static_cast<std::size_t>(declare_parameter<int>("min_stations", 2));
        lying_step_m_ = declare_parameter<double>("lying_step_m", lying_step_m_);
        ids_file_ = declare_parameter<std::string>("ids_file", "");
        if (!ids_file_.empty())
        {
            std::ifstream in(ids_file_);
            ids_.restore(in);
            RCLCPP_INFO(
                get_logger(), "%zu ladder ids restored from %s", ids_.size(), ids_file_.c_str());
        }
        robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");
        costmap_topic_ = declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap");
        costmap_sub_ = create_subscription<OccupancyGrid>(
            costmap_topic_,
            rclcpp::QoS(1).reliable().transient_local(),
            [this](const OccupancyGrid::ConstSharedPtr & grid) { costmap_ = grid; });
        viewpoints_srv_ = create_service<LadderViewpoints>(
            "~/viewpoints",
            [this](
                const std::shared_ptr<LadderViewpoints::Request> & request,
                const std::shared_ptr<LadderViewpoints::Response> & response) {
                onViewpoints(*request, *response);
            });
        approach_srv_ = create_service<LadderApproach>(
            "~/approach",
            [this](
                const std::shared_ptr<rclcpp::Service<LadderApproach>> & service,
                const std::shared_ptr<rmw_request_id_t> & header,
                const std::shared_ptr<LadderApproach::Request> & request) {
                onApproach(service, header, *request);
            });
    }

private:
    void onObjects(const WorldObjectArray & objects)
    {
        LadderArray out;
        out.header = objects.header;
        for (const WorldObject & object : objects.objects)
        {
            // A fragment canopy confirmed apart from its ladder would list that ladder twice.
            if (object.label != label_ || object.state == WorldObject::STATE_REMOVED
                || tooSmall(
                    {.length = object.size.x, .width = object.size.y, .height = object.size.z},
                    min_extent_m_))
            {
                continue;
            }
            Ladder ladder;
            const std::size_t given = ids_.size();
            ladder.id = ids_.idOf(object.id);
            if (ids_.size() != given)
            {
                saveIds();
            }
            ladder.object_id = object.id;
            ladder.class_name = object.label;
            ladder.confidence = object.confidence;
            ladder.pose = object.pose;
            ladder.size = object.size;
            ladder.observations = object.observations;
            ladder.first_seen = object.first_seen;
            ladder.last_seen = object.last_seen;
            const StanceResult stance = stanceOf(
                std::max(object.size.x, object.size.y),
                std::min(object.size.x, object.size.y),
                object.size.z,
                object.observations,
                stance_);
            ladder.stance = static_cast<std::uint8_t>(stance.stance);
            ladder.stance_confidence = static_cast<float>(stance.confidence);
            ladder.stance_source = Ladder::STANCE_FROM_SHAPE;
            ladder.pose_source = Ladder::POSE_MAP;
            out.ladders.push_back(std::move(ladder));
        }
        map_ = std::move(out);
        publishLadders();
    }

    /// Writes the ids given so far to ids_file, whole or not at all, so a restart keeps them.
    void saveIds()
    {
        if (ids_file_.empty())
        {
            return;
        }
        const std::string temporary = ids_file_ + ".tmp";
        {
            std::ofstream out(temporary, std::ios::trunc);
            ids_.write(out);
            out.close();
            if (!out)
            {
                RCLCPP_WARN(get_logger(), "ladder ids not saved to %s", temporary.c_str());
                return;
            }
        }
        std::error_code error;
        std::filesystem::rename(temporary, ids_file_, error);
        if (error)
        {
            RCLCPP_WARN(
                get_logger(),
                "ladder ids not saved to %s: %s",
                ids_file_.c_str(),
                error.message().c_str());
        }
    }

    /// Publishes canopy's ladders with each one's local fit over it.
    void publishLadders()
    {
        latest_ = map_;
        for (Ladder & ladder : latest_.ladders)
        {
            const auto local = local_.find(ladder.id);
            if (local != local_.end())
            {
                ladder = mergeLocal(ladder, local->second);
            }
            const auto vlm = vlm_.find(ladder.id);
            if (vlm != vlm_.end())
            {
                ladder = mergeVlm(ladder, vlm->second);
            }
            const auto gaps = gaps_.find(ladder.id);
            if (gaps != gaps_.end())
            {
                ladder.gaps = gaps->second.gaps;
                ladder.one_viewpoint = gaps->second.one_viewpoint;
            }
        }
        dropDuplicates();
        ladders_pub_->publish(latest_);
    }

    /// Leaves out a track that is another's ladder again: the same library model on the same
    /// spot, which canopy tracked twice (L1 and L3, 0.1 to 0.16 m apart, 28 Nov). The track with
    /// the lower number stays: it may be inspected already.
    void dropDuplicates()
    {
        auto & ladders = latest_.ladders;
        const auto number = [](const Ladder & ladder) {
            return std::pair(ladder.id.size(), ladder.id);
        };
        std::erase_if(ladders, [&](const Ladder & later) {
            return std::ranges::any_of(ladders, [&](const Ladder & earlier) {
                if (earlier.model.empty() || earlier.model != later.model
                    || number(earlier) >= number(later))
                {
                    return false;
                }
                const bool same = sameLadder(footprintOf(earlier), footprintOf(later), duplicate_);
                if (same)
                {
                    RCLCPP_INFO_THROTTLE(
                        get_logger(),
                        *get_clock(),
                        10000,
                        "%s is %s again (same %s on the same spot): left out",
                        later.id.c_str(),
                        earlier.id.c_str(),
                        later.model.c_str());
                }
                return same;
            });
        });
    }

    /// Publishes the floor that ladders not known from their shape to stand cover, so the costmaps
    /// keep the robot off it: lying ones, unknown ones, which may lie, and ones only a model
    /// called upright. canopy's box counts beside a local fit's until the fit has converged, since
    /// a long lying ladder's first views may see only part of it.
    void publishKeepout()
    {
        std::vector<std::array<float, 3>> points;
        const std::string frame = latest_.header.frame_id.empty() ? "map" : latest_.header.frame_id;
        // Where the robot stands, so a keepout that came onto it does not trap it there.
        std::optional<Footprint> robot;
        try
        {
            const auto pose = tf_buffer_.lookupTransform(frame, robot_frame_, tf2::TimePointZero);
            robot = Footprint{
                .x = pose.transform.translation.x,
                .y = pose.transform.translation.y,
                .length = robot_length_m_ + (2.0 * keepout_clear_m_),
                .width = robot_width_m_ + (2.0 * keepout_clear_m_),
                .yaw = yawOf(pose.transform.rotation)};
        }
        catch (const tf2::TransformException & error)
        {
            // No pose yet: nothing new is left out.
            RCLCPP_DEBUG(get_logger(), "keepout without the robot's pose: %s", error.what());
        }
        std::vector<std::string> covered;
        const auto cover = [&](const std::string & id, Footprint box) {
            box.length += 2.0 * keepout_margin_m_;
            box.width += 2.0 * keepout_margin_m_;
            const auto grid = guard_.filter(
                id,
                box,
                footprintPoints(
                    {box.x, box.y},
                    box.yaw,
                    box.length,
                    box.width,
                    keepout_spacing_m_,
                    keepout_height_m_),
                robot);
            points.insert(points.end(), grid.begin(), grid.end());
            covered.push_back(id);
        };
        for (const Ladder & ladder : latest_.ladders)
        {
            const auto canopy = std::ranges::find(map_.ladders, ladder.id, &Ladder::id);
            if (ladder.stance == Ladder::STANCE_UPRIGHT
                && ladder.stance_source == Ladder::STANCE_FROM_SHAPE)
            {
                continue;
            }
            // Until a fit has converged, its ends may fall short of a long lying ladder's: it is
            // stretched along its length to canopy's box (never sideways, where the stations are).
            cover(
                ladder.id,
                ladder.pose_source == Ladder::POSE_LOCAL && !ladder.converged
                        && canopy != map_.ladders.end()
                    ? stretchAlong(footprintOf(ladder), footprintOf(*canopy))
                    : footprintOf(ladder));
        }
        guard_.keepOnly(covered);
        PointCloud2 cloud;
        // Stamped now: the costmaps drop observations older than their persistence.
        cloud.header.stamp = now();
        cloud.header.frame_id = frame;
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): sensor_msgs' modifier API
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(points.size());
        sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
        for (const auto & point : points)
        {
            *x = point[0];
            *y = point[1];
            *z = point[2];
            ++x;
            ++y;
            ++z;
        }
        keepout_pub_->publish(cloud);
    }

    void onApproach(
        const std::shared_ptr<rclcpp::Service<LadderApproach>> & service,
        const std::shared_ptr<rmw_request_id_t> & header,
        const LadderApproach::Request & request)
    {
        LadderApproach::Response response;
        const Ladder * ladder = nullptr;
        for (const Ladder & known : latest_.ladders)
        {
            if (known.id == request.id)
            {
                ladder = &known;
            }
        }
        if (ladder == nullptr)
        {
            response.message = "no ladder " + request.id + " on /ladders";
            service->send_response(*header, response);
            return;
        }
        const double top_m = ladder->pose.position.z + (ladder->size.z / 2.0);
        response.standoff = request.standoff > 0.0F ? request.standoff
                                                    : static_cast<float>(standoffFor(top_m, rule_));
        if (!approach_client_->service_is_ready())
        {
            approachWithoutCanopy(*ladder, response);
            service->send_response(*header, response);
            return;
        }
        auto asked = std::make_shared<GetApproachPose::Request>();
        asked->target = ladder->object_id;
        asked->standoff = response.standoff;
        // Answered from canopy's reply: the executor stays free while canopy plans.
        approach_client_->async_send_request(
            asked,
            // NOLINTNEXTLINE(performance-unnecessary-value-param): rclcpp's callback takes it by value
            [service, header, response](rclcpp::Client<GetApproachPose>::SharedFuture future) {
                const auto & answer = future.get();
                LadderApproach::Response out = response;
                out.success = answer->success;
                out.message = answer->message;
                out.pose = answer->pose;
                service->send_response(*header, out);
            });
    }

    /// A costmap as the viewpoint checks read it.
    static CostGrid gridOf(const OccupancyGrid & map)
    {
        return {
            .origin_x = map.info.origin.position.x,
            .origin_y = map.info.origin.position.y,
            .resolution_m = map.info.resolution,
            .width = static_cast<int>(map.info.width),
            .height = static_cast<int>(map.info.height),
            .data = map.data};
    }

    /// The candidates where the robot can stand, see the ladder and walk to, and how many were
    /// dropped for each.
    struct Free
    {
        std::vector<Station> stations;
        std::vector<Drop> drops;       // per candidate, why it was left out
        std::size_t blocked_spot = 0;  // where the robot cannot stand
        std::size_t blocked_view = 0;  // without a clear view
        std::size_t no_way_in = 0;     // where it cannot walk to
    };

    /// The free candidates of @p candidates; with @p reach, only those the robot can walk to.
    [[nodiscard]] Free freeOf(
        const CostGrid & grid,
        const Footprint & footprint,
        const std::vector<Station> & candidates,
        const std::optional<Reach> & reach) const
    {
        Free out;
        std::vector<Station> & free = out.stations;
        for (const Station & station : candidates)
        {
            const double walk_m =
                reach ? reach->to(station.x, station.y, reach_tolerance_m_) : -1.0;
            if (!freeFootprint(
                    grid,
                    station,
                    robot_length_m_,
                    robot_width_m_,
                    station_max_cost_,
                    unknown_is_free_))
            {
                ++out.blocked_spot;
                out.drops.push_back(Drop::kSpot);
            }
            else if (!viewClear(grid, footprint, station, view_margin_m_, view_max_cost_))
            {
                ++out.blocked_view;
                out.drops.push_back(Drop::kView);
            }
            else if (reach && walk_m < 0.0)
            {
                ++out.no_way_in;
                out.drops.push_back(Drop::kWay);
            }
            else
            {
                out.drops.push_back(Drop::kFree);
                free.push_back(station);
                free.back().walk_m = walk_m;
                free.back().turns = roomToTurn(
                    grid,
                    station,
                    robot_length_m_,
                    robot_width_m_,
                    station_max_cost_,
                    unknown_is_free_);
                free.back().near_clear =
                    nearClear(grid, footprint, station, view_margin_m_, view_own_m_);
            }
        }
        return out;
    }

    /// Where the robot stands now in @p frame, or none when TF does not know.
    [[nodiscard]] std::optional<std::array<double, 2>> robotIn(const std::string & frame) const
    {
        try
        {
            // The newest: where the robot is now.
            const auto at = tf_buffer_.lookupTransform(frame, robot_frame_, tf2::TimePointZero);
            return std::array{at.transform.translation.x, at.transform.translation.y};
        }
        catch (const tf2::TransformException & error)
        {
            RCLCPP_WARN(get_logger(), "where the robot stands is not known: %s", error.what());
            return std::nullopt;
        }
    }

    /// Where the robot can walk from @p robot, when the check is on and the robot is known.
    [[nodiscard]] std::optional<Reach> reachOf(
        const CostGrid & grid, const std::optional<std::array<double, 2>> & robot) const
    {
        if (!reach_check_ || !robot)
        {
            return std::nullopt;
        }
        return reachFrom(grid, *robot, reach_max_cost_, unknown_is_free_, reach_start_m_);
    }

    /// Adds the free stations along a lying ladder's sides, where the robot can turn too (they are
    /// extra views), to @p stations; returns how many were blocked.
    std::size_t addAlongLength(
        const CostGrid & grid,
        const Footprint & footprint,
        const std::optional<Reach> & reach,
        std::vector<Station> & stations) const
    {
        std::size_t blocked = 0;
        for (Station & along : alongLength(stations, footprint, lying_step_m_))
        {
            along.walk_m = reach ? reach->to(along.x, along.y, reach_tolerance_m_) : -1.0;
            if ((!reach || along.walk_m >= 0.0)
                && freeFootprint(
                    grid,
                    along,
                    robot_length_m_,
                    robot_width_m_,
                    station_max_cost_,
                    unknown_is_free_)
                && roomToTurn(
                    grid,
                    along,
                    robot_length_m_,
                    robot_width_m_,
                    station_max_cost_,
                    unknown_is_free_)
                && viewClearInFront(grid, footprint, along, view_margin_m_, view_max_cost_))
            {
                stations.push_back(std::move(along));
            }
            else
            {
                ++blocked;
            }
        }
        return blocked;
    }

    /// Without canopy's world model (left out, or down), the approach is the free top-in-view
    /// station nearest the robot, by the viewpoints' own costmap checks.
    void approachWithoutCanopy(const Ladder & ladder, LadderApproach::Response & response)
    {
        if (costmap_ == nullptr)
        {
            response.message = "canopy's get_approach_pose is not available, nor a global costmap";
            return;
        }
        const OccupancyGrid & map = *costmap_;
        const Footprint footprint = footprintOf(ladder);
        const CostGrid grid = gridOf(map);
        // Unknown, the first free one; known, the shortest walk where the walks are known.
        const std::optional<std::array<double, 2>> robot = robotIn(map.header.frame_id);
        const Free found = freeOf(
            grid,
            footprint,
            candidateStations(footprint, ladder.size.z, view_rule_),
            reachOf(grid, robot));
        const std::vector<Station> & free = found.stations;
        const Station * best = nullptr;
        for (const Station & station : free)
        {
            const auto nearer = [&robot](const Station & a, const Station & b) {
                if (a.walk_m >= 0.0 && b.walk_m >= 0.0)
                {
                    return a.walk_m < b.walk_m;
                }
                return std::hypot(a.x - (*robot)[0], a.y - (*robot)[1])
                       < std::hypot(b.x - (*robot)[0], b.y - (*robot)[1]);
            };
            // A sight line clear of walls close by first, then room to turn, then the nearest.
            const auto rank = [](const Station & s) {
                return std::pair{!s.near_clear, !s.turns};
            };
            const bool first = best == nullptr || rank(station) < rank(*best)
                               || (rank(station) == rank(*best) && robot && nearer(station, *best));
            if (station.top_in_view && first)
            {
                best = &station;
            }
        }
        if (best == nullptr)
        {
            response.message = std::format(
                "canopy's get_approach_pose is not available, and no top-in-view station round {} "
                "is free ({} where the robot cannot stand, {} without a clear view, {} it cannot "
                "walk to)",
                ladder.id,
                found.blocked_spot,
                found.blocked_view,
                found.no_way_in);
            return;
        }
        response.success = true;
        response.message =
            "canopy's get_approach_pose is not available: the nearest free top-in-view station";
        response.pose.header.frame_id = map.header.frame_id;
        response.pose.header.stamp = now();
        response.pose.pose.position.x = best->x;
        response.pose.pose.position.y = best->y;
        tf2::Quaternion heading;
        heading.setRPY(0.0, 0.0, best->yaw);
        response.pose.pose.orientation = tf2::toMsg(heading);
    }

    /// The stations round a ladder, and what the reply says of them.
    struct Plan
    {
        Free found;  // the candidates kept, and the others counted
        std::size_t candidates = 0;
        std::size_t max = 0;  // the most stations asked for
        Stance stance = Stance::kUnknown;
        bool reach_checked = false;
        std::vector<Station> stations;  // the first choices, then the alternates
        std::size_t first_choices = 0;
        std::size_t along = 0;  // of the first choices, along a lying ladder's sides
        std::size_t blocked_along = 0;
        std::vector<Station> filled;  // of the first choices, filled in (fillStations())
        bool one_viewpoint = false;   // every first choice at one spot
        std::optional<bool> label;    // a close label view planned (false: its spots blocked)
        std::vector<MissedTarget> missed;
        std::vector<Miss> why;  // per missed view
    };

    /// @p ladder's stations on @p grid, in walking order from @p robot when it is known.
    [[nodiscard]] Plan planStations(
        const Ladder & ladder,
        const CostGrid & grid,
        const std::optional<std::array<double, 2>> & robot,
        std::size_t max_stations) const
    {
        Plan plan;
        const Footprint footprint = footprintOf(ladder);
        // A box the local fit has not settled may be off: the ring keeps further back from it.
        ViewpointRule rule = view_rule_;
        if (ladder.pose_source != Ladder::POSE_LOCAL || !ladder.converged)
        {
            rule.near_gap_m += unsure_gap_m_;
        }
        const std::vector<Station> candidates = candidateStations(footprint, ladder.size.z, rule);
        plan.candidates = candidates.size();
        const std::optional<Reach> reach = reachOf(grid, robot);
        plan.reach_checked = reach.has_value();
        // Why candidates were dropped, for the operator: where the robot stands, what it sees, or
        // that it cannot walk there.
        plan.found = freeOf(grid, footprint, candidates, reach);
        const std::vector<Station> & free = plan.found.stations;
        plan.stance = static_cast<Stance>(ladder.stance);
        const std::size_t wanted = plan.stance == Stance::kLying ? 4 : 5;
        plan.max = max_stations == 0 ? wanted : std::min(max_stations, wanted);
        std::vector<Station> stations = chooseStations(free, plan.stance, plan.max);
        // A ladder in a corner: still two or three views, from wherever the robot can stand.
        plan.filled = fillStations(free, stations, plan.stance, plan.max, fill_rule_);
        stations.insert(stations.end(), plan.filled.begin(), plan.filled.end());
        // The two sides see a lying ladder's middle alone: all its stations see its whole length.
        const std::size_t before_along = stations.size();
        if (plan.stance == Stance::kLying && max_stations == 0)
        {
            plan.blocked_along = addAlongLength(grid, footprint, reach, stations);
        }
        plan.along = stations.size() - before_along;
        plan.one_viewpoint =
            !stations.empty() && std::ranges::all_of(stations, [&](const Station & s) {
                return std::hypot(s.x - stations.front().x, s.y - stations.front().y) < 0.05;
            });
        plan.missed = missedTargets(stations, plan.stance, plan.max);
        plan.why = whyMissed(plan.missed, candidates, plan.found.drops);
        // A close, square view of the label the localizer placed on the named model, for a full
        // inspection (all the stance's stations); it serves no view of the stance, so it changes
        // neither the gaps nor the one-spot flag.
        const double normal =
            std::hypot(ladder.label_normal.x, ladder.label_normal.y, ladder.label_normal.z);
        if (max_stations == 0 && !ladder.model.empty() && normal > 0.5 && label_rule_.gap_m > 0.0)
        {
            const Free close = freeOf(
                grid,
                footprint,
                labelStations(
                    footprint,
                    {ladder.label_position.x, ladder.label_position.y, ladder.label_position.z},
                    {ladder.label_normal.x, ladder.label_normal.y, ladder.label_normal.z},
                    label_rule_),
                reach);
            plan.label = !close.stations.empty();
            if (*plan.label)
            {
                stations.push_back(close.stations.front());
            }
        }
        plan.first_choices = stations.size();
        // Walked after every first choice, and only for a view whose first choice failed.
        std::vector<Station> alternates = alternateStations(free, stations, plan.stance);
        if (robot)
        {
            stations = walkingOrder(std::move(stations), {footprint.x, footprint.y}, *robot);
            alternates = walkingOrder(std::move(alternates), {footprint.x, footprint.y}, *robot);
        }
        std::ranges::move(alternates, std::back_inserter(stations));
        plan.stations = std::move(stations);
        return plan;
    }

    /// A station as the reply carries it.
    [[nodiscard]] static Viewpoint viewpointOf(
        const Station & station, const std::string & frame, const rclcpp::Time & stamp)
    {
        Viewpoint viewpoint;
        viewpoint.pose.header.frame_id = frame;
        viewpoint.pose.header.stamp = stamp;
        viewpoint.pose.pose.position.x = station.x;
        viewpoint.pose.pose.position.y = station.y;
        tf2::Quaternion heading;
        heading.setRPY(0.0, 0.0, station.yaw);
        viewpoint.pose.pose.orientation = tf2::toMsg(heading);
        for (const Posture posture : station.postures)
        {
            viewpoint.postures.emplace_back(presetOf(posture));
        }
        viewpoint.bearing_rad = static_cast<float>(station.bearing);
        viewpoint.top_in_view = station.top_in_view;
        viewpoint.target = station.target;
        viewpoint.alternate = station.alternate;
        viewpoint.along_m = static_cast<float>(station.along_m);
        viewpoint.label = station.label;
        return viewpoint;
    }

    /// What the reply says of a plan: how many stations, why candidates were dropped, and the
    /// views no station serves with why, so the patrol and the protocol can say which sides went
    /// unphotographed.
    [[nodiscard]] static std::string describe(const Plan & plan)
    {
        const std::span<const Station> chosen(plan.stations.data(), plan.first_choices);
        const auto tight =
            std::ranges::count_if(chosen, [](const Station & s) { return !s.turns; });
        const auto past_wall =
            std::ranges::count_if(chosen, [](const Station & s) { return !s.near_clear; });
        std::string missed;
        for (std::size_t i = 0; i < plan.missed.size(); ++i)
        {
            const MissedTarget & target = plan.missed[i];
            missed += missed.empty() ? "; no station for " : ", ";
            missed += target.top_in_view ? std::string("the top view")
                                         : std::format(
                                               "bearing {:.0f} deg",
                                               target.bearing_rad * 180.0 / std::numbers::pi);
            missed += std::format(" ({})", nameOf(plan.why.at(i)));
        }
        std::string filled;
        if (plan.one_viewpoint && !plan.filled.empty())
        {
            filled = std::format("; {} more from the one free spot, turned", plan.filled.size());
        }
        else if (!plan.filled.empty())
        {
            filled = std::format("; {} filled in from any free side", plan.filled.size());
        }
        std::string label;
        if (plan.label)
        {
            label =
                *plan.label ? "; a close view of its label" : "; its label's close view blocked";
        }
        return std::format(
            "{} of {} stations free round the {} ladder ({} of {} candidates; {} where the robot "
            "cannot stand, {} without a clear view, {} it cannot walk to{}){}{}{}{}{}{}{}",
            std::min(plan.first_choices, plan.max),
            plan.max,
            stanceWord(plan.stance),
            plan.found.stations.size(),
            plan.candidates,
            plan.found.blocked_spot,
            plan.found.blocked_view,
            plan.found.no_way_in,
            plan.reach_checked ? "" : ", not checked",
            plan.along > 0
                ? std::format("; {} more along it ({} blocked)", plan.along, plan.blocked_along)
                : std::string(),
            plan.stations.size() > plan.first_choices
                ? std::format("; {} alternates", plan.stations.size() - plan.first_choices)
                : std::string(),
            filled,
            tight > 0 ? std::format("; {} without room to turn on the spot", tight) : std::string(),
            past_wall > 0 ? std::format("; {} seeing it past a wall close by", past_wall)
                          : std::string(),
            label,
            missed);
    }

    /// The stations round a ladder its stance needs, free in the global costmap, in walking order;
    /// the views none serves go out on /ladders with the ladder.
    void onViewpoints(
        const LadderViewpoints::Request & request, LadderViewpoints::Response & response)
    {
        const auto ladder = std::ranges::find(latest_.ladders, request.id, &Ladder::id);
        if (ladder == latest_.ladders.end())
        {
            response.message = std::format("no ladder {} on /ladders", request.id);
            return;
        }
        if (costmap_ == nullptr)
        {
            response.message = std::format("no global costmap on {} yet", costmap_topic_);
            return;
        }
        const OccupancyGrid & map = *costmap_;
        const Plan plan =
            planStations(*ladder, gridOf(map), robotIn(map.header.frame_id), request.max_stations);
        const rclcpp::Time stamp = now();
        for (const Station & station : plan.stations)
        {
            response.stations.push_back(viewpointOf(station, map.header.frame_id, stamp));
        }
        response.success = plan.first_choices >= std::min(min_stations_, plan.max);
        response.message = describe(plan);
        Gaps & gaps = gaps_[request.id];
        gaps.gaps.clear();
        for (std::size_t i = 0; i < plan.missed.size(); ++i)
        {
            ViewGap gap;
            gap.side = sideOf(plan.missed[i].bearing_rad);
            gap.top_in_view = plan.missed[i].top_in_view;
            gap.reason = nameOf(plan.why.at(i));
            gaps.gaps.push_back(std::move(gap));
        }
        gaps.one_viewpoint = plan.one_viewpoint;
        publishLadders();  // last: it replaces the ladder found above
    }

    std::string label_;
    StandoffRule rule_;
    double min_extent_m_ = 0.5;  // Smaller objects are not ladders, m.
    StanceRule stance_;
    DuplicateRule duplicate_;
    double keepout_spacing_m_ = 0.1;  // Grid spacing of the keepout points, m.
    double keepout_height_m_ = 0.5;   // Inside the costmaps' marking band, m.
    double keepout_margin_m_ = 0.1;   // Added round a lying ladder's box, m.
    double keepout_clear_m_ = 0.1;    // Round the robot's footprint left out of a box on it, m.
    KeepoutGuard guard_;              // What of a keepout that came onto the robot is left out.
    rclcpp::Publisher<PointCloud2>::SharedPtr keepout_pub_;
    rclcpp::TimerBase::SharedPtr keepout_timer_;
    LadderIds ids_;
    std::string ids_file_;  // Where the ids are kept across restarts; empty: in memory only.
    LadderArray map_;       // canopy's ladders alone.
    LadderArray latest_;    // As published: with the local fits over them.
    std::map<std::string, Ladder> local_;
    std::map<std::string, Ladder> vlm_;  // The stance checker's answers, by ladder id.
    /// The views no station served at the last viewpoints request, by ladder id.
    struct Gaps
    {
        std::vector<ViewGap> gaps;
        bool one_viewpoint = false;
    };
    std::map<std::string, Gaps> gaps_;
    rclcpp::Publisher<LadderArray>::SharedPtr ladders_pub_;
    rclcpp::Subscription<WorldObjectArray>::SharedPtr objects_sub_;
    rclcpp::Subscription<LadderArray>::SharedPtr local_sub_;
    rclcpp::Subscription<LadderArray>::SharedPtr vlm_sub_;
    rclcpp::Client<GetApproachPose>::SharedPtr approach_client_;
    rclcpp::Service<LadderApproach>::SharedPtr approach_srv_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    ViewpointRule view_rule_;
    double unsure_gap_m_ =
        0.15;  // Added to the near gap round a box not settled by a local fit, m.
    double robot_length_m_ = 1.3;  // The footprint a station must have free, padding included, m.
    double robot_width_m_ = 0.7;   // Across it, m.
    int station_max_cost_ = 99;    // Of 100: nothing lethal under it.
    double view_margin_m_ = 0.5;   // The view line stops this far outside the ladder, m.
    double view_own_m_ = 0.2;      // Nearer it, lethal cells may be its own points, m.
    int view_max_cost_ = 98;       // Of 100, along the view line.
    bool unknown_is_free_ = true;  // Unknown cells pass, as for Nav2's planner.
    bool reach_check_ = true;      // Only stations the robot can walk to.
    int reach_max_cost_ = 98;      // Of 100: the robot's centre stays out of inscribed cells.
    double reach_start_m_ = 0.5;   // The walk starts from every free cell this close, m.
    double reach_tolerance_m_ = 0.2;  // A station counts as reached this close, m.
    FillRule fill_rule_;              // Two or three views of a ladder in a corner.
    LabelRule label_rule_;            // The close view of a named model's label.
    std::size_t min_stations_ = 2;    // Fewer free: the ladder cannot be PASS.
    double lying_step_m_ = 1.0;       // Between stations along a lying ladder, m.
    std::string robot_frame_;
    std::string costmap_topic_;
    OccupancyGrid::ConstSharedPtr costmap_;
    rclcpp::Subscription<OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Service<LadderViewpoints>::SharedPtr viewpoints_srv_;
};

}  // namespace sighthound_perception

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sighthound_perception::LadderIndexNode>());
    rclcpp::shutdown();
    return 0;
}
