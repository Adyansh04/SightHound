/**
 * @file ladder_index_node.cpp
 * @brief /ladders from canopy's confirmed ladder objects, each with its stance and with the local
 *        fit (/ladders/local) over canopy's pose where one exists; /ladders/keepout: the floor
 *        ladders not known to stand cover; /ladders/approach: where to stand to inspect one; and
 *        /ladders/viewpoints: the stations round one, free in the global costmap.
 */

#include <tf2_ros/transform_listener.h>
#include <algorithm>
#include <array>
#include <canopy_msgs/msg/world_object_array.hpp>
#include <canopy_msgs/srv/get_approach_pose.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <map>
#include <memory>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sighthound_msgs/msg/ladder_array.hpp>
#include <sighthound_msgs/msg/view_gap.hpp>
#include <sighthound_msgs/msg/viewpoint.hpp>
#include <sighthound_msgs/srv/ladder_approach.hpp>
#include <sighthound_msgs/srv/ladder_viewpoints.hpp>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "sighthound_perception/keepout.hpp"
#include "sighthound_perception/ladder_book.hpp"
#include "sighthound_perception/ladder_index.hpp"
#include "sighthound_perception/ladder_index_params.hpp"
#include "sighthound_perception/ladder_msgs.hpp"
#include "sighthound_perception/node_support.hpp"
#include "sighthound_perception/pending_requests.hpp"
#include "sighthound_perception/stance.hpp"
#include "sighthound_perception/tf_support.hpp"
#include "sighthound_perception/viewpoint_plan.hpp"
#include "sighthound_perception/viewpoints.hpp"

namespace sighthound_perception
{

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

/// A costmap as the viewpoint checks read it.
CostGrid gridOf(const OccupancyGrid & map)
{
    return {
        .origin_x = map.info.origin.position.x,
        .origin_y = map.info.origin.position.y,
        .resolution_m = map.info.resolution,
        .width = static_cast<int>(map.info.width),
        .height = static_cast<int>(map.info.height),
        .data = map.data};
}

/// A station as the reply carries it.
Viewpoint viewpointOf(
    const Station & station, const std::string & frame, const rclcpp::Time & stamp)
{
    Viewpoint viewpoint;
    viewpoint.pose.header.frame_id = frame;
    viewpoint.pose.header.stamp = stamp;
    viewpoint.pose.pose.position.x = station.x;
    viewpoint.pose.pose.position.y = station.y;
    viewpoint.pose.pose.orientation = quaternionAboutZ(station.yaw);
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

double steadySeconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

}  // namespace

/**
 * @class LadderIndexNode
 * @brief Republishes canopy's ladders under stable ids and answers approach poses for them.
 */
class LadderIndexNode : public rclcpp::Node
{
public:
    LadderIndexNode()
        : rclcpp::Node("ladders")
        , ids_file_(declare_parameter<std::string>("ids_file", ""))
        , params_(declareLadderIndexParams(*this))
        , book_(params_.book, restoreIds())
        , guard_(params_.keepout.forget_s)
        , tf_buffer_(get_clock())
        , tf_listener_(tf_buffer_)
    {
        approach_timeout_s_ = declare_parameter<double>("approach_timeout_s", approach_timeout_s_);
        if (approach_timeout_s_ <= 0.0)
        {
            throw std::invalid_argument("ladder_index: approach_timeout_s must be positive");
        }
        keepout_pub_ = create_publisher<PointCloud2>(
            declare_parameter<std::string>("keepout_topic", "~/keepout"),
            rclcpp::QoS(1).reliable());
        keepout_timer_ = create_wall_timer(
            std::chrono::duration<double>(params_.keepout.period_s), [this] { publishKeepout(); });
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
                book_.setLocal(*local);
                publishLadders();
            });
        vlm_sub_ = create_subscription<LadderArray>(
            declare_parameter<std::string>("vlm_topic", "/ladders/vlm_stance"),
            latched,
            [this](const LadderArray::ConstSharedPtr & answers) {
                book_.setVlm(*answers);
                publishLadders();
            });
        approach_client_ = create_client<GetApproachPose>(
            declare_parameter<std::string>("approach_service", "/canopy/get_approach_pose"));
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
        approach_timer_ =
            create_wall_timer(std::chrono::seconds(1), [this] { dropLateApproaches(); });
    }

private:
    /// The ids a run before this one gave, from ids_file.
    LadderIds restoreIds()
    {
        LadderIds ids;
        if (!ids_file_.empty())
        {
            std::ifstream in(ids_file_);
            ids.restore(in);
            RCLCPP_INFO(
                get_logger(), "%zu ladder ids restored from %s", ids.size(), ids_file_.c_str());
        }
        return ids;
    }

    void onObjects(const WorldObjectArray & objects)
    {
        if (book_.update(objects))
        {
            saveIds();
        }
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
            book_.ids().write(out);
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
        for (const std::string & note : book_.takeNotes())
        {
            RCLCPP_WARN(get_logger(), "%s", note.c_str());
        }
        ladders_pub_->publish(book_.published());
    }

    /// Publishes the floor of the ladders not known from their shape to stand, so the costmaps
    /// keep the robot off it.
    void publishKeepout()
    {
        const KeepoutParams & keepout = params_.keepout;
        const std::string & map_frame = book_.map().header.frame_id;
        const std::string frame = map_frame.empty() ? "map" : map_frame;
        // Where the robot stands, so a keepout that came onto it does not trap it there.
        std::optional<Footprint> robot;
        std::string error;
        if (const auto pose = lookupLatest(tf_buffer_, frame, robot_frame_, error))
        {
            const tf2::Quaternion q = pose->getRotation();
            robot = Footprint{
                .x = pose->getOrigin().x(),
                .y = pose->getOrigin().y(),
                .length = params_.plan.robot_length_m + (2.0 * keepout.clear_m),
                .width = params_.plan.robot_width_m + (2.0 * keepout.clear_m),
                .yaw = yawOf(q.x(), q.y(), q.z(), q.w())};
        }
        else
        {
            // No pose yet: nothing new is left out.
            RCLCPP_DEBUG(get_logger(), "keepout without the robot's pose: %s", error.c_str());
        }
        std::vector<std::array<float, 3>> points;
        std::vector<std::string> covered;
        for (const KeepoutBox & entry : keepoutBoxes(book_.merged(), book_.map(), keepout.margin_m))
        {
            const Footprint & box = entry.box;
            const auto grid = guard_.filter(
                entry.id,
                box,
                footprintPoints(
                    {box.x, box.y},
                    box.yaw,
                    box.length,
                    box.width,
                    keepout.spacing_m,
                    keepout.height_m),
                robot);
            points.insert(points.end(), grid.begin(), grid.end());
            covered.push_back(entry.id);
        }
        guard_.keepOnly(covered, now().seconds());
        PointCloud2 cloud;
        // Stamped now: the costmaps drop observations older than their persistence.
        cloud.header.stamp = now();
        cloud.header.frame_id = frame;
        fillXyz(cloud, points);
        keepout_pub_->publish(cloud);
    }

    void onApproach(
        const std::shared_ptr<rclcpp::Service<LadderApproach>> & service,
        const std::shared_ptr<rmw_request_id_t> & header,
        const LadderApproach::Request & request)
    {
        LadderApproach::Response response;
        const auto found = std::ranges::find(book_.published().ladders, request.id, &Ladder::id);
        if (found == book_.published().ladders.end())
        {
            response.message = "no ladder " + request.id + " on /ladders";
            service->send_response(*header, response);
            return;
        }
        const Ladder & ladder = *found;
        const double top_m = ladder.pose.position.z + (ladder.size.z / 2.0);
        response.standoff = request.standoff > 0.0F
                                ? request.standoff
                                : static_cast<float>(standoffFor(top_m, params_.standoff));
        if (!approach_client_->service_is_ready())
        {
            approachWithoutCanopy(ladder, response);
            service->send_response(*header, response);
            return;
        }
        auto asked = std::make_shared<GetApproachPose::Request>();
        asked->target = ladder.object_id;
        asked->standoff = response.standoff;
        // Answered from canopy's reply: the executor stays free while canopy plans.
        const auto id = std::make_shared<std::int64_t>(0);  // known once the request is sent
        const auto sent = approach_client_->async_send_request(
            asked,
            // NOLINTNEXTLINE(performance-unnecessary-value-param): rclcpp's callback takes it by value
            [this, service, header, response, id](
                rclcpp::Client<GetApproachPose>::SharedFuture future) {
                const auto & answer = future.get();
                LadderApproach::Response out = response;
                out.success = answer->success;
                out.message = answer->message;
                out.pose = answer->pose;
                service->send_response(*header, out);
                pending_.remove(*id);
                waiting_.erase(*id);
            });
        *id = sent.request_id;
        waiting_.emplace(*id, Waiting{service, header, response});
        pending_.add(*id, steadySeconds());
    }

    /// Answers the approach requests canopy has not answered in time with a failure, and gives up
    /// on them: the caller would wait for its own timeout, and the request would stay in the
    /// client's table.
    void dropLateApproaches()
    {
        for (const std::int64_t id : pending_.takeExpired(steadySeconds(), approach_timeout_s_))
        {
            approach_client_->remove_pending_request(id);
            const auto waiting = waiting_.find(id);
            if (waiting == waiting_.end())
            {
                continue;
            }
            LadderApproach::Response out = waiting->second.response;
            out.message = std::format(
                "canopy's get_approach_pose did not answer within {:.0f} s", approach_timeout_s_);
            waiting->second.service->send_response(*waiting->second.header, out);
            waiting_.erase(waiting);
        }
    }

    /// Where the robot stands now in @p frame, or none when TF does not know.
    [[nodiscard]] std::optional<std::array<double, 2>> robotIn(const std::string & frame) const
    {
        std::string error;
        // The newest: where the robot is now.
        const auto at = lookupLatest(tf_buffer_, frame, robot_frame_, error);
        if (!at)
        {
            RCLCPP_WARN(get_logger(), "where the robot stands is not known: %s", error.c_str());
            return std::nullopt;
        }
        return std::array{at->getOrigin().x(), at->getOrigin().y()};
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
        const Approach choice =
            bestApproach(params_.plan, ladder, gridOf(map), robotIn(map.header.frame_id));
        if (!choice.station)
        {
            response.message = std::format(
                "canopy's get_approach_pose is not available, and no top-in-view station round {} "
                "is free ({} where the robot cannot stand, {} without a clear view, {} it cannot "
                "walk to)",
                ladder.id,
                choice.found.blocked_spot,
                choice.found.blocked_view,
                choice.found.no_way_in);
            return;
        }
        response.success = true;
        response.message =
            "canopy's get_approach_pose is not available: the nearest free top-in-view station";
        response.pose.header.frame_id = map.header.frame_id;
        response.pose.header.stamp = now();
        response.pose.pose.position.x = choice.station->x;
        response.pose.pose.position.y = choice.station->y;
        response.pose.pose.orientation = quaternionAboutZ(choice.station->yaw);
    }

    /// The stations round a ladder its stance needs, free in the global costmap, in walking order;
    /// the views none serves go out on /ladders with the ladder.
    void onViewpoints(
        const LadderViewpoints::Request & request, LadderViewpoints::Response & response)
    {
        const auto ladder = std::ranges::find(book_.published().ladders, request.id, &Ladder::id);
        if (ladder == book_.published().ladders.end())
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
        const Plan plan = planStations(
            params_.plan, *ladder, gridOf(map), robotIn(map.header.frame_id), request.max_stations);
        const rclcpp::Time stamp = now();
        for (const Station & station : plan.stations)
        {
            response.stations.push_back(viewpointOf(station, map.header.frame_id, stamp));
        }
        response.success = plan.viewsServed() >= std::min(params_.plan.min_stations, plan.max);
        response.message = describe(plan);
        std::vector<ViewGap> gaps;
        for (std::size_t i = 0; i < plan.missed.size(); ++i)
        {
            ViewGap gap;
            gap.side = sideOf(plan.missed[i].bearing_rad);
            gap.top_in_view = plan.missed[i].top_in_view;
            gap.reason = nameOf(plan.why.at(i));
            gaps.push_back(std::move(gap));
        }
        // Last: it replaces the ladder found above.
        book_.setGaps(request.id, std::move(gaps), plan.one_viewpoint);
        publishLadders();
    }

    /// An approach request waiting for canopy's reply.
    struct Waiting
    {
        std::shared_ptr<rclcpp::Service<LadderApproach>> service;
        std::shared_ptr<rmw_request_id_t> header;
        LadderApproach::Response response;  ///< What is known of the reply so far.
    };

    std::string ids_file_;  // Where the ids are kept across restarts; empty: in memory only.
    LadderIndexParams params_;
    LadderBook book_;
    KeepoutGuard guard_;                // What of a keepout that came onto the robot is left out.
    double approach_timeout_s_ = 10.0;  // canopy's reply is waited for this long, s.
    PendingRequests pending_;
    std::map<std::int64_t, Waiting> waiting_;
    rclcpp::Publisher<PointCloud2>::SharedPtr keepout_pub_;
    rclcpp::TimerBase::SharedPtr keepout_timer_;
    rclcpp::TimerBase::SharedPtr approach_timer_;
    rclcpp::Publisher<LadderArray>::SharedPtr ladders_pub_;
    rclcpp::Subscription<WorldObjectArray>::SharedPtr objects_sub_;
    rclcpp::Subscription<LadderArray>::SharedPtr local_sub_;
    rclcpp::Subscription<LadderArray>::SharedPtr vlm_sub_;
    rclcpp::Client<GetApproachPose>::SharedPtr approach_client_;
    rclcpp::Service<LadderApproach>::SharedPtr approach_srv_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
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
    int status = 0;
    try
    {
        rclcpp::spin(std::make_shared<sighthound_perception::LadderIndexNode>());
    }
    catch (const std::exception & error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("ladders"), "%s", error.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
