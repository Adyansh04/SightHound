/**
 * @file ladder_msgs.cpp
 * @brief sighthound_msgs/Ladder entries: footprint, merging and the entry of a fit.
 */

#include "sighthound_perception/ladder_msgs.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <numbers>
#include <optional>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/geometry.hpp"
#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/model_match.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{

using sighthound_msgs::msg::Ladder;

// The enums here mirror the message's constants; nothing else pins them.
static_assert(static_cast<std::uint8_t>(Stance::kUnknown) == Ladder::STANCE_UNKNOWN);
static_assert(static_cast<std::uint8_t>(Stance::kUpright) == Ladder::STANCE_UPRIGHT);
static_assert(static_cast<std::uint8_t>(Stance::kLying) == Ladder::STANCE_LYING);
static_assert(kFlagNotConfirmed == Ladder::FLAG_NOT_CONFIRMED);
static_assert(kFlagPossiblyTwo == Ladder::FLAG_POSSIBLY_TWO);

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
    return sighthound_perception::yawOf(q.x, q.y, q.z, q.w);
}

geometry_msgs::msg::Quaternion quaternionAboutZ(double yaw_rad)
{
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(yaw_rad / 2.0);
    q.w = std::cos(yaw_rad / 2.0);
    return q;
}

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

Ladder mergeLocal(Ladder ladder, const Ladder & local)
{
    ladder.local_views = local.local_views;
    ladder.local_flags = local.local_flags;
    if (local.pose_source == Ladder::POSE_LOCAL)
    {
        ladder.pose = local.pose;
        ladder.size = local.size;
        ladder.pose_source = Ladder::POSE_LOCAL;
        ladder.converged = local.converged;
        ladder.height_is_lower_bound = local.height_is_lower_bound;
        ladder.model = local.model;
        ladder.model_error = local.model_error;
        ladder.model_margin = local.model_margin;
        ladder.model_pose = local.model_pose;
        ladder.label_position = local.label_position;
        ladder.label_normal = local.label_normal;
    }
    if (local.stance != Ladder::STANCE_UNKNOWN)
    {
        ladder.stance = local.stance;
        ladder.stance_confidence = local.stance_confidence;
        ladder.stance_source = local.stance_source;
    }
    return ladder;
}

Ladder mergeVlm(Ladder ladder, const Ladder & vlm)
{
    if (ladder.stance == Ladder::STANCE_UNKNOWN && vlm.stance != Ladder::STANCE_UNKNOWN)
    {
        ladder.stance = vlm.stance;
        ladder.stance_confidence = vlm.stance_confidence;
        ladder.stance_source = Ladder::STANCE_FROM_VLM;
    }
    return ladder;
}

Ladder ladderFromFit(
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
    local.pose.orientation = quaternionAboutZ(footprint.yaw);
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

std::string describeFit(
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
        " fit from {} views: centre ({:.2f}, {:.2f}), {:.2f} x {:.2f} m, {:.2f} m high{}, {}, {}",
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

}  // namespace sighthound_perception
