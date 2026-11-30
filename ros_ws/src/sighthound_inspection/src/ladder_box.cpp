#include "sighthound_inspection/ladder_box.hpp"

#include <cmath>

namespace sighthound_inspection
{

using sighthound_msgs::msg::Ladder;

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
    box.flags = flagsOf(
        {.lying = ladder.stance == Ladder::STANCE_LYING,
         .not_confirmed = (ladder.local_flags & Ladder::FLAG_NOT_CONFIRMED) != 0,
         .possibly_two = (ladder.local_flags & Ladder::FLAG_POSSIBLY_TWO) != 0,
         .converged = ladder.converged,
         .height_is_lower_bound = ladder.height_is_lower_bound,
         .one_viewpoint = ladder.one_viewpoint});
    for (const auto & gap : ladder.gaps)
    {
        box.gaps.push_back(
            {.side = gap.side, .top_in_view = gap.top_in_view, .reason = gap.reason});
    }
    return box;
}

}  // namespace sighthound_inspection
