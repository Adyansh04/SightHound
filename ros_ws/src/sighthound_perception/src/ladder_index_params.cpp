/**
 * @file ladder_index_params.cpp
 * @brief Declares and checks the ladder index's parameters.
 */

#include "sighthound_perception/ladder_index_params.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>

#include "sighthound_perception/node_support.hpp"
#include "sighthound_perception/params.hpp"

namespace sighthound_perception
{

void validate(const LadderIndexParams & params)
{
    validate(params.book.stance);
    validate(params.plan);
    const StandoffRule & standoff = params.standoff;
    requireParam(standoff.camera_height_m >= 0.0, "camera_height_m", standoff.camera_height_m);
    requireParam(
        standoff.reach_rad > 0.0 && standoff.reach_rad < std::numbers::pi / 2.0,
        "reach_rad",
        standoff.reach_rad);
    requireParam(standoff.min_m > 0.0, "min_standoff_m", standoff.min_m);
    requireParam(standoff.max_m >= standoff.min_m, "max_standoff_m", standoff.max_m);
    requireParam(params.book.min_extent_m >= 0.0, "min_extent_m", params.book.min_extent_m);
    requireParam(
        params.book.duplicate.centre_fraction >= 0.0,
        "duplicate_centre_fraction",
        params.book.duplicate.centre_fraction);
    requireParam(
        params.book.duplicate.yaw_rad >= 0.0, "duplicate_yaw_rad", params.book.duplicate.yaw_rad);
    const KeepoutParams & keepout = params.keepout;
    // A grid finer than this, or a period of zero, would flood the costmaps or spin the timer.
    requireParam(
        std::isfinite(keepout.spacing_m) && keepout.spacing_m >= 0.01,
        "keepout_spacing_m",
        keepout.spacing_m);
    requireParam(keepout.height_m >= 0.0, "keepout_height_m", keepout.height_m);
    requireParam(keepout.margin_m >= 0.0, "keepout_margin_m", keepout.margin_m);
    requireParam(keepout.clear_m >= 0.0, "keepout_clear_m", keepout.clear_m);
    requireParam(keepout.period_s > 0.0, "keepout_period_s", keepout.period_s);
    requireParam(keepout.forget_s >= 0.0, "keepout_forget_s", keepout.forget_s);
}

LadderIndexParams declareLadderIndexParams(rclcpp::Node & node)
{
    LadderIndexParams p;
    const auto real = [&node](const std::string & name, double fallback) {
        return node.declare_parameter<double>(name, fallback);
    };
    p.book.label = node.declare_parameter<std::string>("object_label", p.book.label);
    StandoffRule & standoff = p.standoff;
    standoff.camera_height_m = real("camera_height_m", standoff.camera_height_m);
    standoff.camera_ahead_m = real("camera_ahead_m", standoff.camera_ahead_m);
    standoff.reach_rad = real("reach_rad", standoff.reach_rad);
    standoff.min_m = real("min_standoff_m", standoff.min_m);
    standoff.max_m = real("max_standoff_m", standoff.max_m);
    p.book.min_extent_m = real("min_extent_m", p.book.min_extent_m);
    p.book.duplicate.centre_fraction =
        real("duplicate_centre_fraction", p.book.duplicate.centre_fraction);
    p.book.duplicate.yaw_rad = real("duplicate_yaw_rad", p.book.duplicate.yaw_rad);
    StanceRule & stance = p.book.stance;
    stance.upright_ratio = real("upright_ratio", stance.upright_ratio);
    stance.lying_ratio = real("lying_ratio", stance.lying_ratio);
    stance.lying_max_height_m = real("lying_max_height_m", stance.lying_max_height_m);
    stance.lying_min_length_m = real("lying_min_length_m", stance.lying_min_length_m);
    stance.min_observations = static_cast<std::uint32_t>(
        countParam(node, "stance_min_observations", stance.min_observations));
    KeepoutParams & keepout = p.keepout;
    keepout.spacing_m = real("keepout_spacing_m", keepout.spacing_m);
    keepout.height_m = real("keepout_height_m", keepout.height_m);
    keepout.margin_m = real("keepout_margin_m", keepout.margin_m);
    keepout.clear_m = real("keepout_clear_m", keepout.clear_m);
    keepout.period_s = real("keepout_period_s", keepout.period_s);
    keepout.forget_s = real("keepout_forget_s", keepout.forget_s);
    PlanParams & plan = p.plan;
    plan.view.near_gap_m = real("near_gap_m", plan.view.near_gap_m);
    plan.view.outer_gap_m = real("outer_gap_m", plan.view.outer_gap_m);
    plan.view.top = standoff;
    plan.unsure_gap_m = real("unsure_gap_m", plan.unsure_gap_m);
    plan.robot_length_m = real("robot_length_m", plan.robot_length_m);
    plan.robot_width_m = real("robot_width_m", plan.robot_width_m);
    plan.station_max_cost = intParam(node, "station_max_cost", plan.station_max_cost, 0, 100);
    plan.view_margin_m = real("view_margin_m", plan.view_margin_m);
    plan.view_own_m = real("view_own_m", plan.view_own_m);
    plan.view_max_cost = intParam(node, "view_max_cost", plan.view_max_cost, 0, 100);
    plan.unknown_is_free = node.declare_parameter<bool>("unknown_is_free", plan.unknown_is_free);
    plan.reach_check = node.declare_parameter<bool>("reach_check", plan.reach_check);
    plan.reach_max_cost = intParam(node, "reach_max_cost", plan.reach_max_cost, 0, 100);
    plan.reach_start_m = real("reach_start_m", plan.reach_start_m);
    plan.reach_tolerance_m = real("reach_tolerance_m", plan.reach_tolerance_m);
    plan.fill.fill_to = countParam(node, "fill_to", plan.fill.fill_to);
    plan.fill.spacing_m = real("fill_spacing_m", plan.fill.spacing_m);
    plan.fill.heading_rad = real("fill_heading_rad", plan.fill.heading_rad);
    plan.label.gap_m = real("label_gap_m", plan.label.gap_m);
    plan.label.camera_ahead_m = real("label_camera_ahead_m", plan.label.camera_ahead_m);
    plan.label.step_m = real("label_step_m", plan.label.step_m);
    plan.label.swing_rad = real("label_swing_rad", plan.label.swing_rad);
    plan.label.look_down_below_m = real("label_look_down_below_m", plan.label.look_down_below_m);
    plan.label_normal_min = real("label_normal_min", plan.label_normal_min);
    plan.min_stations = countParam(node, "min_stations", plan.min_stations);
    plan.lying_step_m = real("lying_step_m", plan.lying_step_m);
    plan.one_viewpoint_m = real("one_viewpoint_m", plan.one_viewpoint_m);
    validate(p);
    return p;
}

}  // namespace sighthound_perception
