/**
 * @file image_index.cpp
 * @brief The image index of a ladder from its sidecars and its box.
 */

#include "sighthound_inspection/image_index.hpp"

#include "sighthound_inspection/evidence.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <numbers>
#include <opencv2/core/matx.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace sighthound_inspection
{
namespace
{

using Box = std::array<double, 4>;

/// A camera's pose both ways.
struct CameraPose
{
    cv::Matx44d map_from_camera;
    cv::Matx44d camera_from_map;
};

/// The pose in a sidecar's `camera_pose_map` (position and quaternion of the camera in the map).
std::optional<CameraPose> cameraPose(const nlohmann::json & pose)
{
    if (!pose.is_object() || !pose.contains("position") || !pose.contains("orientation_xyzw"))
    {
        return std::nullopt;
    }
    const auto p = pose["position"].get<std::array<double, 3>>();
    const auto [x, y, z, w] = pose["orientation_xyzw"].get<std::array<double, 4>>();
    const cv::Matx33d r(
        1 - (2 * (y * y + z * z)),
        2 * (x * y - z * w),
        2 * (x * z + y * w),
        2 * (x * y + z * w),
        1 - (2 * (x * x + z * z)),
        2 * (y * z - x * w),
        2 * (x * z - y * w),
        2 * (y * z + x * w),
        1 - (2 * (x * x + y * y)));
    const cv::Matx33d rt = r.t();
    const cv::Vec3d t = -(rt * cv::Vec3d(p[0], p[1], p[2]));
    // clang-format off
    return CameraPose{
        .map_from_camera = cv::Matx44d(
            r(0, 0), r(0, 1), r(0, 2), p[0],
            r(1, 0), r(1, 1), r(1, 2), p[1],
            r(2, 0), r(2, 1), r(2, 2), p[2],
            0, 0, 0, 1),
        .camera_from_map = cv::Matx44d(
            rt(0, 0), rt(0, 1), rt(0, 2), t[0],
            rt(1, 0), rt(1, 1), rt(1, 2), t[1],
            rt(2, 0), rt(2, 1), rt(2, 2), t[2],
            0, 0, 0, 1)};
    // clang-format on
}

nlohmann::json rowsJson(const cv::Matx44d & m)
{
    nlohmann::json rows = nlohmann::json::array();
    for (int r = 0; r < 4; ++r)
    {
        rows.push_back({m(r, 0), m(r, 1), m(r, 2), m(r, 3)});
    }
    return rows;
}

std::optional<Box> clipped(const std::optional<Box> & box, int width, int height)
{
    if (!box)
    {
        return std::nullopt;
    }
    const Box in{
        std::max((*box)[0], 0.0),
        std::max((*box)[1], 0.0),
        std::min((*box)[2], static_cast<double>(width)),
        std::min((*box)[3], static_cast<double>(height))};
    if (in[2] <= in[0] || in[3] <= in[1])
    {
        return std::nullopt;
    }
    return in;
}

double area(const Box & box)
{
    return (box[2] - box[0]) * (box[3] - box[1]);
}

/// The share of a projected box that lies inside the image, 0 to 1.
double inside(const std::optional<Box> & box, int width, int height)
{
    const auto in = clipped(box, width, height);
    if (!box || !in || area(*box) <= 0.0)
    {
        return 0.0;
    }
    return area(*in) / area(*box);
}

/// The sidecars of a folder (`<nnn>.json`), by number.
std::vector<std::filesystem::path> sidecars(const std::filesystem::path & folder)
{
    std::vector<std::pair<int, std::filesystem::path>> found;
    for (const auto & entry : std::filesystem::directory_iterator(folder))
    {
        const std::string stem = entry.path().stem().string();
        int number = 0;
        const auto [end, error] = std::from_chars(stem.data(), stem.data() + stem.size(), number);
        if (entry.path().extension() == ".json" && error == std::errc()
            && end == stem.data() + stem.size())
        {
            found.emplace_back(number, entry.path());
        }
    }
    std::ranges::sort(found);
    std::vector<std::filesystem::path> paths;
    paths.reserve(found.size());
    for (auto & [number, path] : found)
    {
        paths.push_back(std::move(path));
    }
    return paths;
}

/// Whether a code lies in or at the ladder: by its map position when it has one, else by its
/// centre in the frame's box; a code that cannot be judged is kept.
bool codeBelongs(
    const nlohmann::json & code,
    const LadderBox & ladder,
    const std::optional<Box> & frame_box,
    const IndexRule & rule)
{
    const nlohmann::json position = code.value("position_map", nlohmann::json(nullptr));
    if (position.is_array() && position.size() == 3)
    {
        const double dx = position[0].get<double>() - ladder.centre_m[0];
        const double dy = position[1].get<double>() - ladder.centre_m[1];
        const double c = std::cos(ladder.yaw_rad);
        const double s = std::sin(ladder.yaw_rad);
        const double along = std::abs((dx * c) + (dy * s));
        const double across = std::abs((-dx * s) + (dy * c));
        const double up = std::abs(position[2].get<double>() - ladder.centre_m[2]);
        const double outside = std::hypot(
            std::max(along - (ladder.size_m[0] / 2.0), 0.0),
            std::max(across - (ladder.size_m[1] / 2.0), 0.0),
            std::max(up - (ladder.size_m[2] / 2.0), 0.0));
        return outside <= rule.code_box_margin_m;
    }
    const nlohmann::json corners = code.value("corners_px", nlohmann::json(nullptr));
    if (!frame_box || !corners.is_array() || corners.empty())
    {
        return true;
    }
    double u = 0.0;
    double v = 0.0;
    for (const auto & corner : corners)
    {
        u += corner[0].get<double>() / static_cast<double>(corners.size());
        v += corner[1].get<double>() / static_cast<double>(corners.size());
    }
    const double grow_u = rule.code_px_margin * ((*frame_box)[2] - (*frame_box)[0]);
    const double grow_v = rule.code_px_margin * ((*frame_box)[3] - (*frame_box)[1]);
    return u >= (*frame_box)[0] - grow_u && u <= (*frame_box)[2] + grow_u
           && v >= (*frame_box)[1] - grow_v && v <= (*frame_box)[3] + grow_v;
}

nlohmann::json boxJson(const std::optional<Box> & box)
{
    return box ? nlohmann::json{(*box)[0], (*box)[1], (*box)[2], (*box)[3]}
               : nlohmann::json(nullptr);
}

}  // namespace

std::string_view nameOf(Side side)
{
    switch (side)
    {
        case Side::kFront:
            return "front";
        case Side::kLeft:
            return "left";
        case Side::kBack:
            return "back";
        case Side::kRight:
            return "right";
    }
    return "front";
}

Side sideOf(const LadderBox & ladder, double x_m, double y_m)
{
    double bearing =
        std::atan2(y_m - ladder.centre_m[1], x_m - ladder.centre_m[0]) - ladder.yaw_rad;
    bearing = std::remainder(bearing, 2.0 * std::numbers::pi);
    constexpr double kQuarter = std::numbers::pi / 4.0;
    if (std::abs(bearing) <= kQuarter)
    {
        return Side::kFront;
    }
    if (std::abs(bearing) >= 3.0 * kQuarter)
    {
        return Side::kBack;
    }
    return bearing > 0.0 ? Side::kLeft : Side::kRight;
}

std::optional<std::array<double, 4>> projectedBox(
    const LadderBox & ladder,
    double z0_m,
    double z1_m,
    const Intrinsics & k,
    const cv::Matx44d & camera_from_map,
    double near_plane_m)
{
    if (z1_m <= z0_m || k.fx <= 0.0 || k.fy <= 0.0)
    {
        return std::nullopt;
    }
    const double c = std::cos(ladder.yaw_rad);
    const double s = std::sin(ladder.yaw_rad);
    const double half_l = ladder.size_m[0] / 2.0;
    const double half_w = ladder.size_m[1] / 2.0;
    // The corners in the camera's frame, indexed by their (a, b, z) signs as bits 0 to 2.
    std::array<cv::Vec4d, 8> corners;
    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        const double a = (i & 1U) != 0 ? half_l : -half_l;
        const double b = (i & 2U) != 0 ? half_w : -half_w;
        const double z = (i & 4U) != 0 ? z1_m : z0_m;
        corners.at(i) = camera_from_map
                        * cv::Vec4d(
                            ladder.centre_m[0] + (a * c) - (b * s),
                            ladder.centre_m[1] + (a * s) + (b * c),
                            z,
                            1.0);
    }
    Box box{1e18, 1e18, -1e18, -1e18};
    bool any = false;
    const auto add = [&](const cv::Vec4d & p) {
        const double u = (k.fx * p[0] / p[2]) + k.cx;
        const double v = (k.fy * p[1] / p[2]) + k.cy;
        box = {std::min(box[0], u), std::min(box[1], v), std::max(box[2], u), std::max(box[3], v)};
        any = true;
    };
    // Each of the 12 edges, cut at the near plane: a corner behind the camera would project
    // mirrored, so only the part of the edge beyond the plane is projected.
    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        const cv::Vec4d & p = corners.at(i);
        if (p[2] > near_plane_m)
        {
            add(p);
        }
        for (const std::size_t bit : {1U, 2U, 4U})
        {
            const std::size_t j = i | bit;
            if (j == i)
            {
                continue;
            }
            const cv::Vec4d & q = corners.at(j);
            if ((p[2] > near_plane_m) != (q[2] > near_plane_m))
            {
                const double t = (near_plane_m - p[2]) / (q[2] - p[2]);
                add(p + (t * (q - p)));
            }
        }
    }
    if (!any)
    {
        return std::nullopt;
    }
    return box;
}

bool indexStale(const LadderBox & before, const LadderBox & after, double max_m, double max_rad)
{
    const double shift = std::hypot(
        after.centre_m[0] - before.centre_m[0],
        after.centre_m[1] - before.centre_m[1],
        after.centre_m[2] - before.centre_m[2]);
    double resized = 0.0;
    for (std::size_t i = 0; i < 3; ++i)
    {
        resized = std::max(resized, std::abs(after.size_m.at(i) - before.size_m.at(i)));
    }
    // A box turned half round is the same box.
    const double turned =
        std::abs(std::remainder(after.yaw_rad - before.yaw_rad, std::numbers::pi));
    const auto model = [](const LadderBox & box) {
        return box.model ? box.model->name : "";
    };
    const auto sorted_flags = [](std::vector<std::string> flags) {
        std::ranges::sort(flags);
        return flags;
    };
    const auto sorted_gaps = [](std::vector<ViewGap> gaps) {
        std::ranges::sort(gaps, [](const ViewGap & a, const ViewGap & b) {
            return std::tie(a.side, a.top_in_view, a.reason)
                   < std::tie(b.side, b.top_in_view, b.reason);
        });
        return gaps;
    };
    return shift > max_m || resized > max_m || turned > max_rad || model(before) != model(after)
           || sorted_flags(before.flags) != sorted_flags(after.flags)
           || sorted_gaps(before.gaps) != sorted_gaps(after.gaps);
}

nlohmann::json imageIndex(
    const std::filesystem::path & folder,
    const std::string & ladder_id,
    const LadderBox & ladder,
    const IndexRule & rule)
{
    const double z0 = ladder.centre_m[2] - (ladder.size_m[2] / 2.0);
    const double z1 = ladder.centre_m[2] + (ladder.size_m[2] / 2.0);
    const std::array<std::pair<double, double>, 3> bands{
        {{z0, z0 + rule.bottom_m}, {z0 + rule.bottom_m, z1 - rule.top_m}, {z1 - rule.top_m, z1}}};
    nlohmann::json frames = nlohmann::json::array();
    nlohmann::json codes = nlohmann::json::array();
    std::optional<std::size_t> overview;
    std::pair<double, double> overview_score{-1.0, -1.0};
    for (const auto & path : sidecars(folder))
    {
        std::ifstream in(path);
        const nlohmann::json s = nlohmann::json::parse(in, nullptr, false);
        if (s.is_discarded())
        {
            std::cerr << std::format("skipping unparsable sidecar {}\n", path.string());
            continue;
        }
        const auto add_codes = [&](const std::optional<Box> & frame_box) {
            for (const auto & code : s.value("codes", nlohmann::json::array()))
            {
                if (!codeBelongs(code, ladder, frame_box, rule))
                {
                    continue;
                }
                codes.push_back(
                    {{"type", code.value("type", "")},
                     {"id", code.value("id", -1)},
                     {"payload", code.value("payload", "")},
                     {"readable", code.value("readable", false)},
                     {"frame", s.value("id", "")},
                     {"corners_px", code.value("corners_px", nlohmann::json(nullptr))},
                     {"position_map", code.value("position_map", nlohmann::json(nullptr))}});
            }
        };
        const auto pose = cameraPose(s.value("camera_pose_map", nlohmann::json()));
        if (!pose || !s.contains("intrinsics"))
        {
            // Taken for this ladder but not placeable (TF failed): its label was still read.
            add_codes(std::nullopt);
            continue;
        }
        const auto & placed = *pose;
        const nlohmann::json & ki = s["intrinsics"];
        const Intrinsics k{
            .fx = ki.value("fx", 0.0),
            .fy = ki.value("fy", 0.0),
            .cx = ki.value("cx", 0.0),
            .cy = ki.value("cy", 0.0),
            .width = ki.value("width", 0),
            .height = ki.value("height", 0)};
        if (k.width <= 0 || k.height <= 0)
        {
            add_codes(std::nullopt);
            continue;
        }
        const auto whole = clipped(
            projectedBox(ladder, z0, z1, k, placed.camera_from_map, rule.near_plane_m),
            k.width,
            k.height);
        const double image_share =
            whole ? area(*whole) / (static_cast<double>(k.width) * k.height) : 0.0;
        if (image_share < rule.min_box_share)
        {
            // Codes too: with the ladder this small in view, a label is likely another object's.
            continue;
        }
        std::array<double, 3> shares{};
        for (std::size_t b = 0; b < bands.size(); ++b)
        {
            shares.at(b) = inside(
                projectedBox(
                    ladder,
                    bands.at(b).first,
                    bands.at(b).second,
                    k,
                    placed.camera_from_map,
                    rule.near_plane_m),
                k.width,
                k.height);
        }
        const std::string camera = s.value("camera", "");
        nlohmann::json frame{
            {"id", s.value("id", "")},
            {"file", path.stem().string() + ".jpg"},
            {"camera", camera},
            {"station", s.value("station", 0)},
            {"posture", s.value("posture", "")},
            {"side",
             nameOf(sideOf(ladder, placed.map_from_camera(0, 3), placed.map_from_camera(1, 3)))},
            {"box_px", boxJson(whole)},
            {"bands", {{"bottom", shares[0]}, {"middle", shares[1]}, {"top", shares[2]}}},
            {"sharpness", s.value("sharpness", 0.0)},
            {"intrinsics",
             {{"fx", k.fx},
              {"fy", k.fy},
              {"cx", k.cx},
              {"cy", k.cy},
              {"width", k.width},
              {"height", k.height}}},
            {"camera_pose_map", rowsJson(placed.map_from_camera)},
            {"depth", s.value("depth", nlohmann::json(nullptr))},
            {"depth_scale", s.value("depth_scale", nlohmann::json(nullptr))},
            {"overview", false}};
        // The overview shows the whole ladder, as large as possible.
        const std::pair<double, double> score{
            std::round((shares[0] + shares[1] + shares[2]) * 100.0), image_share};
        if (camera == rule.overview_camera && score > overview_score)
        {
            overview_score = score;
            overview = frames.size();
        }
        add_codes(whole);
        frames.push_back(std::move(frame));
    }
    if (overview)
    {
        frames.at(*overview)["overview"] = true;
    }
    return {
        {"object", ladder_id},
        {"pose", {ladder.centre_m[0], ladder.centre_m[1], ladder.centre_m[2], ladder.yaw_rad}},
        {"size", {ladder.size_m[0], ladder.size_m[1], ladder.size_m[2]}},
        {"flags", ladder.flags},
        {"matched_model",
         ladder.model ? nlohmann::json{{"name", ladder.model->name},
                                       {"error_m", ladder.model->error_m},
                                       {"margin_m", ladder.model->margin_m},
                                       {"position_m", ladder.model->position_m},
                                       {"orientation_xyzw", ladder.model->orientation_xyzw}}
                      : nlohmann::json(nullptr)},
        {"frames", frames},
        {"codes", codes},
        {"gaps", gapsJson(ladder.gaps)}};
}

std::vector<std::string> flagsOf(const FlagInputs & inputs)
{
    std::vector<std::string> flags;
    if (inputs.lying)
    {
        flags.emplace_back("lying");
    }
    if (inputs.not_confirmed)
    {
        flags.emplace_back("not_confirmed");
    }
    if (inputs.possibly_two)
    {
        flags.emplace_back("possibly_two");
    }
    if (!inputs.converged)
    {
        flags.emplace_back("fit_not_converged");
    }
    if (inputs.height_is_lower_bound)
    {
        flags.emplace_back("height_lower_bound");
    }
    // Every station at one spot: the views are not independent, so the review cannot pass it.
    if (inputs.one_viewpoint)
    {
        flags.emplace_back("one_viewpoint");
    }
    return flags;
}

nlohmann::json gapsJson(const std::vector<ViewGap> & gaps)
{
    nlohmann::json out = nlohmann::json::array();
    for (const ViewGap & gap : gaps)
    {
        out.push_back(
            {{"side", gap.side}, {"top_in_view", gap.top_in_view}, {"reason", gap.reason}});
    }
    return out;
}

void writeImageIndex(const std::filesystem::path & folder, const nlohmann::json & index)
{
    // A QR payload is raw bytes: replace what is not UTF-8 instead of throwing.
    const std::string text = index.dump(1, ' ', false, nlohmann::json::error_handler_t::replace);
    if (const auto error = writeFileAtomically(folder / "index.json", text))
    {
        throw std::runtime_error(*error);
    }
}

}  // namespace sighthound_inspection
