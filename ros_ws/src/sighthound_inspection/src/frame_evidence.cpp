#include "sighthound_inspection/frame_evidence.hpp"

#include <algorithm>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <utility>

#include "sighthound_inspection/evidence.hpp"

namespace sighthound_inspection
{

cv::Mat depthMetres(const cv::Mat & image, std::string_view encoding)
{
    cv::Mat metres;
    if (encoding == "32FC1")
    {
        metres = image;
    }
    else if (encoding == "16UC1")
    {
        image.convertTo(metres, CV_32FC1, 0.001);
    }
    return metres;
}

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

std::vector<std::uint8_t> alignedDepthPng(const cv::Mat & depth_m, const cv::Size & frame_size)
{
    return depth_m.empty() || depth_m.size() != frame_size ? std::vector<std::uint8_t>{}
                                                           : depthPng(depth_m);
}

std::vector<RankedFrame> rankBySharpness(const std::vector<cv::Mat> & frames)
{
    std::vector<RankedFrame> ranked;
    ranked.reserve(frames.size());
    for (std::size_t i = 0; i < frames.size(); ++i)
    {
        cv::Mat grey;
        cv::cvtColor(frames[i], grey, cv::COLOR_BGR2GRAY);
        ranked.push_back({.sharpness = sharpness(grey, {}), .bgr = frames[i], .source = i});
    }
    std::ranges::stable_sort(ranked, [](const RankedFrame & a, const RankedFrame & b) {
        return a.sharpness > b.sharpness;
    });
    return ranked;
}

CodeSearch searchCodes(
    const MarkerDetector & detector,
    const std::vector<RankedFrame> & ranked,
    std::size_t code_frames)
{
    const auto any_readable = [](const std::vector<CodeHit> & hits) {
        return std::ranges::any_of(hits, [](const CodeHit & h) { return h.readable; });
    };
    CodeSearch search{.hits = detector.detect(ranked.front().bgr), .chosen = 0};
    for (std::size_t k = 1; k < std::min(code_frames, ranked.size()) && !any_readable(search.hits);
         ++k)
    {
        std::vector<CodeHit> more = detector.detect(ranked[k].bgr);
        if (any_readable(more))
        {
            search.hits = std::move(more);
            search.chosen = k;
        }
    }
    return search;
}

std::vector<PlacedCode> placeCodes(
    const std::vector<CodeHit> & hits,
    const cv::Mat & depth_m,
    const cv::Size & frame_size,
    const Pinhole & pinhole,
    const std::optional<tf2::Transform> & map_from_camera,
    int half_px)
{
    std::vector<PlacedCode> placed;
    placed.reserve(hits.size());
    for (const CodeHit & hit : hits)
    {
        cv::Point2f centre;
        for (const cv::Point2f & corner : hit.corners)
        {
            centre += corner / 4.0F;
        }
        // The colour intrinsics place a depth pixel only when the two images align.
        const bool aligned = !depth_m.empty() && depth_m.size() == frame_size;
        const auto point =
            !aligned || !map_from_camera
                ? std::nullopt
                : pointAt(depth_m, pinhole.fx, pinhole.fy, pinhole.cx, pinhole.cy, centre, half_px);
        PlacedCode code{.hit = hit, .position_map = std::nullopt, .json = nullptr};
        if (const auto in_map = inMap(map_from_camera, point))
        {
            code.position_map = std::array<double, 3>{in_map->x(), in_map->y(), in_map->z()};
        }
        nlohmann::json corners = nlohmann::json::array();
        for (const cv::Point2f & corner : hit.corners)
        {
            corners.push_back({corner.x, corner.y});
        }
        code.json = {
            {"type", std::string(nameOf(hit.type))},
            {"id", hit.id},
            {"payload", hit.payload},
            {"corners_px", corners},
            {"px_per_cell", hit.px_per_cell},
            {"skew_deg", hit.skew_deg},
            {"sharpness", hit.sharpness},
            {"readable", hit.readable},
            {"position_map",
             code.position_map
                 ? nlohmann::
                       json{(*code.position_map)[0], (*code.position_map)[1], (*code.position_map)[2]}
                 : nlohmann::json(nullptr)}};
        placed.push_back(std::move(code));
    }
    return placed;
}

nlohmann::json sidecarJson(const SidecarFields & fields, const nlohmann::json & codes)
{
    return {
        {"ladder_id", fields.ladder_id},
        {"camera", fields.camera},
        {"frame_id", fields.frame_id},
        {"stamp", {{"sec", fields.stamp_sec}, {"nanosec", fields.stamp_nanosec}}},
        {"station", fields.station},
        {"posture", fields.posture},
        {"purpose", fields.purpose},
        {"log_only", fields.log_only},
        {"burst_frames", fields.burst_frames},
        {"sharpness", fields.sharpness},
        {"size_px", {fields.size_px.width, fields.size_px.height}},
        {"intrinsics",
         {{"fx", fields.pinhole.fx},
          {"fy", fields.pinhole.fy},
          {"cx", fields.pinhole.cx},
          {"cy", fields.pinhole.cy},
          {"width", fields.size_px.width},
          {"height", fields.size_px.height}}},
        {"camera_pose_map", poseJson(fields.map_from_camera)},
        {"codes", codes}};
}

}  // namespace sighthound_inspection
