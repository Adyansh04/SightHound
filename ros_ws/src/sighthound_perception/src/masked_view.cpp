/**
 * @file masked_view.cpp
 * @brief Masked depth as points and the ray through a mask's top.
 */

#include "sighthound_perception/masked_view.hpp"

#include <cstddef>
#include <cstdint>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

std::vector<Point3> maskedPoints(
    const InstanceMask & instance,
    const cv::Mat & depth_m,
    const Pinhole & camera,
    int erode_px,
    const DepthWindow & window)
{
    std::vector<Point3> points;
    if (instance.mask.type() != CV_8UC1 || depth_m.type() != CV_32FC1
        || instance.mask.size() != instance.roi.size() || camera.fx <= 0.0 || camera.fy <= 0.0)
    {
        return points;
    }
    const cv::Rect inside = instance.roi & cv::Rect(0, 0, depth_m.cols, depth_m.rows);
    if (inside.empty())
    {
        return points;
    }
    cv::Mat mask = instance.mask;
    if (erode_px > 0)
    {
        // Outside the box counts as background, so the mask's own edge erodes too.
        cv::erode(
            instance.mask,
            mask,
            cv::getStructuringElement(cv::MORPH_RECT, {(2 * erode_px) + 1, (2 * erode_px) + 1}),
            {-1, -1},
            1,
            cv::BORDER_CONSTANT,
            cv::Scalar(0));
    }
    const cv::Point offset = inside.tl() - instance.roi.tl();
    points.reserve(static_cast<std::size_t>(inside.area()));
    for (int r = 0; r < inside.height; ++r)
    {
        const auto * m = mask.ptr<std::uint8_t>(r + offset.y) + offset.x;
        const auto * d = depth_m.ptr<float>(r + inside.y) + inside.x;
        const double y_per_z = (inside.y + r - camera.cy) / camera.fy;
        for (int c = 0; c < inside.width; ++c)
        {
            const double z = d[c];
            // NaN fails both comparisons and is left out.
            const bool in_window = z >= window.min_m && z <= window.max_m;
            if (m[c] == 0 || !in_window)
            {
                continue;
            }
            points.push_back(
                {static_cast<float>((inside.x + c - camera.cx) / camera.fx * z),
                 static_cast<float>(y_per_z * z),
                 static_cast<float>(z)});
        }
    }
    return points;
}

std::optional<TopRay> maskTop(
    const InstanceMask & instance, const Pinhole & camera, int band_px, int edge_px)
{
    if (instance.mask.type() != CV_8UC1 || instance.mask.empty() || camera.fx <= 0.0
        || camera.fy <= 0.0)
    {
        return std::nullopt;
    }
    int top = -1;
    double column_sum = 0.0;
    int count = 0;
    for (int r = 0; r < instance.mask.rows && (top < 0 || r <= top + band_px); ++r)
    {
        const auto * m = instance.mask.ptr<std::uint8_t>(r);
        for (int c = 0; c < instance.mask.cols; ++c)
        {
            if (m[c] != 0)
            {
                top = top < 0 ? r : top;
                column_sum += c;
                ++count;
            }
        }
    }
    if (count == 0)
    {
        return std::nullopt;
    }
    const double u = instance.roi.x + (column_sum / count);
    const int v = instance.roi.y + top;
    return TopRay{
        .direction =
            {static_cast<float>((u - camera.cx) / camera.fx),
             static_cast<float>((v - camera.cy) / camera.fy),
             1.0F},
        .cut_by_frame = v <= edge_px};
}

}  // namespace sighthound_perception
