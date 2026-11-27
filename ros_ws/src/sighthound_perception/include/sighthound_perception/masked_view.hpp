/**
 * @file masked_view.hpp
 * @brief What one camera frame says about a ladder: the depth inside its mask as points, and the
 *        ray through the mask's top.
 */

#pragma once

#include <opencv2/core.hpp>
#include <optional>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/pinhole.hpp"

namespace sighthound_perception
{

/// One instance's mask over part of an image, as the segmenter returns it.
struct InstanceMask
{
    cv::Rect roi;  ///< The instance's box in the image, px.
    cv::Mat mask;  ///< CV_8UC1 of the box's size, non-zero inside the instance.
};

/// The depths a camera's points are taken from, m.
struct DepthWindow
{
    double min_m = 0.28;  ///< Nearer pixels are left out, m.
    double max_m = 3.0;   ///< And farther ones, m.
};

/// The ray through a mask's top, in the camera's optical frame (z forward, x right, y down).
struct TopRay
{
    Point3 direction;           ///< Not unit length: z is 1.
    bool cut_by_frame = false;  ///< The mask reaches the image's top edge: the top is not seen.
};

/**
 * @brief The depth inside an instance's mask, eroded, as points in the camera's optical frame.
 * @param[in] instance The mask; the part outside the depth image is ignored.
 * @param[in] depth_m  CV_32FC1 depth along the optical axis, m; 0 or NaN where none.
 * @param[in] camera   The camera the depth is aligned to.
 * @param[in] erode_px The mask is first eroded by this many pixels: a thin rail's edge pixels
 *                     carry the background's depth.
 * @param[in] window   Depths outside it are left out.
 * @return Points in the optical frame, m; empty for a mask of the wrong size or type.
 */
[[nodiscard]] std::vector<Point3> maskedPoints(
    const InstanceMask & instance,
    const cv::Mat & depth_m,
    const Pinhole & camera,
    int erode_px,
    const DepthWindow & window);

/**
 * @brief The ray through a mask's top: the mean column of the mask's pixels within @p band_px
 *        rows of its top row.
 * @param[in] instance The mask.
 * @param[in] camera   The camera.
 * @param[in] band_px  Rows below the top row that set the column, px.
 * @param[in] edge_px  A top row this close to the image's top edge is cut by the frame, px.
 * @return The ray, or none for an empty mask.
 */
[[nodiscard]] std::optional<TopRay> maskTop(
    const InstanceMask & instance, const Pinhole & camera, int band_px, int edge_px);

}  // namespace sighthound_perception
