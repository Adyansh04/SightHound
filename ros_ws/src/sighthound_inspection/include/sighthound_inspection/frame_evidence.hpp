/**
 * @file frame_evidence.hpp
 * @brief What one saved frame is made of, free of ROS: depth to metres and to a PNG, the sharpest
 *        frame of a burst, the codes found in it placed in the map, and its JSON sidecar.
 */

#pragma once

#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "sighthound_inspection/markers.hpp"

namespace sighthound_inspection
{

/**
 * @brief Depth in metres from a depth image's pixels.
 * @param[in] image    The pixels as the message carries them.
 * @param[in] encoding "32FC1" (metres) or "16UC1" (millimetres).
 * @return The depth in metres (32FC1 shares @p image); empty for another encoding.
 */
[[nodiscard]] cv::Mat depthMetres(const cv::Mat & image, std::string_view encoding);

/**
 * @brief A point in front of a camera, in the map.
 * @param[in] map_from_camera The camera's pose in the map, when known.
 * @param[in] point           The point in the camera's frame, when known.
 * @return The point in the map; none unless both are known.
 */
[[nodiscard]] std::optional<tf2::Vector3> inMap(
    const std::optional<tf2::Transform> & map_from_camera,
    const std::optional<std::array<double, 3>> & point);

/**
 * @brief A pose as the sidecar writes it.
 * @param[in] pose The pose, when known.
 * @return `{position, orientation_xyzw}`, or null.
 */
[[nodiscard]] nlohmann::json poseJson(const std::optional<tf2::Transform> & pose);

/**
 * @brief Depth in metres as a 16-bit PNG in millimetres; holes, and depth beyond 65 m, are 0.
 * @param[in] depth_m The depth, 32FC1, m.
 * @return The PNG; empty when it cannot be encoded.
 */
[[nodiscard]] std::vector<std::uint8_t> depthPng(const cv::Mat & depth_m);

/**
 * @brief The depth's PNG, only when the depth is aligned pixel for pixel with the frame.
 * @param[in] depth_m    The depth, m; may be empty.
 * @param[in] frame_size The colour frame's size.
 * @return The PNG; empty when there is no depth or its size differs.
 */
[[nodiscard]] std::vector<std::uint8_t> alignedDepthPng(
    const cv::Mat & depth_m, const cv::Size & frame_size);

/// One frame of a burst with how sharp it is.
struct RankedFrame
{
    double sharpness = 0.0;  ///< Variance of the Laplacian of the whole frame.
    cv::Mat bgr;             ///< The frame.
    std::size_t source = 0;  ///< Its index in the burst.
};

/**
 * @brief A burst's frames, sharpest first; frames equally sharp keep their order.
 * @param[in] frames The burst's frames, BGR.
 * @return The frames ranked.
 */
[[nodiscard]] std::vector<RankedFrame> rankBySharpness(const std::vector<cv::Mat> & frames);

/// The codes read in a burst and the frame they were read in.
struct CodeSearch
{
    std::vector<CodeHit> hits;  ///< Every code found in that frame.
    std::size_t chosen = 0;     ///< Its index in the ranking.
};

/**
 * @brief Searches the sharpest frame for the label's code; a label it shows unreadable (a
 *        reflection, a gait sway) may read in the next sharpest, up to @p code_frames in all, and
 *        that frame is then the chosen one.
 * @param[in] detector    The detector.
 * @param[in] ranked      The burst, sharpest first; not empty.
 * @param[in] code_frames The most frames searched.
 * @return The hits and the frame they are from.
 */
[[nodiscard]] CodeSearch searchCodes(
    const MarkerDetector & detector,
    const std::vector<RankedFrame> & ranked,
    std::size_t code_frames);

/// A code with its place in the map and its sidecar entry.
struct PlacedCode
{
    CodeHit hit;
    std::optional<std::array<double, 3>> position_map;  ///< Where depth placed it, map, m.
    nlohmann::json json;                                ///< Its entry in the sidecar's `codes`.
};

/// The colour camera's pinhole, from its camera_info.
struct Pinhole
{
    double fx = 0.0;  ///< Focal length along x, px.
    double fy = 0.0;  ///< Focal length along y, px.
    double cx = 0.0;  ///< Principal point x, px.
    double cy = 0.0;  ///< Principal point y, px.
};

/**
 * @brief Places each code in the map with the camera's depth and writes its sidecar entry.
 * @param[in] hits            The codes found.
 * @param[in] depth_m         The depth aligned to the frame, m; may be empty.
 * @param[in] frame_size      The saved frame's size; depth of another size places nothing.
 * @param[in] pinhole         The colour camera's intrinsics.
 * @param[in] map_from_camera The camera's pose, when known.
 * @param[in] half_px         The depth window round a code's centre, px.
 * @return One entry per code, in order.
 */
[[nodiscard]] std::vector<PlacedCode> placeCodes(
    const std::vector<CodeHit> & hits,
    const cv::Mat & depth_m,
    const cv::Size & frame_size,
    const Pinhole & pinhole,
    const std::optional<tf2::Transform> & map_from_camera,
    int half_px);

/// What a frame's sidecar says besides its codes.
struct SidecarFields
{
    std::string ladder_id;
    std::string camera;
    std::string frame_id;
    std::int32_t stamp_sec = 0;
    std::uint32_t stamp_nanosec = 0;
    std::uint32_t station = 0;
    std::string posture;
    std::string purpose;
    bool log_only = false;
    std::size_t burst_frames = 0;
    double sharpness = 0.0;
    cv::Size size_px;
    Pinhole pinhole;
    std::optional<tf2::Transform> map_from_camera;
};

/**
 * @brief The JSON sidecar of a saved frame.
 * @param[in] fields The frame's facts.
 * @param[in] codes  The codes' entries, a JSON array.
 * @return The sidecar.
 */
[[nodiscard]] nlohmann::json sidecarJson(
    const SidecarFields & fields, const nlohmann::json & codes);

}  // namespace sighthound_inspection
