/**
 * @file markers.hpp
 * @brief The machine-readable codes of inspection labels in a camera frame: AprilTag 36h11,
 *        ArUco 6x6 and QR, each with how well it is seen (pixels per cell, skew, sharpness).
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <opencv2/core.hpp>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace sighthound_inspection
{

/// The code families a label may carry.
enum class CodeType : std::uint8_t
{
    kAprilTag = 0,  ///< AprilTag 36h11: its id indexes the ladder list.
    kAruco = 1,     ///< ArUco DICT_6X6_250: likewise.
    kQr = 2,        ///< QR: the ladder id and the next inspection date as text.
};

/// The name a code family goes by in logs and evidence ("apriltag", "aruco", "qr").
[[nodiscard]] std::string_view nameOf(CodeType type);

/// What to search for and what makes a code well enough seen to read.
struct MarkerSearch
{
    bool apriltag = true;                   ///< Search for AprilTag 36h11.
    bool aruco = true;                      ///< Search for ArUco 6x6.
    bool qr = true;                         ///< Search for QR codes.
    double min_px_per_cell_apriltag = 3.0;  ///< AprilTags decode from this many px a cell.
    double min_px_per_cell_aruco = 2.3;     ///< ArUco tags from this many.
    double min_px_per_module_qr = 3.0;      ///< QR codes from this many px a module.
    int qr_modules = 29;                    ///< Modules across the labels' QR codes (version 3).
    double max_skew_deg = 40.0;  ///< Codes turned further from the camera are unreliable.
};

/// One code found in a frame.
struct CodeHit
{
    CodeType type = CodeType::kAprilTag;
    int id = -1;                           ///< The tag's id; -1 for a QR code.
    std::string payload;                   ///< A QR code's text when it decoded, else empty.
    std::array<cv::Point2f, 4> corners{};  ///< The code's outer corners in the image, px.
    double shortest_side_px = 0.0;         ///< The quad's shortest side, px.
    double px_per_cell = 0.0;              ///< Shortest side over the cells across the code.
    double skew_deg = 0.0;                 ///< Off facing the camera, from the side ratios.
    double sharpness = 0.0;                ///< Variance of the Laplacian inside the quad.
    bool readable = false;                 ///< Enough px per cell and little enough skew.
};

/**
 * @class MarkerDetector
 * @brief Finds the label codes in a frame.
 */
class MarkerDetector
{
public:
    /**
     * @brief Sets up the detectors.
     * @param[in] search What to search for and the limits for a readable code.
     * @throws std::invalid_argument When a limit is not positive or the skew not in (0, 90) deg.
     */
    explicit MarkerDetector(const MarkerSearch & search);

    /**
     * @brief The codes in a frame.
     * @param[in] image An 8-bit grey or 3-channel colour frame.
     * @return Every code found, its quality measured; empty for an empty or other frame.
     */
    [[nodiscard]] std::vector<CodeHit> detect(const cv::Mat & image) const;

private:
    MarkerSearch search_;
};

/**
 * @brief How sharp a region of a grey frame is: the variance of its Laplacian.
 * @param[in] grey    An 8-bit grey frame.
 * @param[in] polygon The region's corners, px; the whole frame when empty.
 * @return The variance, grey levels squared; 0 for an empty region.
 */
[[nodiscard]] double sharpness(const cv::Mat & grey, std::span<const cv::Point2f> polygon);

/**
 * @brief The best of several hits for reading the label: the largest shortest side among the
 *        readable ones.
 * @param[in] hits The hits, from one frame or many.
 * @return Its index, or none when no hit is readable.
 */
[[nodiscard]] std::optional<std::size_t> bestHit(std::span<const CodeHit> hits);

}  // namespace sighthound_inspection
