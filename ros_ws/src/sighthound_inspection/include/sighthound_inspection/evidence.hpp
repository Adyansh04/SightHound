/**
 * @file evidence.hpp
 * @brief Where a run's evidence frames are kept and how they are named, and where a pixel with
 *        depth lies in front of its camera.
 */

#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace sighthound_inspection
{

/**
 * @brief Whether a ladder id is safe as a directory name: letters, digits, '_' and '-' only.
 * @param[in] id The id, such as "L3".
 * @return False for an empty id or any other character.
 */
[[nodiscard]] bool safeId(std::string_view id);

/**
 * @brief Writes a file so a reader sees the old content or the new, never half: to
 *        `<path>.partial`, then renamed over @p path.
 * @param[in] path  The file.
 * @param[in] bytes Its content.
 * @return Why it could not be written; none when it was.
 */
[[nodiscard]] std::optional<std::string> writeFileAtomically(
    const std::filesystem::path & path, std::span<const char> bytes);

/**
 * @class EvidenceStore
 * @brief Saves evidence frames as <root>/<ladder>/<nnn>.jpg with a JSON sidecar <nnn>.json (written last, each file in one rename), under
 *        the id "<ladder>-<nnn>", numbered on from the frames a ladder already has.
 */
class EvidenceStore
{
public:
    /**
     * @brief Opens a run's evidence directory, creating it when missing.
     * @param[in] root The directory.
     * @throws std::filesystem::filesystem_error When it cannot be created.
     */
    explicit EvidenceStore(std::filesystem::path root);

    /**
     * @brief Saves one frame, its sidecar and, when given, its depth as <nnn>.depth.png.
     * @param[in] ladder_id The ladder, a safe id.
     * @param[in] jpeg      The encoded frame.
     * @param[in] sidecar   What to say about it; its "id" is set to the evidence id, and "depth"
     *                      and "depth_scale" (0.001 m a unit) when a depth image is saved.
     * @param[in] depth_png The aligned depth, a 16-bit PNG in millimetres; empty for none.
     * @return The evidence id, such as "L3-007".
     * @throws std::invalid_argument For an unsafe ladder id.
     * @throws std::runtime_error When a file cannot be written.
     */
    std::string save(
        const std::string & ladder_id,
        std::span<const std::uint8_t> jpeg,
        nlohmann::json sidecar,
        std::span<const std::uint8_t> depth_png = {});

    /// The run's evidence directory.
    [[nodiscard]] const std::filesystem::path & root() const
    {
        return root_;
    }

private:
    std::filesystem::path root_;
    std::map<std::string, int> next_;  // The next number per ladder.
};

/**
 * @brief The point in front of a camera seen at a pixel: the median depth round it, back-projected.
 * @param[in] depth_m    CV_32FC1 depth along the optical axis, m; 0 or NaN where none.
 * @param[in] fx         Focal length along x, px.
 * @param[in] fy         Focal length along y, px.
 * @param[in] cx         Principal point x, px.
 * @param[in] cy         Principal point y, px.
 * @param[in] pixel      The pixel.
 * @param[in] half_px    The window round it is this far either side, px.
 * @return The point in the optical frame (z forward), m; none when the window holds no depth.
 */
[[nodiscard]] std::optional<std::array<double, 3>> pointAt(
    const cv::Mat & depth_m,
    double fx,
    double fy,
    double cx,
    double cy,
    cv::Point2f pixel,
    int half_px);

}  // namespace sighthound_inspection
