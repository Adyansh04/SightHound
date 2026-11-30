/**
 * @file image_index.hpp
 * @brief A ladder's image index: every saved frame with the side it shows, the ladder's box in it
 *        and the share of each height band in view, from geometry, for the review to read.
 */

#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <opencv2/core/matx.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace sighthound_inspection
{

/// A view of a ladder no station served, and why (sighthound_msgs/ViewGap).
struct ViewGap
{
    std::string side;          ///< "front", "left", "back" or "right".
    bool top_in_view = false;  ///< The top view from further back, not a near one.
    std::string reason;        ///< "no way in", "blocked" or "taken".

    bool operator==(const ViewGap &) const = default;
};

/// The asset library's model a ladder's points match by shape, as the localizer named it.
struct MatchedModel
{
    std::string name;
    double error_m = 0.0;                ///< Points to its surface, mean, m.
    double margin_m = 0.0;               ///< The next model's lead, m.
    std::array<double, 3> position_m{};  ///< Its frame's origin, map, m.
    std::array<double, 4> orientation_xyzw{0.0, 0.0, 0.0, 1.0};  ///< Its frame in the map.
};

/// A ladder's box in the map, as /ladders gives it.
struct LadderBox
{
    std::array<double, 3> centre_m{};   ///< The footprint's centre, z at mid-height, map, m.
    double yaw_rad = 0.0;               ///< The heading of its long side (length), map, rad.
    std::array<double, 3> size_m{};     ///< Length, width and height, m.
    std::vector<std::string> flags;     ///< Words the review's rules read (`lying`, ...).
    std::vector<ViewGap> gaps;          ///< The views no station served.
    std::optional<MatchedModel> model;  ///< The matched model, none while the localizer names none.
};

/// What a /ladders entry says that the review turns into flags.
struct FlagInputs
{
    bool lying = false;                  ///< The stance is lying.
    bool not_confirmed = false;          ///< The local not-confirmed flag.
    bool possibly_two = false;           ///< The local possibly-two flag.
    bool converged = true;               ///< The fit converged.
    bool height_is_lower_bound = false;  ///< The height is only a lower bound.
    bool one_viewpoint = false;          ///< Every station was at one spot.
};

/**
 * @brief The words the review's rules read, from a ladder's state.
 * @param[in] inputs The state.
 * @return The flags, in the fixed order `lying`, `not_confirmed`, `possibly_two`,
 *         `fit_not_converged`, `height_lower_bound`, `one_viewpoint`.
 */
[[nodiscard]] std::vector<std::string> flagsOf(const FlagInputs & inputs);

/**
 * @brief The views no station served, as the image index and the found list write them.
 * @param[in] gaps The views.
 * @return One object per view: `side`, `top_in_view`, `reason`.
 */
[[nodiscard]] nlohmann::json gapsJson(const std::vector<ViewGap> & gaps);

/**
 * @brief Whether an image index written with one state of a ladder no longer matches its newest
 *        state: the projected boxes and bands are stale, the matched model changed, or a flag or
 *        a view gap the review reads was added, dropped or changed.
 * @param[in] before The ladder as the index was written with it.
 * @param[in] after  The newest.
 * @param[in] max_m  The largest centre shift or size change still current, m.
 * @param[in] max_rad The largest turn of the long side still current, rad (a half turn is none:
 *                    the box looks the same).
 * @return True when any of them is exceeded or differs.
 */
[[nodiscard]] bool indexStale(
    const LadderBox & before, const LadderBox & after, double max_m, double max_rad);

/// How the index cuts the height bands, which frames and codes it keeps, and its overview.
struct IndexRule
{
    double bottom_m = 0.4;        ///< The bottom band, up from the box's floor, m.
    double top_m = 0.4;           ///< The top band, down from the box's top, m.
    double min_box_share = 0.05;  ///< Frames whose box covers less of the image are left out.
    double near_plane_m = 0.05;   ///< A box is cut where it comes closer to the camera, m.
    /// A code placed further than this outside the ladder's box belongs to another object, m.
    double code_box_margin_m = 0.5;
    /// A code with no position is kept when its centre lies inside the frame's box grown by this
    /// share of its size.
    double code_px_margin = 0.15;
    std::string overview_camera = "front_optical";  ///< The camera whose frame is the overview.
};

/// A side of a ladder against the heading of its long side, as the stations name them.
enum class Side : std::uint8_t
{
    kFront = 0,  ///< Within 45 deg of the heading.
    kLeft = 1,   ///< A quarter turn anticlockwise of it.
    kBack = 2,   ///< Opposite it.
    kRight = 3,  ///< A quarter turn clockwise of it.
};

/// Pinhole intrinsics, px.
struct Intrinsics
{
    double fx = 0.0;  ///< Focal length along x, px.
    double fy = 0.0;  ///< Focal length along y, px.
    double cx = 0.0;  ///< Principal point x, px.
    double cy = 0.0;  ///< Principal point y, px.
    int width = 0;    ///< Image width, px.
    int height = 0;   ///< Image height, px.
};

/**
 * @brief The name the index uses for a side.
 * @param[in] side The side.
 * @return "front", "left", "back" or "right".
 */
[[nodiscard]] std::string_view nameOf(Side side);

/**
 * @brief The side of a ladder a camera at a point looks at.
 * @param[in] ladder The ladder.
 * @param[in] x_m    The camera's x, map, m.
 * @param[in] y_m    The camera's y, map, m.
 * @return The side whose 90 deg sector round the ladder's centre holds the point.
 */
[[nodiscard]] Side sideOf(const LadderBox & ladder, double x_m, double y_m);

/**
 * @brief The pixel box of the ladder's box between two heights, unclipped to the image. The part
 *        of the box nearer than the near plane is cut off, not projected.
 * @param[in] ladder          The ladder.
 * @param[in] z0_m            The slice's bottom, map, m.
 * @param[in] z1_m            The slice's top, map, m.
 * @param[in] k               The camera's intrinsics.
 * @param[in] camera_from_map The map in the camera's optical frame (z forward).
 * @param[in] near_plane_m    The distance in front of the camera the box is cut at, m.
 * @return u0, v0, u1, v1 in px; none when no part of the box lies beyond the near plane.
 */
[[nodiscard]] std::optional<std::array<double, 4>> projectedBox(
    const LadderBox & ladder,
    double z0_m,
    double z1_m,
    const Intrinsics & k,
    const cv::Matx44d & camera_from_map,
    double near_plane_m);

/**
 * @brief The image index of one ladder, from the sidecars in its evidence folder.
 * @details Frames without intrinsics or a camera pose, and frames whose box covers less than
 *          IndexRule::min_box_share of the image, are left out. The frame of
 *          IndexRule::overview_camera showing most of the ladder is the overview. A code is
 *          listed unless it lies outside the ladder (IndexRule::code_box_margin_m by its map
 *          position, else IndexRule::code_px_margin by its pixels in the frame's box); the
 *          sidecar keeps it.
 * @param[in] folder    The ladder's folder, `<run>/evidence/<ladder>`.
 * @param[in] ladder_id The ladder's id ("L3").
 * @param[in] ladder    Its box and flags.
 * @param[in] rule      The bands and the share a frame needs.
 * @return The index, in the format NervROS's review reads. A sidecar that is not valid JSON is
 *         skipped.
 */
[[nodiscard]] nlohmann::json imageIndex(
    const std::filesystem::path & folder,
    const std::string & ladder_id,
    const LadderBox & ladder,
    const IndexRule & rule);

/**
 * @brief Writes `<folder>/index.json`, replacing any earlier one in a single rename.
 * @param[in] folder The ladder's folder.
 * @param[in] index  The index.
 * @throws std::runtime_error When it cannot be written.
 */
void writeImageIndex(const std::filesystem::path & folder, const nlohmann::json & index);

}  // namespace sighthound_inspection
