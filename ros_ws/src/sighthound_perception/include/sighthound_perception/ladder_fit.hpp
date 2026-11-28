/**
 * @file ladder_fit.hpp
 * @brief A ladder's footprint, heading, height and stance from the views of a robot standing
 *        near it: masked depth points per camera, and where each view's mask ends on top.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{

/// A point, m: in the map frame unless a function says otherwise.
struct Point3
{
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
};

/// The fit's thresholds; ladder_localizer.yaml holds the values and how they were tuned.
struct FitParams
{
    double front_band_m = 1.3;           ///< Points further than the view's nearest + this go, m.
    double front_band_percentile = 5.0;  ///< "Nearest": this percentile of the view's ranges.
    double floor_clearance_m = 0.05;     ///< Points this close to the floor are the floor, m.
    double prior_gate_m = 1.3;          ///< Points further than this from the prior centre go, m...
    double prior_gate_pad_m = 0.3;      ///< ...or than the prior box's half diagonal + this, m.
    double low_band_m = 1.2;            ///< The footprint comes from points below this height, m.
    double trim_percent = 1.0;          ///< The box ignores this share of points at each end, %.
    double yaw_step_rad = 0.0349;       ///< The box's heading is searched in these steps, rad.
    std::size_t min_points = 30;        ///< Fewer points: no fit.
    double converged_centre_m = 0.05;   ///< A view moving the centre less than this, m...
    double converged_yaw_rad = 0.0873;  ///< ...the heading less than this, rad...
    double converged_size_ratio = 0.10;  ///< ...and each side by less than this share: converged.
    double converged_min_move_m = 0.5;   ///< Only a view this far from the last one counts, m...
    std::size_t converged_steps = 2;     ///< ...and this many such steps in a row must agree.
    std::size_t unconfirmed_after = 2;   ///< Views without the ladder before it is not confirmed.
    double phantom_max_m = 0.5;          ///< A fit lower and shorter than this is no ladder, m.
    double two_ladders_width_m = 0.9;    ///< Not lying and wider than this: maybe two, m.
};

/**
 * @brief Checks the thresholds once, where they are loaded.
 * @param[in] params The thresholds.
 * @throws std::invalid_argument Naming the first parameter out of its range, and its value.
 */
void validate(const FitParams & params);

/// Bits of LadderFit::flags(), with the values of sighthound_msgs/Ladder's FLAG_* constants.
inline constexpr std::uint8_t kFlagNotConfirmed = 1;  ///< No mask from close by, or too small.
inline constexpr std::uint8_t kFlagPossiblyTwo = 2;   ///< Not lying, wider than one ladder.

/// What canopy's map says about a ladder before the robot looks at it from close by.
struct Prior
{
    std::array<double, 2> centre{};  ///< The box's centre, map, m.
    double half_diagonal_m = 0.0;    ///< Half the box's floor diagonal, m (0 when unknown).
    double floor_z = 0.0;            ///< The floor's height under the ladder, map, m.
};

/// One camera's points of the ladder in one view, and where the camera was.
struct SensorPoints
{
    Point3 origin;                                 ///< The camera's centre, map, m.
    std::vector<Point3> points;                    ///< Depth inside the ladder's mask, map, m.
    Point3 axis{.x = 0.0F, .y = 0.0F, .z = 1.0F};  ///< Its optical axis, map (unit length).
    double half_fov_rad = std::numbers::pi;        ///< Half its narrower field of view, rad.
    double range_m = 1e9;                          ///< The farthest depth it takes points from, m.
};

/// What a camera that added points could see: the shape match counts only the surface in it.
struct ViewCone
{
    Point3 origin;                                 ///< The camera's centre, map, m.
    Point3 axis{.x = 0.0F, .y = 0.0F, .z = 1.0F};  ///< Its optical axis, map (unit length).
    double half_fov_rad = std::numbers::pi;        ///< Half its narrower field of view, rad.
    double range_m = 1e9;                          ///< The farthest depth it takes, m.
};

/// Where one view's ladder mask ends on top: the ray through its topmost pixel, in the map.
struct MaskTop
{
    Point3 origin;              ///< The camera's centre, m.
    Point3 direction;           ///< The ray's direction (need not be unit length).
    bool cut_by_frame = false;  ///< The mask touches the image's top edge: the top is not seen.
};

/// A rotated rectangle on the floor: the ladder's footprint.
struct Footprint
{
    double x = 0.0;       ///< Centre, map, m.
    double y = 0.0;       ///< Centre, map, m.
    double length = 0.0;  ///< Long side, m.
    double width = 0.0;   ///< Short side, m.
    double yaw = 0.0;     ///< Heading of the long side, rad, in (-pi, pi].
};

/// What the views so far say about the ladder.
struct LadderEstimate
{
    Footprint footprint;
    double floor_z = 0.0;               ///< The floor under it, map, m.
    double height_m = 0.0;              ///< From the mask tops, else from the points, m.
    bool height_is_lower_bound = true;  ///< No view saw the top: the height is a minimum.
    StanceResult stance;                ///< The shape rule on footprint and height.
    std::size_t views = 0;              ///< Views that added points.
    std::size_t points = 0;             ///< Points behind the fit.
    bool converged = false;             ///< The last view left the fit (nearly) unchanged.
};

/**
 * @brief Keeps a view's points within its front depth band: what lies behind the ladder and was
 *        seen through it (walls, floor far behind) leaves. Points with a NaN or infinite
 *        coordinate leave too.
 * @param[in] points The view's points, m.
 * @param[in] origin The sensor's centre, in the points' frame, m.
 * @param[in] params The band.
 * @return The finite points no further from @p origin than the band's nearest range plus its
 *         depth.
 */
[[nodiscard]] std::vector<Point3> frontBand(
    std::span<const Point3> points, const Point3 & origin, const FitParams & params);

/**
 * @brief The smallest rectangle over heading whose sides are the points' trimmed extents.
 * @param[in] xy     Points' floor coordinates, m.
 * @param[in] params The trim and the heading step.
 * @return The footprint, or none for fewer than @p params.min_points points.
 */
[[nodiscard]] std::optional<Footprint> trimmedFootprint(
    std::span<const std::array<double, 2>> xy, const FitParams & params);

/**
 * @brief A footprint stretched along its long side to cover another box's reach along that side.
 * @details For the keepout of a ladder whose fit has not converged: the first views may miss a
 *          long lying ladder's ends, never its sides, so the footprint keeps its width and heading
 *          and takes the other box's extent along its length.
 *
 * @param[in] fit   The footprint to stretch.
 * @param[in] other The other box (the world model's, of any heading).
 * @return The footprint, longer at either end where @p other reaches further along its long side.
 */
[[nodiscard]] Footprint stretchAlong(const Footprint & fit, const Footprint & other);

/**
 * @brief The top over the footprint centre: each view's mask-top ray at its closest approach to
 *        the vertical line above the centre, the highest of those not cut by the frame.
 * @param[in] tops    The views' mask tops.
 * @param[in] centre  The footprint centre, map, m.
 * @param[in] floor_z The floor's height, map, m.
 * @return The height of the top above the floor, m, or none when every top is cut or missing.
 */
[[nodiscard]] std::optional<double> topAboveFloor(
    std::span<const MaskTop> tops, const std::array<double, 2> & centre, double floor_z);

/**
 * @class LadderFit
 * @brief Accumulates the views of one ladder and fits it after each.
 * @details Each view's points pass their camera's front band; the fit drops the floor, gates the
 *          points round the prior, fits the trimmed footprint on the points below the low band,
 *          takes the height from the mask tops (else from the points, flagged a lower bound),
 *          classifies the stance once enough views added points, and calls the fit converged when
 *          the last view changed it little.
 */
class LadderFit
{
public:
    /**
     * @brief Starts a fit for one ladder.
     * @param[in] prior  canopy's box for it, and the floor under it.
     * @param[in] params The thresholds (checked with validate()).
     * @param[in] stance The stance rule; its min_observations counts views here.
     */
    LadderFit(const Prior & prior, const FitParams & params, const StanceRule & stance);

    /**
     * @brief Of several candidate masks of one camera, the one that is this ladder.
     * @param[in] candidates Each candidate mask's points and the camera's centre, map, m.
     * @return The candidate whose front-band points' median lies nearest the fit's centre (the
     *         prior's before the first fit) and within the gate; none when no candidate does.
     */
    [[nodiscard]] std::optional<std::size_t> pick(std::span<const SensorPoints> candidates) const;

    /**
     * @brief Adds one view and refits.
     * @param[in] cameras The view's points per camera (each camera's mask of this ladder).
     * @param[in] tops    The view's mask tops, from the cameras that give the height.
     * @return The estimate after this view, or none while there are too few points; a view that
     *         adds no points leaves the last estimate as it was, and one taken from where the last
     *         was (another posture at one station) leaves its convergence as it was.
     */
    std::optional<LadderEstimate> addView(
        std::span<const SensorPoints> cameras, std::span<const MaskTop> tops);

    /// The last estimate, if any.
    [[nodiscard]] const std::optional<LadderEstimate> & estimate() const
    {
        return last_;
    }

    /// Points behind the fit so far, after the filters.
    [[nodiscard]] std::size_t points() const
    {
        return points_.size();
    }

    /// The points behind the fit so far, after the filters, map, m.
    [[nodiscard]] std::span<const Point3> cloud() const
    {
        return points_;
    }

    /// The views of the cameras that added points.
    [[nodiscard]] std::span<const ViewCone> views() const
    {
        return cones_;
    }

    /// Views added so far, with points or without.
    [[nodiscard]] std::size_t attempts() const
    {
        return attempts_;
    }

    /// The fit's doubts about the ladder: kFlagNotConfirmed and kFlagPossiblyTwo bits, 0 for none.
    [[nodiscard]] std::uint8_t flags() const;

    /// The prior the fit started from.
    [[nodiscard]] const Prior & prior() const
    {
        return prior_;
    }

private:
    Prior prior_;
    double gate_m_;  // Radius round the prior centre that keeps points, m.
    FitParams params_;
    StanceRule stance_;
    std::vector<Point3> points_;
    std::vector<ViewCone> cones_;
    std::vector<MaskTop> tops_;
    std::size_t views_ = 0;
    std::size_t attempts_ = 0;
    std::optional<LadderEstimate> last_;
    std::optional<std::array<double, 2>> last_station_;  // Where the views were taken from, m.
    std::size_t steady_ = 0;  // Steps from one station to the next that changed the fit little.
};

}  // namespace sighthound_perception
