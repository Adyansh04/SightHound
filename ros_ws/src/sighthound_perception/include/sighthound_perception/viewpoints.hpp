/**
 * @file viewpoints.hpp
 * @brief Where to stand to inspect a ladder: candidate stations round its footprint, whether the
 *        costmap leaves one free with a clear view, and the stations a stance needs.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "sighthound_perception/cost_grid.hpp"
#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/geometry.hpp"
#include "sighthound_perception/ladder_index.hpp"
#include "sighthound_perception/reach.hpp"
#include "sighthound_perception/stance.hpp"
#include "sighthound_perception/station.hpp"

namespace sighthound_perception
{

/// How far from a ladder the stations are.
struct ViewpointRule
{
    double near_gap_m = 0.8;   ///< Camera to the footprint's edge, for feet, rungs and labels, m.
    double outer_gap_m = 1.2;  ///< A second ring for the near views, where the first is blocked, m.
    StandoffRule top;          ///< The camera and limits that put the top in the look-up view.
};

/// Where to stand for a close, square view of a ladder's label.
struct LabelRule
{
    double gap_m = 0.5;           ///< The camera to the label's face, m; 0 for no label view.
    double camera_ahead_m = 0.4;  ///< The camera ahead of the trunk's centre, m.
    double step_m = 0.15;         ///< Where blocked, this much further back...
    double swing_rad = 0.35;      ///< ...after this far round the label either way, rad.
    /// A label lower than this, m above the floor, is looked at nose down (a fallen ladder's or a
    /// low step's), else level and nose up.
    double look_down_below_m = 0.55;
};

/// How many stations a ladder gets at least, when its views' windows find too few.
struct FillRule
{
    std::size_t fill_to = 3;   ///< Fill up to this many stations; 0 adds none.
    double spacing_m = 0.45;   ///< Between camera positions preferred, not required, m.
    double heading_rad = 0.3;  ///< A lone spot's extra views turn this far either side, rad.
};

/**
 * @brief The 24 candidates: 8 bearings 45 deg apart from the footprint's long side, each at the
 *        near gap, at the top-in-view standoff and at the outer gap (a near view from further
 *        back), facing the footprint's centre.
 * @param[in] footprint The ladder's footprint.
 * @param[in] top_m     Its top above the floor, m.
 * @param[in] rule      The gaps.
 * @return Near candidates, then top-in-view, then outer, each list from bearing 0 (along the long
 *         side) round by +45 deg; no postures yet.
 */
[[nodiscard]] std::vector<Station> candidateStations(
    const Footprint & footprint, double top_m, const ViewpointRule & rule);

/**
 * @brief Candidate stations for a close view of a ladder's label: the camera `gap_m` in front of
 *        its face, then swung round the label either way, then the same `step_m` further back;
 *        each facing the label, looking level, then nose up.
 * @param[in] footprint The ladder's footprint (for the bearing and where along it the label is).
 * @param[in] label     The label's centre, map, m.
 * @param[in] normal    Its face's outward normal, map.
 * @param[in] rule      The gaps.
 * @return The candidates in that order, each `label` and serving kLabelTarget; none when the
 *         face looks more up or down than sideways, or the rule's gap is 0.
 */
[[nodiscard]] std::vector<Station> labelStations(
    const Footprint & footprint,
    const std::array<double, 3> & label,
    const std::array<double, 3> & normal,
    const LabelRule & rule);

/**
 * @brief The stations a stance needs, of the free candidates, with their postures.
 * @details Upright or unknown: the near stations nearest 0, 90, 180 and -90 deg (postures
 *          neutral, look down, look up) and the top-in-view one nearest 0 deg (look up), in the order
 *          front, side, top, back, other side. Lying: the near stations nearest +90 and -90 deg,
 *          along its long sides (neutral, look down), then its two ends (neutral, look down). A
 *          target takes the free candidate nearest its bearing, within 45 deg, that no other target
 *          took: one whose sight line passes no wall close by (Station::near_clear) first, then one
 *          where the robot can turn (Station::turns); at one bearing the near ring before the
 *          outer one.
 * @param[in] free          The free candidates.
 * @param[in] stance        The ladder's stance.
 * @param[in] max_stations  At most this many, the first in the order above.
 * @return The stations, in the order above; fewer than the stance needs when too few are free.
 */
[[nodiscard]] std::vector<Station> chooseStations(
    std::span<const Station> free, Stance stance, std::size_t max_stations);

/**
 * @brief More stations where chooseStations() found fewer than FillRule::fill_to (a ladder in a
 *        corner): its missing views, in order, each take the free candidate farthest from every
 *        station so far, whatever its bearing; then, when one spot is all there is, that spot at
 *        headings FillRule::heading_rad either side.
 * @details A candidate at least FillRule::spacing_m from every station goes first, then one whose
 *          sight line passes no wall close by, then one where the robot can turn, then the
 *          farthest. The views missedTargets() names stay missing: a station added here does not
 *          see the side it stands in for.
 * @param[in] free          The free candidates.
 * @param[in] chosen        What chooseStations() returned.
 * @param[in] stance        The ladder's stance.
 * @param[in] max_stations  The most stations asked for.
 * @param[in] rule          How many, how far apart, how far to turn.
 * @return The new stations (a lone spot's are copies turned either side), each with every
 *         posture its stance looks in and the missing view it stands in for.
 */
[[nodiscard]] std::vector<Station> fillStations(
    std::span<const Station> free,
    std::span<const Station> chosen,
    Stance stance,
    std::size_t max_stations,
    const FillRule & rule);

/**
 * @brief Second choices for the views chooseStations() found a station for: per view, the
 *        nearest free candidate within 45 deg of it that no station and no earlier view's
 *        alternate took (ranked as chooseStations() ranks), with the view's postures and its
 *        target.
 * @param[in] free   The free candidates.
 * @param[in] chosen What chooseStations() returned.
 * @param[in] stance The ladder's stance.
 * @return The alternates, marked so, in the views' order; none for a view without a station.
 */
[[nodiscard]] std::vector<Station> alternateStations(
    std::span<const Station> free, std::span<const Station> chosen, Stance stance);

/**
 * @brief Stations along a lying ladder's long sides, so its whole length is seen: each side
 *        station copied every @p step_m along the ladder, facing it square, while the view's
 *        centre stays on the ladder.
 * @param[in] sides     The stations chosen for a lying ladder (chooseStations()); its end
 *                      stations, within 45 deg of the long side, are not copied.
 * @param[in] footprint The ladder's footprint.
 * @param[in] step_m    Between stations along it, m; 0 or less gives none.
 * @return The new stations, each a view of its own numbered after the highest of @p sides,
 *         nearest the centre first; not checked against the costmap.
 */
[[nodiscard]] std::vector<Station> alongLength(
    std::span<const Station> sides, const Footprint & footprint, double step_m);

/**
 * @brief A view chooseStations() wanted and found no free station for.
 */
struct MissedTarget
{
    /// Round the ladder from its front, rad.
    double bearing_rad = 0.0;
    /// The view of the top from further back.
    bool top_in_view = false;
};

/// Why a candidate station was left out.
enum class Drop : std::uint8_t
{
    kFree = 0,  ///< Not left out.
    kSpot = 1,  ///< The robot cannot stand there (freeFootprint()).
    kView = 2,  ///< Its view of the ladder is blocked (viewClear()).
    kWay = 3,   ///< The robot cannot walk there (reachFrom()).
};

/// Why no station serves a view.
enum class Miss : std::uint8_t
{
    kBlocked = 0,  ///< Nowhere in its window to stand with a clear view.
    kNoWayIn = 1,  ///< A spot to stand and see from, which the robot cannot walk to.
    kTaken = 2,    ///< Its free spots serve other views.
};

/**
 * @brief Why each view of @p missed has no station, from the candidates in its window (within
 *        45 deg of its bearing, of its kind: top-in-view or not): one the robot cannot walk to
 *        makes it Miss::kNoWayIn; else a free one, which another view took, Miss::kTaken; else
 *        Miss::kBlocked.
 * @param[in] missed     What missedTargets() returned.
 * @param[in] candidates The candidates.
 * @param[in] drops      Per candidate, in its order, why it was left out.
 * @return One reason per view of @p missed, in its order.
 */
[[nodiscard]] std::vector<Miss> whyMissed(
    std::span<const MissedTarget> missed,
    std::span<const Station> candidates,
    std::span<const Drop> drops);

/**
 * @brief The side of a ladder a view from a bearing shows, as the image index names it.
 * @param[in] bearing_rad From the ladder's long axis, rad.
 * @return "front" within 45 deg of it, "back" from 135 deg, else "left" at positive bearings and
 *         "right" at negative ones.
 */
[[nodiscard]] std::string_view sideOf(double bearing_rad);

/**
 * @brief A reason's words.
 * @param[in] miss The reason.
 * @return "blocked", "no way in" or "taken".
 */
[[nodiscard]] std::string_view nameOf(Miss miss);

/**
 * @brief The views of @p stance that @p chosen leaves without a station, up to @p max_stations
 *        wanted, in chooseStations()'s order.
 * @param[in] chosen        What chooseStations() returned.
 * @param[in] stance        The ladder's stance.
 * @param[in] max_stations  The most stations asked for.
 */
[[nodiscard]] std::vector<MissedTarget> missedTargets(
    std::span<const Station> chosen, Stance stance, std::size_t max_stations);

/**
 * @brief Orders stations for one walk round the ladder: the one the robot walks to first, then on
 *        round in the direction whose next station is nearer.
 * @details The first is the one with the shortest walk (Station::walk_m) when every station has
 *          one, else the nearest in a straight line.
 * @param[in] stations The stations.
 * @param[in] centre   The ladder's centre, map, m.
 * @param[in] robot    The robot's position, map, m.
 * @return The stations in walking order.
 */
[[nodiscard]] std::vector<Station> walkingOrder(
    std::vector<Station> stations,
    const std::array<double, 2> & centre,
    const std::array<double, 2> & robot);

/**
 * @brief How many views a stance needs: the most stations a ladder of that stance is given.
 * @param[in] stance The ladder's stance.
 * @return Five for an upright or unknown ladder, four for a lying one.
 */
[[nodiscard]] std::size_t viewCount(Stance stance);

/**
 * @brief The adapter's preset for a posture.
 * @param[in] posture The posture.
 * @return "neutral", "look_up" or "look_down".
 */
[[nodiscard]] const char * presetOf(Posture posture);

}  // namespace sighthound_perception
