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

#include "sighthound_perception/ladder_fit.hpp"
#include "sighthound_perception/ladder_index.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{

/// The body postures a station's views are taken in, as the adapter's presets name them.
enum class Posture : std::uint8_t
{
    kNeutral = 0,   ///< "neutral": level, standing height.
    kLookUp = 1,    ///< "look_up": nose up, for the top.
    kLookDown = 2,  ///< "look_down": nose down, for the feet and a lying ladder.
};

/// How far from a ladder the stations are.
struct ViewpointRule
{
    double near_gap_m = 0.8;   ///< Camera to the footprint's edge, for feet, rungs and labels, m.
    double outer_gap_m = 1.2;  ///< A second ring for the near views, where the first is blocked, m.
    StandoffRule top;          ///< The camera and limits that put the top in the look-up view.
};

/// A place to stand and look at a ladder from, and the postures to look in.
struct Station
{
    double x = 0.0;                 ///< The trunk's centre, map, m.
    double y = 0.0;                 ///< The trunk's centre, map, m.
    double yaw = 0.0;               ///< Facing the ladder's centre, rad.
    double bearing = 0.0;           ///< From the centre, against the long side, rad, (-pi, pi].
    bool top_in_view = false;       ///< Far enough back for the top (else a near station).
    std::vector<Posture> postures;  ///< The views to take there, in order.
    std::uint8_t target = 0;        ///< The view it serves, from 0 (chooseStations()' order).
    bool alternate = false;         ///< A second choice for its view (alternateStations()).
    double along_m = 0.0;           ///< Where along the long side it looks, from the centre, m.
    bool turns = true;              ///< The robot can turn on the spot there (roomToTurn()).
    bool near_clear = true;         ///< Its sight line passes no wall close by (nearClear()).
    double walk_m = -1.0;        ///< The walk to it from the robot (reachFrom()), m; < 0 unknown.
    bool fill = false;           ///< Added where too few were free (fillStations()).
    bool one_viewpoint = false;  ///< A lone free spot's view at another heading.
    bool label = false;          ///< A close view of the ladder's label (labelStations()).
};

/// The view number a label's station serves: none of a stance's views.
inline constexpr std::uint8_t kLabelTarget = 255;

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

/// A costmap as nav_msgs/OccupancyGrid holds it: row-major cells, 0 to 100, -1 unknown.
struct CostGrid
{
    double origin_x = 0.0;              ///< The first cell's corner, map, m.
    double origin_y = 0.0;              ///< The first cell's corner, map, m.
    double resolution_m = 0.05;         ///< A cell's side, m.
    int width = 0;                      ///< Cells along x.
    int height = 0;                     ///< Cells along y.
    std::span<const std::int8_t> data;  ///< width x height cells, row-major from origin.
};

/// Where the robot can walk from where it stands: the walk to each cell of a costmap.
struct Reach
{
    double origin_x = 0.0;       ///< The first cell's corner, map, m.
    double origin_y = 0.0;       ///< The first cell's corner, map, m.
    double resolution_m = 0.05;  ///< A cell's side, m.
    int width = 0;               ///< Cells along x.
    int height = 0;              ///< Cells along y.
    std::vector<float> walk_m;   ///< Per cell, row-major, the walk there, m; < 0 out of reach.

    /**
     * @brief The shortest walk to a cell within @p tolerance_m of a point.
     * @param[in] x           The point, map, m.
     * @param[in] y           The point, map, m.
     * @param[in] tolerance_m Cells this close count, m; 0 is the point's own cell.
     * @return The walk, m; negative when the robot cannot get there or the point is off the map.
     */
    [[nodiscard]] double to(double x, double y, double tolerance_m) const;
};

/**
 * @brief The walk from the robot to every cell it can get to, as the global planner sees the
 *        costmap: the shortest 8-connected path over cells of at most @p max_cost.
 * @details Every cell within @p start_radius_m of the robot that holds no obstacle starts a walk,
 *          whatever its cost, as the planner starts from where the robot stands: backed against a
 *          wall, the robot is inside the wall's inflation.
 * @param[in] grid            The costmap.
 * @param[in] robot           Where the robot stands, map, m.
 * @param[in] max_cost        The highest cost the robot's centre may cross, 0 to 100 (99 is the
 *                            costmap's inscribed cost, which Nav2's planner does not cross).
 * @param[in] unknown_is_free An unknown cell can be crossed (Nav2's planner with allow_unknown).
 * @param[in] start_radius_m  The cells round the robot a walk starts from, m.
 * @return The walks; every cell out of reach when the robot is off the map.
 */
[[nodiscard]] Reach reachFrom(
    const CostGrid & grid,
    const std::array<double, 2> & robot,
    int max_cost,
    bool unknown_is_free,
    double start_radius_m);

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
 * @brief Whether the robot can stand at a station: no cell under its footprint, a rectangle along
 *        the station's heading, above a cost.
 * @param[in] grid            The costmap.
 * @param[in] station         The station.
 * @param[in] length_m        The footprint along the heading, padding included, m.
 * @param[in] width_m         The footprint across it, padding included, m.
 * @param[in] max_cost        The highest cost allowed, 0 to 100 (100 is lethal).
 * @param[in] unknown_is_free An unknown cell passes (as Nav2's planner with allow_unknown).
 * @return False when a cell is too costly, unknown (unless allowed) or off the map.
 */
[[nodiscard]] bool freeFootprint(
    const CostGrid & grid,
    const Station & station,
    double length_m,
    double width_m,
    int max_cost,
    bool unknown_is_free);

/**
 * @brief Whether the robot can turn on the spot at a station to any heading: freeFootprint() at
 *        every 30 deg of a half turn, after which the rectangle repeats.
 * @details Nav2's spin and its controllers refuse a turn whose footprint touches an obstacle, and
 *          a walk may end at a station with any heading. Between those headings the corners' arcs
 *          bulge 0.02 m past the rectangles, inside a padding of 0.05 m each side.
 * @param[in] grid            The costmap.
 * @param[in] station         The station.
 * @param[in] length_m        The footprint along the heading, padding included, m.
 * @param[in] width_m         The footprint across it, padding included, m.
 * @param[in] max_cost        The highest cost allowed, 0 to 100 (100 is lethal).
 * @param[in] unknown_is_free An unknown cell passes.
 * @return False when the footprint at some heading is not free.
 */
[[nodiscard]] bool roomToTurn(
    const CostGrid & grid,
    const Station & station,
    double length_m,
    double width_m,
    int max_cost,
    bool unknown_is_free);

/**
 * @brief Whether the line between two points crosses no cell above a cost (unknown cells pass:
 *        they block no view).
 * @param[in] grid     The costmap.
 * @param[in] from     One end, map, m.
 * @param[in] to       The other end, map, m.
 * @param[in] max_cost The highest cost allowed, 0 to 100.
 * @return False when a cell on the line costs more or the line leaves the map.
 */
[[nodiscard]] bool clearLine(
    const CostGrid & grid,
    const std::array<double, 2> & from,
    const std::array<double, 2> & to,
    int max_cost);

/**
 * @brief Whether a station's view of a ladder is clear: the line from the station to just outside
 *        the footprint's edge, on the station's bearing, crosses no cell above a cost.
 * @param[in] grid      The costmap.
 * @param[in] footprint The ladder's footprint.
 * @param[in] station   The station.
 * @param[in] margin_m  The line ends this far outside the edge, past the ladder's own inflation, m.
 * @param[in] max_cost  The highest cost allowed, 0 to 100.
 * @return False when something stands between the station and the ladder.
 */
[[nodiscard]] bool viewClear(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    int max_cost);

/**
 * @brief Whether a station's sight line passes no wall close by the ladder: on from where
 *        viewClear() stops to nearer the footprint's edge, the line crosses no lethal cell.
 * @details Nearer the edge than @p own_m lie the ladder's own points; a box no fit has settled
 *          may sit off them by more, so a station failing this is only a last choice.
 * @param[in] grid      The costmap.
 * @param[in] footprint The ladder's footprint.
 * @param[in] station   The station.
 * @param[in] margin_m  Where viewClear()'s line stops, outside the edge, m.
 * @param[in] own_m     Where this line stops, outside the edge, m.
 * @return False when a lethal cell lies on the line between the two.
 */
[[nodiscard]] bool nearClear(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    double own_m);

/**
 * @brief The stations a stance needs, of the free candidates, with their postures.
 * @details Upright or unknown: the near stations nearest 0, 90, 180 and -90 deg (postures look
 *          down, neutral, look up) and the top-in-view one nearest 0 deg (look up), in the order
 *          front, side, top, back, other side. Lying: the near stations nearest +90 and -90 deg,
 *          along its long sides (neutral, look down), then its two ends (look down, neutral). A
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
 * @return The new stations, marked Station::fill (and Station::one_viewpoint for a turned copy),
 *         each with every posture its stance looks in and the missing view it stands in for.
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
 * @brief Whether a station's view square onto the part of the ladder in front of it is clear:
 *        the line from the station to just outside the footprint there crosses no cell above a
 *        cost.
 * @param[in] grid      The costmap.
 * @param[in] footprint The ladder's footprint.
 * @param[in] station   The station.
 * @param[in] margin_m  The line ends this far outside the footprint, m.
 * @param[in] max_cost  The highest cost allowed, 0 to 100.
 * @return False when something stands between the station and the ladder.
 */
[[nodiscard]] bool viewClearInFront(
    const CostGrid & grid,
    const Footprint & footprint,
    const Station & station,
    double margin_m,
    int max_cost);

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

}  // namespace sighthound_perception
