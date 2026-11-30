/**
 * @file ladder_index.hpp
 * @brief The semantic map's ladders by stable ids, and where to stand to inspect one.
 */

#pragma once

#include <cstddef>
#include <istream>
#include <map>
#include <ostream>
#include <string>

#include "sighthound_perception/footprint.hpp"

namespace sighthound_perception
{

/**
 * @brief Gives each of canopy's ladder objects an id that holds for the run: L1, L2, ... in the
 *        order they are first seen. An id is never given twice, even after its object is gone.
 */
class LadderIds
{
public:
    /**
     * @brief The id of a canopy object, given now if it has none yet.
     * @param[in] object_id canopy's object id, such as "O12".
     * @return Its ladder id, such as "L3".
     */
    std::string idOf(const std::string & object_id);

    /**
     * @brief Whether a canopy object has an id.
     * @param[in] object_id canopy's object id, such as "O12".
     * @return True when idOf() or restore() gave it one.
     */
    [[nodiscard]] bool knows(const std::string & object_id) const
    {
        return by_object_.contains(object_id);
    }

    /**
     * @brief How many ids were given.
     */
    [[nodiscard]] std::size_t size() const
    {
        return by_id_.size();
    }

    /**
     * @brief Takes back ids a run gave before a restart, one "<object_id> <ladder_id>" line each,
     *        so they hold across it; the next new id comes after the highest.
     * @param[in] in The lines; one that does not read as a pair, names an object or an id
     *               already given, or numbers an id past the last this can follow, is skipped.
     */
    void restore(std::istream & in);

    /**
     * @brief Writes the ids given, one "<object_id> <ladder_id>" line each, as restore() reads.
     * @param[out] out Where to.
     */
    void write(std::ostream & out) const;

private:
    std::map<std::string, std::string> by_object_;
    std::map<std::string, std::string> by_id_;
    int next_ = 1;
};

/// Where the inspecting camera sees from, and the room the robot needs.
struct StandoffRule
{
    double camera_height_m = 0.54;  ///< The front colour camera above the floor, standing, m.
    double camera_ahead_m = 0.39;   ///< And ahead of the trunk's centre, m.
    double reach_rad = 0.62;        ///< Highest ray above level in the look-up posture, rad.
    double min_m = 2.0;             ///< Never closer: labels stay readable, the robot clear, m.
    double max_m = 6.0;             ///< Never further: the detail is lost beyond, m.
};

/// A ladder object's box: its footprint's centre in the map and its full extents, m.
struct LadderBox
{
    double x = 0.0;
    double y = 0.0;
    double length = 0.0;
    double width = 0.0;
    double height = 0.0;
};

/**
 * @brief Whether a ladder object is too small to be a ladder: a fragment or a false detection.
 * @param[in] box          The object's box.
 * @param[in] min_extent_m Shortest a ladder is along its longest axis, m.
 * @return True when the box is shorter than @p min_extent_m along every axis.
 */
[[nodiscard]] bool tooSmall(const LadderBox & box, double min_extent_m);

/// When two tracks are one ladder.
struct DuplicateRule
{
    double centre_fraction =
        0.5;                ///< Centres closer than this share of the narrower footprint's width.
    double yaw_rad = 0.35;  ///< Headings equal modulo pi within this, rad.
};

/**
 * @brief Whether two tracks of the same library model are the same ladder: their fitted
 *        footprints sit on one another (a ladder is symmetric, so a heading and its opposite are
 *        one). Two ladders cannot stand closer than their width.
 * @param[in] a      One track's footprint (length along its heading).
 * @param[in] b      The other's.
 * @param[in] rule   The limits.
 * @return True when the centres are closer than the rule's share of the narrower width and the
 *         headings agree modulo pi.
 */
[[nodiscard]] bool sameLadder(const Footprint & a, const Footprint & b, const DuplicateRule & rule);

/**
 * @brief The distance from a ladder at which its top fits the look-up posture's view.
 * @param[in] top_m The ladder's top above the floor, m.
 * @param[in] rule  The camera and the limits.
 * @return The standoff from the ladder, clamped to the rule's limits, m.
 */
[[nodiscard]] double standoffFor(double top_m, const StandoffRule & rule);

}  // namespace sighthound_perception
