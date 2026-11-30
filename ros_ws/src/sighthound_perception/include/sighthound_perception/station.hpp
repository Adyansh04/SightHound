/**
 * @file station.hpp
 * @brief A place to stand and look at a ladder from, and the postures to look in.
 */

#pragma once

#include <cstdint>
#include <vector>

namespace sighthound_perception
{

/// The body postures a station's views are taken in, as the adapter's presets name them.
enum class Posture : std::uint8_t
{
    kNeutral = 0,   ///< "neutral": level, standing height.
    kLookUp = 1,    ///< "look_up": nose up, for the top.
    kLookDown = 2,  ///< "look_down": nose down, for the feet and a lying ladder.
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
    double walk_m = -1.0;  ///< The walk to it from the robot (reachFrom()), m; < 0 unknown.
    bool label = false;    ///< A close view of the ladder's label (labelStations()).
};

/// The view number a label's station serves: none of a stance's views.
inline constexpr std::uint8_t kLabelTarget = 255;

}  // namespace sighthound_perception
