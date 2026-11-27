/**
 * @file keepout.hpp
 * @brief Keeps a ladder's keepout from trapping the robot where it stands.
 */
#pragma once

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "sighthound_perception/ladder_fit.hpp"

namespace sighthound_perception
{

/**
 * @brief Whether a rotated rectangle on the floor holds a point.
 * @param[in] rect The rectangle.
 * @param[in] x    The point, map, m.
 * @param[in] y    The point, map, m.
 * @return True inside or on its edge.
 */
[[nodiscard]] bool contains(const Footprint & rect, double x, double y);

/**
 * @brief Whether two rotated rectangles on the floor overlap (separating axes).
 * @param[in] a One rectangle.
 * @param[in] b The other.
 * @return True when they share any area or touch.
 */
[[nodiscard]] bool overlaps(const Footprint & a, const Footprint & b);

/**
 * @class KeepoutGuard
 * @brief Leaves the floor under the robot out of a ladder's keepout when the keepout came onto
 *        the robot.
 * @details A keepout that appears or moves onto the robot's footprint (the world model confirms a
 *          lying ladder next to the robot, or a refit grows its box) stops every move, away
 *          included, since the collision monitor sees it under the robot. The floor the robot
 *          covered at that moment is left out until the robot no longer overlaps the box. A robot
 *          that walks into a keepout it was given before gets no exemption.
 */
class KeepoutGuard
{
public:
    /**
     * @brief The points of a ladder's keepout to publish.
     * @param[in] id     The ladder's id on /ladders.
     * @param[in] box    Its keepout box, margin included.
     * @param[in] points Its points (over @p box).
     * @param[in] robot  The robot's footprint now, margin included; none when not known.
     * @return @p points, without those in the ladder's exemption.
     */
    [[nodiscard]] std::vector<std::array<float, 3>> filter(
        const std::string & id,
        const Footprint & box,
        std::vector<std::array<float, 3>> points,
        const std::optional<Footprint> & robot);

    /**
     * @brief Forgets every ladder but these, such as one now known to stand.
     * @param[in] ids The ladders still covered.
     */
    void keepOnly(const std::vector<std::string> & ids);

private:
    std::map<std::string, Footprint> last_box_;  ///< The box published last, per ladder.
    std::map<std::string, Footprint> exempt_;    ///< The robot's footprint when its box came on.
};

}  // namespace sighthound_perception
