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

#include "sighthound_perception/footprint.hpp"

namespace sighthound_perception
{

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
     * @brief A guard that forgets a ladder only after it has been left out for a while.
     * @param[in] forget_after_s How long a ladder may be absent from keepOnly() before its box
     *                           and exemption are forgotten, s: a ladder whose stance flickers
     *                           keeps what the guard knows of it.
     */
    explicit KeepoutGuard(double forget_after_s) : forget_after_s_(forget_after_s) {}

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
     * @brief Forgets the ladders that have been absent from @p ids for the forget time.
     * @param[in] ids   The ladders covered now.
     * @param[in] now_s The time now, s.
     */
    void keepOnly(const std::vector<std::string> & ids, double now_s);

private:
    std::map<std::string, Footprint> last_box_;   ///< The box published last, per ladder.
    std::map<std::string, Footprint> exempt_;     ///< The robot's footprint when its box came on.
    std::map<std::string, double> absent_since_;  ///< Per ladder not covered, since when, s.
    double forget_after_s_;
};

}  // namespace sighthound_perception
