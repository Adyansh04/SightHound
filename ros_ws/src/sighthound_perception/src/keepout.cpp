/**
 * @file keepout.cpp
 * @brief Keeps a ladder's keepout from trapping the robot where it stands.
 */

#include "sighthound_perception/keepout.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "sighthound_perception/footprint.hpp"

namespace sighthound_perception
{
std::vector<std::array<float, 3>> KeepoutGuard::filter(
    const std::string & id,
    const Footprint & box,
    std::vector<std::array<float, 3>> points,
    const std::optional<Footprint> & robot)
{
    auto exempt = exempt_.find(id);
    if (robot)
    {
        const bool on_robot = overlaps(box, *robot);
        if (exempt != exempt_.end() && !on_robot)
        {
            exempt_.erase(exempt);  // The robot has left the box.
            exempt = exempt_.end();
        }
        if (exempt == exempt_.end() && on_robot)
        {
            // The box came onto the robot, rather than the robot walking into it.
            const auto last = last_box_.find(id);
            if (last == last_box_.end() || !overlaps(last->second, *robot))
            {
                exempt = exempt_.emplace(id, *robot).first;
            }
        }
    }
    last_box_[id] = box;
    if (exempt != exempt_.end())
    {
        const Footprint & zone = exempt->second;
        std::erase_if(
            points, [&zone](const std::array<float, 3> & p) { return contains(zone, p[0], p[1]); });
    }
    return points;
}

void KeepoutGuard::keepOnly(const std::vector<std::string> & ids, double now_s)
{
    for (const std::string & id : ids)
    {
        absent_since_.erase(id);
    }
    std::vector<std::string> forgotten;
    const auto check = [&](const std::string & id) {
        if (std::ranges::find(ids, id) != ids.end())
        {
            return;
        }
        const double since = absent_since_.try_emplace(id, now_s).first->second;
        if (now_s - since >= forget_after_s_)
        {
            forgotten.push_back(id);
        }
    };
    for (const auto & entry : last_box_)
    {
        check(entry.first);
    }
    for (const auto & entry : exempt_)
    {
        check(entry.first);
    }
    for (const std::string & id : forgotten)
    {
        last_box_.erase(id);
        exempt_.erase(id);
        absent_since_.erase(id);
    }
}

}  // namespace sighthound_perception
