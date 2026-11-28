/**
 * @file ladder_index.cpp
 * @brief Stable ladder ids and the standoff rule.
 */

#include "sighthound_perception/ladder_index.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <istream>
#include <numbers>
#include <optional>
#include <ostream>
#include <string>
#include <system_error>

namespace sighthound_perception
{

std::string LadderIds::idOf(const std::string & object_id)
{
    const auto known = by_object_.find(object_id);
    if (known != by_object_.end())
    {
        return known->second;
    }
    std::string id = "L" + std::to_string(next_++);
    by_object_.emplace(object_id, id);
    by_id_.emplace(id, object_id);
    return id;
}

std::optional<std::string> LadderIds::objectOf(const std::string & id) const
{
    const auto known = by_id_.find(id);
    return known == by_id_.end() ? std::nullopt : std::optional(known->second);
}

void LadderIds::restore(std::istream & in)
{
    std::string object_id;
    std::string id;
    while (in >> object_id >> id)
    {
        int number = 0;
        const char * digits = id.data() + 1;
        const auto [end, error] = std::from_chars(digits, id.data() + id.size(), number);
        if (id.size() < 2 || id.front() != 'L' || error != std::errc()
            || end != id.data() + id.size() || number < 1 || by_object_.contains(object_id)
            || by_id_.contains(id))
        {
            continue;
        }
        by_object_.emplace(object_id, id);
        by_id_.emplace(id, object_id);
        next_ = std::max(next_, number + 1);
    }
}

void LadderIds::write(std::ostream & out) const
{
    for (const auto & [object_id, id] : by_object_)
    {
        out << object_id << ' ' << id << '\n';
    }
}

bool tooSmall(const LadderBox & box, double min_extent_m)
{
    return std::max({box.length, box.width, box.height}) < min_extent_m;
}

bool sameLadder(const Footprint & a, const Footprint & b, const DuplicateRule & rule)
{
    const double apart = std::hypot(a.x - b.x, a.y - b.y);
    // Headings modulo pi: remainder() into (-pi/2, pi/2].
    const double turn = std::abs(std::remainder(a.yaw - b.yaw, std::numbers::pi));
    return apart < rule.centre_fraction * std::min(a.width, b.width) && turn < rule.yaw_rad;
}

double standoffFor(double top_m, const StandoffRule & rule)
{
    const double from_top = (top_m - rule.camera_height_m) / std::tan(rule.reach_rad);
    return std::clamp(from_top + rule.camera_ahead_m, rule.min_m, rule.max_m);
}

}  // namespace sighthound_perception
