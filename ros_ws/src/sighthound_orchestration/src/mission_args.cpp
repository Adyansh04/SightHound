/**
 * @file mission_args.cpp
 * @brief The rules for names, step names and argument values in a mission.
 */

#include "mission_args.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <format>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>

#include "sighthound_orchestration/catalog.hpp"
#include "sighthound_orchestration/text_values.hpp"

namespace sighthound_orchestration
{

namespace
{

constexpr std::size_t kMaxNameLength = 64;
constexpr std::size_t kMaxArgLength = 200;
constexpr std::size_t kMaxPhrase = 80;
constexpr double kMaxStationM = 1000.0;
/// A little over a full turn, for a yaw written as an angle rather than wrapped.
constexpr double kMaxStationYaw = 2.0 * std::numbers::pi + 1.0;

/// Whether @p value is "x;y;yaw": three finite numbers, the position within the map's reach.
bool isStation(std::string_view value)
{
    const std::size_t first = value.find(';');
    const std::size_t second = first == std::string_view::npos ? first : value.find(';', first + 1);
    if (second == std::string_view::npos || value.find(';', second + 1) != std::string_view::npos)
    {
        return false;
    }
    const auto x = realNumber(value.substr(0, first));
    const auto y = realNumber(value.substr(first + 1, second - first - 1));
    const auto yaw = realNumber(value.substr(second + 1));
    return x && y && yaw && std::abs(*x) <= kMaxStationM && std::abs(*y) <= kMaxStationM
           && std::abs(*yaw) <= kMaxStationYaw;
}

bool isPhrase(std::string_view value)
{
    return !value.empty() && value.size() <= kMaxPhrase && std::ranges::all_of(value, [](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == ' ' || c == '-' || c == '_'
               || c == '\'';
    });
}

}  // namespace

bool validName(std::string_view name)
{
    return !name.empty() && name.size() <= kMaxNameLength && std::ranges::all_of(name, [](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_';
    });
}

/// Whether @p name is a step's: s, its number and an underscore, then the rest, as s1_GoToPose.
bool isStepName(std::string_view name)
{
    const auto underscore = name.find('_');
    return name.starts_with('s') && underscore != std::string_view::npos && underscore >= 2
           && underscore + 1 < name.size()
           && std::ranges::all_of(name.substr(1, underscore - 1), [](char c) {
                  return std::isdigit(static_cast<unsigned char>(c)) != 0;
              });
}

/// The blackboard key a whole value names, "s1_target_id" for "{s1_target_id}", or nothing.
std::optional<std::string_view> referenceIn(std::string_view value)
{
    if (value.size() < 3 || value.front() != '{' || value.back() != '}')
    {
        return std::nullopt;
    }
    return value.substr(1, value.size() - 2);
}

/// Why an earlier step's output cannot be this argument, or empty when it can.
std::string mismatch(const SkillArg & arg, const SkillArg & out)
{
    // A list that restrict() narrowed is what a planner may write, not what the robot can do: a
    // value an earlier step found on the robot stands in for one, but not a world model's id,
    // which a list of the robot's own names was narrowed to keep out. The catalog's lists stay.
    if (!arg.allowed.empty() && (!arg.narrowed || out.type == "world_id"))
    {
        return "takes only " + join(arg.allowed) + ", so it cannot take another step's output";
    }
    if (arg.type == "world_id" && out.type != "world_id")
    {
        return std::format("takes an id from the world model, and {} is not one", out.name);
    }
    if (arg.format == "id" && out.type != "world_id" && out.format != "id")
    {
        return std::format("takes an id, and {} is not one", out.name);
    }
    if (arg.type != "world_id" && arg.format != "id" && !arg.format.empty()
        && arg.format != out.format)
    {
        return std::format("takes a {}, and {} is not one", arg.format, out.name);
    }
    return {};
}

/// Why @p value cannot be this argument, or empty when it can.
// NOLINTNEXTLINE(readability-function-cognitive-complexity): one case per argument format
std::string problemWith(const SkillArg & arg, std::string_view value)
{
    if (value.empty())
    {
        return "is empty";
    }
    if (value.size() > kMaxArgLength)
    {
        return "is too long";
    }
    if (value.find_first_of("{}") != std::string_view::npos)
    {
        return "must be a plain value, not a reference to something else";
    }
    if (!arg.allowed.empty() && std::ranges::find(arg.allowed, value) == arg.allowed.end())
    {
        return "must be one of: " + join(arg.allowed);
    }
    if (arg.type == "world_id")
    {
        const bool shaped = value.size() >= 2 && value.size() <= kMaxNameLength
                            && std::isupper(static_cast<unsigned char>(value.front())) != 0
                            && std::ranges::all_of(value.substr(1), [](char c) {
                                   return std::isdigit(static_cast<unsigned char>(c)) != 0;
                               });
        if (arg.format == "phrase" && !shaped && !isPhrase(value))
        {
            return "must be an id from the world model, such as R2 or O17, or plain words "
                   "(letters, digits, spaces, hyphens), at most 80 characters";
        }
        if (arg.format != "phrase" && !shaped)
        {
            return "must be an id from the world model: a capital letter and a number, such as "
                   "R2 for a room or O17 for an object";
        }
    }
    else if (arg.format == "id")
    {
        const bool plain = value.size() <= kMaxNameLength && std::ranges::all_of(value, [](char c) {
                               return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_';
                           });
        if (!plain)
        {
            return "must be an id: letters, digits and underscores, such as O17 or red_block";
        }
    }
    else if (arg.format == "phrase")
    {
        if (!isPhrase(value))
        {
            return "must be plain words (letters, digits, spaces, hyphens), at most 80 "
                   "characters, with no commas, equals signs or semicolons";
        }
    }
    else if (arg.format == "station" && !isStation(value))
    {
        return "must be x;y;yaw in the map frame, metres and radians, for example "
               "4.30;-5.60;1.5708";
    }
    else if (arg.format == "number")
    {
        const auto number = realNumber(value);
        if (!number || *number < arg.min || *number > arg.max)
        {
            return std::format("must be a number from {} to {}", arg.min, arg.max);
        }
    }
    return {};
}

}  // namespace sighthound_orchestration
