/**
 * @file params.hpp
 * @brief Checks of parameter values that become counts or sizes, so a negative or absurd value
 *        stops the node at start rather than wrapping into a huge unsigned one.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <format>
#include <stdexcept>
#include <string_view>

namespace sighthound_perception
{

/**
 * @brief A parameter taken as a count.
 * @param[in] name  The parameter's name, for the message.
 * @param[in] value Its value.
 * @return @p value as an unsigned count.
 * @throws std::invalid_argument For a negative value.
 */
[[nodiscard]] inline std::size_t countOf(std::string_view name, std::int64_t value)
{
    if (value < 0)
    {
        throw std::invalid_argument(
            std::format("parameter {} = {} must not be negative", name, value));
    }
    return static_cast<std::size_t>(value);
}

/**
 * @brief A parameter taken as an int within limits.
 * @param[in] name  The parameter's name, for the message.
 * @param[in] value Its value.
 * @param[in] min   The lowest allowed.
 * @param[in] max   The highest allowed.
 * @return @p value.
 * @throws std::invalid_argument For a value outside [min, max].
 */
[[nodiscard]] inline int intWithin(std::string_view name, std::int64_t value, int min, int max)
{
    if (value < min || value > max)
    {
        throw std::invalid_argument(
            std::format("parameter {} = {} must lie in [{}, {}]", name, value, min, max));
    }
    return static_cast<int>(value);
}

/**
 * @brief Throws when a condition on a parameter does not hold.
 * @param[in] ok    The condition.
 * @param[in] name  The parameter's name.
 * @param[in] value Its value, for the message.
 * @throws std::invalid_argument When @p ok is false.
 */
inline void requireParam(bool ok, std::string_view name, double value)
{
    if (!ok)
    {
        throw std::invalid_argument(std::format("parameter {} = {} is out of range", name, value));
    }
}

}  // namespace sighthound_perception
