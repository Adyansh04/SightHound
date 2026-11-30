#ifndef SIGHTHOUND_ORCHESTRATION_MISSION_ARGS_HPP
#define SIGHTHOUND_ORCHESTRATION_MISSION_ARGS_HPP

/**
 * @file mission_args.hpp
 * @brief The rules for names, step names and argument values in a mission.
 */

#include <optional>
#include <string>
#include <string_view>

#include "sighthound_orchestration/catalog.hpp"

namespace sighthound_orchestration
{

/// Whether @p name is 1 to 64 letters, digits or underscores.
[[nodiscard]] bool validName(std::string_view name);

/// Whether @p name is a step's: s, its number and an underscore, then the rest, as s1_GoToPose.
[[nodiscard]] bool isStepName(std::string_view name);

/// The blackboard key a whole value names, "s1_target_id" for "{s1_target_id}", or nothing.
[[nodiscard]] std::optional<std::string_view> referenceIn(std::string_view value);

/// Why an earlier step's output @p out cannot be the argument @p arg, or empty when it can.
[[nodiscard]] std::string mismatch(const SkillArg & arg, const SkillArg & out);

/// Why @p value cannot be the argument @p arg, or empty when it can.
[[nodiscard]] std::string problemWith(const SkillArg & arg, std::string_view value);

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_MISSION_ARGS_HPP
