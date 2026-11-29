#ifndef SIGHTHOUND_ORCHESTRATION_MISSION_CHECKER_HPP
#define SIGHTHOUND_ORCHESTRATION_MISSION_CHECKER_HPP

/**
 * @file mission_checker.hpp
 * @brief The walk over a mission's XML that MissionValidator::validate runs.
 */

#include <functional>
#include <optional>
#include <set>
#include <string>
#include <string_view>

#include "sighthound_orchestration/catalog.hpp"
#include "sighthound_orchestration/macro_library.hpp"
#include "sighthound_orchestration/mission_validator.hpp"

namespace sighthound_orchestration
{

/**
 * @brief Checks one mission's text against a catalog, a library and the limits.
 *
 * @param catalog The skills a mission may name.
 * @param library The macros those skills run.
 * @param limits The bounds on the mission's size and worst case.
 * @param internal_tags The tags only the macros may use.
 * @param xml The mission, as it will be run.
 * @param expected_sha256 The hash it was approved under, or nothing to skip that check.
 * @return The verdict: diagnostics, the text's hash, and when it is valid the worst case, the
 *         macros, the steps and the outputs.
 */
[[nodiscard]] Validation checkMission(
    const Catalog & catalog,
    const MacroLibrary & library,
    const Limits & limits,
    const std::set<std::string, std::less<>> & internal_tags,
    std::string_view xml,
    std::optional<std::string_view> expected_sha256);

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_MISSION_CHECKER_HPP
