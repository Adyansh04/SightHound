#ifndef SIGHTHOUND_ORCHESTRATION_NERVROS_EXECUTOR_SUPPORT_HPP
#define SIGHTHOUND_ORCHESTRATION_NERVROS_EXECUTOR_SUPPORT_HPP

/**
 * @file nervros_executor_support.hpp
 * @brief What the executor's two source files share: its clocks and the words for a refusal.
 */

#include <nervros_interfaces/action/execute_mission.hpp>

#include <chrono>
#include <cstdint>
#include <string_view>

#include "sighthound_orchestration/mission_validator.hpp"

namespace sighthound_orchestration::detail
{

using Seconds = std::chrono::duration<double>;
using Clock = std::chrono::steady_clock;

/// @p seconds as the steady clock's own duration.
inline Clock::duration inClockUnits(double seconds)
{
    return std::chrono::duration_cast<Clock::duration>(Seconds(seconds));
}

/// What a mission goal is told once the executor is shutting down.
inline Diagnostic shuttingDownDiagnostic()
{
    return {
        code::kShuttingDown, 0, "", "The executor is shutting down and takes no more missions."};
}

/// The cause a rejection's code names: NONE for a problem of the plan's own.
inline std::uint8_t causeOf(std::string_view code)
{
    using Result = nervros_interfaces::action::ExecuteMission::Result;
    if (code == code::kShuttingDown)
    {
        return Result::CAUSE_SHUTDOWN;
    }
    if (code == code::kBusy)
    {
        return Result::CAUSE_BUSY;
    }
    return Result::CAUSE_NONE;
}

}  // namespace sighthound_orchestration::detail

#endif  // SIGHTHOUND_ORCHESTRATION_NERVROS_EXECUTOR_SUPPORT_HPP
