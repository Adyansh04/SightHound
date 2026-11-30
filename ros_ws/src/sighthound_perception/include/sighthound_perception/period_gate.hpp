/**
 * @file period_gate.hpp
 * @brief Lets one stamp through per period, and starts over when the clock jumps back.
 */

#pragma once

#include <optional>

namespace sighthound_perception
{

/**
 * @class PeriodGate
 * @brief Passes a stamp at most once per period; a stamp earlier than the last passed one (a
 *        simulator reset, a looped bag) passes and restarts the period.
 */
class PeriodGate
{
public:
    /**
     * @brief A gate with its period.
     * @param[in] period_s Seconds between stamps let through; 0 or less lets every stamp through.
     */
    explicit PeriodGate(double period_s) : period_s_(period_s) {}

    /**
     * @brief Whether a stamp is let through; if so it becomes the last.
     * @param[in] stamp_s The stamp, s.
     * @return True when at least the period has passed since the last stamp let through, or the
     *         stamp lies before it.
     */
    [[nodiscard]] bool pass(double stamp_s)
    {
        if (last_ && stamp_s >= *last_ && stamp_s - *last_ < period_s_)
        {
            return false;
        }
        last_ = stamp_s;
        return true;
    }

private:
    double period_s_;
    std::optional<double> last_;
};

}  // namespace sighthound_perception
