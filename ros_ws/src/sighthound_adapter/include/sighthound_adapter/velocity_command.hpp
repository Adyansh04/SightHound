#ifndef SIGHTHOUND_ADAPTER_VELOCITY_COMMAND_HPP
#define SIGHTHOUND_ADAPTER_VELOCITY_COMMAND_HPP

/**
 * @file velocity_command.hpp
 * @brief The last velocity command with its two-clock freshness check and the limits applied.
 */

#include <cstdint>

#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{

/**
 * @brief The latest `cmd_vel`, and what of it may go to Move.
 * @details Times are nanoseconds on the ROS clock and on the steady clock.
 */
class VelocityCommand
{
public:
    /**
     * @param limits          What passes to Move.
     * @param timeout_s       Age of a command on the ROS clock beyond which it is stale, s.
     * @param timeout_wall_s  The same on the steady clock, s.
     */
    VelocityCommand(const VelocityLimits & limits, double timeout_s, double timeout_wall_s);

    /// Stores a command received at the given times.
    void set(const Velocity & command, std::int64_t ros_ns, std::int64_t wall_ns);

    /// Forgets the command: only one received afterwards counts again.
    void clear();

    /// Whether a command was received since the last clear().
    [[nodiscard]] bool has() const;

    /**
     * @brief Whether the command may still be obeyed.
     * @details Fresh on both clocks: the ROS clock follows the simulator, the steady one still
     *          runs when the ROS clock is frozen or never started.
     * @param stopped  The stop latch; a stopped adapter obeys nothing.
     */
    [[nodiscard]] bool fresh(bool stopped, std::int64_t ros_ns, std::int64_t wall_ns) const;

    /**
     * @brief The velocity to send for this control step, and the deadband lift states updated.
     * @param is_fresh  The result of fresh(); a stale command gives zero and arms both lifts.
     */
    [[nodiscard]] Velocity shape(bool is_fresh);

    /// Whether the stored command, limited, would move the robot.
    [[nodiscard]] bool wouldMove() const;

private:
    VelocityLimits limits_;
    double timeout_s_;
    double timeout_wall_s_;
    Velocity command_;
    std::int64_t command_ros_ns_ = 0;
    std::int64_t command_wall_ns_ = 0;
    bool have_command_ = false;
    bool vx_lift_armed_ = true;
    bool vyaw_lift_armed_ = true;
};

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_VELOCITY_COMMAND_HPP
