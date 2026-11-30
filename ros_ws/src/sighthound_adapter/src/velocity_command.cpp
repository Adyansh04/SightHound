#include "sighthound_adapter/velocity_command.hpp"

namespace sighthound_adapter
{

namespace
{
constexpr double kNsPerS = 1e9;

double secondsBetween(std::int64_t later_ns, std::int64_t earlier_ns)
{
    return static_cast<double>(later_ns - earlier_ns) / kNsPerS;
}
}  // namespace

VelocityCommand::VelocityCommand(
    const VelocityLimits & limits, double timeout_s, double timeout_wall_s)
    : limits_(limits), timeout_s_(timeout_s), timeout_wall_s_(timeout_wall_s)
{}

void VelocityCommand::set(const Velocity & command, std::int64_t ros_ns, std::int64_t wall_ns)
{
    command_ = command;
    command_ros_ns_ = ros_ns;
    command_wall_ns_ = wall_ns;
    have_command_ = true;
}

void VelocityCommand::clear()
{
    have_command_ = false;
}

bool VelocityCommand::has() const
{
    return have_command_;
}

bool VelocityCommand::fresh(bool stopped, std::int64_t ros_ns, std::int64_t wall_ns) const
{
    return have_command_ && !stopped && secondsBetween(ros_ns, command_ros_ns_) <= timeout_s_
           && secondsBetween(wall_ns, command_wall_ns_) <= timeout_wall_s_;
}

Velocity VelocityCommand::shape(bool is_fresh)
{
    vx_lift_armed_ = is_fresh ? vxLiftArmed(vx_lift_armed_, command_.vx_mps, limits_) : true;
    vyaw_lift_armed_ =
        is_fresh ? vyawLiftArmed(vyaw_lift_armed_, command_.vyaw_rps, limits_) : true;
    return is_fresh ? limitVelocity(command_, limits_, vx_lift_armed_, vyaw_lift_armed_)
                    : Velocity{};
}

bool VelocityCommand::wouldMove() const
{
    return !isZero(limitVelocity(command_, limits_));
}

}  // namespace sighthound_adapter
