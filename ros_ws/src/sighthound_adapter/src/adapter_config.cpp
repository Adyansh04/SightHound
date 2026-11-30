#include "sighthound_adapter/adapter_config.hpp"

#include <format>
#include <initializer_list>
#include <stdexcept>
#include <tuple>

namespace sighthound_adapter
{

RemoteCombos parseRemoteCombos(const std::string & estop, const std::string & resume)
{
    RemoteCombos combos;
    try
    {
        combos.estop_mask = remoteMask(estop);
    }
    catch (const std::invalid_argument & e)
    {
        throw std::invalid_argument(std::format("remote.estop: {}", e.what()));
    }
    try
    {
        combos.resume_mask = remoteMask(resume);
    }
    catch (const std::invalid_argument & e)
    {
        throw std::invalid_argument(std::format("remote.resume: {}", e.what()));
    }
    if ((combos.resume_mask & combos.estop_mask) == combos.estop_mask)
    {
        throw std::invalid_argument(std::format(
            "remote.resume '{}' holds every button of remote.estop '{}', so it would only stop",
            resume,
            estop));
    }
    combos.description = std::format("{} stops the robot, {} resumes", estop, resume);
    return combos;
}

void validateRanges(const AdapterConfig & config)
{
    const VelocityLimits & limits = config.limits;
    const PostureLimits & posture = config.posture;
    const std::initializer_list<std::tuple<const char *, double, double, double>> ranges{
        {"velocity.vx_max_mps", limits.vx_max_mps, 0.0, 0.6},
        {"velocity.vy_max_mps", limits.vy_max_mps, 0.0, 0.4},
        {"velocity.vyaw_max_rps", limits.vyaw_max_rps, 0.0, 0.8},
        {"velocity.vx_zero_below_mps", limits.vx_zero_below_mps, 0.0, 0.1},
        {"velocity.vyaw_zero_below_rps", limits.vyaw_zero_below_rps, 0.0, 0.2},
        {"velocity.vx_min_mps", limits.vx_min_mps, 0.0, limits.vx_max_mps},
        {"velocity.vyaw_min_rps", limits.vyaw_min_rps, 0.0, limits.vyaw_max_rps},
        {"velocity.vyaw_start_rps", limits.vyaw_start_rps, 0.0, 0.2},
        {"velocity.command_timeout_s", config.command_timeout_s, 0.01, 1.0},
        {"velocity.command_timeout_wall_s", config.command_timeout_wall_s, 0.01, 2.0},
        {"posture.roll_max_rad", posture.roll_max_rad, 0.0, 0.6},
        {"posture.pitch_max_rad", posture.pitch_max_rad, 0.0, 0.6},
        {"posture.yaw_max_rad", posture.yaw_max_rad, 0.0, 0.6},
        {"posture.height_min_m", posture.height_min_m, -0.2, 0.0},
        {"posture.height_max_m", posture.height_max_m, 0.0, 0.2},
        {"posture.angle_rate_rps", posture.angle_rate_rps, 0.01, 1.0},
        {"posture.height_rate_mps", posture.height_rate_mps, 0.01, 0.2},
        {"posture.settle_tolerance_rad", config.settle_tolerance_rad, 0.005, 0.2},
        {"posture.settle_hold_s", config.settle_hold_s, 0.0, 5.0},
        {"posture.settle_timeout_s", config.settle_timeout_s, 0.5, 30.0},
        {"posture.still_speed_mps", config.still_speed_mps, 0.0, 0.2},
        {"posture.still_time_s", config.still_time_s, 0.0, 5.0},
        {"lowstate_gap_s", config.lowstate_gap_s, 0.005, 1.0},
        {"robot_state_timeout_s", config.robot_state_timeout_s, 0.05, 2.0},
        {"imu_check.samples", static_cast<double>(config.imu_check_samples), 1.0, 10000.0},
        {"imu_check.still_rps", config.imu_check_still_rps, 0.0, 1.0},
        {"imu_check.max_axis_error_rad", config.imu_check_max_axis_error_rad, 0.0, 1.6},
        {"imu_check.accel_tolerance_mps2", config.imu_check_accel_tolerance_mps2, 0.0, 5.0},
        {"joint_state_rate_hz", config.joint_state_rate_hz, 1.0, 500.0},
        {"sport_odom_rate_hz", config.sport_odom_rate_hz, 1.0, 500.0},
        {"control_rate_hz", config.control_rate_hz, 5.0, 200.0},
    };
    for (const auto & [name, value, lo, hi] : ranges)
    {
        if (const auto error = rangeError(name, value, lo, hi))
        {
            throw std::invalid_argument(*error);
        }
    }
}

}  // namespace sighthound_adapter
