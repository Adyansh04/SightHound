#ifndef SIGHTHOUND_ADAPTER_ADAPTER_CONFIG_HPP
#define SIGHTHOUND_ADAPTER_ADAPTER_CONFIG_HPP

/**
 * @file adapter_config.hpp
 * @brief Every parameter of the adapter as plain fields, and the checks that refuse a bad set.
 */

#include <cstdint>
#include <map>
#include <string>

#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{

/**
 * @brief The adapter's parameters. The defaults match the node's declared defaults.
 */
struct AdapterConfig
{
    VelocityLimits limits;
    PostureLimits posture;
    /// Named postures (`posture.presets.<name>`).
    std::map<std::string, Attitude> presets;
    /// Age after which a velocity command is stale, on the ROS clock and on the steady clock, s.
    double command_timeout_s = 0.25;
    double command_timeout_wall_s = 0.5;
    /// The one-time IMU check (see ImuStillCheck).
    int imu_check_samples = 500;
    double imu_check_still_rps = 0.05;
    double imu_check_max_axis_error_rad = 0.17;
    double imu_check_accel_tolerance_mps2 = 1.0;
    /// Largest gap between LowState messages before a warning, s.
    double lowstate_gap_s = 0.05;
    /// Silence of LowState or SportModeState that stops the robot, s.
    double robot_state_timeout_s = 0.5;
    /// Posture settling: the tolerance, the time within it, and the give-up time.
    double settle_tolerance_rad = 0.05;
    double settle_hold_s = 0.3;
    double settle_timeout_s = 5.0;
    /// A posture needs the base slower than still_speed_mps for still_time_s.
    double still_speed_mps = 0.05;
    double still_time_s = 0.5;
    std::string imu_frame_id;
    double control_rate_hz = 20.0;
    double joint_state_rate_hz = 50.0;
    double sport_odom_rate_hz = 50.0;
    /// The controller the robot must run; empty: no check (the simulator).
    std::string motion_mode;
    /// The remote's combinations, as `R1+R2`.
    std::string remote_estop;
    std::string remote_resume;
};

/**
 * @brief The remote's e-stop and resume combinations as keys-word masks.
 */
struct RemoteCombos
{
    std::uint16_t estop_mask = 0;
    std::uint16_t resume_mask = 0;
    /// What they do, for the log.
    std::string description;
};

/**
 * @brief Parses the remote's combinations.
 * @throws std::invalid_argument If either is not an allowed combination (remoteMask()), or if the
 *         resume one holds every button of the e-stop one.
 */
[[nodiscard]] RemoteCombos parseRemoteCombos(const std::string & estop, const std::string & resume);

/**
 * @brief Refuses a parameter outside its range or NaN.
 * @details The velocity and angle bounds are Unitree's B2 Move and Euler caps, the rest sanity
 *          bounds: a NaN maximum would pass every clamp, a negative one makes std::clamp
 *          undefined, and a NaN threshold never trips.
 * @throws std::invalid_argument Naming the parameter and its value.
 */
void validateRanges(const AdapterConfig & config);

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_ADAPTER_CONFIG_HPP
