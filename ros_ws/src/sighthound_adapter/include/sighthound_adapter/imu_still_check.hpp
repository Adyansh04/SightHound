#ifndef SIGHTHOUND_ADAPTER_IMU_STILL_CHECK_HPP
#define SIGHTHOUND_ADAPTER_IMU_STILL_CHECK_HPP

/**
 * @file imu_still_check.hpp
 * @brief The one-time check of the IMU's conventions from samples taken while the robot is still.
 */

#include <array>
#include <optional>

#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{

/**
 * @brief The settings of the check.
 */
struct ImuStillConfig
{
    /// Still samples averaged before the verdict.
    int samples = 500;
    /// Gyroscope magnitude below which a sample counts as still, rad/s.
    double still_rps = 0.05;
    /// Largest accepted angle between the accelerometer and the quaternion's up axis, rad.
    double max_axis_error_rad = 0.17;
    /// Largest accepted difference of the accelerometer's norm from 9.81 m/s^2.
    double accel_tolerance_mps2 = 1.0;
};

/**
 * @brief The verdict of the check.
 */
struct ImuVerdict
{
    bool passed = false;
    ImuCheck check;
};

/**
 * @brief Collects still samples and compares their mean accelerometer with the attitude once.
 */
class ImuStillCheck
{
public:
    explicit ImuStillCheck(const ImuStillConfig & config);

    /**
     * @brief Offers one IMU sample.
     * @param quat_wxyz  Attitude as (w, x, y, z).
     * @param gyro       Angular velocity, rad/s.
     * @param accel      Accelerometer, m/s^2.
     * @return The verdict on the sample that completes the check, otherwise std::nullopt; always
     *         std::nullopt afterwards. Samples that are not still are not counted.
     */
    [[nodiscard]] std::optional<ImuVerdict> add(
        const std::array<float, 4> & quat_wxyz,
        const std::array<float, 3> & gyro,
        const std::array<float, 3> & accel);

private:
    ImuStillConfig config_;
    bool checked_ = false;
    int count_ = 0;
    std::array<double, 3> accel_sum_{};
};

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_IMU_STILL_CHECK_HPP
