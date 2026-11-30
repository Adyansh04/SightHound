#include "sighthound_adapter/imu_still_check.hpp"

#include <cmath>
#include <cstddef>

namespace sighthound_adapter
{

ImuStillCheck::ImuStillCheck(const ImuStillConfig & config) : config_(config) {}

std::optional<ImuVerdict> ImuStillCheck::add(
    const std::array<float, 4> & quat_wxyz,
    const std::array<float, 3> & gyro,
    const std::array<float, 3> & accel)
{
    if (checked_ || std::hypot(gyro[0], gyro[1], gyro[2]) > config_.still_rps)
    {
        return std::nullopt;
    }
    for (std::size_t i = 0; i < 3; ++i)
    {
        accel_sum_[i] += accel[i];
    }
    if (++count_ < config_.samples)
    {
        return std::nullopt;
    }
    checked_ = true;
    std::array<float, 3> mean{};
    for (std::size_t i = 0; i < 3; ++i)
    {
        mean[i] = static_cast<float>(accel_sum_[i] / count_);
    }
    ImuVerdict verdict;
    verdict.check = checkImu(quat_wxyz, mean);
    verdict.passed =
        !(verdict.check.axis_error_rad > config_.max_axis_error_rad
          || std::abs(verdict.check.accel_norm_mps2 - 9.81) > config_.accel_tolerance_mps2);
    return verdict;
}

}  // namespace sighthound_adapter
