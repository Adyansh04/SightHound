#ifndef SIGHTHOUND_LOCALIZATION_LIDAR_CLOUD_HPP
#define SIGHTHOUND_LOCALIZATION_LIDAR_CLOUD_HPP

/**
 * @file lidar_cloud.hpp
 * @brief Converts a lidar driver's cloud to the layout FAST-LIO's Velodyne input reads, without
 *        the robot's own body; ROS-message based but node-free, so it tests alone.
 */

#include <array>
#include <cstddef>
#include <string>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace sighthound_localization
{

/**
 * @brief Which input fields carry what. An empty name means the driver does not send it.
 */
struct CloudLayout
{
    /// Per-point time: absolute (rslidar_sdk's float64 `timestamp`, seconds since the epoch)
    /// or relative to the scan start (`time`), see time_is_absolute.
    std::string time_field = "timestamp";
    /// Unit of the time field, in seconds per count (1.0 for seconds, 1e-9 for nanoseconds).
    double time_scale_s = 1.0;
    /// True when the time field is absolute; the earliest point then becomes the scan start.
    bool time_is_absolute = true;
    std::string ring_field = "ring";
    std::string intensity_field = "intensity";
};

/**
 * @brief An axis-aligned box in the base frame, and the base-to-lidar transform it is tested in.
 */
struct BodyBox
{
    /// Box corners in the base frame, metres.
    std::array<double, 3> min_m{0.0, 0.0, 0.0};
    std::array<double, 3> max_m{0.0, 0.0, 0.0};
    /// The lidar frame in the base frame: rotation (row-major 3x3) and translation, metres.
    std::array<double, 9> rotation{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    std::array<double, 3> translation_m{0.0, 0.0, 0.0};
    /// False: no box test (nothing known yet about where the lidar sits).
    bool enabled = false;
};

/**
 * @brief What a conversion kept and dropped, for the node's diagnostics.
 */
struct CloudStats
{
    std::size_t kept = 0;
    std::size_t body = 0;     ///< Inside the body box.
    std::size_t range = 0;    ///< Outside [min_range_m, max_range_m].
    std::size_t invalid = 0;  ///< Non-finite coordinates.
    bool have_time = false;
    bool have_ring = false;
};

/**
 * @brief Writes @p out as `x y z intensity` (float32), `ring` (uint16) and `time` (float32,
 *        seconds after the scan start), the layout FAST-LIO's Velodyne handler reads.
 *
 * Points that are non-finite, nearer than @p min_range_m or beyond @p max_range_m from the
 * sensor, or inside the body box, are dropped. Missing fields are written as zero: FAST-LIO then
 * estimates time from azimuth per ring, which needs the ring.
 *
 * @param in           The driver's cloud, in the lidar frame.
 * @param layout       Which fields carry time, ring and intensity.
 * @param box          The body box; ignored when not enabled.
 * @param min_range_m  Nearer returns are dropped (the driver's no-echo points sit at the sensor).
 * @param max_range_m  Farther returns are dropped; non-positive keeps everything.
 * @param[out] out     The converted cloud, same frame; its stamp is the scan start.
 * @return What was kept and dropped.
 */
CloudStats convertCloud(
    const sensor_msgs::msg::PointCloud2 & in,
    const CloudLayout & layout,
    const BodyBox & box,
    double min_range_m,
    double max_range_m,
    sensor_msgs::msg::PointCloud2 & out);

}  // namespace sighthound_localization

#endif  // SIGHTHOUND_LOCALIZATION_LIDAR_CLOUD_HPP
