# sighthound_localization

The B2's odometry, `odom -> base_footprint -> base_link`:

- `lidar_front_end`: the lidar driver's cloud to `/lidar/points` in the layout FAST-LIO's Velodyne
  input reads (`x y z intensity ring time`, time in seconds after the scan start), without the
  robot's body (a box in `base_link`: the trunk and the legs' whole swing), non-finite and
  near returns. Everything downstream reads `/lidar/points`. It warns when a cloud is stamped
  more than `max_stamp_lag_s` off the host's clock (a lidar on a clock of its own).
- FAST-LIO2 (`ros_ws/src/vendor/FAST_LIO`, our fork of hku-mars/FAST_LIO, branch `sighthound`,
  run as its own process) on `/lidar/points` and the trunk IMU (`/imu`).
- `odometry_publisher`: re-expresses the odometry in a gravity-aligned `odom` and publishes
  `odom -> base_footprint -> base_link` and `/odom`. Sources: `fast_lio` (default), `sport_mode`
  (the B2's leg odometry from the adapter), `ground_truth` (simulation only). The body's height
  comes from the feet, its tilt from the IMU with FAST-LIO's drift low-passed out. A FAST-LIO
  sample that implies more than `max_speed_mps` (2 m/s) or `max_yaw_rate_rps` (4 rad/s) since
  the last good one is dropped as a diverged match; if they keep coming, `source_timeout_ms`
  (500 ms of ROS time) passes, odom stops and Nav2 stops the robot. `wall_timeout_ms` (2000 ms of
  wall time) does the same when the ROS clock stops. Both must be finite and positive, or the
  node does not configure. Odom is published once per new source stamp. Restart localization to
  recover.

The `odometry_publisher` is a lifecycle node; the launch file sets `autostart`, and the process
exits with code 1 when it cannot configure and activate.

| Topic | Type | What |
|---|---|---|
| `cloud_in` (in, remapped to the sensor profile's cloud topic) | `PointCloud2` | The lidar driver's cloud |
| `cloud_out` (out, remapped to `/lidar/points`, best effort) | `PointCloud2` | FAST-LIO's layout, body removed |
| `~/lidar_odometry` (in, `/fast_lio/odometry`) | `nav_msgs/Odometry` | FAST-LIO's pose |
| `~/imu` (in, `/imu`) | `sensor_msgs/Imu` | Gravity reference for the tilt |
| `~/base_state` (in, `/adapter/sport_odom` or `/sim/ground_truth/odom`) | `nav_msgs/Odometry` | The sport-mode and ground-truth sources |
| `~/odom` (out, `/odom`) | `nav_msgs/Odometry` | Odometry in `base_footprint`, twist in the child frame |
| `/tf` (out) | `tf2_msgs/TFMessage` | `odom -> base_footprint -> base_link` |

Launch arguments: `odometry` (`fast_lio`, `sport_mode`, `ground_truth`), `cloud`,
`front_end_params` and `use_sim_time`. The tilt beyond which the heading is held is `max_tilt_deg`.

`map -> odom` is not here: `sighthound_navigation` (slam_toolbox or AMCL).

```bash
ros2 launch sighthound_localization localization.launch.py odometry:=fast_lio
```

Parameters: `config/lidar_front_end.yaml` (the robot's rslidar_sdk layout, the body box),
`config/fast_lio_helios.yaml`, `config/odometry_publisher.yaml`. The defaults in code equal the
files.

Tests: `colcon test --packages-select sighthound_localization` (`test_lidar_cloud`,
`test_odom_math`, `test_odometry_publisher` for the start-up, `test_fast_lio_extrinsic`, which holds FAST-LIO's
extrinsic to the URDF and the sensor profile, and `test_parameter_defaults`).
