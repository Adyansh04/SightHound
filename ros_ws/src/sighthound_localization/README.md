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
  passes, odom stops and Nav2 stops the robot. Restart localization to recover.

`map -> odom` is not here: `sighthound_navigation` (slam_toolbox or AMCL).

```bash
ros2 launch sighthound_localization localization.launch.py odometry:=fast_lio
```

Parameters: `config/lidar_front_end.yaml` (the robot's rslidar_sdk layout, the body box),
`config/fast_lio_helios.yaml`, `config/odometry_publisher.yaml`.

Tests: `colcon test --packages-select sighthound_localization` (`test_lidar_cloud`, `test_odom_math`,
and `test_fast_lio_extrinsic`, which holds FAST-LIO's extrinsic to the URDF and the sensor profile).
