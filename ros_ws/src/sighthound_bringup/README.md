# sighthound_bringup

Composes the B2's stack: description, adapter, odometry and navigation.

```bash
ros2 launch sighthound_bringup bringup.launch.py sim:=true mode:=mapping
ros2 launch sighthound_bringup bringup.launch.py sim:=true mode:=localization map:=<map.yaml>
```

`odometry:=ground_truth` (simulation only) rules the odometry out of a fault; with it,
`mode:=static` fixes `map -> odom` at identity (and serves `map:=` when given), for tests that
teleport the robot. The simulator's
lidar layout is `config/lidar_front_end_sim.yaml`; on the robot pass
`front_end_params:=<sighthound_localization>/config/lidar_front_end.yaml`.

On the robot's Orin, `robot.launch.py` starts the sensor drivers and `bringup.launch.py` with
`sim:=false` and the robot's lidar layout; bringup's other arguments pass through:

```bash
ros2 launch sighthound_bringup robot.launch.py
ros2 launch sighthound_bringup robot.launch.py mode:=localization map:=<map.yaml>
```

`robot_sensors.launch.py` starts one driver per sensor of the profile
(sighthound_description's `config/sensors.yaml`) that the robot has:

| Sensor | Driver | Source | Topics |
|---|---|---|---|
| Lidar (RS-Helios) | `rslidar_sdk` (built from source with ring and time per point) | UDP from 192.168.123.200, ports 6699 and 7788 | `/scan_cloud` in `lidar_link` |
| `top_depth` (D455) | `realsense2_camera` | The Orin's USB | `/camera_depth/head/color/*`, `aligned_depth_to_color/*` |
| `front_optical`, `rear_optical` | `gscam` | Unitree's RTP H.264 multicast, 230.1.1.1 ports 1720 and 1721 | `/camera/{front,rear}_optical/color/{image_raw,camera_info}` |

The drivers' own settings are `config/robot_sensors.yaml` (ROS parameters) and
`config/rslidar.yaml` (rslidar_sdk's format; the launch fills in the profile's topic and frame).
The optical cameras' `camera_info` is the profile's pinhole model until they are calibrated.
`nic:=` (default `$ROBOT_NIC`, else `eno1`) is the interface the multicast arrives on.
