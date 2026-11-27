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
