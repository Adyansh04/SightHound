# sighthound_navigation

Mapping, localization and navigation for the B2: configuration and launch, and one Nav2 tree
condition in C++.

- `pointcloud_to_laserscan`: `/lidar/points` to `/scan` in `base_footprint` (gravity aligned),
  0.25 to 1.2 m above the floor.
- `mode:=mapping`: slam_toolbox builds the map and owns `map -> odom`.
- `mode:=localization`: map_server and AMCL on a saved map (`map:=`).
- `mode:=static`: `map -> odom` fixed at identity and a saved map (`map:=`, optional) served as
  is. Simulator only, with `odometry:=ground_truth`: for tests that teleport the robot, which
  slam_toolbox and AMCL cannot follow.
- `nav:=true`: Nav2 and its collision monitor between `/cmd_vel_raw` and `/cmd_vel`, footprint
  1.2 x 0.6 m. The trees (`config/navigate_to_*.xml`) walk forward with RotationShim + Regulated
  Pure Pursuit to 1 m short of the goal, then align position and heading with RotationShim + DWB,
  which also steps sideways and slowly backwards (its shim turns only to the goal's heading, never
  toward the path, so a goal off to the side is stepped to). A goal within 1 m skips the walk.
  Where the robot cannot turn on the spot to start the walk, DWB walks it out. The first recovery backs out 0.3 m at 0.15 m/s (upstream's
  BackUp speed sits in the gait's deadband). `navigate_to_pose.xml` first backs straight towards
  a goal close behind (within 1.2 m and over 115 deg off the heading) with DriveOnHeading at
  0.2 m/s: no tuning of the two controllers made them back rather than turn round.
- `IsGoalBehind` and `IsGoalNear` (`src/is_goal_behind_condition.cpp`, library
  `sighthound_is_goal_behind_bt_node` in bt_navigator's `plugin_lib_names`): the tree conditions
  for the backing, with the distance to back as its output, and for skipping the walk; the
  backing rule itself (`src/goal_behind.cpp`) has no ROS in it and its own test.

```bash
ros2 launch sighthound_navigation navigation.launch.py mode:=mapping nav:=true
```

Parameters: `config/nav2_params.yaml`, `config/scan.yaml`, `config/slam_mapping.yaml`,
`config/localization.yaml`.

RViz: `rviz/navigation.rviz` (on a saved map) and `rviz/mapping.rviz` (with slam_toolbox's panel
and pose graph), from Nav2's `nav2_default_view.rviz` with the B2's cloud, Regulated Pure Pursuit's
arc, the collision monitor's polygon and the top RealSense's and the rear camera's colour feeds:

```bash
ros2 launch sighthound_navigation rviz.launch.py config:=mapping use_sim_time:=true
```

Tests (in the stack container): `colcon test --packages-select sighthound_navigation`.
