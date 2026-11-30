# sighthound_navigation

Mapping, localization and navigation for the B2: configuration and launch for slam_toolbox, AMCL,
Nav2 and its collision monitor, plus two Nav2 behavior tree conditions in C++.

## Launch

```bash
ros2 launch sighthound_navigation navigation.launch.py mode:=mapping nav:=true
```

The launch file needs `/lidar/points` and the `odom -> base_footprint` transform
(`sighthound_localization`). Its arguments:

| Argument | What it does |
|---|---|
| `mode` | `mapping`: slam_toolbox builds the map and owns `map -> odom`. `localization`: map_server and AMCL on a saved map (`map:=`). `static`: `map -> odom` fixed at identity and an optional saved map served as is; simulator only, with `odometry:=ground_truth`, for tests that teleport the robot, which slam_toolbox and AMCL cannot follow. |
| `map` | The saved `map.yaml`, for `localization` and `static`. |
| `nav` | `true` (default) starts Nav2 and the collision monitor. |
| `nav2_params` | Nav2's parameter file; another file tries another controller. |
| `semantic_layer` | `true` adds the semantic segmentation layer to both costmaps (`config/nav2_semantic.yaml`), fed by `sighthound_perception`'s `semantic_masks`. |
| `use_sim_time` | `true` (default) against the simulator, `false` on the robot. |

## Nodes

| Node | In | Out |
|---|---|---|
| `pointcloud_to_laserscan` | `/lidar/points` | `/scan` in `base_footprint` (gravity aligned), 0.25 to 1.2 m above the floor |
| `slam_toolbox` (mapping) | `/scan`, odometry | `/map`, `map -> odom` |
| `map_server`, `amcl` (localization) | the saved map, `/scan` | `/map`, `map -> odom` |
| Nav2 servers (`nav:=true`) | goals on `/navigate_to_pose` and `/navigate_through_poses` | `/cmd_vel_raw` |
| `collision_monitor` (`nav:=true`) | `/cmd_vel_raw`, `/lidar/points`, `/ladders/keepout` | `/cmd_vel` |

The footprint is 1.2 x 0.6 m. The Nav2 servers run uncomposed, because composed, the nested
costmap parameters do not arrive.

## Behavior trees

`config/navigate_to_pose.xml` (the default of `bt_navigator`) walks forward with RotationShim and
Regulated Pure Pursuit to 1 m short of the goal, then aligns position and heading with
RotationShim and DWB, which also steps sideways and slowly backwards. Its shim turns only to the
goal's heading, never toward the path, so DWB steps to a goal off to the side. A goal within 1 m
skips the walk, and where the robot cannot turn on the spot to start the walk, DWB walks it out.
The first recovery backs out 0.3 m at 0.15 m/s, because upstream's BackUp speed sits in the gait's
deadband.

A goal close behind (within 1.2 m and over 115 degrees off the heading) is backed to first with
DriveOnHeading at 0.2 m/s: no tuning of the two controllers made them back rather than turn
round.

Two more trees: `navigate_through_poses.xml`, the default for several poses, and
`navigate_to_position.xml`, which ends at the goal's position whatever the heading. No launch file
here selects the second; a `NavigateToPose` leaf or a goal picks it with its `behavior_tree`
field (`package://sighthound_navigation/config/navigate_to_position.xml`).

The C++ is in `src/is_goal_behind_condition.cpp`, library `sighthound_is_goal_behind_bt_node`,
which `bt_navigator` loads through `plugin_lib_names`:

| Node | What it does |
|---|---|
| `IsGoalBehind` | SUCCESS when the goal lies close behind; writes the distance to back. |
| `IsGoalNear` | SUCCESS when the goal lies within `max_distance` (1 m), so the tree skips the walk. |

Their rules are in `src/goal_behind.cpp`, which has no ROS in it.

## Parameters

`config/nav2_params.yaml`, `config/nav2_semantic.yaml`, `config/scan.yaml`,
`config/slam_mapping.yaml` and `config/localization.yaml`. Each value that is not obvious has a
comment with its unit and why it has that value.

## RViz

`rviz/navigation.rviz` (on a saved map) and `rviz/mapping.rviz` (with slam_toolbox's panel and
pose graph) start from Nav2's `nav2_default_view.rviz` with the B2's cloud, Regulated Pure
Pursuit's arc, the collision monitor's polygon and the top RealSense's and the rear camera's colour
feeds:

```bash
ros2 launch sighthound_navigation rviz.launch.py config:=mapping use_sim_time:=true
```

## Tests

In the stack container:

```bash
colcon test --packages-select sighthound_navigation
```

`test_goal_behind` covers the backing and nearness rules. The launch files are Python, as ROS 2
launch files are; everything else is C++.
