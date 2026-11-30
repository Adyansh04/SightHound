# Navigation

How the B2 knows where it is and drives to a goal: the robot adapter, FAST-LIO2 odometry, a 2D
map (slam_toolbox while mapping, AMCL on a saved map) and Nav2. The same stack runs against the
simulator and the robot; [the architecture](../architecture.md) has the picture and the packages.

## Contents

1. Running it
2. Watching it: RViz and videos
3. Odometry
4. The map and `map -> odom`
5. Nav2
6. Postures and the costmaps
7. When a part fails
8. The gates
9. On the robot

## 1. Running it

The gate starts the simulator and the whole stack, then drives the robot to goals drawn from the
map (section 8):

```bash
NAV_ARGS="odometry:=fast_lio mode:=mapping" tests/sim/run.sh site_flat 1500 nav_gate
```

Results land in `data/sim/runs/<world>_<time>/`: `nav.json`, the stack's log `stack.log`, the map
the goals were drawn from (`map_at_start.npz`) and the saved map (`map.yaml`, `map.pgm`). A saved
map is the input of a localization run (the path as the stack container sees it):

```bash
NAV_ARGS="odometry:=fast_lio mode:=localization map:=/sighthound/data/sim/runs/<run>/map.yaml" \
    tests/sim/run.sh site_flat 1500 nav_gate
```

By hand, in the stack container while the simulator runs:

```bash
ros2 launch sighthound_bringup bringup.launch.py sim:=true odometry:=fast_lio mode:=mapping
```

| Argument | Choices | What it changes |
|---|---|---|
| `odometry` | `fast_lio` (default), `sport_mode`, `ground_truth` | The source of `odom -> base_footprint`; `ground_truth` (simulation only) rules the odometry out when a run fails |
| `mode` | `mapping` (default), `localization` | slam_toolbox builds the map, or AMCL localizes on `map:=` |
| `nav` | `true` (default), `false` | Nav2 and the collision monitor |
| `front_end_params` | a YAML file | The lidar driver's cloud layout (simulator or robot) |

## 2. Watching it: RViz and videos

Two RViz views in `sighthound_navigation/rviz/`, made from Nav2's `nav2_default_view.rviz`
(nav2_bringup) with the B2's lidar cloud, Regulated Pure Pursuit's arc and point, the collision
monitor's polygon, and the top RealSense's and the rear camera's colour feeds as panels in the
right column:

- `navigation.rviz`: on a saved map with AMCL (its particles), top down.
- `mapping.rviz`: while slam_toolbox maps, with slam_toolbox's panel (from its
  `slam_toolbox_default.rviz`) and pose graph, in an orbit view that follows the robot.

In the stack container (on a laptop, after `xhost +local:` on the host):

```bash
ros2 launch sighthound_navigation rviz.launch.py config:=mapping use_sim_time:=true
```

A headless run records itself with `RECORD=true`: the simulator adds a chase camera behind and
above the B2 (`/sim/follow/color/image_raw`, 1280 x 720 at 15 Hz, not one of the robot's sensors),
and `tests/sim/record.py` draws RViz (`tests/sim/record.rviz`: the mapping view without its side
panels, the two colour feeds beside the 3D view) on a virtual display. Both are
recorded on wall time and joined side by side in `<run>/video.mp4`, RViz on the left, with
`follow.mp4` and `rviz.mp4` beside it. `RECORD_SIZE` (such as `1920x1080`) records both halves at another size,
and `RECORD_RVIZ` another view:

```bash
RECORD=true GATE_REST_S=0 GATE_GOALS=8 NAV_ARGS="odometry:=fast_lio mode:=mapping" \
    tests/sim/run.sh site_flat 1500 nav_gate
```

The video runs at the simulator's real-time factor (about 0.8).

## 3. Odometry

- `lidar_front_end` turns the driver's cloud into one layout (`x y z intensity ring time`, time
  in seconds after the scan start) and drops the robot's own body (a box in `base_link` around
  the trunk and the legs' whole swing), non-finite points and returns nearer than 0.1 m. FAST-LIO2,
  the scan and the costmaps all read its output, `/lidar/points`.
- FAST-LIO2 (`ros_ws/src/vendor/FAST_LIO`, branch `sighthound`) fuses that cloud with the trunk
  IMU (`/imu`, 200 Hz from LowState). It initialises on its first 1000 IMU samples (5 s), so the
  robot stands still for those. Its settings are in `sighthound_localization/config/fast_lio_helios.yaml`; the extrinsic
  is the lidar's emitter in `imu_link`, held to the URDF by `test_fast_lio_extrinsic`.
- `odometry_publisher` re-expresses FAST-LIO's pose in a gravity-aligned `odom` and publishes
  `odom -> base_footprint -> base_link` and `/odom`. `base_footprint` stays level and on the floor
  while the trunk pitches or rocks with the gait, so the 2D scan and the costmaps do not tilt.

## 4. The map and `map -> odom`

- `pointcloud_to_laserscan` cuts `/lidar/points` into `/scan` in `base_footprint`: points 0.25 to
  1.2 m above the floor, 0.7 to 30 m away, one beam a degree.
- Mapping: slam_toolbox (`config/slam_mapping.yaml`) adds a scan after 0.5 m or 0.5 rad of
  motion. `check_min_dist_and_heading_precisely: true` makes a turn in place count; without it
  slam_toolbox tests the distance only. A cell is marked once three scans have crossed it
  (`min_pass_through: 2`), so a map needs a turn or a few metres of walking before it fills.
- Localization: map_server and AMCL (`config/localization.yaml`) on a saved map, starting at the
  map's origin, where a mapping run started.

## 5. Nav2

- Controllers, walk then align (the trees `config/navigate_to_pose.xml` and
  `navigate_to_position.xml`): the walk follows the path to 1 m short of the goal with Rotation
  Shim over Regulated Pure Pursuit (RPP, `FollowPath`), forward only. The last metre, position
  and heading, goes to Rotation Shim over DWB (`Align`), which can also step sideways (up to
  0.4 m/s) and back slowly (up to 0.2 m/s, at a cost that keeps it for where a turn would hit
  something). Where RPP cannot start, boxed in where the 1.2 m body cannot turn on the spot (it
  sweeps 0.67 m round its centre), DWB walks the path instead and steps out sideways. The
  stations' walks use `navigate_to_position.xml`, which ends at any heading: the patrol then
  turns the robot to the ladder itself.
- The shims turn in place when the path leaves the heading by more than 1.2 rad, until within
  0.3 rad; smaller errors RPP steers out while walking at 0.35 m/s. RPP slows in tight curves,
  near obstacles and over the last 0.6 m to the goal, never below 0.1 m/s (the gait's deadband;
  the adapter lifts slower commands). A turn on the spot from a stop starts from 0.02 rad/s
  (the adapter's `vyaw_start_rps`), since RPP ramps up from the measured yaw rate in small steps.
  While walking, its fine steering reaches the gait unchanged: lifting it to the turn's
  deadband (0.15 rad/s) made the trunk rock left and right at twice the gait's own sway.
- Turns (the shim's, RPP's and Spin's) accelerate at 1 rad/s^2 and slow on sqrt(2 a error) over
  their last 0.18 rad, up to 0.6 rad/s (the adapter's cap). The goal counts as reached once the
  robot has stopped within 0.2 m and 0.25 rad of it (`StoppedGoalChecker`): a goal declared
  while the robot still turned through its heading ended up to 25 degrees past it.
- Footprint 1.2 x 0.6 m, inflation 0.75 m; local costmap 4 x 4 m, so RPP's collision check
  reaches its carrot (up to 1.2 m ahead plus the body's 0.6 m). Points of `/lidar/points` 0.15
  to 1.0 m above the floor mark obstacles in both costmaps; points up to 2 m clear them.
- Lower obstacles (a timber pile, a ladder lying flat) come from the depth cameras:
  sighthound_perception's `floor_obstacles` takes each depth image into `base_footprint` with TF
  at its own stamp, fits the floor in it and marks what stands 5 to 60 cm above that floor once a
  5 cm voxel holds it in 3 of the last 5 images (`depth_layer` in both costmaps); the floor each
  image sees clears it again.
- The site's boundary and the keep-out zones reach both costmaps through Nav2's keepout filter:
  NervROS lays its `[geofence]` zones on a mask (`/keepout_filter_mask`; with a keep-in zone, all
  outside it too), which `costmap_filter_info_server` names to the filters. canopy plans its
  exploration on the same mask (`planning.keepout_mask_topic`), so it never heads for an opening.
- With `semantic_layer:=true`, what SAM 3.1 names in the RGB-D cameras (a ladder lying flat, a
  plank, a pallet) marks both costmaps through Nav2's semantic segmentation layer
  (kiwicampus/semantic_segmentation_layer, built into the stack image): lethal from the third
  sighting of a tile, fading 3 s after it was last seen (`config/nav2_semantic.yaml`).
- AMCL uses the omni motion model (the trot drifts sideways) with low odometry noise (alpha 0.1:
  FAST-LIO drifts 0.1 to 0.3 % of the distance walked), and injects random particles when its
  fit worsens, so a start pose given half a metre off converges.
- The trees' first recovery backs out 0.3 m at 0.15 m/s (Nav2's BackUp, at 0.05 m/s, is inside
  the gait's deadband). The collision monitor sits between the controller (`/cmd_vel_raw`) and
  the adapter (`/cmd_vel`) and slows the robot so that it reaches nothing within 1 s: its polygon
  is the footprint itself, its points 0.15 to 0.9 m above the floor. Points inside the polygon
  stop every motion, so a polygon larger than the footprint lets the controllers park the robot
  where it cannot move again.

## 6. Postures and the costmaps

The B2 tilts and lowers its body to point its cameras (the adapter's `SetPosture`: roll up to
0.2 rad, pitch 0.3 rad, yaw 0.3 rad, height -0.10 to +0.05 m). The lidar moves with the trunk, so
the floor moves in the lidar's view; it must not move in the costmaps:

- The costmaps and the scan measure heights above `base_footprint`, which sits on the floor under
  the trunk (`odom -> base_footprint` has z 0). The trunk's height above it comes from the legs
  (the feet in TF, from `/joint_states`), its tilt from FAST-LIO corrected toward the IMU. A
  crouch lowers the lidar in TF by as much as the trunk drops, and the floor stays at z 0.
- FAST-LIO's own height never reaches the costmaps, so its vertical drift cannot lift or sink
  the floor out of the height band.
- Obstacles are marked only within 3 m of the lidar (`obstacle_max_range`), where a tilt error
  of 2.9 degrees would still keep the floor under the 0.15 m cut.

`tests/sim/posture_gate.py` holds each posture, and a pitch swing from up to down, against the
simulator's truth (site_flat, FAST-LIO):

| Measured | Ramping | Held |
|---|---|---|
| Trunk tilt in TF against truth | at most 0.5 degrees | at most 0.4 degrees |
| Trunk height in TF against truth | at most 38 mm | at most 14 mm |
| New lethal cells, local costmap | 0 | 0 |
| New lethal cells, global costmap | 0 to 3, at 3.1 to 3.3 m | 0 to 3 |

The global cells are real objects at the edge of the 3 m marking range (a crushed ladder lying
on the floor, its top near the 0.15 m cut) that a few centimetres of body motion bring into
range; every one is gone a few seconds after the robot stands level again, and the scan matches
the one before the posture. slam_toolbox and AMCL take no scan while the robot stands still, so
a posture never reaches the map.

### Scanning a ladder top to bottom

Standing still in front of a ladder, the robot points its front colour camera low (nose down
0.3 rad, crouched 0.10 m), level, and high (nose up 0.3 rad, raised 0.05 m). With the camera's
43 degree vertical field that reaches 39 degrees above and below level, so the top of a ladder
of height H is in view from about (H - 0.6) / 0.72 + 0.4 m away (3 degrees to spare): 2.1 m for
a 1.8 m step ladder, 3.4 m for a 2.8 m extension ladder, 4.3 m for a 3.4 m leaning ladder.
Closer, the feet stay in view and the label is larger; further, the top fits.

`tests/sim/ladder_scan.py` checks it on every standing ladder of a world. The robot is placed
(or, with `LADDER_REACH=navigate`, walks with Nav2) in front of the ladder's climbing side, takes
the three postures starting from joint lock, and counts the ladder's height as seen when it
projects inside a frame with no wall, column, slab or stacked timber in between. It writes
`ladder_scan.json` and per ladder the three frames side by side (the RealSense's below):

```bash
INITIAL_PHASE=standing tests/sim/run.sh site_flat 1500 ladder_scan
LADDERS="L11 L1" LADDER_REACH=navigate RECORD=true tests/sim/run.sh site_flat 1500 ladder_scan
```

Every posture settled, and every standing ladder was seen from feet to top (10 of 10 in
site_rough, 12 of 13 in site_flat) except two: a timber pile hides L3's feet from the front (a
second viewpoint is needed), and no free spot stands in front of the folded L13.

Walked there with Nav2, the robot stops within 0.35 m of the spot but 12 to 29 degrees off its
heading: Nav2's goal check passes at 0.3 rad while the robot still turns at 0.6 rad/s, and the
gait takes about half a second to stop. The scan therefore turns in place to face the ladder
once the robot stands still (Nav2's Spin, by the bearing error), and only then takes the
postures; a posture also waits until the trunk has stopped, or the adapter refuses it.

## 7. When a part fails

Every link between Nav2 and the legs fails toward standing still, and more than one layer
catches each failure:

- The adapter's watchdog: no velocity command for 0.25 s stops the robot (StopMove).
- The collision monitor stops the robot when its cloud is older than 1 s or can no longer be
  placed in TF (`source_timeout`).
- The costmaps go stale when no cloud arrives for 0.5 s (`expected_update_rate`), and the
  controller stops on a stale costmap.
- The odometry publisher goes silent when FAST-LIO's pose stops advancing for 0.5 s, so nothing
  downstream drives on a frozen pose.

`tests/sim/posture_gate.py` kills one process while the robot walks to a goal (`GATE_FAULT`) and
times how long until the truth says it stands still:

| Killed | Stopped after | First to act |
|---|---|---|
| Nav2's controller | 0.54 s | the adapter's watchdog |
| The lidar front end | 0.38 s | the collision monitor (its cloud can no longer be placed in TF) |
| FAST-LIO | 0.76 s | the collision monitor, then the silent odometry |

The adapter also never stands up a lying, damped or recovering robot on a velocity command
(StandUp is an explicit `~/stand_up`), and it checks LowState's IMU once at start (section 9).

## 8. The gates

`tests/sim/nav_gate.py` scores the stack against the simulator's truth:

1. Waits for the map, the truth, `map -> base_footprint` and Nav2.
2. Stands for 60 s: the odometry's drift at rest (`odom_rest_drift_m`).
3. Turns once in place with Nav2's Spin, so slam_toolbox fills the map around the start.
4. Draws 6 goals from the map's free space, at least 1 m from anything occupied, reachable from
   the robot and 2 m apart, each with a heading of its own, and sends each to Nav2's
   `NavigateToPose`; the heading error is taken once the robot has settled.
5. Fits the map's track to the truth's (a rigid 2D fit over the whole run) and scores each goal
   through that fit.

It passes when 80 % of the goals end within 0.45 m of the truth, nothing falls, and no map pose
lies more than 0.5 m from the fitted truth. `nav.json` also holds the odometry's error at each
goal against the truth aligned at the start (`odom_error_m`) and its drift per distance walked
(`odom_drift_pct`); these are reported, not gated, since `map -> odom` corrects them.

`GATE_INITIAL_POSE="x,y,yaw"` starts AMCL off the robot's pose (a localization run on a map
mapped from the same start): after the first turn it must be back within 0.2 m and 5 degrees
(from 0.58 m and 11.5 degrees off, it was at 0.11 m and 3.2 degrees).
`tests/sim/check_map.py` compares a saved map with its world's walls, columns and slabs after a
rigid fit: the occupied cells lie a median 4.8 cm from them in site_flat and 9.5 cm in
site_rough (one and two map cells).

`tests/sim/posture_gate.py` holds the postures of section 6 and passes when every posture
settles, no new lethal cell and no more than 3 changed scan beams are left a few seconds after
each, the map pose moves no more than 5 cm beyond the truth, the robot walks to a goal
afterwards, and it stops within the limit when its `GATE_FAULT` process is killed
(`GATE_POSTURES=false` runs only the fault). It writes `posture.json`:

```bash
NAV_ARGS="odometry:=fast_lio mode:=mapping" tests/sim/run.sh site_flat 1200 posture_gate
GATE_POSTURES=false GATE_FAULT=lio tests/sim/run.sh site_flat 900 posture_gate
```

Measured on both worlds, both modes, with FAST-LIO: every goal within 0.05 to 0.34 m of the
truth, the map within 3 to 9 cm RMS of the truth's track, FAST-LIO drifting 0.13 to 0.34 % of the
distance walked and 4 to 6 cm in a minute at rest.

## 9. On the robot

Launch with `sim:=false`, the robot's DDS network (`.env.robot`) and
`front_end_params:=<sighthound_localization>/config/lidar_front_end.yaml` (rslidar_sdk's layout:
absolute `timestamp` in seconds, `ring`). Then check, in this order, what the simulator cannot
show (an e-stop holder present, low speed first):

1. One clock. rslidar_sdk stamps with the host's clock (`use_lidar_clock: false`) unless the lidar
   is synced by PTP. `lidar_front_end` warns when a cloud is stamped more than 0.5 s off the clock;
   with a lidar on its own clock FAST-LIO diverges and the collision monitor holds the robot.
2. The IMU. The adapter checks LowState's IMU once while the robot stands still: an error means
   the quaternion order (w, x, y, z), the axes or the units (m/s^2) differ from what it assumes.
   It also reports LowState gaps.
3. The time offset. `time_offset_lidar_to_imu` in `fast_lio_helios.yaml` is 0 in simulation, where
   both share the physics clock; on the robot, fit it from rotation traces (or LiDAR_IMU_Init),
   since LowState is stamped on receipt.
4. The body box. Stand, crouch and tilt with the lidar recording: no return of the robot's own
   head or legs may reach `/lidar/points` (`body_box_*_m` in `lidar_front_end.yaml`), or the
   collision monitor stops the robot for itself.
5. Unitree's own obstacle avoidance. Switch it off explicitly; whether it changes Move commands on
   the B2 is not documented.
6. Standing up. The adapter never stands up a lying, damped or recovering robot on a velocity
   command; call `/adapter/stand_up` first.
7. Speed. FAST-LIO is tested at 0.35 m/s (Nav2) and capped at 0.4 m/s (adapter); a Go2 report saw
   FAST-LIO2 fail near 0.5 m/s.

The simulator walks with a learned policy (rl_sar's), not Unitree's controller, so values that
depend on how the gait responds were measured on a stand-in. They are few, and conservative for
a controller that responds better; check each on the robot:

| Value | Where | Measured on the simulated gait |
|---|---|---|
| Smallest walking and turning commands: 0.1 m/s, 0.15 rad/s | `adapter.yaml` `velocity.*_min_*` | it barely walks below 0.1 m/s; a lower real deadband only makes these floors redundant |
| Turn acceleration: 1.0 rad/s^2 | `nav2_params.yaml` `max_angular_accel`, `rotational_acc_lim` | 0.6 rad/s in about 0.5 s; a quicker controller slows a turn a little earlier than it needs |
| Goal tolerances: 0.2 m, 0.25 rad | `nav2_params.yaml` `general_goal_checker` | a stop lags about 0.5 s; if a real robot coasts further, a goal never settles |
| Posture settling: 0.03 rad held 0.3 s, 5 s timeout | `adapter.yaml` `posture.*` | Unitree's own posture controller may settle slower or faster |

The rest (footprint, heights, ranges, staleness, the planner, AMCL, FAST-LIO, the postures'
limits) does not depend on the gait.

Known limits of the 2D costmaps: the height band is measured from the floor under the robot, so a
slope ahead (a 10 degree ramp from about 0.85 m out) is marked as an obstacle, and a drop-off
(a slab edge, a shaft) is not seen at all. Outdoors on uneven ground the standard remedy is a
ground segmentation (Patchwork++) before the costmaps; drop-offs need keep-out zones from the site
map.
