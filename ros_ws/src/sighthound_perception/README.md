# sighthound_perception

The B2's semantic map of ladders. canopy's world model (`ros_ws/src/canopy`) maps rooms, camera
coverage and objects over the SLAM map, with a SAM 3.1 detector per depth camera of the sensor
profile. The detector asks for 31 phrases (ladders, look-alikes such as tripods and hand trucks,
and furniture); only objects canopy labels `ladder` reach `/ladders`. This package gives canopy the
B2's values and puts the map's ladders on `/ladders` under ids that hold for the run (`L1`, `L2`,
...; kept in `<world_dir>/ladder_ids.txt`, so a restart or a resumed world keeps them), with the
pose to stand at to inspect each. From close by, `ladder_localizer` fits each ladder's footprint,
heading, height, stance (fallen or upright) and library model over canopy's rough box. How this
works in detail: [docs/how-it-works.md](docs/how-it-works.md).

## Running

SAM 3.1 (`sam3_inference`'s `segment_objects` service) must run first, where the GPU is. Then, in
simulation:

```bash
ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true
```

or this package alone beside a running stack:

```bash
ros2 launch sighthound_perception semantic_map.launch.py use_sim_time:=true world_dir:=/sighthound/data/worlds/site
```

`tests/sim/run.sh <world> <seconds> semantic_gate` explores a world from scratch and scores the
map against the simulator's ladders; `tests/sim/run.sh <world> <seconds> localize_gate` places the
robot round each ladder, fits it with `ObserveLadder` and scores the fits after each station.

## Nodes

| Node | Does |
|---|---|
| `canopy` (canopy) | The world model, with `config/world_model.yaml` over canopy's own values |
| `detector_<camera>` (canopy_perception) | SAM 3.1 on the camera's keyframes, `config/detector.yaml` over canopy's |
| `ladders` (`ladder_index`) | `/ladders` with each ladder's stance and local fit, `/ladders/keepout`, `/ladders/approach` and `/ladders/viewpoints` |
| `ladder_localizer` | `/ladders/observe`: one view of a ladder from close by per goal, and `/ladders/local`. C++ |
| `floor_obstacles` | Low obstacles for the costmaps' `depth_layer`: each depth image taken into `base_footprint` with TF at its own stamp, the floor fitted in it (RANSAC, 2 cm inliers), points 5 to 60 cm above it kept once a 5 cm voxel holds one in 3 of the last 5 images, on `~/<camera>/obstacles`, and the floor's points on `~/<camera>/floor` to clear with. One node for every depth camera of the sensor profile |
| `semantic_masks` | With `semantic_layer:=true`: every 0.3 s each RGB-D camera's newest colour image goes to SAM 3.1 (`/segment_objects`) with `prompts`, and the instances come back as a label mask (`~/<camera>/label_mask`, mono8, class k for the k-th prompt) and the aligned depth's points on the same grid (`~/<camera>/points`, organised), with the image's stamp, and `~/label_info` (latched) naming the classes, for Nav2's semantic segmentation layer. C++ |
| `<camera>_lidar_depth` (`lidar_depth`) | Depth for a colour camera without its own: each lidar cloud (`/lidar/points`) projected into the camera, published as RealSense names aligned depth (`<namespace>/aligned_depth_to_color/{image_raw,camera_info}`, 16UC1 millimetres, every `period_s`), so canopy maps with the camera. One per camera of the launch argument `lidar_depth_cameras` (default `front_optical`) |

`ladder_index` interfaces (its reply to `/ladders/approach` is given up after `approach_timeout_s` when canopy does not answer):

| Direction | Name | Type |
|---|---|---|
| Sub | `/canopy/objects` | `canopy_msgs/WorldObjectArray`, latched |
| Sub | `/ladders/local` | `sighthound_msgs/LadderArray`, latched: `ladder_localizer`'s fits |
| Sub | `/ladders/vlm_stance` | `sighthound_msgs/LadderArray`, latched: sighthound_vlm's stance answers, taken only where the shape left the stance unknown |
| Pub | `/ladders` | `sighthound_msgs/LadderArray`, latched: id, canopy object id, class, confidence, footprint pose and box, sightings, stance (upright, lying or unknown, from the box's height against its longest floor side), and the local fit's pose and size where one exists (`pose_source`), its views, convergence and doubts |
| Pub | `/ladders/keepout` | `sensor_msgs/PointCloud2`, 1 Hz, map frame: a grid at 0.1 m over the box of each ladder not known to stand (lying, unknown, or upright only by a vision model's answer; the local fit's box, until the fit converged stretched along its length as far as canopy's box reaches; a box that appears or grows onto the robot leaves the floor under it out until the robot has left the box), so the costmaps and the collision monitor keep the robot off a ladder too low for their own marking band |
| Srv | `/ladders/approach` | `sighthound_msgs/LadderApproach`: a ladder id in, canopy's approach pose out, at a standoff that puts the ladder's top in the look-up posture's view (or the one asked for); without canopy's world model, the free top-in-view station nearest the robot |
| Sub | `/global_costmap/costmap` | `nav_msgs/OccupancyGrid`, latched (Nav2's) |
| Srv | `/ladders/viewpoints` | `sighthound_msgs/LadderViewpoints`: a ladder id (and the most stations wanted) in; the stations its stance needs out, free in the costmap with a clear view of it, each with its postures, in walking order from the robot |

`ladder_localizer` interfaces:

| Direction | Name | Type |
|---|---|---|
| Sub | `/ladders` | `sighthound_msgs/LadderArray`, latched: the prior of a ladder's first view |
| Sub | `<camera namespace>/color/image_raw`, `/aligned_depth_to_color/image_raw`, `/color/camera_info` | `sensor_msgs/Image`, `CameraInfo`, per camera of the config |
| Client | `/segment_objects` | `sam3_inference_msgs/SegmentObjects` |
| Action | `/ladders/observe` | `sighthound_msgs/ObserveLadder`: a ladder id (and `reset`) in; the ladder after the view, the points it added and what each camera saw out. Call it with the robot standing still, at stations 45 deg or more apart |
| Pub | `/ladders/local` | `sighthound_msgs/LadderArray`, latched: every ladder fitted so far |
| Pub | `/ladders/crops` | `sighthound_msgs/LadderCrop`: each view's crop round the ladder's mask, for the stance checker (`crops_topic`, `crop_margin`) |

## Configuration

- `config/world_model.yaml`: canopy's values for the B2: keyframe rules, footprint radius,
  speeds and dwell for planning, approach standoff, the body box the self filter drops, and
  ladders among the kinds clean-up keeps however low they lie (a ladder flat on the floor).
- `config/detector.yaml`: the ladder phrases and SAM 3.1's score threshold, with how they were
  chosen (`tests/sim/score_segmentation.py` on simulated frames with true masks).
- `config/stance.yaml`: the stance rule's thresholds, with how they were tuned; loaded by both
  `ladder_index` and `ladder_localizer`.
- `config/ladder_index.yaml`: the sightings the stance needs, the keepout grid, the standoff
  rule's camera and limits, the smallest object listed as a ladder, and how free a station must
  be.
- `config/ladder_localizer.yaml`: the cameras (by sensor profile name; the launch file looks up
  their namespaces), SAM 3.1's phrases and timeout, the fit's filters, convergence and doubts,
  and the shape match's library and limits (`models_dir`, `match.*`), with how each was measured.
- `config/lidar_depth.yaml`: how lidar points become depth pixels (splat size, depth limits).
- `config/floor_obstacles.yaml`: the depth range, the robot's own footprint, the floor fit and the
  heights an obstacle stands at, and how many images keep it, with how each was chosen.
- `config/semantic_masks.yaml`: the prompts (one class each; sighthound_navigation's
  `nav2_semantic.yaml` names the same, held equal by `tests/sim/test_semantic_config.py`), the
  score, the period and the stride.
- The cameras are the sensor profile's depth cameras (`sighthound_description`'s
  `config/sensors.yaml`): a camera added or moved there is mapped with no change here.

## Tests

```bash
colcon test --packages-select sighthound_perception
```

The gtests cover the shape match (`test_model_match`, `test_icp`, `test_model_library`), the local
fit and its masked depth (`test_ladder_fit`, `test_masked_view`), ids, the standoff and the list on
`/ladders` (`test_ladder_index`, `test_ladder_book`), the stance rule and the keepout
(`test_stance`, `test_footprint`, `test_keepout`), the stations (`test_viewpoints`, `test_viewpoint_plan`), the
depth and obstacle nodes' maths (`test_lidar_depth`, `test_floor_obstacles`, `test_semantic_mask`)
and the shared checks (`test_support`), plus the lint tests. The tests also build `match_clouds`
(not installed): `match_clouds <models dir> <clouds dir>` runs the shape match on saved ladder
clouds (`<id>.xyz` float32 points with an `<id>.json` of the floor, views and truth) and prints
each ranking.

## Why there is Python

The three launch files (`launch/*.launch.py`) are Python, as ROS 2 launch requires; every node is
C++.
