# sighthound_perception

The B2's semantic map of ladders. canopy's world model (`ros_ws/src/canopy`) maps rooms,
camera coverage and objects over the SLAM map, with a SAM 3.1 detector per depth camera of the
sensor profile asking for ladders only. This package gives it the B2's values and puts the map's
ladders on `/ladders` under ids that hold for the run (`L1`, `L2`, ...; kept in
`<world_dir>/ladder_ids.txt`, so a restart or a resumed world keeps them), with the pose to stand at
to inspect each. From close by, `ladder_localizer` fits each ladder's footprint, heading, height and
stance (fallen or upright) over canopy's rough box.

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
map against the simulator's ladders (`tests/sim/semantic_gate.py`); with `RECORD=true` it records
`rviz/semantic_map.rviz` beside the simulator's chase camera. `tests/sim/run.sh <world> <seconds>
localize_gate` places the robot round each ladder, fits it with `ObserveLadder` from canopy-like
priors and scores the fits after each station (`tests/sim/localize_gate.py`).

## How a ladder gets into the map

1. canopy takes a keyframe per camera and view: the base still for `settle_s`, the camera
   holding its view (a posture's tilt counts), and the view new against the camera's recent
   keyframes (10 deg turned or 0.3 m moved). It keeps the keyframe's depth and poses.
2. The camera's detector queues the keyframes and asks SAM 3.1 about each in turn, so the robot
   walks on while the model works; `/detector_<camera>/queue` says how many wait.
3. canopy lifts each mask with the keyframe's depth (0.25 to 4.5 m), drops points inside the
   B2's own body box, and associates it with the objects nearby; a second sighting confirms it.
4. `ladder_index` republishes the confirmed ladders on `/ladders`, less objects too small to be a
   ladder (fragments and false detections), each with its stance from the box's shape. A track
   that sits on another of the same matched model (centres within half the ladder's width, headings
   equal modulo pi) is the same ladder tracked twice: the higher id is left out.
5. Near a ladder, each `/ladders/observe` goal adds one view to its local fit (below);
   `ladder_index` puts the fit's pose, size and stance over canopy's.

## The local fit

canopy's box is rough: its centre is 0.1 to 0.3 m off, its heading follows the walls, not the
ladder, and its sides are 0.2 to 0.3 m too long. `ladder_localizer` refines it from where the robot
stands, one `ObserveLadder` goal per station:

1. It waits for frames taken after the robot settled, from each camera of
   `config/ladder_localizer.yaml` (the level front camera with depth from the lidar, the front
   RealSense with its own).
2. SAM 3.1 segments each colour frame with the detector's phrases. Of the masks, the one whose
   depth lies nearest the ladder's current centre is the ladder's.
3. The depth inside the mask, eroded by 3 px, becomes points in the map. Per camera, points
   further than the nearest 5 % plus 1.3 m are what was seen through the ladder; points within
   5 cm of the floor are the floor; points far from canopy's centre are another object.
4. The footprint is the smallest box whose sides are the 1-99 % extents of the points below 1.2 m.
   The height comes from the level camera's mask top, cast above the footprint's centre; when every
   view cut the top, it comes from the points and is only a lower bound.
5. The stance is the shape rule (`config/stance.yaml`) on the fit, once two views added points.
   The fit is converged when a view moved it under 5 cm, 5 deg and 10 %. No mask in two views, or
   a fit too small for a ladder, flags it not confirmed; a ladder not lying with a footprint wider
   than one ladder flags it possibly two.
6. The shape match names the ladder's model in the asset library (`models_dir`: build.py's
   manifests and their `surface` samples). Every sound model is fitted to the points by ICP from
   the footprint (heading, position, a tilt for leaning types); the score is the points' mean
   distance to its surface plus a share for its surface a camera had in view with no point near
   it. A model is named only when it fits within `match.max_error_m`, the best with other facts
   scores `match.min_margin_m` worse, and cameras saw the ladder from two places; otherwise
   `model` stays empty. The name, its error and margin, and where the model sits go out with the
   fit (`model`, `model_error`, `model_margin`, `model_pose` on `/ladders`). On the 17-ladder run
   of 28 Nov 2026: 12 named right, none wrong, 5 left unnamed; live in the localize gate: 11
   named right, none wrong, 6 left unnamed.

## Where to stand

`/ladders/viewpoints` answers where to inspect a ladder from. Of 24 candidates round its footprint
(8 bearings 45 deg apart from its long side, each 0.8 m from the footprint, at the standoff that
puts the top in the look-up view, and 1.2 m from the footprint for a near view where the first ring
is blocked), it keeps those where the robot's footprint (1.2 x 0.6 m plus 0.05 m each side, turned
to face the ladder) covers no lethal cell of the global costmap and whose line of sight to the
ladder is clear, then takes what the stance needs: upright or unknown, the front, a side, the top-
in-view station, the back and the other side (looking down, level and up at each near one); lying,
both long sides (level, then down), its ends (down, then level), and more along the sides every
`lying_step_m` (1.0 m) out to its ends, square to the part in front of each. A blocked bearing takes
the nearest free one within 45 deg. A view takes a station whose sight line passes no wall close by
the ladder first (no lethal cell from 0.5 to 0.2 m outside its box), then one where the footprint is
free at every heading (the robot can turn on the spot there to face the ladder), and the others only
where none of those serves it; the stations along a lying ladder need room to turn. Round a box no
converged local fit has settled, the near stations keep 0.15 m further back.

Only candidates the robot can walk to stay: a flood fill from where it stands over the global
costmap, its centre crossing no inscribed cell (`reach_*`), drops the others as out of reach, and the
station with the shortest walk comes first in the walking order. A ladder in a corner, whose views'
45 deg windows find fewer than `fill_to` (3) stations, gets its missing views filled from any free
side, farthest from the stations so far first; a lone free spot gives its views at 17 deg either
side too, and the ladder is flagged `one_viewpoint` (NEEDS_REVIEW at best). Each view left without a
station goes out on the ladder in `/ladders` (`gaps`: the side, and why: no way in, blocked, or
taken by another view), for the image index and the protocol. After the first choices come second
choices, one per view (`alternate`, with its view's number in `target`), which the patrol walks to
only for a view whose first choice it could not reach.

For a full inspection (all the stance's stations) of a ladder whose model the localizer named, one
more first choice looks closely at its label (`label` on the station): the model's label box,
placed on `/ladders` as `label_position` and `label_normal`, seen square from `label_gap_m`
(0.6 m, camera to label), level and nose up; where that spot is blocked, it swings round the label
`label_swing_rad` either way, then steps `label_step_m` back. It serves none of the stance's views,
so the gaps and the one-viewpoint flag stay as they were; the patrol takes its views with the
purpose `label`.

## Nodes

| Node | Does |
|---|---|
| `canopy` (canopy) | The world model, with `config/world_model.yaml` over canopy's own values |
| `detector_<camera>` (canopy_perception) | SAM 3.1 on the camera's keyframes, `config/detector.yaml` over canopy's |
| `ladders` (`ladder_index`) | `/ladders` with each ladder's stance and local fit, `/ladders/keepout`, `/ladders/approach` and `/ladders/viewpoints` |
| `ladder_localizer` | `/ladders/observe`: one view of a ladder from close by per goal, and `/ladders/local`. C++ |
| `floor_obstacles` | Low obstacles for the costmaps' `depth_layer`: each depth image taken into `base_footprint` with TF at its own stamp, the floor fitted in it (RANSAC, 2 cm inliers), points 5 to 60 cm above it kept once a 5 cm voxel holds one in 3 of the last 5 images, on `~/<camera>/obstacles`, and the floor's points on `~/<camera>/floor` to clear with. One node for every depth camera of the sensor profile |
| `semantic_masks` | With `semantic_layer:=true`: every 0.3 s each RGB-D camera's newest colour image goes to SAM 3.1 (`/segment_objects`) with `prompts`, and the instances come back as a label mask (`~/<camera>/label_mask`, mono8, class k for the k-th prompt) and the aligned depth's points on the same grid (`~/<camera>/points`, organised), with the image's stamp, and `~/label_info` (latched) naming the classes, for Nav2's semantic segmentation layer. C++ |
| `<camera>_lidar_depth` (`lidar_depth`) | Depth for a colour camera without its own: each lidar cloud (`/lidar/points`) projected into the camera, published as RealSense names aligned depth (`<namespace>/aligned_depth_to_color/{image_raw,camera_info}`, 16UC1 millimetres, every `period_s`), so canopy maps with the camera. One per camera of the launch argument `lidar_depth_cameras` (default the level front and rear cameras) |

`ladder_index` interfaces:

| Direction | Name | Type |
|---|---|---|
| Sub | `/canopy/objects` | `canopy_msgs/WorldObjectArray`, latched |
| Sub | `/ladders/local` | `sighthound_msgs/LadderArray`, latched: `ladder_localizer`'s fits |
| Pub | `/ladders` | `sighthound_msgs/LadderArray`, latched: id, canopy object id, class, confidence, footprint pose and box, sightings, stance (upright, lying or unknown, from the box's height against its longest floor side), and the local fit's pose and size where one exists (`pose_source`), its views, convergence and doubts |
| Pub | `/ladders/keepout` | `sensor_msgs/PointCloud2`, 1 Hz, map frame: a grid at 0.1 m over the box of each ladder not known to stand (lying or unknown; the local fit's box, until the fit converged stretched along its length as far as canopy's box reaches; a box that appears or grows onto the robot leaves the floor under it out until the robot has left the box), so the costmaps and the collision monitor keep the robot off a ladder too low for their own marking band |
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

runs `test_model_match` (the shape match on synthetic ladders: the right one among others of its
height, look-alikes with other facts, one place, leaning and lying ladders, the library's files),
`test_ladder_index` (stable ids, fragments, the standoff rule), `test_stance` (the stance
rule on the simulator's ladder boxes, the keepout grid), `test_lidar_depth` (points
land on their pixels, nearest first, within the depth limits), `test_ladder_fit` (the local fit on
synthetic step ladders at seven headings with the floor and a wall in view, a leaning ladder, long
lying ladders, two ladders side by side, a phantom, a top never seen, picking the mask, bad
parameters), `test_masked_view` (masked depth to points, the mask's top), `test_viewpoints`
(where the stations fall, the costmap checks, the stations per stance with blocked sides and a
wall, the walk's flood fill, the corner fill, why a view has no station, the walking order),
`test_floor_obstacles` (a floor seen by a tilted camera, the fit under a shaken trunk, the split
by height, persistence), `test_semantic_mask` (instances on the label grid, the best score winning,
the points on the same grid) and the lint tests. The tests also build `match_clouds` (not
installed): `match_clouds <models dir> <clouds dir>` runs the shape match on saved ladder clouds
(`<id>.xyz` float32 points with an `<id>.json` of the floor, views and truth) and prints each
ranking.
