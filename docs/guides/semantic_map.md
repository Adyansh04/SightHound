# Semantic map of ladders

The B2 explores the site with canopy's world model and finds the ladders on it: SAM 3.1 segments
each camera view, canopy lifts the masks into the map with depth, and the ladders land on
`/ladders` under ids that hold for the run (`L1`, `L2`, ...), with the pose to stand at to inspect
each. This guide covers running it, how it works, and how it is checked in simulation.

## Contents

1. Running
2. How a ladder gets into the map
3. Exploring: the behaviour tree
4. Going to a ladder
5. Checks in simulation
6. On the robot

## 1. Running

SAM 3.1 runs where the GPU is, as `sam3_inference`'s `segment_objects` service (CUDA 13 and
TensorRT 11; `ros_ws/src/sam3_inference/sam3_inference/README.md` builds its engines):

```bash
ros2 launch sam3_inference sam3_segmentation.launch.py
```

The stack with the semantic map, against the simulator:

```bash
ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true world_dir:=/sighthound/data/worlds/site
```

Then explore with the behaviour tree, which walks the site, looks around at each stop and saves
the world when done:

```bash
ros2 launch sighthound_orchestration bt_executor.launch.py tree:=missions/explore_site.xml
```

RViz on canopy's view (map, floor plan, camera coverage, rooms, objects, viewpoints, the front
camera and SAM 3.1's masks):

```bash
rviz2 -d ros_ws/install/sighthound_perception/share/sighthound_perception/rviz/semantic_map.rviz
```

## 2. How a ladder gets into the map

1. Cameras. canopy maps with both RealSense cameras (45 deg down) and the level front and rear
   colour cameras, which have no depth of their own: `lidar_depth` projects each lidar cloud
   into them as a sparse depth image (`lidar_depth_cameras`, `config/lidar_depth.yaml`). SAM 3.1
   finds 88 % of the ladders within 4 m in the level views, about half in the RealSense ones.
2. Keyframes. canopy (`ros_ws/src/canopy`) takes one frame per camera and view: the base still
   for `settle_s` (1 s), the camera holding its view over that time (a posture's tilt counts),
   and the view new against the camera's recent keyframes (turned 10 deg or moved 0.3 m). It
   keeps the keyframe's depth, camera pose and base pose.
3. A queue. Each depth camera's detector queues its keyframes and asks SAM 3.1 about each in
   turn, as soon as the last answer is in. The robot walks on meanwhile: a slow GPU only makes
   the queue longer. `/detector_<camera>/queue` holds the count; the tree waits for 0 before it
   saves.
4. Lifting. canopy lifts each mask with its keyframe's depth (0.25 to 4.5 m), whatever the delay,
   drops the points inside the B2's own body box (the rear camera sees the hind legs), and
   associates the result with the objects nearby. A second sighting confirms an object: in the
   camera pass the robot goes back to where its base stood for the first one, when that spot
   still has room to stand, and looks again at everything it glimpsed from there.
5. `/ladders`. `ladder_index` (`sighthound_perception`) republishes canopy's confirmed ladders
   under stable ids. An object under 0.5 m along every axis is not listed: a fragment of a
   ladder canopy confirmed apart from it, or a false detection.

SAM 3.1 asks only for ladders (`sighthound_perception/config/detector.yaml`: "ladder", "step
ladder", "stepladder", "extension ladder" at score 0.6). On 951 simulated frames with true masks
these found 97 % of the ladders seen whole within 4 m, with under 0.01 false ladders a frame
(`tests/sim/score_segmentation.py`, section 5).

Only SAM 3.1 needs the queue. Measured in simulation, canopy's own work stays far under SAM's
time: a depth frame into coverage under 1 ms, a keyframe's masks about 1 ms, a lidar cloud 4 to
5 ms, and the rooms and maps it publishes once a second 7 to 8 ms (34 ms at most). The world
model logs these per viewpoint.

## 3. Exploring: the behaviour tree

`sighthound_orchestration` runs BehaviorTree.CPP missions from skill macros
(`trees/library/`). `ExploreSite` asks canopy for frontier viewpoints until the map is closed,
then for coverage viewpoints until the cameras have seen it, and at each one:

1. walks there with Nav2;
2. per heading canopy plans, turns to it and looks around (`LookAround`): each posture of
   `postures` (default `look_up;look_down`), held `keyframe_s` (1.3 s) for a keyframe, then
   back to neutral;
3. reports the viewpoint reached or not.

Then it waits for the detectors' queues, has canopy clean up and saves the world. The B2's
RealSense pair looks 45 deg down, one forward and one back; tilted 0.3 rad towards level a camera
sees the ladders around it far better (section 5). Nose up lifts the front camera's view and nose
down the rear one's, so the default holds both, after the level view taken on arrival. For
cameras that look straight ahead, set `postures` empty: the tree only turns.

## 4. Going to a ladder

`/ladders/approach` (`sighthound_msgs/LadderApproach`) gives the pose to inspect a ladder from:
canopy's approach pose, facing the ladder, far enough back that its top fits the look-up
posture's view (`config/ladder_index.yaml`), or at the standoff asked for. The `GoToLadder` skill
walks there and turns to face the ladder:

```bash
ros2 service call /ladders/approach sighthound_msgs/srv/LadderApproach "{id: L3}"
```

## 5. Checks in simulation

Segmentation against the simulator's true masks (`GT_MASKS=true`; the simulation guide):

```bash
GT_MASKS=true LADDER_REACH=navigate tests/sim/run.sh site_flat 2400 ladder_scan
python3 tests/sim/segment_frames.py data/sim/runs/<run>/masks
python3 tests/sim/score_segmentation.py data/sam3_eval/<name> data/sim/runs/<run>/masks
```

The semantic map against the simulator's ladders: explores from scratch, then matches canopy's
ladders to the truth by placement, counts false ladders and measures position and height error.
`GATE_DRIVER=tree` explores with the `ExploreSite` mission instead of the gate's own loop;
`GATE_GO_TO=true` then walks to each ladder found with `GoToLadder`; `RECORD=true` records
`rviz/semantic_map.rviz` (with SAM 3.1's masks on every mapped camera's keyframes)
beside the simulator's chase camera, both at 1920 x 1080:

```bash
GATE_DRIVER=tree GATE_GO_TO=true RECORD=true tests/sim/run.sh site_flat 3000 semantic_gate
```

It writes `semantic_gate.json` in the run's folder and fails when a standing or leaning ladder is
missed, a false ladder is mapped, a ladder lies more than 0.5 m off, or a ladder is not reached:
the robot must stop within 0.5 m of the approach pose, facing the ladder within 15 deg.

A short test of the camera pass and its second looks, then the walks to the ladders found:

```bash
GATE_PASSES=coverage EXPLORE_S=420 GATE_GO_TO=true tests/sim/run.sh site_flat 2400 semantic_gate
```

## 6. On the robot

- The cameras are the sensor profile's depth cameras (`sighthound_description`'s
  `config/sensors.yaml`). Each camera's images must be stamped in
  `<name>_color_optical_frame`, which `description.launch.py` puts on the camera's URDF frame.
- SAM 3.1 runs on the operator's PC over the robot's network; its engines are built for that
  PC's GPU on first start.
- To measure on the robot: the posture tilt and settle time (`keyframe_s`, canopy's `settle_s`),
  the body box (`objects.self_box_m`), and the standoff rule's camera height and reach.
