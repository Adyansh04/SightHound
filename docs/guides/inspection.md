# Ladder inspection

Once the semantic map holds a ladder, the B2 inspects it from close by. It first fits the
ladder's footprint, heading, height and stance (fallen or upright) from a few views, then walks
round it to the stations its stance needs. At each station it saves every camera's sharpest
frame as evidence and searches it for the label's code. This guide covers running it, how each
step works, and how it is checked in simulation.

## Contents

1. Running
2. Fallen or upright: the stance
3. The local fit
4. Where to stand: the stations
5. The evidence and the label
6. The skills
7. Checks in simulation

## 1. Running

SAM 3.1 runs where the GPU is (see [semantic_map.md](semantic_map.md)). The stack with the
semantic map starts the ladder index, the localizer and the evidence recorder; `vlm:=true` adds
the stance checker, which needs the model server (llama.cpp with Qwen3.5-9B on
`127.0.0.1:18081`, the agent's local model):

```bash
ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true vlm:=true executor:=true
```

A mission fits and inspects one ladder:

```xml
<SubTree ID="LocalizeLadder" name="s1_LocalizeLadder" ladder="L3"
         stance="{s1_stance}" converged="{s1_converged}"/>
<SubTree ID="InspectLadder" name="s2_InspectLadder" ladder="L3" mode="full" stations_max="3"
         views="{s2_views}" label_found="{s2_label_found}"/>
```

The agent sends these as missions to the mission executor, or `sighthound_bt_executor` runs them
from a file.

## 2. Fallen or upright: the stance

A ladder's stance comes from its box: r = height / longest floor side. It is upright at
r >= 1.2, lying at r <= 0.5 when no taller than 0.8 m and at least 1.5 m long, and unknown
otherwise (`ros_ws/src/sighthound_perception/config/stance.yaml`). On canopy's boxes it needs
three sightings; on the local fit, two views. Unknown is safe: the patrol fits the ladder from
close by, and a vision-language model can settle what the fit cannot.

The keepout: Nav2 marks obstacles only 0.15 to 1.0 m above the floor, and a ladder lying flat is
about 0.1 m high. `ladder_index` publishes the floor of every ladder not known from its shape to
stand (`/ladders/keepout`) into both costmaps and the collision monitor. It covers the local fit's
box; until the fit has converged, that box is stretched along its length as far as canopy's box
reaches, since the first views may miss a long ladder's ends, never its sides. A keepout that
appears or grows onto the robot (a lying ladder confirmed right beside it) leaves the floor under
the robot out until the robot has left the box, or it would stop every move, away included. A
model's "upright" never lifts it.

The stance checker (`sighthound_vlm`) asks the model about a ladder only when its fit has two
views and still no stance, on the localizer's crop round the ladder's mask. Its answer is taken
only for a ladder whose stance is unknown, so it never overrides the geometry. Every request is
logged with its crop. The model is the local server's by default; `provider` in
`ros_ws/src/sighthound_vlm/config/stance_checker.yaml` switches to OpenAI's API (`openai`, a
vision model of the key's account) or to Claude (`anthropic`, `claude-haiku-5-5`), each with
`api_key_file` naming the key's file. Keys are read from their file and never logged;
`max_requests` caps the calls in a run (100).

## 3. The local fit

canopy's box is rough: its centre is 0.1 to 0.3 m off, its heading follows the walls, not the
ladder, and its sides run 0.2 to 0.3 m long. `ladder_localizer` refines it, one
`/ladders/observe` goal per view, with the robot standing still:

1. SAM 3.1 segments the level front camera's frame and the front RealSense's. Of the masks, the
   one whose depth lies nearest the ladder's current centre is the ladder's.
2. The depth inside the mask (the RealSense's own, the lidar's for the level camera), eroded by
   3 px, becomes points in the map.
3. Three filters drop what is not the ladder: per camera, points further than the nearest 5 %
   plus 1.3 m (seen through the ladder); points within 5 cm of the floor; and points far from
   canopy's centre (1.3 m, or its box's half diagonal plus 0.3 m for a long box).
4. The footprint is the smallest box whose sides are the 1-99 % extents of the points below
   1.2 m. The height comes from the level camera's mask top cast above the footprint's centre;
   when no view saw the top, from the points, and it is flagged a lower bound.
5. The fit converges when a view moves it less than 5 cm, 5 deg and 10 %. A view that adds no
   points leaves it as it was.

The fit's doubts keep a ladder from PASS: no mask from close by in two views, or a fit too small
for a ladder ("not confirmed"); a ladder not lying with a footprint wider than 0.9 m ("possibly
two ladders"). `ladder_index` puts the fit's pose, size and stance over canopy's on `/ladders`.

## 4. Where to stand: the stations

`/ladders/viewpoints` takes 24 candidates round the footprint: 8 bearings 45 deg apart from its
long side, each 0.8 m from the footprint (near), 1.2 m (outer: a near view's place where the near
one is blocked) and at the standoff that puts the top in the look-up view. It keeps those where
the robot's footprint (1.2 x 0.6 m plus 0.05 m each side, facing the ladder) covers no lethal cell
of the global costmap and whose line of sight to the ladder is clear, then takes what the stance
needs:

| Stance | Stations, in order | Postures at each |
|---|---|---|
| Upright or unknown | front, side, top in view, back, other side | look down, level, look up (the top station: look up) |
| Lying | both long sides, both ends, then along the sides every 1.0 m out to the ends | sides: level, look down; ends: look down, level |

A view takes the free candidate within 45 deg of its bearing ranked first by a sight line that
passes no wall close by the ladder (no lethal cell from 0.5 to 0.2 m outside its box), then by
room to turn on the spot (the footprint free at every heading, checked every 30 deg; the walk
ends with any heading), then by the nearest bearing, the near ring before the outer one. A
station without either is a last choice, not dropped. Each view also gets a second choice
(`alternate`), walked after the first choices and only when its first choice could not be
reached. Round a box no converged fit has settled, the near stations keep 0.15 m further back.
The stations come in walking order from the robot, and the answer says how many candidates were
dropped and why (where the robot would stand, the view, or no way there) and which views have no
station.

Only candidates the robot can walk to count: a flood fill over the global costmap from where it
stands, its centre crossing no inscribed cell, drops the others, and the shortest walk picks the
first station. A ladder in a corner, whose views' windows leave fewer than 3 stations, takes its
missing views from any free side, farthest from the stations so far first; a lone free spot gives
its views turned 17 deg either side too, and the ladder is flagged `one_viewpoint`, NEEDS_REVIEW
at best. Each view left without a station goes out on the ladder in `/ladders` (`gaps`: its side
and why: no way in, blocked, or taken by another view). The image index and the found list keep
it, and the protocol lists it under the views not taken, with "not reached" for a side that had a
station and no frame from it.

At a station the patrol turns the robot to the part of the ladder the station looks at (its
`along_m` on the newest `/ladders` fit) from wherever the walk stopped, and corrects that turn
once (under 3 deg it does not turn). One view then refines the fit, and the robot turns to the
refined fit, corrected once more the same way, before its postures.
`InspectLadder` and `LocalizeLadder` clear both costmaps and wait 2 s before asking, so marks the
robot left behind block nothing.

## 5. The evidence and the label

`/inspection/capture` (`sighthound_inspection`'s `evidence_recorder`) saves one view: from each of
the two front cameras (every station faces the ladder), the sharpest frame of a burst of five, as
`<runs_dir>/<run>/evidence/<ladder>/<nnn>.jpg`. Beside each frame, a JSON sidecar holds the
camera's pose in the map and its intrinsics, the station, posture, sharpness and the codes found;
`front_depth`'s aligned depth is saved as `<nnn>.depth.png` (millimetres). The evidence id
(`L3-007`) is what every verdict cites. Each view is reported on `/inspection/events`.

After each view, and whenever the ladder's box on `/ladders` moves 5 cm or turns 0.05 rad, the
recorder rewrites `<ladder>/index.json`, the image index NervROS's review
reads: per frame the side it shows (the camera's bearing against the ladder's long side, named as
the stations are), the ladder's box in pixels and how much of each height band (bottom and top
0.4 m, the middle between) is in view, from the ladder's newest `/ladders` entry; and the flags
the review's rules read (`lying` from the stance, `not_confirmed` and `possibly_two` from the local
fit's doubts, `fit_not_converged`, `height_lower_bound`). Frames whose box covers under 5 % of the
image are left out. `evidence/found.json` lists every ladder on `/ladders` with its box, so the
review can name a ladder that was found but never photographed.

Each saved frame is searched for the label's code, and while none reads, the burst's next
sharpest frames too (3 in all): AprilTag 36h11, ArUco 6x6 and QR. A code counts as
readable with enough pixels per cell (AprilTag 3, ArUco 2.3, QR 3 px a module) and under 40 deg
of skew; with depth at its centre it is placed in the map. In simulation, tags read from the ring
stations themselves (0.8 to 1.5 m), so both worlds put an AprilTag on every label. A QR code on
the same label does not read from the robot's camera: its 1.2 mm modules need about 0.4 m, where
the label leaves the frame. A close-up for QR waits for the venue's label and camera.

## 6. The skills

| Skill | What it does | Hands on |
|---|---|---|
| `LocalizeLadder` | Walks to the ladder's approach pose, then to two stations 0.8 m from it, and takes two views at each: level (feet, a ladder on the floor) and nose up (the top) | stance, converged |
| `InspectLadder` | `full`: walks the stations, and per posture saves the evidence and refines the fit. `log_only`: one view from the approach pose, the ladder logged as not inspected | views, label found |

Both level the body before walking, since the adapter refuses to walk while a posture is held.
A station that cannot be reached, or a view that fails, is skipped.

## 7. Checks in simulation

```bash
NAV_ARGS="mode:=static" tests/sim/run.sh test_stances 2400 localize_gate
NAV_ARGS="mode:=static map:=/sighthound/data/sim/runs/<run>/world/map.yaml" tests/sim/run.sh site_flat 3000 inspect_gate
GATE_DRIVER=tree GATE_INSPECT=true tests/sim/run.sh site_flat 9000 semantic_gate
NAV_ARGS="mode:=static map:=/sighthound/data/sim/runs/<run>/world/map.yaml" tests/sim/run.sh site_flat 3600 ladder_dataset
```

The gates teleport the robot, which slam_toolbox cannot follow (its map drifts and grows ghost
walls), so they run on ground-truth odometry with `map -> odom` fixed: `NAV_ARGS="mode:=static"`,
plus the saved map of the site for the stations (`map:=` a `map.yaml` from an exploring run).

- `localize_gate` places the robot round each ladder from canopy-like priors (centre off by
  0.2 m, a box along the map's axes), fits it, and scores the fit against the simulator's truth
  after each station, with the keepout over every lying ladder.
- `inspect_gate` does what `InspectLadder` does at every ladder of a world, with the robot placed
  at each station: the stations per stance, a frame from every camera with its pose, and the
  label codes read (none read as the wrong ladder).
- `semantic_gate` with `GATE_INSPECT=true` is the patrol end to end: it explores, then runs
  `LocalizeLadder` and `InspectLadder` on every ladder found, and scores the stances, the views
  and the tag labels.
- `ladder_dataset` is a dataset rather than a check: the views the inspection takes of every
  ladder, at the stations its rule picks round the true footprint and in their postures, with the
  robot placed at each. Per view: the RealSense's colour and depth, the level camera's colour and
  the lidar projected into it, the scan, every camera's intrinsics and pose, and the evidence
  recorder's own frames and sidecars; SAM 3.1's mask of the ladder in both images comes after,
  with the simulator down (`ladder_dataset.py <run> --masks`). Written as three datasets, one per
  sensor setup (RealSense RGB-D, both cameras with a fused cloud, level camera with lidar), with
  bags of the run for replaying it without the simulator (`tests/sim/ladder_dataset.py`). The
  project reconstructs no ladder in 3D: the review works on the photos with their depth.

The agent drives the same skills from its chat. `tests/sim/agent_run.py` plays a script of
prompts into the NervROS window (rendered offscreen on the GPU) and records it; `WORLD_FROM`
resumes a saved world so a test can start at the ladders:

```bash
WORLD_FROM=data/sim/runs/<run> AGENT_SUITE=tests/sim/agent_scripts/inspect_saved.txt tests/sim/run.sh site_flat 3600 agent_run
AGENT_MODEL=gpt-6-luna AGENT_SUITE=tests/sim/agent_scripts/explore_then_inspect.txt tests/sim/run.sh site_flat 4200 agent_run
```

Measured on 17 Nov (RTX 5090, `mode:=static`):

| Check | Result |
|---|---|
| `inspect_gate`, site_flat | Passes. Stations free of the 5 an upright ladder needs: 5 for seven ladders, 4 for two, 3 for two, 2 for L3 (leaning on the north wall), none for L4 (leaning on the inner wall among three other ladders); the lying L7, 1 of 2. The AprilTag and ArUco labels read, no code read as the wrong ladder, none of the 11 QR labels (1.2 mm modules) |
| `localize_gate`, test_stances | After four stations, 90 % of fits within 0.06 m of the centre, 2 deg of the heading and 0.14 m of the length; 5 of 10 converged. Fails on one ladder: a lying extension ladder whose stabilizer bar the trimmed fit leaves out (0.47 m wide against 0.93 m) |
| Agent, saved world, local Qwen | "Go to ladder L1 and inspect it": walked, fitted and inspected from 4 stations, 10 views. "Take pictures of ladder L2 from three sides": 3 stations, 7 views |
| Agent, from scratch, Claude Haiku | Explored for 9 minutes, then "Inspect ladder number 1": it stopped the exploration, fitted and inspected L1 in 5 minutes |
