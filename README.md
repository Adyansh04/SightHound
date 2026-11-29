# SightHound: Ladder Patrol

Project website: [sighthound-nesseler.vercel.app](https://sighthound-nesseler.vercel.app/)

A Unitree B2 quadruped that patrols a construction site, finds every ladder, inspects each one
from several sides and heights, reads its inspection label, and writes a digital safety protocol
with photo evidence, live. Built for nesseler's Challenge 2, Site Safety Patrol, at the CTRL
Construction Robotics Hackathon 2026 in Aachen.

The operator asks once ("explore the site and inspect every ladder"), approves the plan once, and
the robot does the rest on its own: it maps the site, finds the ladders, walks round each one,
tilts its body to look up and down, and hands every photo to a review that decides PASS, FAIL or
NEEDS_REVIEW by fixed rules. No unsafe ladder may ever be marked safe: anything uncertain ends
NEEDS_REVIEW.

Contents: [architecture at a glance](#architecture-at-a-glance) · [demo videos](#demo-videos) ·
[what we built](#what-we-built) · [how it works](#how-it-works) · [on the robot](#on-the-robot) ·
[key algorithms](#key-algorithms) · [running it](#running-it) · [packages](#packages) ·
[references](#references)

## Architecture at a glance

![SightHound's architecture: on the B2, the sensors feed localization, navigation and the robot adapter, and perception and inspection; on the operator side, SAM 3.1 segments the camera frames, the review judges the evidence and the NervROS agent sends one approved mission](docs/media/architecture.svg)

- **One request, one approval.** The NervROS agent turns "inspect every ladder" into a mission of
  the robot's behaviour-tree skills, and the robot runs it on its own.
- **Find.** canopy explores frontiers, then camera coverage; SAM 3.1 segments the ladders and the
  site's objects in every camera; each ladder gets a 3D fit, a stance (standing or fallen) and the
  closest model from the team's reconstructions of the venue's ladders.
- **Inspect.** The robot walks to free stations round each ladder, faces it, tilts to look up and
  down, and keeps the sharpest frame of every camera with the label read.
- **Judge.** Vision models answer the DGUV 208-016 ladder checklist on two disjoint photo sets, a
  second model confirms, and fixed rules decide PASS, FAIL or NEEDS_REVIEW, each verdict with its
  evidence and reasons.
- **Safe by construction.** Only the adapter commands motion (speed caps, a watchdog, a latched
  stop); anything uncertain is NEEDS_REVIEW, never PASS.
- **One codebase.** The same stack runs in Isaac Sim and on the real B2; only the adapter's backend
  differs.

## Demo videos

All four run in Isaac Sim on the same stack as the robot, sped up as noted.

### The venue room: the full loop

The B2 explores the room, finds the ladders (two standing, two on the floor), inspects each from
several sides with postures and reviews them. Isaac Sim's chase camera, RViz and the NervROS app
side by side, 10 times faster.

https://github.com/user-attachments/assets/e82d1c92-8af8-4260-8329-302a1f20e3fa

### Inspecting a ladder

One ladder close up: the robot walks to free stations round it, faces it, tilts its body to look up
and down and keeps the sharpest frames, 4 times faster.

https://github.com/user-attachments/assets/e7910a5a-80ca-4738-94bc-eec59831b2ab

### The review and the site report

The NervROS app's review of six ladders, four from the venue room in simulation and two
photographed by the real B2: each verdict with its reasons and photos and the site report, then the
real wooden ladder's inspection protocol in nesseler's form with the data read from its tag (a
close-up of the tag added from its print file), 2 times faster.

https://github.com/user-attachments/assets/05dcd793-174c-45e3-a431-cf9f95ceb1a8

### Reviewing a standing ladder

The agent reviews a standing step ladder live: the overview, each height band on two image sets
and closer looks at crops, then a second model. Then a full review of the same ladder: FAIL on two
feet without caps, the site report, and the defect marked on the ladder's matched 3D model, 2 times
faster.

https://github.com/user-attachments/assets/011feff7-0ed5-4f2f-ad04-a30e62e9ff10

### The Entrance: exploration

A large gallery world with 14 ladders and site equipment, explored with five cameras into canopy's
semantic map of the ground floor, 15 times faster.

https://github.com/user-attachments/assets/ad7f9d8b-a7ce-4bd4-8273-2870132083ab

### Exploration: Demo Video

https://github.com/user-attachments/assets/f28d4292-311b-4b85-a8cb-1b8a2a52060c



### Real world mapping example

The real B2's teleoperated bag from the venue (29 Nov, 02:55), replayed offline on a laptop:
FAST-LIO2 and slam_toolbox map the room from the lidar, canopy adds the room and the objects it
places, and SAM 3.1 masks the front camera (ladder, doors, desk, chair, ...), 6 times faster.

https://github.com/user-attachments/assets/448f86e1-be4e-430c-a503-a0ad382ee5c9

### Real world navigation example

The B2's Nav2 run at the venue (29 Nov, 11:03), replayed as recorded: the map slam_toolbox built
live, the nine goals given in RViz, Nav2's plans and the path walked, with canopy's room and
camera coverage on top and SAM 3.1 masks on the front camera beside it, 2 times faster.

https://github.com/user-attachments/assets/85a0e01e-c084-46f4-ab5d-54163126e6e2

### Semantic maps

canopy's map at the end of a run: the occupancy map from the lidar, and every object SAM 3.1
found in the cameras, boxed and named (ladders, doors, desks, radiators, fire extinguishers, ...).

| The Entrance, final run: 11 of its 14 ladders and the site's equipment | The Entrance in the NervROS app's 3D view |
|---|---|
| ![The Entrance's semantic map: the ground floor with the objects found boxed in red](docs/media/semantic_map_entrance.png) | ![The NervROS app showing the Entrance's semantic map in 3D with the ladders and objects labelled](docs/media/entrance_3d_view.jpg) |

![The site_flat world's semantic map, a construction site with 17 ladders explored in full, with the objects found boxed](docs/media/semantic_map_site_flat.png)

site_flat, a construction site with 17 ladders, explored in full.

## What we built

The whole pipeline, from the robot's motors to the protocol, runs in simulation and on the real
B2 from the same code; only the robot adapter's backend differs.

- **A simulated B2** in Isaac Sim 6.2 behind the robot's own Unitree DDS interface: a learned gait,
  body postures, the lidar and five cameras on their real mounts, in worlds full of ladders with
  known defects, including the team's scan of the venue room and its real ladders.
- **The robot adapter**, the only code that talks to the B2's sport API: speed limits, a watchdog
  that stops the robot when commands stop, postures (look up, look down) ramped only while
  standing, the normal and AI controllers, and a latched stop.
- **Localization and navigation**: FAST-LIO2 lidar-inertial odometry, a 2D map from slam_toolbox,
  Nav2 with keep-out zones round ladders lying on the floor.
- **A semantic map of the site** with canopy: frontier and camera-coverage exploration, SAM 3.1
  segmenting every camera view by open-vocabulary prompts (ladders and 30 site objects such as fire
  extinguishers, exit signs and gas cylinders), objects kept once their sightings agree.
- **A digital twin of each ladder**: its footprint, height and stance (standing or fallen) fitted
  from masked depth and lidar, matched by shape against the library of the venue's ladders, which
  the team reconstructed in Blender.
- **The inspection**: stations round each ladder chosen for a free, reachable view; at each, the
  robot faces the ladder, takes level, look-up and look-down views, saves the sharpest frame of
  every camera and reads the label.
- **The review and the verdict**: vision models answer the DGUV 208-016 ladder checklist on two
  disjoint sets of photos per band of the ladder, a second model confirms, and fixed rules decide.
- **The agent and the report**: NervROS turns a typed request into a mission of the robot's
  skills, runs it after one approval, and shows the map, the ladders as 3D models with their
  verdicts, every camera and the live site report; the protocol exports in German and English.

## How it works

One request and one approval, then the B2 runs the whole patrol on its own:

![How a patrol runs: move safely, find every ladder, inspect each one, judge and report; the NervROS agent turns one request into the mission for stages two and three](docs/media/pipeline.svg)

| Step | What does it | Where |
|---|---|---|
| Walk and tilt | A learned gait in the simulator, the B2's sport API on the robot; the adapter caps speeds, stops when commands stop and ramps postures only while standing | `sim/`, `sighthound_adapter` |
| Localize | FAST-LIO2 lidar-inertial odometry; slam_toolbox builds the 2D map while exploring | `sighthound_localization`, `vendor/FAST_LIO` |
| Navigate | Nav2: a planned path, Regulated Pure Pursuit to walk it, a slow final alignment; the collision monitor slows or stops; ladders lying on the floor are keep-out zones | `sighthound_navigation` |
| Explore | canopy chooses frontiers, then camera-coverage viewpoints; the B2 looks level, up and down at each | `canopy`, `sighthound_orchestration` |
| Find ladders | SAM 3.1 masks every camera by prompt; canopy keeps an object once its sightings agree | `sam3_inference`, `canopy` |
| Fit, stance and match | The ladder's box from masked depth and lidar; standing or lying from its shape; the closest model of the ladder library by shape | `sighthound_perception` |
| Stations | Candidate spots round the box, free in the costmap with a clear view and room to turn | `sighthound_perception` |
| Patrol | BehaviorTree.CPP skills: `ExploreSite`, `LocalizeLadder`, `InspectLadder` | `sighthound_orchestration` |
| Evidence | The sharpest frame of a burst per camera, the label read (tag, code, sticker text), an image index per ladder | `sighthound_inspection`, `sighthound_labels` |
| Review | Vision models answer each checklist item on two image sets; a second model confirms before any PASS | NervROS review, `sighthound_bringup/config/nervros/review/` |
| Verdict | Rules: FAIL when two answers agree on a defect, PASS only when every mandatory item is seen and confirmed safe with high confidence, else NEEDS_REVIEW; the label informs, it never decides | `review/rules.toml` |
| Agent and report | NervROS: request to mission, one approval, the protocol, the site report and live events, its 3D viewer | `nervros`, `sighthound_bringup` |

## On the robot

The B2 carries an NVIDIA Orin ("byte"); our stack runs there in its own Docker container,
beside the organisers' stack and on Unitree's DDS domain 0. The operator's laptop is cabled to the
robot's network.

![On the robot: drivers, localization, Nav2, the adapter and canopy run on the B2's Orin in Docker; SAM 3.1, the NervROS app, RViz and a keyboard stop run on the operator's laptop](docs/media/robot.svg)

What runs on the real B2 today:

- **Sensors**: the lidar at 10 Hz, the D455 colour and depth at 15 Hz, the front and rear cameras
  at 14 Hz; the front camera calibrated on the robot (reprojection error 0.15 px).
- **The adapter**: walking through the sport API, the normal and AI controllers switched while the
  robot lies, look-up and look-down postures settled within 0.05 rad, a latched stop that refuses
  every command until resumed, bound to a key for runs without the remote.
- **Localization and navigation**: FAST-LIO2 and slam_toolbox map the room while the robot walks
  (no jumps over 7.5 m of driving), and Nav2 walks to goals set in RViz at 0.2 m/s.
- **Perception**: SAM 3.1 finds the ladder in the robot's own front camera (score 0.97), served
  from the laptop GPU in about 0.5 s per frame including the transfer.

## Key algorithms

### Localization

![Localization: lidar and IMU feed FAST-LIO2, which gives odom to base_footprint; slam_toolbox builds the 2D map and publishes map to odom](docs/media/localization.svg)

FAST-LIO2 fuses lidar and IMU into smooth odometry; slam_toolbox corrects its drift against the 2D
map and publishes `map → odom`. canopy saves the map with its world (ladders, coverage), so a
resumed session names every ladder as before.

### Exploring and finding ladders

- canopy picks the next frontier, then coverage viewpoints; at each, the B2 stops and looks level,
  up and down (`ExploreSite`).
- SAM 3.1 masks every camera image for the ladder words and the site's objects; a ladder is kept
  once its sightings agree on its 3D box, named L1, L2, ... by the ladder index.
- Low obstacles the lidar misses (a ladder flat on the floor) come from the D455's floor fit into
  the costmaps, and a ladder known to lie becomes a keep-out zone and an alert.

### Inspecting a ladder

![Inspecting a ladder: approach, first views, then station after station while one is free, reachable and in clear sight, walking there and saving a view per posture; when none is left, views from where it stands](docs/media/inspection.svg)

- A standing ladder gets the front, the sides, the back and a view of its top; a lying one gets
  stations along both long sides and at both ends, looking down.
- A side that cannot be reached is recorded with its reason, so the review and the protocol say
  what was not seen.
- Each view saves the sharpest frame of a burst per camera, reads the label, and writes the
  ladder's image index (camera pose, intrinsics, the ladder's box in the image).

### From photos to a verdict

The review is NervROS's generic `review` module (Rust), set up for ladders in
`sighthound_bringup/config/nervros/review/`: the checklist after DGUV Information 208-016 (17
items, 12 of them mandatory), the rules, the prompts and the inspection form. It starts when a
ladder's inspection ends.

![The review of one ladder: the photos split into two image sets, an overview and a screening of each height band by gpt-6.2-sol with closer looks at crops, a confirmation by gpt-6.1-terra, then fixed rules; the verdict feeds verdict.json, the protocol and the site report, and the label reader fills the protocol](docs/media/review.svg)

| Step | Model | Asks and returns |
|---|---|---|
| Overview | `gpt-6.2-sol` | Per image set: the ladder type (Stehleiter, Anlegeleiter, ...) and any text in view |
| Screen each band | `gpt-6.2-sol` | Bottom, middle and top, set A and set B apart: each checklist item of that band as `ok`, `defect`, `cannot_see` or `not_applicable`, with a confidence, the images that show it and a region |
| Look closer | `gpt-6.2-sol` | The crops the model asked for, at most 3 turns and 8 crops per ladder |
| Confirm | `gpt-6.1-terra` | Only when no defect was found: the type and the mandatory items over up to 6 photos; a defect only this model sees is asked again on each set |
| Rules | none | Code: a pure function of the answers, below |
| Label | none | After the verdict: OCR (RapidOCR, Tesseract), EAN barcodes and the round inspection sticker; fills the form, never decides |

- Both models are OpenAI's (`sighthound_bringup/config/nervros/models.toml`), and no model sits in both chains. The
  models only describe what they see: every answer is JSON checked against a schema, and an
  unusable reply is asked once more with the reason.
- Limits: 30 calls and 0.50 USD per ladder. Items left unanswered at a limit keep the ladder at
  NEEDS_REVIEW.
- Every call is logged in `review/<id>/calls/` (prompt, image hashes, raw reply, tokens, cost):
  `nervros-cli review --replay` re-runs a review offline, without the network.

![The rules: each checklist item is DEFECT, OK or UNCERTAIN; any defect or a ladder on the floor makes FAIL, every mandatory item OK with the type confirmed makes PASS, anything else NEEDS_REVIEW; the inspection form turns these into take out of use, repair, a competent person's check, or fit for use](docs/media/verdict.svg)

What a review writes, per run in `data/runs/<run>/review/`:

- `<id>/verdict.json`: the verdict and the operator's final word, the agreed type, every checklist
  item's state with its reason, confidence, models and evidence photo ids, the conditions a PASS
  still lacks, and the hashes of the checklist, rules and prompt it ran with.
- `site.json`: every ladder with its verdict, pose, size and defects, FAIL first; a ladder found
  but never inspected is NEEDS_REVIEW.
- The protocol: nesseler's inspection form (after BGI 694) per ladder, in German and English, as
  HTML and PDF, each row marked in order, defect, could not be judged, by hand or not applicable,
  sealed by `evidence.sha256`.
- Live: verdicts on `/inspection/verdicts`, pins on `/inspection/markers` (red, amber, green), and
  the review window and site report in the NervROS app.

```json
{
  "object": "L2",
  "outcome": {
    "verdict": "FAIL",
    "agreed_type": "stehleiter",
    "criteria": [
      {"item": "rungs", "state": "DEFECT", "confidence": 0.857, "models": ["gpt-6.2-sol"],
       "evidence": ["L2-001", "L2-002", "L2-003", "L2-004"],
       "reason": "On the left-hand climbing face, two rungs are visible from the bottom, followed by a gap about twice the normal rung spacing."},
      {"item": "stiles", "state": "UNCERTAIN", "reason": "gpt-6.2-sol was only medium sure"}
    ]
  },
  "calls": 16,
  "usd": 0.337
}
```

## Running it

Everything runs in Docker. The simulator needs one machine with an NVIDIA GPU; the real B2 needs
its Orin, a laptop on the robot's network and an e-stop holder. Guides with more detail are in
[docs/guides](docs/guides): [simulation](docs/guides/simulation.md),
[navigation](docs/guides/navigation.md), [semantic map](docs/guides/semantic_map.md),
[inspection](docs/guides/inspection.md), [agent](docs/guides/agent.md) and
[recordings](docs/guides/recordings.md).

### Requirements

1. Docker with the compose plugin. Nothing else project-related is installed on the host.
2. For the simulator: an x86_64 machine with an NVIDIA RTX GPU, the NVIDIA container toolkit and a
   current driver. The simulator image is based on `nvcr.io/nvidia/isaac-sim:6.2.0.1`, so accept
   NVIDIA's licence and log in to NGC once (`docker login nvcr.io`). The first start compiles
   shaders for a few minutes. The simulator is the heavy part: do not run it on a machine you
   need for something else.
3. SAM 3.1 needs a GPU with CUDA 13 and TensorRT 11 where the `sam3_inference` package is built
   (its engines take about 2.6 GB of GPU memory). It is not in the stack image. The weights are
   gated on Hugging Face (request access at https://huggingface.co/facebook/sam3.1).
4. DDS: Cyclone DDS (`rmw_cyclonedds_cpp`). In simulation the simulator and the stack share the
   host's network and talk over loopback (`config/cyclonedds_sim.xml`). On the robot, Unitree's
   domain 0 on the interface cabled to it carries DDS (`config/cyclonedds_robot.xml`, the interface
   name in `ROBOT_NIC`). The two env files `.env.sim` and `.env.robot` are the only difference
   between simulation and robot.
5. The OpenAI API key: a file holding the bare key, outside the repository. NervROS reads the
   path in `ros_ws/src/sighthound_bringup/config/nervros/models.toml` (`key = { file = ... }`,
   `~/api_keys/openai_sighthound_1.key` as committed). Create that file on the machine that runs
   the NervROS app and the review, or change the path in `models.toml`. Without it the agent has
   no model. NervROS stops at 60 USD of spend.
6. Internet only for the first fetch and for the OpenAI calls. The robot's Orin needs none.

### Build

1. Clone with the submodules (canopy, NervROS and our FAST-LIO2 fork), on the laptop host:

   ```bash
   git clone --recurse-submodules https://github.com/Adyansh04/SightHound.git
   cd SightHound
   export HOST_UID=$(id -u) HOST_GID=$(id -g)
   ```

2. Fetch the B2's model and walking policy, convert the policy to ONNX (Python 3.12 with torch
   (CPU), onnx and onnxruntime), and fetch the third-party assets (Poly Haven textures and
   models; checked against their MD5):

   ```bash
   scripts/fetch_robot.sh
   python3 scripts/policy_to_onnx.py data/robot/policy/policy.pt data/robot/policy/policy.onnx
   python3 scripts/fetch_assets.py
   ```

3. Build the two images on an amd64 machine (the stack image has Nav2, RViz, FAST-LIO2's
   dependencies, Rust for NervROS and the Orin's sensor drivers; the sim image holds Isaac Sim):

   ```bash
   docker compose build stack
   docker compose --profile sim build sim
   ```

4. The arm64 stack image for the Orin: download the prebuilt one (a GitHub release, checked
   against SHA256SUMS), or build `docker/stack` on an arm64 machine as its header says:

   ```bash
   scripts/robot_sync.sh --fetch-image
   ```

5. Draw the ladder textures and labels (in the sim image) and build the ladder library (Blender
   5.3 on the host). The localizer's shape match reads the library, so the robot needs it too:

   ```bash
   docker compose --profile sim run --rm sim /isaac-sim/python.sh assets/ladders/textures.py data/assets/ladders/textures/kit
   blender -b -Y -P assets/ladders/build.py -- data/assets/ladders
   docker compose --profile sim run --rm sim /isaac-sim/python.sh assets/markers/make.py data/assets/labels
   ```

6. SAM 3.1 weights (not in the repository). Export the ONNX graphs once, with the recipe in
   [sam3_inference's README](ros_ws/src/sam3_inference/sam3_inference/README.md#models); they end
   up in `data/models/sam3/`, and the engines are built on the GPU at the first start. The OCR
   models for the label reader go to `data/models/rapidocr/`.

7. Build the ROS workspace inside the stack container, with capped parallelism (the compiler
   otherwise runs a laptop out of memory):

   ```bash
   docker compose up -d stack
   docker exec -it -w /sighthound/ros_ws sighthound-stack bash -c "source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash && source /opt/semantic_ws/install/setup.bash && MAKEFLAGS=-j4 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=OFF"
   ```

8. Build NervROS (the app and the CLI) in the same container, with its interface overlay:

   ```bash
   docker exec -it -w /sighthound/ros_ws/src/nervros sighthound-stack bash
   ```

   ```bash
   export NERVROS_EXTRA_IDL_PACKAGES="sighthound_msgs;canopy_msgs"
   ./scripts/build-overlay.sh ../sighthound_msgs ../canopy/canopy_msgs
   source scripts/ros-env.sh
   cargo build --release -p nervros-gui -p nervros-cli
   ```

### Simulation

1. Run a demo world end to end (laptop host). It starts the simulator and the stack, drives the
   B2, writes its results and tears everything down:

   ```bash
   tests/sim/run.sh venue_room
   ```

   `tests/sim/run.sh <world> [seconds] [mode]`. Worlds are the files of `sim/config/worlds/`:
   `venue_room` (the venue's room with two ladders standing and one fallen), `site_flat` (17
   ladders), `site_rough`, `entrance`, `test_open` (an empty slab). Modes: `scenario` (default),
   `walk`, `tour`, and the gates `nav_gate`, `posture_gate`, `ladder_scan`, `semantic_gate`,
   `localize_gate`, `inspect_gate`, `patrol_gate`, `ladder_dataset`, `recording_kit` and
   `agent_run`. The default time is 240 s. Useful variables: `RECORD=true` (a video of RViz beside
   the simulator's chase camera), `SHOWCASE=false` (no overview cameras), `REAL_TIME_FACTOR=0.25`
   (for a slower GPU), `NAV_ARGS="..."` (extra bringup arguments).

2. Results land in `data/sim/runs/<world>_<time>/`: `sim.log`, `stack.log`, `report.json` and the
   camera frames, plus `video.mp4` with `RECORD=true`. The gates that need perception
   (`semantic_gate`, `localize_gate`, `inspect_gate`, `patrol_gate`, `agent_run`) wait for the
   `/segment_objects` service, so start SAM 3.1 first, where it is built (step 6 above):

   ```bash
   ros2 launch sam3_inference sam3_segmentation.launch.py use_sim_time:=true
   ```

3. The full demo with the agent, a patrol from one request (needs SAM 3.1 and the OpenAI key).
   `agent_run` plays a scripted request and approves it, recording the app:

   ```bash
   RECORD=true tests/sim/run.sh site_flat 6000 agent_run
   ```

4. To drive it yourself and use the app, start the pieces by hand. On the laptop host start the
   simulator (`HEADLESS=false` opens Isaac Sim's window, `WORLD` picks the world):

   ```bash
   docker compose --env-file .env.sim --profile sim up -d
   docker exec -it -e WORLD=venue_room sighthound-sim /isaac-sim/python.sh /sighthound/sim/sim.py
   ```

5. In a second shell, start the stack with the semantic map and the mission executor, in the
   stack container (SAM 3.1 running as in step 2):

   ```bash
   docker exec -it -w /sighthound sighthound-stack bash -c "source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash && source /opt/semantic_ws/install/setup.bash && source ros_ws/install/setup.bash && ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true executor:=true"
   ```

6. Open RViz (a third shell; run `xhost +local:` on the host first):

   ```bash
   docker exec -it -w /sighthound sighthound-stack bash -c "source /opt/ros/jazzy/setup.bash && source ros_ws/install/setup.bash && ros2 launch sighthound_navigation rviz.launch.py config:=mapping use_sim_time:=true"
   ```

7. Open the NervROS app in the stack container (the profile is the B2's), and type the request,
   for example "inspect every ladder":

   ```bash
   docker exec -it -w /sighthound/ros_ws/src/nervros sighthound-stack bash -c "source scripts/ros-env.sh && cargo run --release -p nervros-gui -- --profile ../sighthound_bringup/config/nervros/nervros.toml"
   ```

8. The profile starts observe-only and supervised: arm the robot in the app, read the mission it
   shows (explore the site, find and inspect each ladder, review, report), and approve it once.
   The robot then runs the whole patrol by itself. The Review tab shows each ladder's verdict and
   evidence; the protocol exports from there or from the CLI (last section).

9. Teardown (laptop host):

   ```bash
   docker compose --profile sim down
   ```

### On the real B2

The stack runs in a container on the B2's Orin (arm64, JetPack 6), on Unitree's DDS domain 0.
SAM 3.1, the app and RViz run on the laptop, cabled to the robot's network
(192.168.123.0/24; give the laptop the static address 192.168.123.99/24 and set `ROBOT_NIC` in
`.env.robot` to its interface name). Do all of this with an e-stop holder beside the robot, at low
speed first. Nothing in this section is run without the operator saying so.

1. Copy the checkout, the ladder library, the OCR models, SAM 3.1's ONNX graphs and the arm64
   image to the Orin (laptop host; `ssh b2` is the robot's address in `~/.ssh/config`):

   ```bash
   scripts/robot_sync.sh icom@<robot>
   ```

2. Stop the organisers' drivers and motion program on the Orin first (`robot_stack.sh` refuses to
   start while `rslidar_sdk_node`, `realsense2_camera_node`, `xsens_mti_node`, `FSM_b2.py` or
   `mononavi` run, since they hold the lidar, the camera and the sport API). Then load the image,
   start the container and build the workspace, capped for the Orin's memory (on the Orin, in the
   synced checkout):

   ```bash
   scripts/robot_stack.sh setup
   ```

3. Start the drivers and the stack on the Orin. This runs `robot.launch.py`: the lidar, the D455
   and the two Unitree cameras, the adapter, FAST-LIO2, slam_toolbox, Nav2 and the collision
   monitor. `motion_mode:=normal` is the controller that takes posture calls; the default `ai` has
   none. Other bringup arguments pass through:

   ```bash
   scripts/robot_stack.sh launch motion_mode:=normal semantic_map:=true executor:=true
   ```

   To localize on a saved map instead of mapping, add `mode:=localization map:=<map.yaml>`.

4. Start SAM 3.1 on the laptop's GPU, on the robot's DDS domain, so the Orin's canopy can call
   `/segment_objects`:

   ```bash
   ros2 launch sam3_inference sam3_segmentation.launch.py
   ```

5. Check the graph before anything moves (on the Orin, in `scripts/robot_stack.sh shell`): every
   sensor at its rate, the TF chain `map`, `odom`, `base_footprint`, `base_link`, and each camera's
   info. It sends nothing to the robot.

   ```bash
   python3 scripts/smoke_check.py
   ```

6. Stand the robot up and test the stop. On the Orin, in `scripts/robot_stack.sh shell`. The
   adapter is the only node that commands the robot; the services below are its own. The remote's
   R1+R2 does what `stop` does, and R2+A resumes; the log must say `Remote seen on LowState`
   before the first walk:

   ```bash
   ros2 service call /adapter/stand_up std_srvs/srv/Trigger
   ros2 service call /adapter/stop std_srvs/srv/Trigger
   ros2 service call /adapter/resume std_srvs/srv/Trigger
   ros2 service call /adapter/stand_down std_srvs/srv/Trigger
   ros2 service call /adapter/select_normal std_srvs/srv/Trigger
   ros2 service call /adapter/select_ai std_srvs/srv/Trigger
   ros2 action send_goal /adapter/set_posture sighthound_msgs/action/SetPosture "{preset: look_up}"
   ```

   `stop` is latched: no velocity or posture command is obeyed until `resume`. The controller
   switches work only while the robot lies down. Postures go out only while it stands still and
   ramp slowly; presets are `look_up`, `neutral` and `look_down`. Motion stops 0.25 s after the
   last `/cmd_vel`. Speeds are capped at 0.4 m/s and 0.6 rad/s.

7. Drive by hand, at 0.2 m/s to start (on the Orin, in the container shell; keys i forward, comma
   back, j and l turn, J and L sideways, k or space stop, q and z faster or slower). A button page
   (postures, stand up, lie down, stop, resume, controller) is at http://192.168.123.222:8091:

   ```bash
   python3 tests/robot/posture/teleop_keys.py --speed 0.2 --turn 0.4
   ```

   ```bash
   python3 tests/robot/posture/robot_panel.py
   ```

8. RViz and Nav2 goals on the laptop (host: `xhost +local:`, with `.env.robot` and `ROBOT_NIC`
   set). Click "2D Goal Pose" in RViz and the robot walks there at up to 0.2 to 0.35 m/s:

   ```bash
   docker compose --env-file .env.robot up -d stack
   docker exec -it -w /sighthound sighthound-stack bash -c "source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash && source ros_ws/install/setup.bash && ros2 launch sighthound_navigation rviz.launch.py config:=mapping"
   ```

9. Record a bag on the Orin (profiles `gait`, `mapping`, `sensors`, `ladder`; stop with Ctrl-C;
   the report gives rates, noise and the postures reached):

   ```bash
   ros2 launch sighthound_dataset record.launch.py profile:=mapping
   ros2 run sighthound_dataset bag_report data/recordings/<session>/bag
   ```

10. Start the exploration and inspection from the app on the laptop (it needs the OpenAI key
    file, as above). Pull the Orin's evidence runs to the laptop while it works, so the app
    reviews them live; then open the app as in the simulation, arm the robot, approve the mission
    once:

    ```bash
    scripts/robot_sync.sh --pull-runs icom@<robot>
    ```

    The robot walks, finds each ladder, inspects it from several sides and heights, and the app
    fills the protocol. Press the remote's R1+R2 at any time to stop.

11. Shutdown. Return the robot to Unitree's own mode: lie it down, switch to the `ai`
    controller, then stop our container (the adapter sends StopMove as it exits). Restart the
    organisers' drivers and motion program as they set them up:

    ```bash
    ros2 service call /adapter/stand_down std_srvs/srv/Trigger
    ros2 service call /adapter/select_ai std_srvs/srv/Trigger
    ```

    ```bash
    scripts/robot_stack.sh stop
    ```

### The review offline

On a saved run (`data/runs/<run>`, as the evidence recorder wrote it), in the stack container. It
needs the OpenAI key for a fresh review; `--replay` needs no network:

```bash
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --object L3
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --replay
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --export --lang de
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --export --lang en
```

`--replay` re-runs the verdict rules from each call's log. `--export` writes one printable sheet
per ladder to `<run>/review/protocol-de/` (or `protocol-en/`) and seals the evidence in
`review/evidence.sha256`; `--verify` names any file changed since. A verdict is PASS, FAIL or
NEEDS_REVIEW, and anything uncertain is NEEDS_REVIEW.

## Packages

The ROS 2 workspace is `ros_ws/src/`. Our packages are named `sighthound_<responsibility>`, their
interfaces live in `sighthound_msgs`, and `sighthound_bringup` composes the stack for the simulator
or the robot. canopy and NervROS are git submodules (our commits on their `sighthound` branches), as
is our FAST-LIO2 fork under `vendor/`. The rows follow the pipeline, from the robot to the review.

| Package | Language | Responsible for | Main nodes or tools |
|---|---|---|---|
| [sighthound_adapter](ros_ws/src/sighthound_adapter/README.md) | C++20 | The only client of the B2's sport API. Every motion command passes its speed limits and watchdog; it also changes posture (look up, look down) while the robot stands still. Takes `/cmd_vel`, talks to the sport API and motion switcher, serves the `SetPosture` action. | `adapter` |
| [sighthound_description](ros_ws/src/sighthound_description/README.md) | URDF, YAML | The B2's URDF and the one sensor profile (`config/sensors.yaml`: lidar, cameras, topics, frames, intrinsics) that the simulator and the stack both read. | `description.launch.py` |
| [sighthound_localization](ros_ws/src/sighthound_localization/README.md) | C++20 | Odometry, `odom -> base_footprint -> base_link` and `/odom`. Cleans the lidar cloud for FAST-LIO2 and turns its output into a gravity-aligned odometry, with a divergence check that stops odometry if the match jumps. | `lidar_front_end`, `odometry_publisher` (runs FAST-LIO2 beside them) |
| [sighthound_navigation](ros_ws/src/sighthound_navigation/README.md) | C++20, YAML | Mapping, localization and navigation configuration: slam_toolbox (mapping) or AMCL (saved map), Nav2, the lidar scan, and one Nav2 behaviour-tree condition. Ladders on the floor become keep-out zones in the costmaps. | `pointcloud_to_laserscan` (config), `is_goal_behind` BT condition, `navigation.launch.py`, `rviz.launch.py` |
| [sam3_inference](ros_ws/src/sam3_inference/sam3_inference/README.md) and `sam3_inference_msgs` | C++20 | SAM 3.1 open-vocabulary instance segmentation on TensorRT, served as the `segment_objects` service (an image and phrases in, instance masks out). canopy's detectors and `ladder_localizer` call it. The messages package holds the service so clients build without CUDA. | `sam3_segmentation_node`, `export_sam3.py` |
| [sighthound_perception](ros_ws/src/sighthound_perception/README.md) | C++20 | The B2's ladder map. Puts canopy's ladders on `/ladders` under ids that hold for the run, with stance (upright or lying), keep-out zones and the stations to inspect from. `ladder_localizer` fits each ladder's footprint, heading, height and stance from close by and matches it to the closest model. Also floor obstacles, lidar-based depth and SAM label masks for the costmaps. | `ladder_index`, `ladder_localizer`, `floor_obstacles`, `lidar_depth`, `semantic_masks` |
| [sighthound_vlm](ros_ws/src/sighthound_vlm/README.md) | Python | Asks a vision model for the stance of a ladder whose shape left it unknown. The answer is taken only while the stance is unknown, and never lifts a keep-out zone. | `stance_checker` |
| [sighthound_inspection](ros_ws/src/sighthound_inspection/README.md) | C++20 | The evidence of each inspection. At each view it saves the sharpest frame of a burst from every camera with a JSON sidecar, searches it for the label's code (AprilTag, ArUco, QR), writes each ladder's image index that the review reads, and reports on `/inspection/events`. Serves the `CaptureEvidence` action. | `evidence_recorder` |
| [sighthound_labels](ros_ws/src/sighthound_labels/README.md) | Python | Reads the labels on inspected ladders (maker, type, serial and article numbers, barcode, handwritten number) with two OCR engines and a barcode reader, and the round inspection sticker for the next inspection date. The label informs the protocol and never decides a verdict. | `read_labels` |
| [sighthound_orchestration](ros_ws/src/sighthound_orchestration/README.md) | C++20 | The patrol as BehaviorTree.CPP v4 trees. The tree decides the order; each leaf calls Nav2, canopy, the localizer, the evidence recorder or the adapter. Also the executor that checks and runs the missions a NervROS agent sends. | `sighthound_bt_executor`, `nervros_executor`, `sighthound_bt_node_model` |
| [sighthound_msgs](ros_ws/src/sighthound_msgs/README.md) | ROS 2 interfaces | Our interfaces: `Ladder` and `LadderArray` (`/ladders`), `InspectionEvent` and `CodeSighting` (`/inspection/events`), `LadderCrop`, `Viewpoint`, `ViewGap`, the `LadderApproach` and `LadderViewpoints` services, and the `CaptureEvidence`, `ObserveLadder` and `SetPosture` actions. | none |
| [sighthound_bringup](ros_ws/src/sighthound_bringup/README.md) | Launch, YAML | Composes the stack (description, adapter, odometry, navigation, and with `semantic_map:=true` the semantic map and inspection) for the simulator (`sim:=true`) or the robot, and holds the NervROS review configuration in `config/nervros/`. | `bringup.launch.py`, `robot.launch.py`, `robot_sensors.launch.py` |
| [canopy](https://github.com/Adyansh04/canopy) (submodule `ros_ws/src/canopy`) | C++, Python | The world model: rooms, objects and camera coverage over the SLAM map, the viewpoint planner for exploration, and the detector and describer front end that call SAM 3.1. Packages `canopy`, `canopy_msgs` and `canopy_perception`, plus the model servers in `servers/`. | `canopy` (`world_model.launch.py`), `detector`, `object_describer`, `segmenter`, `mock_detector` |
| [NervROS](https://github.com/Adyansh04/nervros) (submodule `ros_ws/src/nervros`) | Rust | The agent and the review. It turns "inspect every ladder" into a mission for approval, and its generic `review` module judges the photos against the DGUV 208-016 checklist with fixed verdict rules, configured from `sighthound_bringup`. A Cargo workspace, not a colcon package. | crates and apps below |
| `nervros-core` (crate) | Rust | Configuration, model providers, tools, guard, missions and the session, and the `review` module: the review passes, the rules engine, the verdicts and the protocol export (the checklist, rules and prompts themselves are configured in `sighthound_bringup`). | library |
| `nervros-ros`, `rosidl-schema`, `nervros-viz`, `nervros-replay` (crates) | Rust | ROS 2 access (calls, actions, images, TF) behind one trait; `.msg`, `.srv` and `.action` files turned into JSON Schema; the Rerun view of agent and map data; recorded model exchanges replayed offline. | libraries |
| `nervros-gui`, `nervros-cli` (apps) | Rust | The desktop app (chat, Rerun viewer, review window, site report) and the headless tool (chat, doctor, evals, `review --replay`). | `nervros-gui`, `nervros-cli` |
| [FAST_LIO](https://github.com/Adyansh04/FAST_LIO) (submodule `ros_ws/src/vendor/FAST_LIO`) | C++ | Our fork of hku-mars FAST-LIO2, the lidar-inertial odometry that `sighthound_localization` runs and reads. | `fastlio_mapping` |
| [sighthound_dataset](ros_ws/src/sighthound_dataset/README.md) | Python | The recording kit for the first hours on the real B2: bags and camera snapshots driven by Unitree's remote, plus reports on rates, noise, sharpness and posture response, and a ladder point cloud tool. | `remote_actions`, `snapshot`, `bag_report`, `step_test`, `ladder_cloud`, `sim_remote`, `record.launch.py` |

### Other folders

| Folder | What it holds |
|---|---|
| `sim/` | The Isaac Sim app: the B2, its sport mode behind Unitree's DDS interface, sensors, the walking policy and the worlds (`site_flat`, `site_edges`, `venue_room`, `entrance`, ...; `sim/config/`). Unit tests in `sim/test`. |
| `assets/` | The ladder factory (`assets/ladders/build.py`, the team's Blender reconstructions of the venue's ladders), the venue room, and the label and inspection-sticker generators (`assets/markers/`). |
| `scripts/` | Fetching the robot model and assets, converting the walking policy to ONNX, and syncing to and running the stack on the robot (`robot_sync.sh`, `robot_stack.sh`). |
| `docker/`, `compose.yaml`, `config/` | The stack image and the simulator image, their compose profiles, and the Cyclone DDS settings for the simulator and the robot. |
| `tests/` | Simulator gates and agent runs (`tests/sim/`), the robot's posture panel, teleoperation, velocity and calibration tools (`tests/robot/`), and the review's evaluation set and scoring (`tests/eval/`). |
| `docs/` | Guides (agent, inspection, navigation, recordings, semantic map, simulation) and the figures used in the README (`docs/media/`). |

## References

- [canopy](https://github.com/Adyansh04/canopy): the world model that explores and maps the site
  (branch `sighthound`)
- [NervROS](https://github.com/Adyansh04/nervros): the agent, its review and its viewer (branch
  `sighthound`), on [Rerun](https://rerun.io)'s viewer
- [SAM 3.1](https://github.com/facebookresearch/sam3): open-vocabulary segmentation
  (`sam3_inference`), with [CLIP](https://github.com/openai/CLIP)'s BPE vocabulary for its tokenizer
- [FAST-LIO2](https://github.com/hku-mars/FAST_LIO): lidar-inertial odometry (our fork:
  [Adyansh04/FAST_LIO](https://github.com/Adyansh04/FAST_LIO), branch `sighthound`)
- [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) and
  [Nav2](https://github.com/ros-navigation/navigation2): mapping and navigation
- [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP): the missions
- [rl_sar](https://github.com/fan-ziqi/rl_sar) and [robot_lab](https://github.com/fan-ziqi/robot_lab):
  the B2 walking policy and the model it was trained on
- [unitree_ros](https://github.com/unitreerobotics/unitree_ros),
  [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) and
  [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2): the B2's description, messages
  and SDK
- [Isaac Sim](https://developer.nvidia.com/isaac/sim): the simulator; NVIDIA's SimReady assets for
  the site's objects
- [Poly Haven](https://polyhaven.com): textures, HDRIs and props
- [Fiberglass Step Ladder 6' (New)](https://sketchfab.com/3d-models/fiberglass-step-ladder-6-new-4f0a875a047d451cb65316f590bbcdc2)
  on Sketchfab: one of the ladders
- [DGUV Information 208-016](https://publikationen.dguv.de/): the ladder checklist the review
  follows
