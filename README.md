# SightHound: Ladder Patrol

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
[key algorithms](#key-algorithms) · [running it](#running-it) · [layout](#repository-layout) ·
[references](#references)

## Architecture at a glance

```mermaid
flowchart TB
    subgraph robot["On the robot: Unitree B2 + Orin"]
        S["Sensors<br/>lidar, IMU, 5 cameras"] --> L["Localization<br/>FAST-LIO2 + slam_toolbox"]
        L --> N["Navigation<br/>Nav2"]
        N --> A["Robot adapter<br/>the only motion interface"]
        S --> P["Perception<br/>canopy world model,<br/>ladder fit, stance, model"]
        P --> I["Inspection<br/>stations, postures, evidence"]
        I --> N
    end
    subgraph op["Operator side"]
        G["SAM 3.1<br/>segmentation on a GPU"]
        R["Review<br/>vision models + fixed rules"]
        U["NervROS agent<br/>chat, missions, 3D view, report"]
    end
    P <--> G
    I --> R --> U
    U -- "one approved mission" --> I
```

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

<!-- Video links: GitHub assets, to be added. -->

| Run | NervROS window | RViz | Isaac Sim |
|---|---|---|---|
| The venue room, the full loop: explore, find the ladders (two standing, two on the floor), inspect each from several sides with postures, review, site report | _(link to come)_ | _(link to come)_ | _(link to come)_ |
| The Entrance, a large gallery world with 14 ladders: a full exploration building the semantic map of the ground floor, sped up 15 times (four panels) | _(link to come)_ | | |
| The real B2: postures, walking, FAST-LIO and Nav2 goals in the team's room, SAM 3.1 finding a ladder in the robot's own camera | _(link to come)_ | _(link to come)_ | |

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

```mermaid
flowchart LR
    subgraph s1["1 · Move safely"]
        direction TB
        a1["Unitree B2 or Isaac Sim<br/>lidar, IMU, 5 cameras"] --> a2["Localize<br/>FAST-LIO2 + slam_toolbox"]
        a2 --> a3["Navigate<br/>Nav2: plan, walk, align"]
    end
    subgraph s2["2 · Find every ladder"]
        direction TB
        b1["Explore<br/>canopy picks viewpoints"] --> b2["Segment<br/>SAM 3.1 masks"]
        b2 --> b3["Map<br/>ladders on /ladders"]
    end
    subgraph s3["3 · Inspect each one"]
        direction TB
        c1["Fit and match<br/>footprint, stance, model"] --> c2["Plan stations<br/>sides, top, ends"]
        c2 --> c3["Capture<br/>face it, tilt, sharpest frames, label"]
    end
    subgraph s4["4 · Judge and report"]
        direction TB
        d1["Review<br/>vision models answer the checklist"] --> d2["Rules<br/>PASS, FAIL or NEEDS_REVIEW"]
        d2 --> d3["Report<br/>protocol, site report, 3D view"]
    end
    s1 --> s2 --> s3 --> s4
    ag(["NervROS agent<br/>request to mission"]) -.-> s2
    ag -.-> s3
```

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

```mermaid
flowchart LR
    subgraph robot["Unitree B2 + Orin (Docker)"]
        direction TB
        drv["Drivers<br/>RS-Helios lidar, D455 on top,<br/>front and rear cameras (RTP H.264)"]
        ad["sighthound_adapter<br/>sport API, postures, controller,<br/>watchdog, stop"]
        loc["FAST-LIO2 + slam_toolbox"]
        nav["Nav2"]
        can["canopy world model<br/>+ inspection"]
        drv --> loc --> nav --> ad
        drv --> can
    end
    subgraph laptop["Operator laptop (GPU)"]
        direction TB
        sam["SAM 3.1<br/>segment_objects service"]
        ui["NervROS app, RViz"]
        estop["Keyboard stop"]
    end
    can <-- "keyframes / masks" --> sam
    ui <-- "map, ladders, goals" --> robot
    estop -- "adapter stop" --> ad
```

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

```mermaid
flowchart LR
    L["Lidar + IMU"] --> F["FAST-LIO2<br/>odom → base_footprint"]
    F --> SL["slam_toolbox<br/>2D map"]
    SL --> M["map → odom"]
```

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

```mermaid
flowchart TB
    A["Approach<br/>a pose off the ladder, facing it"] --> V["Views: level, look up<br/>fit footprint, stance, model"]
    V --> N["Next station<br/>candidate spots round the box"]
    N --> C{"free, reachable,<br/>clear sight?"}
    C -- "yes" --> T["walk, face the ladder,<br/>save a view per posture"]
    C -- "none left" --> H["views from where it stands"]
    T --> N
```

- A standing ladder gets the front, the sides, the back and a view of its top; a lying one gets
  stations along both long sides and at both ends, looking down.
- A side that cannot be reached is recorded with its reason, so the review and the protocol say
  what was not seen.
- Each view saves the sharpest frame of a burst per camera, reads the label, and writes the
  ladder's image index (camera pose, intrinsics, the ladder's box in the image).

### From photos to a verdict

```mermaid
flowchart LR
    I["image index<br/>photos + poses"] --> O["Overview<br/>type, flags"]
    O --> B["Per band: bottom, middle, top<br/>2 image sets (A, B)"]
    B --> Z["Closer looks<br/>crops the model asks for"]
    Z --> K["Second model<br/>confirms"]
    K --> R["Rules<br/>PASS / FAIL / NEEDS_REVIEW"]
```

- The review splits each band's photos into two disjoint sets, so one bad photo cannot decide
  alone, and asks the checklist items as questions with JSON answers: status, confidence, which
  images show it.
- Rules: FAIL when two answers agree on a defect; PASS only when every mandatory item was seen
  safe in both sets, from enough sides, with high confidence, and confirmed by the second model;
  everything else NEEDS_REVIEW. A lying ladder is FAIL. The label is read and reported but never
  decides.
- Every model call is logged with its images, so a run replays offline.

## Running it

In simulation (a machine with an NVIDIA GPU and Docker):

```bash
scripts/fetch_robot.sh
```

```bash
python3 scripts/fetch_assets.py
```

```bash
tests/sim/run.sh venue_room
```

The full steps, including the ladder and label builds, are in the
[simulation guide](docs/guides/simulation.md); navigation, the semantic map, the inspection, the
agent and recordings each have a guide in [docs/guides](docs/guides).

On the robot (the Orin, with an e-stop holder present):

```bash
scripts/robot_sync.sh icom@<robot>
```

```bash
scripts/robot_stack.sh setup
```

```bash
scripts/robot_stack.sh launch motion_mode:=normal
```

## Repository layout

| Path | What it holds |
|---|---|
| `compose.yaml`, `docker/` | The stack image (ROS 2 Jazzy, Cyclone DDS, Unitree's messages and SDK) and the simulator image (Isaac Sim 6.2 with Jazzy) |
| `config/` | DDS for the simulator and for the robot |
| `sim/` | The Isaac Sim app: the B2, its sport mode, sensors and worlds (`site_flat`, `site_edges`, `venue_room`, `entrance`, ...) |
| `ros_ws/src/` | The ROS 2 stack: the adapter, localization (FAST-LIO2 in `vendor/`), navigation, perception (ladder index, fit, stance, model match), inspection and labels, orchestration (behaviour trees, mission executor), the dataset kit, bringup; canopy and NervROS as submodules; SAM 3.1 in `sam3_inference` |
| `assets/` | The ladder factory and the team's reconstructions of the venue's ladders (Blender), labels and tags |
| `scripts/` | Fetching the robot model and assets, syncing to the robot and running the stack there |
| `tests/` | The simulator gates and agent runs (`tests/sim/`), the robot's posture panel, teleoperation and calibration (`tests/robot/`), the review's evaluation set (`tests/eval/`) |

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
