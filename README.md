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
[key algorithms](#key-algorithms) · [running it](#running-it) · [layout](#repository-layout) ·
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
photographed by the real B2: each verdict with its reasons and photos, and the site report.

https://github.com/user-attachments/assets/6fd39398-0c2d-4f69-ac83-afcc79041d53

### The Entrance: exploration

A large gallery world with 14 ladders and site equipment, explored with five cameras into canopy's
semantic map of the ground floor, 15 times faster.

https://github.com/user-attachments/assets/ad7f9d8b-a7ce-4bd4-8273-2870132083ab

### Exploration: Demo Video

https://github.com/user-attachments/assets/f28d4292-311b-4b85-a8cb-1b8a2a52060c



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
