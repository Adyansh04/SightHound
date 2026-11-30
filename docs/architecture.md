# Architecture

How SightHound is built, from the robot's motors to the protocol. Back to the
[README](../README.md).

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

## How a patrol runs

One request and one approval, then the B2 runs the whole patrol on its own:

![How a patrol runs: move safely, find every ladder, inspect each one, judge and report; the NervROS agent turns one request into the mission for stages two and three](media/pipeline.svg)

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

![On the robot: drivers, localization, Nav2, the adapter and canopy run on the B2's Orin in Docker; SAM 3.1, the NervROS app, RViz and a keyboard stop run on the operator's laptop](media/robot.svg)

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

![Localization: lidar and IMU feed FAST-LIO2, which gives odom to base_footprint; slam_toolbox builds the 2D map and publishes map to odom](media/localization.svg)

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

![Inspecting a ladder: approach, first views, then station after station while one is free, reachable and in clear sight, walking there and saving a view per posture; when none is left, views from where it stands](media/inspection.svg)

- A standing ladder gets the front, the sides, the back and a view of its top; a lying one gets
  stations along both long sides and at both ends, looking down.
- A side that cannot be reached is recorded with its reason, so the review and the protocol say
  what was not seen.
- Each view saves the sharpest frame of a burst per camera, reads the label, and writes the
  ladder's image index (camera pose, intrinsics, the ladder's box in the image).
