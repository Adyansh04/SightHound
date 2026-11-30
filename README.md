<p align="center"><img src="docs/media/banner.svg" width="100%" alt="SightHound: a Unitree B2 walks up to a step ladder, tilts its body up and down to inspect it, SAM 3.1 masks the ladder and a checklist ends in a verdict. Overall winner of the CTRL Construction Robotics Hackathon 2026"></p>

<p align="center">
<a href="LICENSE"><img alt="Licence: Apache-2.0" src="https://img.shields.io/badge/licence-Apache--2.0-1f6feb"></a>
<img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS_2-Jazzy-22314e">
<img alt="C++20" src="https://img.shields.io/badge/C%2B%2B-20-00599c">
<img alt="Rust" src="https://img.shields.io/badge/Rust-NervROS-b7410e">
<img alt="Isaac Sim 6.2" src="https://img.shields.io/badge/Isaac_Sim-6.2-76b900">
<a href="https://sighthound-nesseler.vercel.app/"><img alt="Project website" src="https://img.shields.io/badge/website-sighthound--nesseler-0b7285"></a>
</p>

# SightHound

**Overall winner of the CTRL Construction Robotics Hackathon 2026** in Aachen, built for
nesseler's Challenge 2, Site Safety Patrol. Project website:
[sighthound-nesseler.vercel.app](https://sighthound-nesseler.vercel.app/).

SightHound turns a Unitree B2 quadruped into a site safety inspector. It patrols a construction
site, finds every ladder, inspects each one from several sides and heights, reads its inspection
label, and writes a digital safety protocol with photo evidence, live.

The operator asks once ("explore the site and inspect every ladder"), approves the plan once, and
the robot does the rest on its own: it maps the site, finds the ladders, walks round each one,
tilts its body to look up and down, and hands every photo to a review that decides PASS, FAIL or
NEEDS_REVIEW by fixed rules. No unsafe ladder may ever be marked safe: anything uncertain ends
NEEDS_REVIEW.

## Watch it

| The full loop in simulation | The review and the protocol | One ladder's report | Mapping a real site |
|---|---|---|---|
| Explore, find, inspect and review every ladder of the venue room (10 times faster) | Each verdict with its reasons and photos, then a real ladder's protocol in nesseler's form | A contaminated step ladder: its tag and label read, the defect with its photos, the inspection form, then the export to PDF | The real B2's lidar map and SAM 3.1 masks on its camera, replayed from a bag |

https://github.com/user-attachments/assets/e82d1c92-8af8-4260-8329-302a1f20e3fa

https://github.com/user-attachments/assets/05dcd793-174c-45e3-a431-cf9f95ceb1a8

https://github.com/user-attachments/assets/3e4890db-729f-4e94-94b5-a5b66ae72a86

https://github.com/user-attachments/assets/448f86e1-be4e-430c-a503-a0ad382ee5c9

More: [every demo video and the semantic maps](docs/demos.md).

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

## How a patrol runs

![How a patrol runs: move safely, find every ladder, inspect each one, judge and report; the NervROS agent turns one request into the mission for stages two and three](docs/media/pipeline.svg)

The whole pipeline, its algorithms and what runs where: [Architecture](docs/architecture.md).

## Get started

Everything runs in Docker; the simulator needs an NVIDIA RTX GPU. Clone with the submodules:

```bash
git clone --recurse-submodules https://github.com/Adyansh04/SightHound.git
```

Then build the images, fetch and build the assets and the models, and build the workspace as
[Getting started](docs/guides/getting-started.md) describes. A demo world then runs end to end
in simulation (on the host, in the checkout):

```bash
tests/sim/run.sh venue_room
```

## Documentation

| Guide | What it covers |
|---|---|
| [Getting started](docs/guides/getting-started.md) | Requirements, building the images and the workspace, a first run in simulation |
| [Simulation](docs/guides/simulation.md) | The Isaac Sim app, its worlds and ladders, the assets, how it differs from the real B2 |
| [The real robot](docs/guides/robot.md) | The B2 and the operator laptop step by step: drivers, SAM 3.1, mapping, Nav2, postures, stopping it safely |
| [Architecture](docs/architecture.md) | What we built, how a patrol runs, localization, exploring and inspecting |
| [Navigation](docs/guides/navigation.md) | FAST-LIO2, slam_toolbox, Nav2 and the costmaps on a legged robot |
| [Semantic map](docs/guides/semantic_map.md) | canopy's world model of ladders and site objects |
| [Inspection](docs/guides/inspection.md) | Stance, fit, stations and the evidence of each ladder |
| [The review](docs/guides/review.md) | From photos to a verdict: models, rules, outputs and the protocol |
| [The agent](docs/guides/agent.md) | NervROS on the B2: one request, one approved mission |
| [Recordings](docs/guides/recordings.md) | Recording bags and snapshots on the real robot |
| [Packages](docs/packages.md) | Every package and folder, and what it owns |
| [Demos](docs/demos.md) | Every demo video and the semantic maps |

## Built on our own projects

[canopy](https://github.com/Adyansh04/canopy) (the world model) and
[NervROS](https://github.com/Adyansh04/nervros) (the agent and the review) are robot-neutral
projects that also run on the Unitree G1 of [grove-g1](https://github.com/Adyansh04/grove-g1);
SightHound uses them from their `sighthound` branches, as submodules in `ros_ws/src/`.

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

## Licence

SightHound is released under the [Apache License 2.0](LICENSE). The submodules and third-party
models keep their own licences: canopy and NervROS are BSD-3-Clause, FAST-LIO2 is GPL-2.0, and
SAM 3.1 is under Meta's SAM License (`ros_ws/src/sam3_inference/sam3_inference/resources/`).

## The team

The SightHound team at the CTRL Construction Robotics Hackathon 2026, with the Unitree B2 and a
step ladder from the venue.

<p align="center"><img src="docs/media/team.jpg" width="45%" alt="The five members of the SightHound team standing round the Unitree B2 robot, one of them sitting on a step ladder"></p>
