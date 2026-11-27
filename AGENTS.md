# AGENTS.md: SightHound (Ladder Patrol)

Instructions for coding agents (Claude Code, opencode, Codex) and for people working in this
repository. Read it before changing anything. Claude Code reads `CLAUDE.md`, not this file: put a
local, uncommitted `CLAUDE.md` holding the line `@AGENTS.md` beside it.

## The project

CTRL Hackathon 2026, nesseler Challenge 2, Site Safety Patrol. A Unitree B2 quadruped (lidar, depth
cameras) patrols a mock construction site, finds every ladder, inspects it from several sides and
heights, reads its inspection label, and writes a digital safety protocol with evidence, live.

The jury's criteria, in order: no unsafe ladder marked safe, every ladder found, a protocol the
site manager can use, autonomy (one approval, then fully autonomous).

The stack, in layers:

1. Robot adapter: the only code that talks to Unitree's sport API (simulator or hardware backend).
2. Localization: FAST-LIO2, slam_toolbox or AMCL.
3. Navigation: Nav2, with coverage and viewpoint planning from canopy.
4. Ladder perception: SAM 3.1 masks, 3D ladder instances, their parts and labels.
5. Evidence: frames, their sidecars, an image index per ladder.
6. Orchestration: a BehaviorTree.CPP patrol.
7. Agent, review and dashboard: NervROS; vision models answer the DGUV 208-016 checklist, verdict
   rules decide.
8. Output: the JSON protocol, live events, the report.

Modules come into this repository one at a time from the team's pre-hack work: each with its
config, tests and README, built and tested here, one pull request each.

## Environment

- Everything runs in Docker; nothing project-related is installed on the host. ROS 2 Jazzy
  (Ubuntu 24.04, Python 3.12, GCC 13) with `rmw_cyclonedds_cpp`, which Unitree's DDS requires.
- Dependencies go in the Dockerfile, `package.xml` or rosdep, never installed by hand into a
  running container.
- Every node runs against the simulator (Isaac Sim) with no hardware. The simulator and the robot
  share all code; only the adapter's backend and the DDS settings differ.
- Every sensor setting (topic, frame, intrinsics, mount) lives in one sensor profile file; nothing
  else hard-codes them.
- Build with `colcon build` capped (`--parallel-workers` and `MAKEFLAGS=-j`), or a laptop runs out
  of memory. One simulator per machine at a time.

## Code

- C++20 first: the adapter, control, the patrol tree, detector inference and 3D lifting, tracking,
  anything above 50 Hz. Python only where there is no viable C++ path (the Isaac Sim app, asset
  generation, model clients, dataset tools, launch files, tests); the package README says why.
  NervROS and the review are Rust.
- ROS 2 packages are named `sighthound_<responsibility>`; interfaces in `sighthound_msgs`, the
  stack composed in `sighthound_bringup`. A package appears when its work starts, never empty.
- Every node parameter has its value in the package's `config/*.yaml`, with a comment where it is
  not obvious; the code's default mirrors it. Thresholds that decide pass or fail are parameters,
  with a comment saying how they were tuned.
- Comments say why, in one or two lines. No dead code, no commented-out code, no history in
  comments or docs ("was", "now uses").
- C++: `.clang-format` and `.clang-tidy` at the root, zero findings. Python: ruff, line length
  100, single quotes. Rust: rustfmt, clippy with `-D warnings`.
- Vision-model calls return structured JSON (text, date, per-criterion verdict, confidence), name
  their model in config, and log each request and reply with its evidence image ids, so a run can
  be replayed offline.

### The interface contract

Renaming any of these is a breaking change: say so in the commit (`!`) and tell the team.

| What | Names |
|---|---|
| Motion | `/cmd_vel` (Twist) and a posture command |
| State | `/odom`; TF `map → odom → base_footprint → base_link → sensors` |
| Sensors | `/lidar/points`, `/imu`, `/cameras/<name>/{image_raw,depth,camera_info}` |
| Perception | `/ladders` |
| Inspection | `/inspection/events`, `/patrol/state`, `/patrol/start`, `/patrol/stop` |

## Safety

Not style. The first list protects hardware and people; the second, the challenge.

The robot:

- Only the adapter commands motion, with velocity limits and a watchdog: motion stops when
  commands stop.
- Posture changes (attitude, body height) only while the robot stands still; ramp, never snap.
- Nothing runs on the real robot without the team lead's word and an e-stop holder beside it.
  Lowest speed first.

The verdicts:

- Three states only: PASS, FAIL, NEEDS_REVIEW. Uncertain, missing, unreadable or inconsistent
  evidence is NEEDS_REVIEW, never PASS.
- FAIL if any criterion fails; PASS only if every mandatory criterion passes with high confidence
  across several views, and a second model agrees. A single model's answer never makes a PASS.
- Every verdict carries its evidence image ids and its reason. Any change to the assessment logic
  or its thresholds is checked against the labelled evaluation set: no unsafe ladder may pass.

## Secrets and data

- API keys live in files outside the repository. Never print, log or commit them, never put them
  in a URL.
- Recordings and images are the open dataset: no identifiable people in anything published.
- Credit third-party models, code and data by name and URL.

## Git

- Branch from `main`, open a pull request, merge once checks pass; one coherent change per pull
  request. Branch names say what changes: `feat/ladder-index`, `fix/odom-drift`.
- Commit messages: `<type>(<scope>): <imperative summary>`, lowercase, no period, under 72
  characters; at most one short body line. Types: `feat`, `fix`, `refactor`, `perf`, `docs`,
  `style`, `test`, `build`, `ci`, `chore`, `data`, `revert`. Scopes follow the layers: `adapter`,
  `sim`, `localization`, `navigation`, `perception`, `assessment`, `patrol`, `protocol`, `agent`,
  `dataset`. Add `!` for a breaking change: `refactor(bringup)!: ...`.
- No AI attribution in commits or pull requests (no `Co-Authored-By` trailers or "generated by"
  lines).
- Never commit screenshots or clips nobody on the team has looked at, keys, recordings or build
  output.
- A pull request body: one line on what it does, a few bullets, and a "Testing:" line saying
  what ran and passed.

## Before calling work done

- Build the packages you touched and run their tests; check the change in the simulator when it
  touches runtime behaviour.
- Read your own diff. Update the README or docs a change makes stale, in the same change.
- Plan anything non-trivial first: the packages touched, the interfaces, how it is tested in
  simulation.
