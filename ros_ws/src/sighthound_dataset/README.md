# sighthound_dataset

The first hours on the real B2, before the stack runs on it: the operator walks the robot with
Unitree's own remote while this package records bags of every sensor, saves snapshots of every
camera and changes postures on the remote's buttons, and reports on each bag (rates, lidar and
depth noise, image sharpness, IMU noise, the gait's response, the postures reached). The numbers
tune the stack and the simulator; the snapshots and bags feed the ladder models and the detector
checks. What to record on day one: [docs/guides/recordings.md](../../../docs/guides/recordings.md).

| Node or tool | What |
|---|---|
| `remote_actions` | Reads the remote from `/lowstate`'s `wireless_remote` once it carries the remote (the B2), else `/wirelesscontroller` (the simulator), and runs an action per button combination: a snapshot, a numbered mark on `/dataset/marks`, the next posture preset and back to neutral through the adapter's `/adapter/set_posture` |
| `snapshot` | Keeps every camera's latest colour, aligned depth and camera info; `~/take` (`std_srvs/Trigger`) writes them as PNG (depth 16-bit, mm) with `meta.json`: intrinsics, each camera's pose in `map` and `odom`, the robot's attitude, body height, speed and gait from `/sportmodestate`, the adapter's state, the last mark |
| `record.launch.py` | A session: `ros2 bag record` (mcap, zstd) of one profile's topics, with both nodes, into `<out>/<profile>_<date-time>/` (`bag/`, `snapshots/`, `session.yaml`) |
| `bag_report` | `report.md` and `report.json` for a bag: every topic's rate, gaps and stamp lag; lidar points, floor noise and returns off the robot's body; camera sharpness and brightness; depth fill and its noise standing still; IMU noise and bias standing still; each held command's speed reached, gain, lag and stop; each posture's attitude, yaw change and settle time; the marks; the TF pairs |
| `step_test` | Small velocity steps through the adapter (`/cmd_vel` at 20 Hz), each started with Enter and marked in the bag; refuses steps above 0.4 m/s, 0.6 rad/s or 10 s; Ctrl-C stops sending, and the adapter's watchdog stops the robot |
| `ladder_cloud` | A ladder's height and footprint from the snapshots around it or from the lidar in a bag: every depth snapshot (or every fifth scan, placed by the bag's transforms) taken into one frame, the points within a radius kept, the floor found under them; the cloud as a PLY file Blender opens. The front depth camera looks 45 deg down and sees a ladder's lower part; the lidar sees all of it (in simulation 1.46 m for a 1.42 m ladder, its width within 1 cm, with `--radius 0.65`) |
| `sim_remote` | Simulation only: plays a session of walks and button presses as the remote and, standing in for Unitree's firmware, the walks on `/cmd_vel` through the adapter; refuses to run without simulated time |

The button combinations (`config/remote_actions.yaml`) hold R1 with a face button: the B2's
firmware acts on START, the arrows and every L1 or L2 combination. No combination fires while a
firmware button is held. Check each on the robot on its stand before the first walk.

| Combination | Action |
|---|---|
| R1 + A | Snapshot of every camera |
| R1 + B | Mark, numbered, in the bag |
| R2 + B | Next posture preset (`posture_presets` in `config/remote_actions.yaml`); the adapter refuses it unless the robot stands still |
| R2 + Y | Back to neutral |

Recording profiles (`config/record.yaml`): `gait` (the robot's state, commands, remote, marks,
TF), `mapping` (and the lidar), `sensors` and `ladder` (and every camera raw, about 90 MB/s with
the front cameras).

```bash
ros2 launch sighthound_dataset record.launch.py profile:=ladder cameras:=front_optical,top_depth
```

```bash
ros2 run sighthound_dataset bag_report data/recordings/ladder_20261123_101500/bag
```

```bash
ros2 run sighthound_dataset ladder_cloud data/recordings/ladder_20261123_101500/bag --at 5.0 0.0 --radius 0.65
```

In simulation, the whole kit with a simulated remote, and its checks (`kit_checks.json`):

```bash
tests/sim/run.sh site_flat 600 recording_kit
```

Python because it is dataset tooling at the operator's pace: a few button presses and snapshots a
minute, and offline reports. Unitree's button layout: unitree_sdk2's `unitree_joystick.hpp`
([unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)).

Tests: `colcon test --packages-select sighthound_dataset` (the remote's decoding and combos, the
step test's limits, image conversion, the report's arithmetic on synthetic data, a ladder's size
from points and its PLY).
