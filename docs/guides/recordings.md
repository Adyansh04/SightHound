# Recordings on day one

What to record in the first hours with the real B2, before the stack runs on it: the operator
walks the robot with Unitree's own remote, `sighthound_dataset` records bags and snapshots, and
each bag's report tunes a file of the stack or the simulator. Every motion needs the e-stop holder
beside the robot; the rules of [hardware-checklist.md](hardware-checklist.md) apply throughout.
The kit itself: [sighthound_dataset](../../ros_ws/src/sighthound_dataset/README.md).

Contents:

1. [Before the first recording](#1-before-the-first-recording)
2. [The recordings, in order](#2-the-recordings-in-order)
3. [After each recording](#3-after-each-recording)
4. [What each report tunes](#4-what-each-report-tunes)

## 1. Before the first recording

1. The laptop on the robot's network on a cable, the stack container started with `.env.robot`
   ([hardware-checklist.md, section 4](hardware-checklist.md#4-network-from-the-laptop-to-the-robot)).
2. The topics are there and `scripts/smoke_check.py` passes, or what fails is written down.
3. The adapter running, for postures on the buttons:

   ```bash
   ros2 launch sighthound_adapter adapter.launch.py
   ```

4. The remote's buttons reach the laptop. With the robot lying down (damped), start a session
   and press each combination; `remote_actions` logs each, and the robot must not react:

   ```bash
   ros2 launch sighthound_dataset record.launch.py profile:=gait
   ```

   | Combination | Action |
   |---|---|
   | R1 + A | Snapshot of every camera |
   | R1 + B | A numbered mark in the bag |
   | R2 + B | Next posture preset (standing still only) |
   | R2 + Y | Back to neutral |

   The remote is read from `/lowstate` on the B2 (its normal controller publishes no
   `/wirelesscontroller`) and from `/wirelesscontroller` in the simulator. If a
   combination makes the robot react, change it in `config/remote_actions.yaml`.
5. Free disk: `df -h data`. The `sensors` profile writes about 50 MB/s after compression; the
   others a tenth of that.
6. A note taker with the session log: one line per mark and per snapshot (number, what, where).

## 2. The recordings, in order

Each is one session (`record.launch.py profile:=<profile>`); stop it with Ctrl-C. Times are
for one take.

| # | Recording | Profile | Time | How |
|---|---|---|---|---|
| 1 | Standing still | `sensors` | 2 min | The robot stands in the open, a flat wall 2 m ahead and a ladder in view. Nobody moves for the first minute. Then R1+X through the postures, R1+A at each |
| 2 | Depth against distance | `sensors` | 3 min | Facing a flat wall from 1, 2, 3 and 4 m: walk back between, stand 20 s at each, R1+B at each distance |
| 3 | Gait on the remote | `gait` | 5 min | On a flat open floor, the stick held at a quarter, a half, three quarters and full for 3 s each, a stop between: forward, back, sideways both ways, turning both ways. R1+B before each block |
| 4 | Postures at a ladder | `ladder` | 3 min | 1.5 m in front of a tall ladder, standing still: R2+B through the presets, R1+A at each, R2+Y |
| 5 | Each ladder | `ladder` | 3 min a ladder | Walk round it at about 1.5 m: front, both sides, back. At each side stand still, R1+A at each posture (R2+B). Then one snapshot 0.8 m from the label. R1+B on arrival, the ladder's name in the log |
| 6 | The site | `mapping` | 10 min | Walk the whole course at about 0.3 m/s along the walls and round every obstacle, and back to the start so the loop closes. R1+B at landmarks |
| 7 | Speed and the map | `mapping` | 3 min | One straight run of the course at 0.2, 0.35 and 0.5 m/s |
| 8 | Obstacles and floor | `sensors` | 3 min | Slowly over and beside cables, thresholds, ramps and low timber, at the patrol's speed |
| 9 | Steps through the adapter | `gait` | 5 min | Only after [on-site-checks.md](on-site-checks.md) sections 3 to 5 pass: `step_test` with a steps file, each step started with Enter |

For recording 9, a steps file (`walk: [vx m/s, vy m/s, wz rad/s]`, `s` its seconds, `stop` a
pause):

```yaml
- {stop: 3}
- {walk: [0.05, 0, 0], s: 3}
- {stop: 3}
- {walk: [0.1, 0, 0], s: 3}
- {stop: 3}
- {walk: [0.2, 0, 0], s: 3}
- {stop: 3}
- {walk: [0.35, 0, 0], s: 3}
- {stop: 3}
- {walk: [0, 0, 0.15], s: 3}
- {stop: 3}
- {walk: [0, 0, 0.4], s: 3}
- {stop: 3}
```

```bash
ros2 run sighthound_dataset step_test steps.yaml
```

## 3. After each recording

1. The report, on the laptop or a PC:

   ```bash
   ros2 run sighthound_dataset bag_report data/recordings/<session>/bag
   ```

2. Read `report.md` beside the bag: every topic at its rate, no long gaps, the stamp lag small
   and steady (a large or growing one is a clock off between computers).
3. Copy the session folder off the laptop; check the snapshots open.
4. Nothing with an identifiable person goes into the open dataset: blur faces first.

## 4. What each report tunes

| Report section | From | Changes |
|---|---|---|
| Topics: rates, gaps, stamp lag | 1 | `sensors.yaml` rates; the clock sync (chrony) when the lag is large |
| TF pairs | 1 | Frame names and mounts against `sighthound_description/urdf/b2.urdf` |
| Lidar: floor noise, body returns, points | 1, 8 | `body_box_*_m` in `sighthound_localization/config/lidar_front_end.yaml`; the simulated lidar |
| Depth: fill, noise standing still | 1, 2 | `depth_noise` in `sensors.yaml` (the noise grows with the distance squared); the floor obstacles' thresholds |
| Cameras: sharpness, brightness | 1, 5 | The snapshot speed and posture settle time; exposure |
| IMU standing still | 1 | FAST-LIO2's IMU noise in `fast_lio_helios.yaml`; the simulated IMU in `sensors.yaml` |
| Gait: speed reached, lag, stop | 3, 9 | `velocity.*` in `sighthound_adapter/config/adapter.yaml` (smallest commands, top speed); Nav2's limits and goal tolerances; `move_calibration` in `sim/config/sim.yaml` |
| Postures: attitude, yaw change, settle | 1, 4 | `posture.*` in `adapter.yaml`; the stations' heights in the patrol |
| Snapshots and `ladder_cloud` | 4, 5 | Each ladder's height and width for its model (`assets/ladders/build.py`): `ladder_cloud` on the session's bag (the lidar sees the whole ladder; the front depth camera only its lower part), with the radius just around the ladder; SAM 3.1 on real frames; the labels' distance |
| The site bag | 6, 7 | The map, keep-out zones and places; FAST-LIO2 at speed (`velocity.vx_max_mps`) |
