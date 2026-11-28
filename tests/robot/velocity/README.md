# Speed tests on the robot

Measures the B2's smallest and largest speeds through the adapter, how fast it follows each step
and how far it runs on after one: `step_test` sends the steps of a session file, a recording
keeps the robot's state, and `bag_report` gives each step's speed reached, lag and stop.

| File | What it does |
|---|---|
| `min_speeds.yaml` | 0.03 to 0.12 m/s forward and back, 0.05 to 0.3 m/s sideways, 0.05 to 0.2 rad/s turning in place |
| `max_speeds.yaml` | 0.2 to 0.4 m/s forward and back, 0.2 to 0.4 m/s sideways, 0.3 to 0.6 rad/s turning in place |

Each speed goes one way, then the other, so the robot ends where it started. It moves 1.2 m from
there at most (0.4 m/s forward for 3 s), plus its stopping distance.

## Before the first step

- The robot stands in the middle of the room, facing along its long side, with 2 m clear ahead
  and behind and 1 m to each side.
- The e-stop holder holds Unitree's remote: R1 and R2 together stop the robot at once, R2 and A
  resume it (`sighthound_adapter`'s README). Each step also waits for Enter on the laptop, and
  Ctrl-C there stops sending.
- Code synced and built on the Orin (`scripts/robot_sync.sh b2`, then `scripts/robot_stack.sh
  build`); Unitree's `ai` controller selected; the organisers' FSM not running.

## Steps

Every command runs in the stack container on the Orin (`scripts/robot_stack.sh shell`), one shell
each.

1. The adapter alone, with its deadband lift off, so the small steps reach the gait as they are
   (`velocity.vx_min_mps` and `velocity.vyaw_min_rps` raise them otherwise):

   ```bash
   ros2 run sighthound_adapter adapter --ros-args --params-file "$(ros2 pkg prefix sighthound_adapter)/share/sighthound_adapter/config/adapter.yaml" -p use_sim_time:=false -p motion_mode:=ai -p velocity.vx_min_mps:=0.0 -p velocity.vyaw_min_rps:=0.0
   ```

2. Check the e-stop with the robot standing still: R1 and R2 on the remote must log `E-stop on the
   remote` and turn `/adapter/state` to `stopped`; R2 and A turn it back to `standing`.

   ```bash
   ros2 topic echo /adapter/state
   ```

3. Stand the robot up and start a recording:

   ```bash
   ros2 service call /adapter/stand_up std_srvs/srv/Trigger
   ```

   ```bash
   ros2 launch sighthound_dataset record.launch.py profile:=gait
   ```

4. Run the session, Enter before each step:

   ```bash
   ros2 run sighthound_dataset step_test tests/robot/velocity/min_speeds.yaml
   ```

   An e-stop ends the session: resume, then start it again.
5. Stop the recording (Ctrl-C). For `max_speeds.yaml`, restart the adapter with its own
   configuration (deadband lift on), then repeat steps 3 and 4:

   ```bash
   ros2 launch sighthound_adapter adapter.launch.py use_sim_time:=false motion_mode:=ai
   ```

6. The report, per step: the speed reached and its share of the command (`gain`), the time to 90 %
   of it (`lag_s`), and how long and how far the robot moved on after the step (`stop`):

   ```bash
   ros2 run sighthound_dataset bag_report data/recordings/<session>/bag
   ```

## What the numbers set

In `ros_ws/src/sighthound_adapter/config/adapter.yaml`:
- `velocity.vx_min_mps` and `velocity.vyaw_min_rps`: the smallest forward speed and turn rate
  the robot follows (a gain near 1); smaller commands get raised to them.
- `velocity.vy_max_mps`: 0 if the B2 does not walk sideways at the speeds Nav2 asks for.
- `velocity.vx_max_mps`: lower it if the robot tracks 0.4 m/s poorly, or if its stopping distance
  is more than the collision monitor's margin around the footprint.
