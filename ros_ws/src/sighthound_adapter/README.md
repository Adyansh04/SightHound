# sighthound_adapter

The robot adapter: the only client of the Unitree B2's sport API, so every motion command passes
its limits and watchdog. The same node runs against the robot and against the simulator, which
serves the same API.

| Topic, service or action | Type | What |
|---|---|---|
| `cmd_vel` (in, remapped to `/cmd_vel`) | `geometry_msgs/Twist` | Body velocity; clamped, deadband lifted, watchdog |
| `/api/sport/request` (out), `/api/sport/response` (in) | `unitree_api` | Move, StopMove, BalanceStand, Euler, BodyHeight, Pose, SwitchEulerMode, StandUp, StandDown |
| `/api/motion_switcher/request` (out), `/api/motion_switcher/response` (in) | `unitree_api` | CheckMode once a second; SelectMode from `~/select_normal`, `~/select_ai` |
| `/lowstate`, `/sportmodestate` (in) | `unitree_go` | The robot's state; LowState's `wireless_remote` packet is Unitree's remote on the B2 |
| `/wirelesscontroller` (in) | `unitree_go/WirelessController` | Unitree's remote where LowState carries none (the simulator) |
| `/imu` (out) | `sensor_msgs/Imu` | Trunk IMU, stamped on receipt, frame `imu_link`, reliable |
| `/joint_states` (out) | `sensor_msgs/JointState` | 12 joints by URDF name, 50 Hz |
| `~/sport_odom` (out) | `nav_msgs/Odometry` | Sport mode's leg odometry, twist in `base_link` |
| `~/state` (out, latched) | `std_msgs/String` | `waiting for /sportmodestate`, `standing`, `walking`, `posture`, `stopped` |
| `~/set_posture` | `sighthound_msgs/action/SetPosture` | A body attitude and height, or a preset; only standing still |
| `~/stand_up`, `~/stand_down` | `std_srvs/Trigger` | Refused while the robot moves or is stopped (stand down also while a posture is held) |
| `~/stop`, `~/resume` | `std_srvs/Trigger` | Stop holds until resume: no velocity, posture, stand up, stand down or controller switch is obeyed |
| `~/select_normal`, `~/select_ai` | `std_srvs/Trigger` | Switch the controller (`motion_mode`), only while the robot lies down and is not stopped |

- E-stop: holding R1 and R2 on Unitree's remote, in any order (`remote.estop`), does what
  `~/stop` does: StopMove at once, then no velocity, posture, stand up, stand down or controller
  switch is obeyed until R2 and A (`remote.resume`) or `~/resume`; a held posture still returns to
  neutral. It works whatever drives the robot (Nav2, `step_test`, the
  agent), as long as the remote reaches the adapter: the log says `Remote seen on LowState` (the
  B2, in both its controllers; its normal one publishes no `/wirelesscontroller`) or `Remote seen
  on /wirelesscontroller` (the simulator). Check it on the stand before each walk.
- Motion mode: with `motion_mode` set (`ai` on the robot, `motion_mode:=` of the launch), only
  StopMove goes out until the motion switcher reports that controller, and again from the moment
  it reports another. `~/select_normal` and `~/select_ai` switch it only while the robot lies down
  (sport mode 5 or 7), since a switch makes a standing robot squat; the postures then follow the
  new controller. Stand the robot up afterwards (`~/stand_up` or the remote). The loss of the
  controller is not latched: once the switcher reports it again, a fresh `cmd_vel` moves the robot
  without an operator action.
- Velocity: no fresh command for `velocity.command_timeout_s` (0.25 s, ROS clock) or
  `velocity.command_timeout_wall_s` (0.5 s, steady clock) stops the robot. With `use_sim_time` set
  and no `/clock`, all motion is refused. Commands are clamped to `velocity.*_max_*`, the planar
  speed to `velocity.vx_max_mps`, and, between `*_zero_below_*` and `*_min_*`, raised out of the
  gait's deadband: forward only when starting from a stop (a walking command slowed below the
  floor stops the robot), yaw only for a turn in place, since walking the gait follows a path
  controller's fine steering as it is. From a stop, a turn in place from `velocity.vyaw_start_rps`
  (0.02 rad/s) up starts at the floor too: a controller ramping a turn up from the measured yaw
  rate otherwise never gets the standing gait to turn. A velocity command switches a robot
  standing in joint lock (after StandUp) to BalanceStand; a lying, damped or recovering robot
  stays down and the command is refused until `~/stand_up`.
- Robot state: LowState carries the remote's e-stop, and SportModeState the mode and the speed.
  No fresh one of either for `robot_state_timeout_s` (0.5 s, steady clock) sends StopMove, ends a
  posture goal, refuses all motion and logs an error saying the e-stop cannot be seen, until both
  are back.
- StopMove: a refusal (any status but 0) is logged as an error and the request is sent again, up
  to three times in a row.
- Shutdown: Ctrl-C, SIGTERM or a callback that throws sends StopMove (twice) before the node
  exits. A killed process (SIGKILL) cannot; how long the B2 keeps a Move without a refresh is
  unmeasured.
- Limits outside Unitree's B2 caps (Move vx 0.6, vy 0.4 m/s, vyaw 0.8 rad/s; Euler 0.6 rad), and
  any other numeric parameter outside its sanity range, NaN or negative, fail the node at start,
  naming the parameter. A preset named in `posture.preset_names` without its four values fails
  the same way.
- A request the gate refuses (shutting down, controller not confirmed, or stopped) is not sent,
  and the posture ramp and the walking state do not advance past what was sent.
- Posture: refused unless the robot has stood still for `posture.still_time_s` (back to neutral
  only while it walks), and for a lying, damped or recovering robot; from joint lock it switches
  to BalanceStand first. The posture ramps
  at `posture.angle_rate_rps` and succeeds once the IMU, relative to the stance, holds within
  `posture.settle_tolerance_rad` (only roll and pitch are measured; height and yaw are not
  verified). A goal beyond the posture limits is clamped, and the result says so. Velocity is
  refused while a posture is held; a posture that does not settle within
  `posture.settle_timeout_s` aborts and ramps back to neutral.
- Posture calls follow `motion_mode`. The B2's `normal` controller (unitree_sdk2_python's 2024 B2
  client) tilts only in its pose mode, where its sticks set the attitude unless Euler mode is on:
  the adapter sends Pose(true) and SwitchEulerMode(true), then Euler (1007), and once level again
  SwitchEulerMode(false) and Pose(false). No BalanceStand after them: the normal controller
  refuses it there. The B2 then reports sport mode 2 (pose) again, where the adapter takes no
  velocity; BodyHeight there is metres from the stance. The `ai` controller and the simulator take
  Euler as 1051 (unitree_sdk2's current B2 client). A controller that answers a posture call with
  3203 (not implemented) ends the posture at once and refuses the next ones; one without
  BodyHeight keeps the standing height. The B2's `ai` controller has neither.
- IMU: once, while the robot first stands still, the accelerometer must point along the up axis
  the quaternion gives, at about 9.81 m/s^2; otherwise an error names the likely cause (quaternion
  order, axes, units in g). A LowState gap longer than `lowstate_gap_s` is reported.
- Parameters: `config/adapter.yaml`, each value commented. The defaults in code equal the file.

Launch arguments: `use_sim_time` (`true` against the simulator, `false` on the robot), `cmd_vel`
(the topic obeyed) and `motion_mode` (`ai` on the robot; empty in the simulator, which has no
motion switcher: with it empty the adapter checks no controller).

```bash
ros2 launch sighthound_adapter adapter.launch.py use_sim_time:=true
ros2 launch sighthound_adapter adapter.launch.py use_sim_time:=false motion_mode:=ai
ros2 action send_goal /adapter/set_posture sighthound_msgs/action/SetPosture "{preset: look_up}"
```

Tests: `colcon test --packages-select sighthound_adapter`: the sport rules and the request gate
(`test/test_sport_logic.cpp`), and `test/test_parameter_defaults.py`, which holds the code's
defaults to the YAML.
