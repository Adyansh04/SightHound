# Postures and driving by hand on the robot

Two tools for trying the B2's body postures and driving it through our adapter, for a hardware
test or a recording session. Both talk only to the adapter, which alone talks to the robot.

| File | What it does |
|---|---|
| `robot_panel.py` | A page of buttons: the posture presets (look up, neutral, look down), stand up, lie down, stop, resume, and the switch between Unitree's `normal` controller (which takes posture calls) and `ai` (the vendor's default, no posture calls). It shows each answer and the adapter's state and latest log line |
| `teleop_keys.py` | Drives the robot from the keyboard (`/cmd_vel`, 20 Hz while a key is held), with teleop_twist_keyboard's keys |

## On the robot

An e-stop holder stands by. The remote's R1+R2 stops the robot through the adapter and refuses
commands until R2+A; Unitree's own stop stays on the remote as always.

The steps run in the stack container on the Orin, each in its own shell
(`ssh -t b2 'cd sighthound && scripts/robot_stack.sh shell'`), except where a step says the
laptop.

1. Start the drivers, and the robot model for TF:

   ```bash
   ros2 launch sighthound_bringup robot_sensors.launch.py
   ```

   ```bash
   ros2 launch sighthound_description description.launch.py use_sim_time:=false
   ```

2. Start the adapter for the controller the robot runs at boot (`ai`). It sends nothing but
   StopMove while the robot runs another one:

   ```bash
   ros2 launch sighthound_adapter adapter.launch.py use_sim_time:=false motion_mode:=ai
   ```

3. Start the panel and open http://192.168.123.222:8091 on the laptop. The panel has no password
   and listens on the loopback address unless told otherwise, so give it the Orin's address on
   the cable, which only the laptop shares:

   ```bash
   python3 tests/robot/posture/robot_panel.py --host 192.168.123.222
   ```

4. On the panel, switch to the `normal` controller: lie down (if the robot stays standing, as the
   `ai` controller may, lie it down with the remote), then normal controller. Wait until the
   status line says "The robot runs the 'normal' controller", then stand up. The adapter switches
   only while the robot lies down, since a switch makes a standing robot squat.

5. On the laptop, drive with the keyboard (i forward, comma back, j and l turn, J and L sideways,
   k stop, q and z faster or slower; it starts at 0.2 m/s and 0.4 rad/s):

   ```bash
   ssh -t b2 "docker exec -it -w /sighthound sighthound-stack bash -c 'source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash && source ros_ws/install/setup.bash && python3 tests/robot/posture/teleop_keys.py'"
   ```

6. At the end, on the panel: neutral, lie down, ai controller, and stand up again if the robot
   should stand for the next person.

## What to expect

- Walk only at neutral. The adapter refuses velocity commands while the body is tilted. After
  neutral the B2's `normal` controller still reports pose mode (sport mode 2), where the adapter
  takes no velocity either and, in Unitree's pose mode, the remote's sticks tilt the body.
- Switching to the `normal` controller makes the robot stand up by itself.
- A posture goes out only while the robot stands still (below 0.05 m/s for 0.5 s): right after a
  turn the panel can answer "refused: the robot is not standing still"; click again a moment
  later. Neutral is refused only while the robot walks.
- look up pitches the nose up 0.3 rad (17 degrees). look down pitches it down 0.3 rad and lowers
  the body 5 cm (BodyHeight, metres from the stance: the trunk came down 9.5 cm with the
  pitch).
- After stop, nothing moves until resume. Lie down is refused while walking or tilted.
- In the `ai` controller a posture ends at once with Unitree's 3203 (no posture call), and later
  postures are refused until the controller changes.
