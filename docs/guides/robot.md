# The real robot

Running SightHound on a Unitree B2. Read [Getting started](getting-started.md) first.

## The setup

The B2 carries an NVIDIA Orin ("byte"); our stack runs there in its own Docker container,
beside the organisers' stack and on Unitree's DDS domain 0. The operator's laptop is cabled to the
robot's network.

![On the robot: drivers, localization, Nav2, the adapter and canopy run on the B2's Orin in Docker; SAM 3.1, the NervROS app, RViz and a keyboard stop run on the operator's laptop](../media/robot.svg)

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

## On the real B2

The stack runs in a container on the B2's Orin (arm64, JetPack 6), on Unitree's DDS domain 0.
SAM 3.1, the app and RViz run on the laptop, cabled to the robot's network
(192.168.123.0/24; give the laptop the static address 192.168.123.99/24 and set `ROBOT_NIC` in
`.env.robot` to its interface name). Do all of this with an e-stop holder beside the robot, at low
speed first. Nothing in this section is run without the operator saying so.

1. Copy the checkout, the ladder library, the OCR models, SAM 3.1's ONNX graphs and the arm64
   image to the Orin (laptop host; `ssh b2` is the robot's address in `~/.ssh/config`):

   ```bash
   scripts/robot_sync.sh icom@<robot>
   ```

2. Stop the organisers' drivers and motion program on the Orin first (`robot_stack.sh` refuses to
   start while `rslidar_sdk_node`, `realsense2_camera_node`, `xsens_mti_node`, `FSM_b2.py` or
   `mononavi` run, since they hold the lidar, the camera and the sport API). Then load the image,
   start the container and build the workspace, capped for the Orin's memory (on the Orin, in the
   synced checkout):

   ```bash
   scripts/robot_stack.sh setup
   ```

3. Start the drivers and the stack on the Orin. This runs `robot.launch.py`: the lidar, the D455
   and the two Unitree cameras, the adapter, FAST-LIO2, slam_toolbox, Nav2 and the collision
   monitor. `motion_mode:=normal` is the controller that takes posture calls; the default `ai` has
   none. Other bringup arguments pass through:

   ```bash
   scripts/robot_stack.sh launch motion_mode:=normal semantic_map:=true executor:=true
   ```

   To localize on a saved map instead of mapping, add `mode:=localization map:=<map.yaml>`.

4. Start SAM 3.1 on the laptop's GPU, on the robot's DDS domain, so the Orin's canopy can call
   `/segment_objects`:

   ```bash
   ros2 launch sam3_inference sam3_segmentation.launch.py
   ```

5. Check the graph before anything moves (on the Orin, in `scripts/robot_stack.sh shell`): every
   sensor at its rate, the TF chain `map`, `odom`, `base_footprint`, `base_link`, and each camera's
   info. It sends nothing to the robot.

   ```bash
   python3 scripts/smoke_check.py
   ```

6. Stand the robot up and test the stop. On the Orin, in `scripts/robot_stack.sh shell`. The
   adapter is the only node that commands the robot; the services below are its own. The remote's
   R1+R2 does what `stop` does, and R2+A resumes; the log must say `Remote seen on LowState`
   before the first walk:

   ```bash
   ros2 service call /adapter/stand_up std_srvs/srv/Trigger
   ros2 service call /adapter/stop std_srvs/srv/Trigger
   ros2 service call /adapter/resume std_srvs/srv/Trigger
   ros2 service call /adapter/stand_down std_srvs/srv/Trigger
   ros2 service call /adapter/select_normal std_srvs/srv/Trigger
   ros2 service call /adapter/select_ai std_srvs/srv/Trigger
   ros2 action send_goal /adapter/set_posture sighthound_msgs/action/SetPosture "{preset: look_up}"
   ```

   `stop` is latched: no velocity or posture command is obeyed until `resume`. The controller
   switches work only while the robot lies down. Postures go out only while it stands still and
   ramp slowly; presets are `look_up`, `neutral` and `look_down`. Motion stops 0.25 s after the
   last `/cmd_vel`. Speeds are capped at 0.4 m/s and 0.6 rad/s.

7. Drive by hand, at 0.2 m/s to start (on the Orin, in the container shell; keys i forward, comma
   back, j and l turn, J and L sideways, k or space stop, q and z faster or slower). A button page
   (postures, stand up, lie down, stop, resume, controller) is at http://192.168.123.222:8091:

   ```bash
   python3 tests/robot/posture/teleop_keys.py --speed 0.2 --turn 0.4
   ```

   ```bash
   python3 tests/robot/posture/robot_panel.py --host 192.168.123.222
   ```

8. RViz and Nav2 goals on the laptop (host: `xhost +local:`, with `.env.robot` and `ROBOT_NIC`
   set). Click "2D Goal Pose" in RViz and the robot walks there at up to 0.2 to 0.35 m/s:

   ```bash
   docker compose -f compose.yaml -f compose.gpu.yaml --env-file .env.robot up -d stack
   docker exec -it -w /sighthound sighthound-stack bash -c "source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash && source ros_ws/install/setup.bash && ros2 launch sighthound_navigation rviz.launch.py config:=mapping"
   ```

9. Record a bag on the Orin (profiles `gait`, `mapping`, `sensors`, `ladder`; stop with Ctrl-C;
   the report gives rates, noise and the postures reached):

   ```bash
   ros2 launch sighthound_dataset record.launch.py profile:=mapping
   ros2 run sighthound_dataset bag_report data/recordings/<session>/bag
   ```

10. Start the exploration and inspection from the app on the laptop (it needs the OpenAI key
    file, as above). Pull the Orin's evidence runs to the laptop while it works, so the app
    reviews them live; then open the app as in the simulation, arm the robot, approve the mission
    once:

    ```bash
    scripts/robot_sync.sh --pull-runs icom@<robot>
    ```

    The robot walks, finds each ladder, inspects it from several sides and heights, and the app
    fills the protocol. Press the remote's R1+R2 at any time to stop.

11. Shutdown. Return the robot to Unitree's own mode: lie it down, switch to the `ai`
    controller, then stop our container (the adapter sends StopMove as it exits). Restart the
    organisers' drivers and motion program as they set them up:

    ```bash
    ros2 service call /adapter/stand_down std_srvs/srv/Trigger
    ros2 service call /adapter/select_ai std_srvs/srv/Trigger
    ```

    ```bash
    scripts/robot_stack.sh stop
    ```
