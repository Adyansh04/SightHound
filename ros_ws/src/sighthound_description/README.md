# sighthound_description

The Unitree B2's description and its sensor profile, shared by the simulator and the stack.

- `urdf/b2.urdf`: the B2 from Unitree's [unitree_ros](https://github.com/unitreerobotics/unitree_ros)
  (`robots/b2_description`), as [robot_lab](https://github.com/fan-ziqi/robot_lab)
  ships it for the walking policy: the two have identical joints, limits and masses. Its meshes
  (`meshes/`, not committed) come from `scripts/fetch_robot.sh`. One frame is ours:
  `head_link`, the RealSense D457 on top of the lidar as its driver's camera_link, its pose
  measured from a robot bag (floor planes and the depth cloud fitted to the lidar's) until the
  organisers' URDF.
- `config/sensors.yaml`: the one sensor profile: lidar model, beams, topics, frames, intrinsics,
  mounts and noise. The simulator builds its sensors from it; the stack reads topics and frames
  from it; each camera's `robot` entry says how the robot reads it (sighthound_bringup's
  `robot_sensors.launch.py`), or null for a camera the robot has no stream of.
- `launch/description.launch.py`: `robot_state_publisher` with the URDF (`use_sim_time`), the
  lidar driver's frame on `lidar_link` at the profile's mount offset, and each camera's
  `<name>_color_optical_frame`, the frame its images are stamped in, on the camera's URDF
  frame (already an optical frame: z forward, x right, y down).

Tests (`colcon test --packages-select sighthound_description`): every sensor frame exists in the
URDF, the URDF has the B2's 12 motors and 74.6 kg, the profile is consistent.

No nodes of its own; no Python outside launch and tests.
