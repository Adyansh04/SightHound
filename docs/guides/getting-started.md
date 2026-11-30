# Getting started


Everything runs in Docker. The simulator needs one machine with an NVIDIA GPU; the real B2 needs
its Orin, a laptop on the robot's network and an e-stop holder. Guides with more detail are in
[docs/guides](../guides): [simulation](simulation.md),
[navigation](navigation.md), [semantic map](semantic_map.md),
[inspection](inspection.md), [agent](agent.md) and
[recordings](recordings.md).

## Requirements

1. Docker with the compose plugin. Nothing else project-related is installed on the host.
2. For the simulator: an x86_64 machine with an NVIDIA RTX GPU, the NVIDIA container toolkit and a
   current driver. The simulator image is based on `nvcr.io/nvidia/isaac-sim:6.2.0.1`, so accept
   NVIDIA's licence and log in to NGC once (`docker login nvcr.io`). The first start compiles
   shaders for a few minutes. The simulator is the heavy part: do not run it on a machine you
   need for something else.
3. SAM 3.1 needs a GPU with CUDA 13 and TensorRT 11 where the `sam3_inference` package is built
   (its engines take about 2.6 GB of GPU memory). It is not in the stack image. The weights are
   gated on Hugging Face (request access at https://huggingface.co/facebook/sam3.1).
4. DDS: Cyclone DDS (`rmw_cyclonedds_cpp`). In simulation the simulator and the stack share the
   host's network and talk over loopback (`config/cyclonedds_sim.xml`). On the robot, Unitree's
   domain 0 on the interface cabled to it carries DDS (`config/cyclonedds_robot.xml`, the interface
   name in `ROBOT_NIC`). The two env files `.env.sim` and `.env.robot` are the only difference
   between simulation and robot.
5. The OpenAI API key: a file holding the bare key, outside the repository. NervROS reads the
   path in `ros_ws/src/sighthound_bringup/config/nervros/models.toml` (`key = { file = ... }`,
   `~/.config/sighthound/openai.key` as committed). Create that file on the machine that runs
   the NervROS app and the review, or change the path in `models.toml`. Without it the agent has
   no model. NervROS stops at 60 USD of spend.
6. Internet only for the first fetch and for the OpenAI calls. The robot's Orin needs none.

## Build

1. Clone with the submodules (canopy, NervROS and our FAST-LIO2 fork), on the laptop host:

   ```bash
   git clone --recurse-submodules https://github.com/Adyansh04/SightHound.git
   cd SightHound
   export HOST_UID=$(id -u) HOST_GID=$(id -g)
   ```

2. Fetch the B2's model and walking policy, convert the policy to ONNX (Python 3.12 with torch
   (CPU), onnx and onnxruntime), and fetch the third-party assets (Poly Haven textures and
   models; checked against their MD5):

   ```bash
   scripts/fetch_robot.sh
   python3 scripts/policy_to_onnx.py data/robot/policy/policy.pt data/robot/policy/policy.onnx
   python3 scripts/fetch_assets.py
   ```

3. Build the two images on an amd64 machine (the stack image has Nav2, RViz, FAST-LIO2's
   dependencies, Rust for NervROS and the Orin's sensor drivers; the sim image holds Isaac Sim):

   ```bash
   docker compose build stack
   docker compose --profile sim build sim
   ```

4. The arm64 stack image for the Orin: download the prebuilt one (a GitHub release, checked
   against SHA256SUMS), or build `docker/stack` on an arm64 machine as its header says:

   ```bash
   scripts/robot_sync.sh --fetch-image
   ```

5. Draw the ladder textures and labels (in the sim image), build the ladder library and export
   the venue's room (Blender 5.3 on the host). The localizer's shape match reads the library, so
   the robot needs it too:

   ```bash
   docker compose --profile sim run --rm sim /isaac-sim/python.sh assets/ladders/textures.py data/assets/ladders/textures/kit
   blender -b -Y -P assets/ladders/build.py -- data/assets/ladders
   blender -b -Y -P assets/ladders/build.py -- data/assets/ladders --models data/assets/ladders/models
   blender -b assets/rooms/venue_room.blend -P assets/rooms/export.py -- data/assets/models/venue_room/venue_room.usdc
   docker compose --profile sim run --rm sim /isaac-sim/python.sh assets/markers/make.py data/assets/labels
   ```

   The first build writes the simulator's USDs, the second the glTF models and their part
   manifests that the shape match and the 3D view read. One ladder, the Sketchfab fibreglass step
   ladder, is a manual download (a Sketchfab account; `assets/manifest.yaml` says where it goes).
   Without it `build.py` builds the others and prints `SKIPPED` for it. A world that places a
   missing prop or ladder stops the simulator with its name, unless the world marks it
   `required: false`.

6. SAM 3.1 weights (not in the repository). Export the ONNX graphs once, with the recipe in
   [sam3_inference's README](../../ros_ws/src/sam3_inference/sam3_inference/README.md#models); they end
   up in `data/models/sam3/`, and the engines are built on the GPU at the first start. The OCR
   models for the label reader go to `data/models/rapidocr/`.

7. Build the ROS workspace inside the stack container, with capped parallelism (the compiler
   otherwise runs a laptop out of memory):

   ```bash
   docker compose -f compose.yaml -f compose.gpu.yaml up -d stack
   docker exec -it -w /sighthound/ros_ws sighthound-stack bash -c "source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash && source /opt/semantic_ws/install/setup.bash && MAKEFLAGS=-j4 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=OFF"
   ```

8. Build NervROS (the app and the CLI) in the same container, with its interface overlay:

   ```bash
   docker exec -it -w /sighthound/ros_ws/src/nervros sighthound-stack bash
   ```

   ```bash
   export NERVROS_EXTRA_IDL_PACKAGES="sighthound_msgs;canopy_msgs"
   ./scripts/build-overlay.sh ../sighthound_msgs ../canopy/canopy_msgs
   source scripts/ros-env.sh
   cargo build --release -p nervros-gui -p nervros-cli
   ```

## Simulation

1. Run a demo world end to end (laptop host). It starts the simulator and the stack, drives the
   B2, writes its results and tears everything down:

   ```bash
   tests/sim/run.sh venue_room
   ```

   `tests/sim/run.sh <world> [seconds] [mode]`. Worlds are the files of `sim/config/worlds/`:
   `venue_room` (the venue's room with two ladders standing and one fallen), `site_flat` (17
   ladders), `site_rough`, `entrance` (needs a licensed stage that is not in the repository) and
   `test_open` (an empty slab). Modes: `scenario` (default),
   `walk`, `tour`, and the gates `nav_gate`, `posture_gate`, `ladder_scan`, `semantic_gate`,
   `localize_gate`, `inspect_gate`, `patrol_gate`, `ladder_dataset`, `recording_kit` and
   `agent_run`. The default time is 240 s. Useful variables: `RECORD=true` (a video of RViz beside
   the simulator's chase camera), `SHOWCASE=false` (no overview cameras), `REAL_TIME_FACTOR=0.25`
   (for a slower GPU), `NAV_ARGS="..."` (extra bringup arguments).

2. Results land in `data/sim/runs/<world>_<time>/`: `sim.log`, `stack.log`, `report.json` and the
   camera frames, plus `video.mp4` with `RECORD=true`. The gates that need perception
   (`semantic_gate`, `localize_gate`, `inspect_gate`, `patrol_gate`, `agent_run`) wait for the
   `/segment_objects` service, so start SAM 3.1 first, where it is built (step 6 above):

   ```bash
   ros2 launch sam3_inference sam3_segmentation.launch.py use_sim_time:=true
   ```

3. The full demo with the agent, a patrol from one request (needs SAM 3.1 and the OpenAI key).
   `agent_run` plays a scripted request and approves it, recording the app:

   ```bash
   RECORD=true tests/sim/run.sh site_flat 6000 agent_run
   ```

4. To drive it yourself and use the app, start the pieces by hand. On the laptop host start the
   simulator (`HEADLESS=false` opens Isaac Sim's window, `WORLD` picks the world):

   ```bash
   docker compose --env-file .env.sim --profile sim up -d
   docker exec -it -e WORLD=venue_room sighthound-sim /isaac-sim/python.sh /sighthound/sim/sim.py
   ```

5. In a second shell, start the stack with the semantic map and the mission executor, in the
   stack container (SAM 3.1 running as in step 2):

   ```bash
   docker exec -it -w /sighthound sighthound-stack bash -c "source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash && source /opt/semantic_ws/install/setup.bash && source ros_ws/install/setup.bash && ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true executor:=true"
   ```

6. Open RViz (a third shell; run `xhost +local:` on the host first):

   ```bash
   docker exec -it -w /sighthound sighthound-stack bash -c "source /opt/ros/jazzy/setup.bash && source ros_ws/install/setup.bash && ros2 launch sighthound_navigation rviz.launch.py config:=mapping use_sim_time:=true"
   ```

7. Open the NervROS app in the stack container (the profile is the B2's), and type the request,
   for example "inspect every ladder":

   ```bash
   docker exec -it -w /sighthound/ros_ws/src/nervros sighthound-stack bash -c "source scripts/ros-env.sh && cargo run --release -p nervros-gui -- --profile ../sighthound_bringup/config/nervros/nervros.toml"
   ```

8. The profile starts observe-only and supervised: arm the robot in the app, read the mission it
   shows (explore the site, find and inspect each ladder, review, report), and approve it once.
   The robot then runs the whole patrol by itself. The Review tab shows each ladder's verdict and
   evidence; the protocol exports from there or from the CLI (last section).

9. Teardown (laptop host):

   ```bash
   docker compose --profile sim down
   ```
