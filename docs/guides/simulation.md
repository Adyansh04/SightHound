# Simulation

The Unitree B2 in Isaac Sim 6.2, standing in for the real robot: the stack talks to it over the
B2's own Unitree DDS interface, so the same code drives the simulator and the robot. Two
construction-site worlds hold ladders with known defects and swappable inspection labels.

## Contents

1. What the simulator is
2. Running it
3. The interface
4. Worlds and ladders
5. Assets
6. Differences from the real B2

## 1. What the simulator is

| Part | In the simulator | On the robot |
|---|---|---|
| Sport mode (Unitree's high-level API) | `sim/sport_mode.py`: Unitree's API IDs, limits and modes, a walking policy and a standing posture controller | Unitree's own sport service |
| Walking | rl_sar's B2 policy (trained with robot_lab in Isaac Lab), 50 Hz over a 200 Hz motor loop; Move speeds go through a measured calibration so the B2 walks at the speed asked for | Unitree's controller |
| Standing, body tilt and height (BalanceStand, Euler, BodyHeight) | Closed-form leg inverse kinematics with the feet planted (`sim/legs.py`), held by stiff joint drives | Unitree's controller |
| Motors | Unitree's motor law, tau = tau_ff + kp (q* - q) + kd (dq* - dq), limited to 200 / 200 / 320 N m: PhysX's implicit joint drives while standing (the motors' own fast loop), torques at 200 Hz while the policy walks, as it trained | The B2's motors |
| Sensors | RTX lidar and cameras on the URDF's sensor frames | The B2's lidar and cameras |

The simulator is Python because Isaac Sim's API is; it is simulation only. Code that runs on the
robot is C++.

## 2. Running it

Fetch the robot model, its policy and the assets once:

```bash
scripts/fetch_robot.sh
python3 scripts/policy_to_onnx.py data/robot/policy/policy.pt data/robot/policy/policy.onnx
python3 scripts/fetch_assets.py
```

The ONNX conversion needs Python 3.12 with torch (CPU), onnx and onnxruntime. Then draw the
ladder textures, build the ladders and draw the labels (Isaac Sim's Python and Blender 5.3; the
textures first, since the ladders reference them):

```bash
docker compose --profile sim run --rm sim /isaac-sim/python.sh assets/ladders/textures.py data/assets/ladders/textures/kit
blender -b -Y -P assets/ladders/build.py -- data/assets/ladders --render data/sim/ladder_previews
docker compose --profile sim run --rm sim /isaac-sim/python.sh assets/markers/make.py data/assets/labels
```

`--render` writes a preview of each ladder on a concrete floor under the site's HDRI, and a
close-up of each of its defects.

Run a world and drive the B2 through Unitree's API (results in `data/sim/runs/`); a failed check
fails the run:

```bash
tests/sim/run.sh site_flat
tests/sim/run.sh site_rough
```

The 20 m walk at 0.6 m/s (on the bare `test_open` slab or across `site_rough`'s ruts), and a
tour that puts the B2 in front of each defective ladder, 2.8 m and 1.5 m from its climbing side
and 1.5 m from its inspection label, and saves its front camera's view level, looking up and
looking down (`tour.json` lists each ladder's ground truth with its frames):

```bash
tests/sim/run.sh test_open 300 walk
SHOWCASE=false tests/sim/run.sh site_flat 600 tour
```

With its UI streamed (`LIVESTREAM=true`), `GUI_SHOTS=<directory>` makes the simulator save the
Isaac Sim window looking at each defective ladder, selected in the stage tree, and from each
overview camera, then exit.

`GT_MASKS=true` saves colour frames of the cameras listed in `sim.yaml`
(`app.ground_truth_masks`) with each ladder's true mask, rendered by Isaac's instance
segmentation, in the run's `masks/`. A frame is taken once the camera has moved 1 m or turned 10
deg since its last one. SAM 3.1 then segments them with every prompt of
`tests/sim/segment_frames.py`, and `tests/sim/score_segmentation.py` scores the masks: the share
of ladders found per prompt and threshold, false ladders, and the same by ladder, camera,
camera tilt and distance, with sheets of the misses. The segmentation runs where
`sam3_inference` runs (CUDA 13 and TensorRT 11):

```bash
GT_MASKS=true LADDER_REACH=navigate tests/sim/run.sh site_flat 2400 ladder_scan
ros2 launch sam3_inference sam3_segmentation.launch.py
python3 tests/sim/segment_frames.py data/sim/runs/<run>/masks
python3 tests/sim/score_segmentation.py data/sam3_eval/<name> data/sim/runs/<run>/masks
```

Every start checks the world's placement and logs a warning for each ladder or prop that reaches
into a wall, a structure or the ground, each leaning ladder that rests on nothing and anything
that floats. The same check runs without the simulator wherever USD's Python bindings are, for
example in Blender's Python:

```bash
blender -b --python-use-system-env -P tests/sim/check_world.py -- site_flat site_rough
```

A run leaves in `data/sim/runs/<world>_<time>/`: the simulator's log, `report.json` (each API
call's answer, distances, angles, topic rates and a `pass` entry per check of the Phase 1 gate),
frames from the robot's cameras and the world's overview cameras (PPM, depth as PGM) and a top
view of one lidar scan (PGM).

To drive it yourself, start the simulator and use any Unitree client against loopback:

```bash
docker compose --env-file .env.sim --profile sim up -d
docker exec -it sighthound-sim /isaac-sim/python.sh /sighthound/sim/sim.py
```

`HEADLESS=false` opens Isaac Sim's window; `WORLD=site_rough` picks the other world; `SEED=<n>`
moves the ladders within their jitter; `RUN_S=<s>` stops after that long; `SHOWCASE=false` drops
the world's overview cameras (`/sim/showcase/*`, for review renders); `FOLLOW_CAMERA=true` adds a
chase camera behind the B2 for videos (`/sim/follow/color/image_raw`, not a robot sensor; see
the navigation guide, which records it beside RViz). The first start compiles
shaders for a few minutes. On an RTX 5090 the simulator runs at about 0.6 of real time with the
lidar, the five robot cameras and their three depth streams, with SAM 3.1 on the same GPU; the
overview cameras bring it down to about 0.4. Tests time themselves on simulation time, so this
only makes a run longer. It needs no network once `scripts/fetch_assets.py` has run.

## 3. The interface

Exactly the robot's: DDS topic `rt/x` is ROS 2 topic `/x`, with Unitree's own types.

| Topic | Type | Direction |
|---|---|---|
| `/api/sport/request`, `/api/sport/response` | `unitree_api/msg/Request`, `Response` | sport API in, answers out |
| `/api/motion_switcher/request`, `/response` | `unitree_api` | mode service (answers "normal") |
| `/lowstate` | `unitree_go/msg/LowState` | motors 0 to 11, IMU, 200 Hz |
| `/sportmodestate`, `/lf/sportmodestate` | `unitree_go/msg/SportModeState` | mode, odometry, feet, 200 Hz and 20 Hz |
| `/scan_cloud` | `sensor_msgs/PointCloud2`, frame `rslidar` (the emitter, 9 cm above `lidar_link`; the robot's driver uses `lidar_link`) | lidar, 10 Hz, 32 beams at the robot's measured elevations |
| `/camera/{front,rear}/color/image_raw`, `.../aligned_depth_to_color/image_raw` (16UC1, mm), `camera_info` | `sensor_msgs` | depth cameras (45 degrees down) |
| `/camera/{front,rear}_optical/color/image_raw`, `camera_info` | `sensor_msgs` | optical cameras (level) |
| `/camera_depth/head/color/image_raw`, `.../aligned_depth_to_color/image_raw` (16UC1, mm), `camera_info` | `sensor_msgs` | the RealSense D457 on top of the lidar (level), frame `head_color_optical_frame` as the robot's driver names it |
| `/clock` | `rosgraph_msgs/Clock` | simulation time |
| `/sim/ground_truth/odom`, `/sim/ladders`, `/sim/showcase/*`, `/sim/teleport` (in, `geometry_msgs/Pose2D`; refused where the B2 would stand in something) | ground truth, review cameras, placing the B2 | simulation only |

The sport API follows Unitree's B2 documentation: BalanceStand (1002) before Move (1008, vx up to
0.6 m/s, vy 0.4 m/s, vyaw 0.8 rad/s) and Euler (1051, roll, pitch and yaw each up to 0.6 rad);
Move stops 1 s after the last command unless SwitchMoveMode(true); StandUp (1004), StandDown
(1005), Damp (1001), RecoveryStand (1006) after a fall, BodyHeight (1013), SpeedLevel (1015).
A call the state does not allow answers -1; an API the simulator does not play answers 3203.
Unitree's own `b2_sport_client` example (unitree_sdk2) drives the simulator unchanged; its
requests on the wire are Move `{"x","y","z"}`, Euler `{"x","y","z"}` and SpeedLevel, SwitchGait
and AutoRecoverySet `{"data"}`. Run SDK programs without ROS 2 sourced: the SDK brings its own
Cyclone DDS 0.10.2 and crashes on Jazzy's.

DDS: Cyclone, on loopback (`config/cyclonedds_sim.xml`), domain 0 as on the robot. The robot
uses `.env.robot` (its network interface) instead of `.env.sim`; nothing else changes.

## 4. Worlds and ladders

| World | What it is |
|---|---|
| `site_flat` | The ground floor of a shell building: concrete slab, formwork columns and walls, block walls, a ceiling, steel props, timber, big bags, cement bags, a scaffold tower; 17 ladders |
| `site_rough` | An outdoor yard on generated uneven ground (undulation, mounds, tyre ruts, 10 and 15 cm curbs, a 10 degree ramp to a plateau) beside a shell building with scaffolding and a container; 11 ladders, two of them extension ladders against the building |
| `entrance` | A museum's entrance hall and hallway (a stage with its own colliders and lights, `approximation: keep`); the robot starts in the hallway with all five cameras (`cameras`, the depth pair from the sensor profile's `sim_cameras` at 5 Hz); the stairs, the gallery above and the sunken courtyard are keep-out (`keepout`; `python3 sim/zones.py entrance` prints them as NervROS `[[geofence.zone]]` in the map frame); 14 ladders, five of them fallen; 19 static site objects (fire extinguishers, first-aid cabinets and kits, hard hats, suppression cylinders, scaffold towers, an orange barrier) from NVIDIA's [SimReady assets](https://docs.omniverse.nvidia.com/simready/latest/simready-assets/assets-overview.html) (CC BY 4.0) |

Each ladder's entry in `sim/config/worlds/<world>.yaml` names its model, placement, defects,
label state (`valid`, `expired`, `dirty`, `missing`), marker (`qr`, `apriltag`, `aruco`,
`none`, or `plate`: the venue's kind of label with no code, its printed values under `plate`)
and the verdict a correct inspection reaches. `site_flat` puts plates on five ladders and
AprilTags, the code that reads from the inspection stations, on the rest; `site_rough` uses
AprilTags. Swapping a marker or a label state is a change of that line. `/sim/ladders`
publishes all of it as JSON for scoring, with each standing
ladder's climbing side (`face_deg`, the bearing from the ladder towards whoever climbs it) and
its label's centre and facing (`label_xyz`, `label_facing_deg`). The label sits flat on a stile's
outer face, as inspection plaques do, so a robot reads it from beside the ladder.

## 5. Assets

`assets/manifest.yaml` lists every downloaded asset and where it comes from. Ladders come from
`assets/ladders/build.py` (our own, built in Blender) plus Poly Haven's ladders, a fiberglass
step ladder from Sketchfab and the team's models of venue ladders (`assets/ladders/reconstructed/`,
metric Blender files with named parts). Online CAD models of real ladders take the same path as
those (`LADDERS` in `build.py`): imported, scaled to metres, given our label, and exported as
USD; a part named in `drop` is left out for a defect variant. A photo texture mixed over a plain
finish, which the USD exporter drops, is flattened into one texture beside the USDs. A CAD file
(STEP and the like) is converted to glTF or USD first, the formats `build.py` imports. Our own
types
follow Werner's "Know Before You Climb" inspection video and German site ladders:

| Type | Built as |
|---|---|
| Step ladder, fibreglass (orange, yellow, blue) | C-channel rails, ribbed aluminium steps with nosing, braces and rivets, a moulded top cap with tool slot and tray, boots with rubber pads, hinged spreader braces, a pictogram warning strip and a duty-rating plate |
| Step ladder, aluminium | Box rails, ribbed steps, plastic cap and feet, red spreader straps |
| Double-sided rung ladder, lean-to ladder with stabiliser bar, podium ladder | As German site ladders |
| Extension ladder, fibreglass or aluminium | Base and fly sections, rung locks, guide brackets, a pulley and rope, swivel shoes with pads and spurs |
| Multi-position ladder (Werner type F), as an A-frame | Two aluminium sections with flat rungs, locking hinges at the top |
| Fibreglass lean ladder (Werner type G) | Yellow C-channel rails with steps, a V-shaped top bracket with pads |

Step ladders also come folded (rear frame closed, spreaders hanging), as one stands against a wall
or column. `--markers` adds a close-up of each ladder's label with each marker, for review.

Each check of the video is a defect setting (`DEFECTS` in `build.py`), built as geometry or as a
decal: a missing, worn or padless foot; a missing, broken (hanging) or unlocked spreader; a
cracked, bent or missing step; a missing, bent or loose rung; a kinked, dented or foot-bent rail;
crushed fibreglass with fibres showing; oil, paint and mud; corrosion; a tape repair; a "do not
use" tag; a peeled or missing warning strip; a missing rung lock, rope or shoe pad. Materials are
tiling texture sets drawn by `assets/ladders/textures.py` (brushed and worn aluminium, fibreglass,
moulded plastic, rubber, ribbed tread, galvanised steel, webbing, tape) and cut-out decals. Labels come from `assets/markers/make.py`, which reads every code back with OpenCV:
it fails if a clean label's QR payload or tag id does not decode, and mud covers three
corners of the code and the date on a `dirty` label, so neither a decoder nor a person can
read it.

Plate labels are drawn after nesseler's label photos (`data/nesseler-data`): euroline's white
type plate printed along the rail or Layher's orange strip (maker, type and article, steps,
length, serial, EAN-13), a 40 mm inspection sticker with the due month cut out, and the site's
number written in red marker. They are true to size at 10 px per mm, transparent between their
parts (world.py sizes each label to its texture and cuts out its transparent pixels), and
`<id>_plate_<state>.json` keeps the printed lines to score a run's label reading against. On
the robot's cameras only the large print and the handwritten number are readable, as at the
venue.

## 6. Differences from the real B2

- The walking gait is a learned policy's, not Unitree's; tilting while walking is refused.
- The policy does not walk sideways (vy is accepted but the B2 does not move), stands still for
  commands below about 0.15 m/s and 0.13 rad/s, and turns in place slower on rough ground (about
  0.5 rad/s for 0.6 asked). Forward speed and turning are calibrated on flat ground
  (`sport_mode.move_calibration` in `sim/config/sim.yaml`).
- Standing is statically stable on stiff joints, not actively balanced: a push the real B2 would
  step against tips the simulated one over.
- The lidar's emitter sits 9 cm above `lidar_link`, above the housing that the B2's mesh models.
- Depth images carry a modelled stereo error (error growing with the square of the range, holes
  at depth edges and outside the D455's range, 0.4 to 6 m), not the
  real cameras' own; IMU readings carry MEMS-class noise and a gyro bias. Both models are in the
  sensor profile (`ros_ws/src/sighthound_description/config/sensors.yaml`).
- The lidar is Isaac's Hesai XT32 profile with its 32 beams spread evenly over the RoboSense
  Helios 5515's -55 to +15 degree field (or the Livox Mid-360's -7 to +52 degrees): per-beam
  tables, the Mid-360's non-repeating pattern and its own IMU are not modelled.
- Walking straight open-loop, the B2 drifts about 1 to 4 m sideways over 20 m.
- Foot forces read zero; `/lowstate` comes at the physics rate (200 Hz), the robot's at its own.
- Odometry in `/sportmodestate` is ground truth with a 2 % scale and slight yaw drift.
- RecoveryStand after a fall puts the robot back on its feet instantly.
