# sighthound_inspection

The evidence of each ladder's inspection. At each view the patrol asks for, `evidence_recorder`
saves the sharpest frame of a short burst from every camera, with a JSON sidecar beside it, and
searches it for the label's machine-readable code (AprilTag 36h11, ArUco 6x6 or QR), and the next
sharpest frames too (`code_frames`, 3) while none reads. It places a
code it reads in the map with the camera's depth, rewrites the ladder's image index (what NervROS's
review reads), and reports the view on `/inspection/events`. Every verdict cites these frames by
their evidence ids (`L3-007`).

## Running

With the semantic map (it starts the level cameras' depth from the lidar):

```bash
ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true
```

or alone beside a running stack:

```bash
ros2 launch sighthound_inspection inspection.launch.py use_sim_time:=true run_name:=site_flat_test
```

## Nodes

| Node | Does |
|---|---|
| `evidence_recorder` | `/inspection/capture` (`sighthound_msgs/CaptureEvidence`): one view of a ladder per goal, from every camera of the config |

| Direction | Name | Type |
|---|---|---|
| Sub | `<camera namespace>/color/image_raw`, `/aligned_depth_to_color/image_raw`, `/color/camera_info` | `sensor_msgs/Image`, `CameraInfo`, per camera of the config |
| Sub | `/ladders` | `sighthound_msgs/LadderArray`, latched: each ladder's box and stance for its image index |
| Action | `/inspection/capture` | `sighthound_msgs/CaptureEvidence`: the ladder id, the station's index, the posture and the purpose (and `log_only`) in; the evidence ids and the best readable code out. Call it with the robot standing still in its posture |
| Pub | `/inspection/events` | `sighthound_msgs/InspectionEvent`, one per capture, latched (the last 50): the evidence ids and folder, station, posture, purpose, and every code seen with its quality and map position |

## Evidence on disk

`<runs_dir>/<run_name>/evidence/<ladder>/<nnn>.jpg`, numbered per ladder, with `<nnn>.json`
beside each: the evidence id, ladder, camera, its frame and stamp, the camera's pose in the map
and intrinsics, station, posture, purpose, the burst's size and the frame's sharpness, and each
code found (type, id or text, corners, pixels per cell, skew, sharpness, readable, map position).
A camera with depth aligned to its frame also saves `<nnn>.depth.png` (16 bit, millimetres). An
empty `run_name` is the node's start time. A restarted node numbers on from what a run already
holds.

After each view `<ladder>/index.json` is rewritten from all the ladder's sidecars and its newest
`/ladders` entry: per frame the side it shows (the camera's bearing against the ladder's long
side, as the stations are named), the ladder's box in pixels and the share of each height band in
view, the flags the review reads (`lying`, `not_confirmed`, `possibly_two`,
`fit_not_converged`, `height_lower_bound`, `one_viewpoint`), the views no station served (`gaps`:
side, top in view, reason), and the library model the localizer matched by shape
(`matched_model`: name, error, margin and its pose in the map; null while it names none).
Frames whose box covers under 5 % of the image are left out. A box part nearer than
`index_near_plane_m` to the camera is cut off, so a close view stays in the index with a partial
box. A code is listed under the ladder only when it lies at it: placed within
`index_code_box_margin_m` of the ladder's box, or, with no depth at the code, centred in the
frame's box grown by `index_code_px_margin`; the sidecar keeps every code. The frame of
`index_overview_camera` showing most of the ladder is marked as the overview.
The index is rewritten at once when a later fit moves the ladder's box on `/ladders`
(`index_refresh_m`, `index_refresh_rad`) or changes its flags, gaps or matched model, so the
review reads the newest. When the sharpest frame of a burst shows no readable code, the sharpest
frame that does is the one saved, so its sidecar describes the frame it names. `found.json`
beside the ladders' folders lists every ladder on `/ladders` with its box and gaps, so the protocol
has a row, not inspected, for one the patrol never reached. Every file is written in one rename.
The result's message names a camera that gave no frames or no `camera_info`.

## Configuration

`config/evidence_recorder.yaml`: the cameras (by sensor profile name; the launch file looks up
their namespaces in `sighthound_description`'s `config/sensors.yaml`), the burst, JPEG quality,
where evidence goes, the label codes with the limits that make one readable (pixels per cell
and skew, from the Phase 0 label sweep in simulation), and the image index's height bands, near plane,
the box share a listed frame needs, the code margins and the overview camera.

## Tests

```bash
colcon test --packages-select sighthound_inspection
```

runs `test_markers` (each code family found with its id or text in synthetic frames, a code seen
side-on or too small not readable, blur lowering sharpness, the best hit, bad input and limits),
`test_evidence` (evidence ids and numbering across restarts, sidecars, unsafe ids, the point at a
pixel with depth; the image index's sides, pixel boxes, bands, left-out frames, overview and
codes on synthetic poses) and the lint tests.
