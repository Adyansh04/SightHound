# Camera calibration on the robot

Calibrates the B2's front and rear optical cameras (their focal length, centre and lens
distortion) with the Zivid ZVD-CB01 board: 7 x 8 squares of 30 mm on a rigid plate, 6 x 7 inner
corners. The D455 needs none: its factory calibration comes with its `camera_info`.

| File | What it does |
|---|---|
| `board.py` | The board and its detection (OpenCV's sector-based checkerboard finder, sub-pixel corners) |
| `capture_frames.py` | Keeps frames of the board that are sharp, held still and add coverage; serves a page with the live image, the coverage, what to do next and the steps (`page.html`), and records the camera to a bag meanwhile |
| `calibrate.py` | Fits pinhole (plumb_bob and rational) and fisheye models, drops outlier views, keeps the model that fits the image's edges best; writes the camera_info YAML, a report and an undistorted frame |
| `lidar_overlay.py` | Draws the lidar's points on the image with the calibration and the URDF's mount, to check both |
| `test_calibration.py`, `test_page.py` | Recover a known camera from rendered views of the board; the page's answers (`python3 -m pytest tests/robot/calibration`, the page's test in the stack container) |

## On the robot

The robot stands still for all of it. In the stack container on the Orin
(`scripts/robot_stack.sh shell`), with the drivers running in a second shell:

```bash
ros2 launch sighthound_bringup robot_sensors.launch.py
```

1. Capture 50 frames of the front camera. Hold the board still in each place, 0.4 to 1.2 m away,
   flat and tilted (up to about 45 degrees), and bring it to every edge and corner of the image:

   ```bash
   python3 tests/robot/calibration/capture_frames.py /camera/front_optical/color/image_raw data/calibration/front_optical
   ```

   Open http://192.168.123.222:8090 on the laptop (the Orin on the cable; `--port` changes it):
   the live image with the board's corners and the cells covered, what to do next and the steps.
   Meanwhile the camera's JPEG stream (raw images when it has none), its `camera_info` and TF go
   into `data/calibration/front_optical/bag_<time>/` (MCAP; `--no-bag` records nothing). At 50
   frames the page says Done; Ctrl-C ends the tool and closes the bag.

2. Calibrate (on the robot or on the laptop after copying the folder):

   ```bash
   python3 tests/robot/calibration/calibrate.py data/calibration/front_optical --camera front_optical
   ```

   A good fit has an RMS under 0.3 px. Check `front_optical_undistorted.png`: straight edges
   stay straight.

3. Repeat for the rear camera (`/camera/rear_optical/color/image_raw`, `--camera rear_optical`).
4. Copy the printed `fx_px` and `intrinsics` into the camera's entry in
   `ros_ws/src/sighthound_description/config/sensors.yaml` and restart the drivers. Where the
   report says to rectify the images (the lens moves the corners by 2 px or more), the stack's
   consumers still take the matrix alone: raise it before relying on 3D from the image's edges.
5. Check the lidar against the image:

   ```bash
   python3 tests/robot/calibration/lidar_overlay.py /camera/front_optical/color/image_raw data/calibration/front_optical_overlay
   ```

   Edges of walls, columns and ladders in the points must fall on the same edges in the image. An
   offset that is the same everywhere is the camera's mount in the URDF (`f_oc_link`).
