"""Builds the inspection's view dataset: every ladder of a world seen from the stations the
inspection's rule picks round its true footprint (an upright ladder's front, left, back and right
in three postures, and its top-in-view station looking up; a lying ladder's two long sides), with
the robot placed (teleported) at each. Per view it records the RealSense's colour and aligned
depth, the level camera's colour and the lidar's depth projected into it, the lidar scan, and
every camera's intrinsics and pose; SAM 3.1's masks of the ladder follow in a second step, so SAM
never shares the GPU with the simulator. Run in the stack container:

    python3 tests/sim/ladder_dataset.py data/sim/runs/<name> [L10,L11]  # the simulator and the
                                                                        # ground-truth stack up
    python3 tests/sim/ladder_dataset.py data/sim/runs/<name> --masks    # afterwards: SAM 3.1 up

A list of ladders (truth ids; run.sh passes LADDERS) records only those.

The first runs as tests/sim/run.sh <world> <seconds> ladder_dataset. The stations follow
/ladders/viewpoints' rule (sighthound_perception's viewpoints.cpp, its numbers read from
ladder_index.yaml): 8 bearings 45 deg apart at the near gap and at the top-in-view standoff, the
robot's footprint free and the view clear on the saved map (/map), counted from the ladder's
climbing face (a lying ladder: its long side). At each view the evidence recorder also saves its
own frames and sidecars (/inspection/capture), for the ladders the index lists from canopy-like
priors of the true boxes. Bags, stamped in simulation time so they replay at the simulator's own
pace: bags/overview (the whole run without images: TF, map, odometry, /ladders, the events) and,
for the ladders in BAG_LADDERS (truth ids, comma separated), bags/<ladder> with the two front
cameras and the lidar as well.

Writes <run>/ladder_dataset/ with three datasets from the same views: A_realsense_rgbd (RealSense
colour, depth and mask), B_rgbd_plus_rgb_lidar (both cameras and the scan, plus a fused coloured
point cloud per ladder) and C_rgb_lidar (level camera colour, projected lidar depth, mask and the
scan); per ladder a transforms.json (nerfstudio layout), and views.csv, ladders.json and README.md.
Sim-only tooling, so Python.
"""

from __future__ import annotations

import csv
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sam3_inference_msgs.srv import SegmentObjects
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gatekit.geometry import yaw_of  # noqa: E402
from inspect_gate import Inspect  # noqa: E402
from localize_gate import priors, rectangle  # noqa: E402

#: The two front cameras: the RealSense (own depth) and the level camera (lidar depth).
CAMERAS = {'realsense': '/camera/front', 'level': '/camera/front_optical'}
#: Each camera's depth image in the full dataset (B).
DEPTH_FILE = {'realsense': 'realsense_depth.png', 'level': 'level_lidar_depth.png'}
LIDAR_TOPIC = '/lidar/points'
#: SAM 3.1's phrases and threshold, as the ladder localizer asks (ladder_localizer.yaml).
PROMPTS = ['ladder', 'step ladder', 'stepladder', 'extension ladder']
MIN_SCORE = 0.6
#: A mask counts as the ladder's when its box overlaps the projected true box this much.
MIN_IOU = 0.1
#: The fused cloud keeps points this close to the ladder's true box, m, on this voxel grid, m.
CROP_M = 0.4
VOXEL_M = 0.01
#: Every second RealSense pixel in each direction goes into the fused cloud.
DEPTH_STRIDE = 2
#: Seconds of simulation to let a posture settle before the frames are taken.
SETTLE_S = 0.6
#: The viewpoint rule's numbers, as the ladder index runs it.
RULE_FILE = (
    Path(__file__).resolve().parents[2]
    / 'ros_ws/src/sighthound_perception/config/ladder_index.yaml'
)
#: Where the evidence recorder files its runs (its runs_dir).
RECORDER_FILE = (
    Path(__file__).resolve().parents[2]
    / 'ros_ws/src/sighthound_inspection/config/evidence_recorder.yaml'
)
#: A lookup's value for a point off the map.
OFF_MAP = 127
AROUND = ['look_down', 'neutral', 'look_up']
#: The stations a stance needs, in the order viewpoints.cpp's chooseStations takes them: name,
#: bearing from the front (deg), top in view, postures.
UPRIGHT = [
    ('front', 0, False, AROUND),
    ('left', 90, False, AROUND),
    ('top', 0, True, ['look_up']),
    ('back', 180, False, AROUND),
    ('right', -90, False, AROUND),
]
LYING = [
    ('left', 90, False, ['neutral', 'look_down']),
    ('right', -90, False, ['neutral', 'look_down']),
]
#: The overview bag's topics: the site and the robot without images.
OVERVIEW_TOPICS = [
    '/clock',
    '/tf',
    '/tf_static',
    '/map',
    '/odom',
    '/sim/ground_truth/odom',
    '/sim/ladders',
    '/canopy/objects',
    '/ladders',
    '/ladders/keepout',
    '/inspection/events',
]
#: A ladder bag's topics: the overview's, the two front cameras and the lidar.
CAMERA_TOPICS = (
    OVERVIEW_TOPICS
    + [LIDAR_TOPIC]
    + [
        f'{ns}/{topic}'
        for ns in CAMERAS.values()
        for topic in (
            'color/image_raw',
            'color/camera_info',
            'aligned_depth_to_color/image_raw',
            'aligned_depth_to_color/camera_info',
        )
    ]
)
#: Wall seconds a new bag recorder gets to find its topics before the views it should hold.
BAG_START_S = 5.0


def matrix(translation, quaternion_xyzw) -> np.ndarray:
    """Return a 4 x 4 transform from a translation and a quaternion (x, y, z, w)."""
    x, y, z, w = quaternion_xyzw
    rot = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    out = np.eye(4)
    out[:3, :3] = rot
    out[:3, 3] = translation
    return out


def world_from_map(map_from_world: tuple) -> np.ndarray:
    """Return the map-to-world transform from the gate's alignment (rotation, map0, world0)."""
    rotation, map0, world0 = map_from_world
    c, s = math.cos(-rotation), math.sin(-rotation)
    out = np.eye(4)
    out[:2, :2] = [[c, -s], [s, c]]
    out[:2, 3] = np.asarray(world0) - out[:2, :2] @ np.asarray(map0)
    return out


def quaternion(rot: np.ndarray) -> list[float]:
    """Return a rotation matrix as a quaternion (x, y, z, w)."""
    w = math.sqrt(max(0.0, 1.0 + rot[0, 0] + rot[1, 1] + rot[2, 2])) / 2.0
    x = math.copysign(
        math.sqrt(max(0.0, 1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2])) / 2.0, rot[2, 1] - rot[1, 2]
    )
    y = math.copysign(
        math.sqrt(max(0.0, 1.0 - rot[0, 0] + rot[1, 1] - rot[2, 2])) / 2.0, rot[0, 2] - rot[2, 0]
    )
    z = math.copysign(
        math.sqrt(max(0.0, 1.0 - rot[0, 0] - rot[1, 1] + rot[2, 2])) / 2.0, rot[1, 0] - rot[0, 1]
    )
    return [x, y, z, w]


def project(points_world: np.ndarray, world_from_camera: np.ndarray, k: np.ndarray) -> tuple:
    """Return pixel coordinates (u, v) and depth of world points in an optical camera."""
    cam = np.linalg.inv(world_from_camera) @ np.c_[points_world, np.ones(len(points_world))].T
    z = cam[2]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = k[0, 0] * cam[0] / z + k[0, 2]
        v = k[1, 1] * cam[1] / z + k[1, 2]
    return u, v, z


def box_corners(lad: dict) -> np.ndarray:
    """Return the ladder's true footprint raised to its true height: 8 corners, world, m."""
    xy = rectangle(lad['footprint'])
    z_low, z_high = lad['box_m'][0][2], lad['box_m'][1][2]
    return np.r_[np.c_[xy, np.full(4, z_low)], np.c_[xy, np.full(4, z_high)]]


def true_box_px(corners: np.ndarray, cam: dict) -> tuple | None:
    """Return the part of a ladder's projected true box inside a camera's image (u0, v0, u1, v1,
    pixels), or None when it is not in view. Close up most of the box falls outside the image,
    and only the part inside can overlap a detection there."""
    k = np.array([[cam['fx'], 0, cam['cx']], [0, cam['fy'], cam['cy']], [0, 0, 1]])
    u, v, z = project(corners, np.array(cam['world_from_camera']), k)
    front = z > 0.05
    if front.sum() < 4:
        return None
    u0, v0 = max(u[front].min(), 0.0), max(v[front].min(), 0.0)
    u1, v1 = min(u[front].max(), cam['width']), min(v[front].max(), cam['height'])
    return (u0, v0, u1, v1) if u1 > u0 and v1 > v0 else None


def iou(a: tuple, b: tuple) -> float:
    """Return the overlap of two boxes (u0, v0, u1, v1) over their union."""
    w = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = w * h
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def backproject(
    depth_mm: np.ndarray, k: np.ndarray, world_from_camera: np.ndarray, stride: int = 1
) -> tuple:
    """Return the world points of a depth image (16-bit millimetres) and their pixel indices."""
    depth = depth_mm[::stride, ::stride].astype(np.float32) / 1000.0
    vs, us = np.nonzero(depth > 0)
    z = depth[vs, us]
    us, vs = us * stride, vs * stride
    cam = np.c_[(us - k[0, 2]) * z / k[0, 0], (vs - k[1, 2]) * z / k[1, 1], z, np.ones_like(z)]
    return (world_from_camera @ cam.T).T[:, :3], vs, us


def write_ply(path: Path, points: np.ndarray, colours: np.ndarray | None = None) -> None:
    """Write points (n x 3, m) and optional colours (n x 3, 0-255) as a binary PLY."""
    fields = [('x', '<f4'), ('y', '<f4'), ('z', '<f4')]
    if colours is not None:
        fields += [('red', 'u1'), ('green', 'u1'), ('blue', 'u1')]
    data = np.empty(len(points), dtype=fields)
    data['x'], data['y'], data['z'] = points[:, 0], points[:, 1], points[:, 2]
    if colours is not None:
        data['red'], data['green'], data['blue'] = colours[:, 0], colours[:, 1], colours[:, 2]
    header = [
        'ply',
        'format binary_little_endian 1.0',
        f'element vertex {len(points)}',
        'property float x',
        'property float y',
        'property float z',
    ]
    if colours is not None:
        header += ['property uchar red', 'property uchar green', 'property uchar blue']
    path.write_bytes(('\n'.join([*header, 'end_header']) + '\n').encode() + data.tobytes())


def voxel(points: np.ndarray, colours: np.ndarray, size_m: float) -> tuple:
    """Return one point (and its colour) per occupied voxel."""
    _, keep = np.unique(np.floor(points / size_m).astype(np.int64), axis=0, return_index=True)
    return points[keep], colours[keep]


def gl_pose(world_from_camera: np.ndarray) -> list:
    """Return an optical camera's pose (z forward, y down) in OpenGL's convention (nerfstudio)."""
    return (world_from_camera @ np.diag([1.0, -1.0, -1.0, 1.0])).tolist()


def station_rule() -> dict:
    """Return the viewpoint rule's parameters as the ladder index loads them."""
    return yaml.safe_load(RULE_FILE.read_text())['ladders']['ros__parameters']


def front_rad(lad: dict) -> float:
    """Return the world bearing stations are counted from: an upright ladder's climbing face, a
    lying one's long side, rad."""
    face = lad.get('face_deg')
    return math.radians(lad['footprint']['yaw_deg'] if face is None else face)


def edge_m(fp: dict, bearing_rad: float) -> float:
    """Return how far a footprint's edge lies from its centre along a world bearing, m."""
    relative = bearing_rad - math.radians(fp['yaw_deg'])
    return min(
        fp['length_m'] / 2.0 / max(abs(math.cos(relative)), 1e-9),
        fp['width_m'] / 2.0 / max(abs(math.sin(relative)), 1e-9),
    )


def candidates(lad: dict, rule: dict) -> list[dict]:
    """Return the 16 candidate stations (viewpoints.cpp's candidateStations), world frame: 8
    bearings 45 deg apart from the front, at the near gap and at the top-in-view standoff, each
    facing the footprint's centre; bearing is from the front, rad."""
    fp = lad['footprint']
    top_gap = (lad['box_m'][1][2] - rule['camera_height_m']) / math.tan(rule['reach_rad'])
    out = []
    for top_in_view in (False, True):
        for k in range(8):
            bearing = math.remainder(k * math.pi / 4.0, 2.0 * math.pi)
            heading = front_rad(lad) + bearing
            edge = edge_m(fp, heading)
            reach = edge + rule['near_gap_m'] + rule['camera_ahead_m']
            if top_in_view:
                reach = float(
                    np.clip(
                        edge + max(rule['near_gap_m'], top_gap) + rule['camera_ahead_m'],
                        rule['min_standoff_m'],
                        rule['max_standoff_m'],
                    )
                )
            out.append(
                {
                    'xy': np.asarray(fp['xy'], float)
                    + reach * np.array([math.cos(heading), math.sin(heading)]),
                    'yaw': math.remainder(heading + math.pi, 2.0 * math.pi),
                    'bearing': bearing,
                    'top_in_view': top_in_view,
                    'edge_m': edge,
                }
            )
    return out


def footprint_free(lookup, station: dict, rule: dict, step_m: float) -> bool:
    """Return whether the robot's footprint at a station holds no cell above station_max_cost
    (viewpoints.cpp's freeFootprint): lookup maps world points (n, 2) to cell values."""
    length, width = rule['robot_length_m'], rule['robot_width_m']
    a, b = np.meshgrid(
        np.linspace(-length / 2, length / 2, math.ceil(length / step_m) + 1),
        np.linspace(-width / 2, width / 2, math.ceil(width / step_m) + 1),
    )
    c, s = math.cos(station['yaw']), math.sin(station['yaw'])
    a, b = a.ravel(), b.ravel()
    cost = lookup(station['xy'] + np.c_[a * c - b * s, a * s + b * c])
    blocked = (cost == OFF_MAP) | (cost > rule['station_max_cost'])
    if not rule['unknown_is_free']:
        blocked |= cost < 0
    return not blocked.any()


def view_clear(lookup, lad: dict, station: dict, rule: dict, step_m: float) -> bool:
    """Return whether the line from a station to view_margin_m outside the footprint's edge holds
    no cell above view_max_cost (viewpoints.cpp's viewClear; unknown cells pass)."""
    heading = front_rad(lad) + station['bearing']
    reach = station['edge_m'] + rule['view_margin_m']
    end = np.asarray(lad['footprint']['xy'], float) + reach * np.array(
        [math.cos(heading), math.sin(heading)]
    )
    t = np.linspace(0.0, 1.0, math.ceil(np.linalg.norm(end - station['xy']) / step_m) + 1)
    cost = lookup(station['xy'] + t[:, None] * (end - station['xy']))
    return not ((cost == OFF_MAP) | (cost > rule['view_max_cost'])).any()


def choose(free: list[dict], lying: bool) -> list[dict]:
    """Return the stations a stance needs (viewpoints.cpp's chooseStations): per target the free
    candidate nearest its bearing within 45 deg that no other target took, with its name and
    postures."""
    chosen, taken = [], set()
    for role, deg, top, postures in LYING if lying else UPRIGHT:
        best, best_off = None, math.pi / 4.0 + 1e-6
        for i, station in enumerate(free):
            off = abs(math.remainder(station['bearing'] - math.radians(deg), 2.0 * math.pi))
            if i not in taken and station['top_in_view'] == top and off < best_off:
                best, best_off = i, off
        if best is not None:
            taken.add(best)
            chosen.append(dict(free[best], role=role, postures=postures))
    return chosen


def gt_stations(lad: dict, lookup, rule: dict, step_m: float) -> tuple[list[dict], str]:
    """Return a ladder's stations by the inspection's rule round its true footprint, and how many
    candidates were dropped and why."""
    free, no_room, no_view = [], 0, 0
    for station in candidates(lad, rule):
        if not footprint_free(lookup, station, rule, step_m):
            no_room += 1
        elif not view_clear(lookup, lad, station, rule, step_m):
            no_view += 1
        else:
            free.append(station)
    return (
        choose(free, lad.get('face_deg') is None),
        f'{no_room} candidates where the robot cannot stand, {no_view} without a clear view',
    )


class MapLookup:
    """The saved map's cell values (0 to 100, -1 unknown) at world points.

    Args:
        grid: The map, in the map frame.
        to_map: Turns world points (n, 2) into map points.
    """

    def __init__(self, grid: OccupancyGrid, to_map) -> None:
        info = grid.info
        #: Cells, row-major from the origin, as nav_msgs/OccupancyGrid holds them.
        self.cells = np.asarray(grid.data, np.int16).reshape(info.height, info.width)
        #: A cell's side, m.
        self.resolution_m = info.resolution
        self.origin = np.array([info.origin.position.x, info.origin.position.y])
        self.origin_yaw = yaw_of(info.origin.orientation)
        self.to_map = to_map

    def __call__(self, points_world: np.ndarray) -> np.ndarray:
        d = self.to_map(points_world) - self.origin
        c, s = math.cos(-self.origin_yaw), math.sin(-self.origin_yaw)
        col = np.floor((d[:, 0] * c - d[:, 1] * s) / self.resolution_m).astype(int)
        row = np.floor((d[:, 0] * s + d[:, 1] * c) / self.resolution_m).astype(int)
        inside = (col >= 0) & (col < self.cells.shape[1]) & (row >= 0) & (row < self.cells.shape[0])
        out = np.full(len(d), OFF_MAP, np.int16)
        out[inside] = self.cells[row[inside], col[inside]]
        return out


def start_bag(path: Path, topics: list[str]) -> subprocess.Popen:
    """Start recording topics into an MCAP bag (zstd), stamped in simulation time."""
    path.parent.mkdir(parents=True, exist_ok=True)
    bag = subprocess.Popen(
        [
            'ros2',
            'bag',
            'record',
            '--use-sim-time',
            '-s',
            'mcap',
            '--storage-preset-profile',
            'zstd_fast',
            '-o',
            str(path),
            *topics,
        ],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=(path.parent / f'{path.name}.log').open('w'),
    )
    time.sleep(BAG_START_S)
    return bag


def stop_bag(bag: subprocess.Popen) -> None:
    """Stop a bag recorder the way Ctrl+C does, so it closes its file."""
    bag.send_signal(signal.SIGINT)
    try:
        bag.wait(timeout=60.0)
    except subprocess.TimeoutExpired:
        bag.kill()


class Recorder(Inspect):
    """The gates' robot, truth, teleport, postures, priors and evidence captures, with the saved
    map and the raw frames of both front cameras."""

    def __init__(self) -> None:
        super().__init__()
        self.bridge = CvBridge()
        #: The saved map (map_server, latched).
        self.map_msg: OccupancyGrid | None = None
        self.create_subscription(
            OccupancyGrid,
            '/map',
            lambda m: setattr(self, 'map_msg', m),
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        #: The newest message per stream, by (camera, kind) and 'lidar'.
        self.latest: dict = {}
        for camera, ns in CAMERAS.items():
            for kind, topic, msg_type in (
                ('rgb', 'color/image_raw', Image),
                ('depth', 'aligned_depth_to_color/image_raw', Image),
                ('info', 'color/camera_info', CameraInfo),
            ):
                self.create_subscription(
                    msg_type,
                    f'{ns}/{topic}',
                    lambda msg, key=(camera, kind): self.latest.__setitem__(key, msg),
                    qos_profile_sensor_data,
                )
        self.create_subscription(
            PointCloud2,
            LIDAR_TOPIC,
            lambda msg: self.latest.__setitem__('lidar', msg),
            qos_profile_sensor_data,
        )

    def fresh(self, after_s: float) -> bool:
        """Return whether every stream has a message stamped after a simulation time."""
        keys = [(c, k) for c in CAMERAS for k in ('rgb', 'depth', 'info')] + ['lidar']
        return all(
            key in self.latest
            and self.latest[key].header.stamp.sec + self.latest[key].header.stamp.nanosec * 1e-9
            >= after_s
            for key in keys
        )

    def pose(self, frame: str) -> np.ndarray:
        """Return the world pose of a frame now (the robot stands still)."""
        t = self.tf.lookup_transform('map', frame, rclpy.time.Time()).transform
        map_from_frame = matrix(
            [t.translation.x, t.translation.y, t.translation.z],
            [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w],
        )
        return world_from_map(self.map_from_world) @ map_from_frame

    def record_view(self, folder: Path, meta: dict) -> dict | None:
        """Save one view of both front cameras and the scan; return the view, or None without
        fresh frames."""
        self.wait_sim(SETTLE_S)
        after = self.sim_s
        if not self.spin_until(lambda: self.fresh(after), 10.0):
            return None
        folder.mkdir(parents=True, exist_ok=True)
        view = dict(meta)
        for camera in CAMERAS:
            rgb_msg, depth_msg = self.latest[(camera, 'rgb')], self.latest[(camera, 'depth')]
            info = self.latest[(camera, 'info')]
            k = np.array(info.k).reshape(3, 3)
            world_from_camera = self.pose(rgb_msg.header.frame_id)
            cv2.imwrite(
                str(folder / f'{camera}_rgb.jpg'),
                self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8'),
                [cv2.IMWRITE_JPEG_QUALITY, 95],
            )
            cv2.imwrite(
                str(folder / DEPTH_FILE[camera]),
                self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.uint16),
            )
            view[camera] = {
                'frame_id': rgb_msg.header.frame_id,
                'width': info.width,
                'height': info.height,
                'fx': k[0, 0],
                'fy': k[1, 1],
                'cx': k[0, 2],
                'cy': k[1, 2],
                'distortion_model': info.distortion_model,
                'd': list(info.d),
                'world_from_camera': world_from_camera.tolist(),
                'position': world_from_camera[:3, 3].tolist(),
                'orientation_xyzw': quaternion(world_from_camera[:3, :3]),
                'depth_source': 'RealSense stereo'
                if camera == 'realsense'
                else 'lidar projected into the camera',
                'mask': False,
                'sam_score': 0.0,
                'stamp': rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9,
            }
        cloud = self.latest['lidar']
        xyz = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        world_from_lidar = self.pose(cloud.header.frame_id)
        scan = (world_from_lidar @ np.c_[xyz.astype(np.float64), np.ones(len(xyz))].T).T[:, :3]
        write_ply(folder / 'lidar_world.ply', scan.astype(np.float32))
        view['lidar_points'] = len(scan)
        return view


class Masker(Node):
    """Asks SAM 3.1 for the ladder in saved colour images, as the ladder localizer would."""

    def __init__(self) -> None:
        super().__init__('ladder_dataset_masks')
        self.bridge = CvBridge()
        self.sam = self.create_client(SegmentObjects, '/segment_objects')

    def segment(self, rgb: np.ndarray, corners: np.ndarray, cam: dict) -> tuple:
        """Return SAM 3.1's mask (full size, 255 inside) of the instance whose box overlaps the
        projected true box most, and its score; (None, 0.0) when there is none."""
        box = true_box_px(corners, cam)
        if box is None or not self.sam.wait_for_service(timeout_sec=10.0):
            return None, 0.0
        sent = self.sam.call_async(
            SegmentObjects.Request(
                image=self.bridge.cv2_to_imgmsg(rgb, 'rgb8'), prompts=PROMPTS, min_score=MIN_SCORE
            )
        )
        rclpy.spin_until_future_complete(self, sent, timeout_sec=30.0)
        answer = sent.result() if sent.done() else None
        if answer is None or not answer.success:
            return None, 0.0
        best, best_iou = None, MIN_IOU
        for seg in answer.segments:
            r = seg.roi
            overlap = iou(
                box, (r.x_offset, r.y_offset, r.x_offset + r.width, r.y_offset + r.height)
            )
            if overlap > best_iou:
                best, best_iou = seg, overlap
        if best is None:
            return None, 0.0
        mask = np.zeros(rgb.shape[:2], np.uint8)
        crop = self.bridge.imgmsg_to_cv2(best.mask, 'mono8')
        r = best.roi
        mask[r.y_offset : r.y_offset + crop.shape[0], r.x_offset : r.x_offset + crop.shape[1]] = (
            crop
        )
        return mask, float(best.score)


def fused_cloud(folder: Path, views: list[dict], lad: dict) -> int:
    """Write a ladder's fused cloud: RealSense depth coloured by its image and lidar points
    coloured by the level camera, near the ladder, on a voxel grid; return its point count."""
    low = np.min(box_corners(lad), axis=0) - CROP_M
    high = np.max(box_corners(lad), axis=0) + CROP_M
    points, colours = [], []
    for view in views:
        vdir = folder / view['view']
        rs = view['realsense']
        k_rs = np.array([[rs['fx'], 0, rs['cx']], [0, rs['fy'], rs['cy']], [0, 0, 1]])
        depth = cv2.imread(str(vdir / 'realsense_depth.png'), cv2.IMREAD_UNCHANGED)
        rgb = cv2.imread(str(vdir / 'realsense_rgb.jpg'))[:, :, ::-1]
        pts, vs, us = backproject(depth, k_rs, np.array(rs['world_from_camera']), DEPTH_STRIDE)
        points.append(pts)
        colours.append(rgb[vs, us])
        lv = view['level']
        k_lv = np.array([[lv['fx'], 0, lv['cx']], [0, lv['fy'], lv['cy']], [0, 0, 1]])
        level_rgb = cv2.imread(str(vdir / 'level_rgb.jpg'))[:, :, ::-1]
        data = np.fromfile(vdir / 'lidar_world.ply', dtype=np.uint8)
        start = data.tobytes().index(b'end_header\n') + len('end_header\n')
        scan = np.frombuffer(data[start:].tobytes(), dtype='<f4').reshape(-1, 3).astype(np.float64)
        u, v, z = project(scan, np.array(lv['world_from_camera']), k_lv)
        seen = (z > 0.1) & (u >= 0) & (u < lv['width'] - 0.5) & (v >= 0) & (v < lv['height'] - 0.5)
        colour = np.full((len(scan), 3), 128, np.uint8)
        colour[seen] = level_rgb[np.round(v[seen]).astype(int), np.round(u[seen]).astype(int)]
        points.append(scan)
        colours.append(colour)
    pts, cols = np.concatenate(points), np.concatenate(colours)
    near = np.all((pts >= low) & (pts <= high), axis=1)
    pts, cols = voxel(pts[near], cols[near], VOXEL_M)
    write_ply(folder / f"fused_{lad['id']}.ply", pts.astype(np.float32), cols.astype(np.uint8))
    return len(pts)


def build(root: Path, views: dict[str, list[dict]], truth: list[dict]) -> None:
    """Write the three datasets from the recorded views (kept under B), and their index."""
    datasets = {
        'A_realsense_rgbd': {
            'realsense_rgb.jpg': 'rgb.jpg',
            'realsense_depth.png': 'depth.png',
            'realsense_mask.png': 'mask.png',
        },
        'C_rgb_lidar': {
            'level_rgb.jpg': 'rgb.jpg',
            'level_lidar_depth.png': 'lidar_depth.png',
            'level_mask.png': 'mask.png',
            'lidar_world.ply': 'lidar_world.ply',
        },
    }
    full = root / 'B_rgbd_plus_rgb_lidar'
    rows = []
    for ladder, ladder_views in views.items():
        for name, files in datasets.items():
            camera = 'realsense' if name.startswith('A') else 'level'
            frames = []
            for view in ladder_views:
                src, dst = full / ladder / view['view'], root / name / ladder / view['view']
                dst.mkdir(parents=True, exist_ok=True)
                for a, b in files.items():
                    if (src / a).exists():
                        shutil.copy2(src / a, dst / b)
                cam = dict(
                    view[camera],
                    station=view['station'],
                    role=view['role'],
                    posture=view['posture'],
                )
                (dst / 'camera.json').write_text(json.dumps(cam, indent=1))
                frames.append(
                    transform_frame(
                        f"{view['view']}/rgb.jpg",
                        cam,
                        f"{view['view']}/{files[DEPTH_FILE[camera]]}",
                        f"{view['view']}/mask.png" if cam['mask'] else None,
                    )
                )
            write_transforms(root / name / ladder / 'transforms.json', frames)
        frames = []
        for view in ladder_views:
            for camera in CAMERAS:
                cam = dict(
                    view[camera],
                    station=view['station'],
                    role=view['role'],
                    posture=view['posture'],
                )
                (full / ladder / view['view'] / f'{camera}_camera.json').write_text(
                    json.dumps(cam, indent=1)
                )
                frames.append(
                    transform_frame(
                        f"{view['view']}/{camera}_rgb.jpg",
                        cam,
                        f"{view['view']}/{DEPTH_FILE[camera]}",
                        f"{view['view']}/{camera}_mask.png" if cam['mask'] else None,
                    )
                )
                rows.append(
                    [
                        ladder,
                        view['view'],
                        view['station'],
                        view['role'],
                        view['posture'],
                        camera,
                        cam['depth_source'],
                        cam['mask'],
                        round(cam['sam_score'], 3),
                        *[round(p, 4) for p in cam['position']],
                        *[round(q, 5) for q in cam['orientation_xyzw']],
                    ]
                )
        write_transforms(full / ladder / 'transforms.json', frames)
    with (root / 'views.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                'ladder',
                'view',
                'station',
                'role',
                'posture',
                'camera',
                'depth',
                'mask',
                'sam_score',
                'x',
                'y',
                'z',
                'qx',
                'qy',
                'qz',
                'qw',
            ]
        )
        writer.writerows(rows)
    (root / 'ladders.json').write_text(json.dumps(truth, indent=2))
    tools = root / 'tools'
    tools.mkdir(exist_ok=True)
    shutil.copy2(
        Path(__file__).with_name('ladder_dataset_backproject.py'), tools / 'backproject.py'
    )


def transform_frame(image: str, cam: dict, depth: str, mask: str | None) -> dict:
    """Return one frame of a nerfstudio transforms.json."""
    frame = {
        'file_path': image,
        'depth_file_path': depth,
        'fl_x': cam['fx'],
        'fl_y': cam['fy'],
        'cx': cam['cx'],
        'cy': cam['cy'],
        'w': cam['width'],
        'h': cam['height'],
        'transform_matrix': gl_pose(np.array(cam['world_from_camera'])),
    }
    if mask:
        frame['mask_path'] = mask
    return frame


def write_transforms(path: Path, frames: list[dict]) -> None:
    """Write a nerfstudio transforms.json (per-frame intrinsics, depth in millimetres)."""
    path.write_text(
        json.dumps(
            {'camera_model': 'OPENCV', 'depth_unit_scale_factor': 0.001, 'frames': frames}, indent=1
        )
    )


def load_views(full: Path) -> dict[str, list[dict]]:
    """Return the recorded views per ladder, from their view.json files."""
    return {
        d.name: [json.loads(p.read_text()) for p in sorted(d.glob('*/view.json'))]
        for d in sorted(full.iterdir())
        if d.is_dir()
    }


def finish(root: Path) -> None:
    """Write the three datasets, their index and the README from the recorded views."""
    truth = json.loads((root / 'ladders.json').read_text())
    notes = json.loads((root / 'notes.json').read_text())
    views = load_views(root / 'B_rgbd_plus_rgb_lidar')
    build(root, views, truth)
    (root / 'README.md').write_text(readme(views, truth, notes))
    print(f'{sum(len(v) for v in views.values())} views, {len(notes)} notes', flush=True)


def capture_all(root: Path, only: list[str]) -> None:
    """Place the robot at every ladder's stations (or only those ladders, truth ids) and record
    each posture's view."""
    full = root / 'B_rgbd_plus_rgb_lidar'
    g = Recorder()
    if not g.spin_until(
        lambda: g.ladders is not None and g.truth is not None and g.sim_s is not None, 300.0
    ):
        sys.exit('No /sim/ladders, ground truth or clock')
    if not g.spin_until(
        lambda: g.map_msg is not None
        and g.tf.can_transform('map', 'base_footprint', rclpy.time.Time()),
        300.0,
    ):
        sys.exit('No /map or no map -> base_footprint')
    g.align_map()
    lookup = MapLookup(g.map_msg, g.to_map)
    rule = station_rule()
    truth = g.ladders
    root.mkdir(parents=True, exist_ok=True)
    (root / 'ladders.json').write_text(json.dumps(truth, indent=2))
    overview = start_bag(root / 'bags' / 'overview', OVERVIEW_TOPICS)
    # The ladder index lists the priors under its own ids, which the evidence is filed by.
    g.objects.publish(priors(g, truth, np.random.default_rng(7)))
    if not g.spin_until(lambda: len(g.index) == len(truth), 120.0):
        stop_bag(overview)
        sys.exit(f'/ladders lists {len(g.index)} of the {len(truth)} priors')
    index_ids = {lad['id']: g.index[f'O{n}'].id for n, lad in enumerate(truth, start=1)}
    (root / 'index_ids.json').write_text(json.dumps(index_ids, indent=1))
    bag_ladders = [x for x in os.getenv('BAG_LADDERS', '').split(',') if x]
    notes = []
    for lad in (lad for lad in truth if not only or lad['id'] in only):
        stations, dropped = gt_stations(lad, lookup, rule, lookup.resolution_m / 2.0)
        needed = len(LYING if lad.get('face_deg') is None else UPRIGHT)
        if len(stations) < needed:
            notes.append(f"{lad['id']}: {len(stations)} of {needed} stations free ({dropped})")
        bag = (
            start_bag(root / 'bags' / lad['id'], CAMERA_TOPICS)
            if lad['id'] in bag_ladders
            else None
        )
        ladder_views = []
        for k, station in enumerate(stations):
            role = station['role']
            g.set_posture({'preset': 'neutral'})
            if not g.place(station['xy'], station['yaw']):
                notes.append(f"{lad['id']} station {k} ({role}): the simulator found it not free")
                continue
            g.wait_still()
            for posture in station['postures']:
                g.set_posture({'preset': posture})
                name = f's{k}_{role}_{posture}'
                folder = full / lad['id'] / name
                view = g.record_view(
                    folder, {'view': name, 'station': k, 'role': role, 'posture': posture}
                )
                if view is None:
                    notes.append(f"{lad['id']} {name}: no frames")
                    continue
                evidence = g.capture_view(index_ids[lad['id']], k, posture)
                view['evidence_ids'] = list(evidence.evidence_ids) if evidence else []
                if evidence and evidence.code_found:
                    code = evidence.code
                    view['code'] = {
                        'type': code.type,
                        'id': code.id,
                        'payload': code.payload,
                        'readable': code.readable,
                        'evidence_id': code.evidence_id,
                    }
                if not view['evidence_ids']:
                    notes.append(
                        f"{lad['id']} {name}: no evidence "
                        f"({evidence.message if evidence else 'no answer'})"
                    )
                (folder / 'view.json').write_text(json.dumps(view, indent=1))
                ladder_views.append(view)
            g.set_posture({'preset': 'neutral'})
        if bag is not None:
            stop_bag(bag)
        fused = fused_cloud(full / lad['id'], ladder_views, lad) if ladder_views else 0
        print(
            f"{lad['id']} ({index_ids[lad['id']]}): {len(stations)} of {needed} stations, "
            f"{len(ladder_views)} views, fused cloud {fused} points; {dropped}",
            flush=True,
        )
    stop_bag(overview)
    # The evidence recorder's own run (named by its start time): copied, so the dataset holds it.
    runs = Path(
        yaml.safe_load(RECORDER_FILE.read_text())['evidence_recorder']['ros__parameters'][
            'runs_dir'
        ]
    )
    recorded = [d for d in runs.glob('*/evidence') if d.is_dir()]
    if recorded:
        shutil.copytree(
            max(recorded, key=lambda d: d.stat().st_mtime), root / 'evidence', dirs_exist_ok=True
        )
    else:
        notes.append(f'no evidence recorder run under {runs}')
    (root / 'notes.json').write_text(json.dumps(notes, indent=1))
    finish(root)
    g.destroy_node()


def mask_all(root: Path) -> None:
    """Add SAM 3.1's mask of the ladder to every recorded colour image, then rebuild."""
    full = root / 'B_rgbd_plus_rgb_lidar'
    truth = {lad['id']: lad for lad in json.loads((root / 'ladders.json').read_text())}
    m = Masker()
    if not m.sam.wait_for_service(timeout_sec=60.0):
        sys.exit('No SAM 3.1 segment_objects service: start sam3_inference first')
    for ladder, views in load_views(full).items():
        corners, found = box_corners(truth[ladder]), 0
        for view in views:
            folder = full / ladder / view['view']
            for camera in CAMERAS:
                bgr = cv2.imread(str(folder / f'{camera}_rgb.jpg'))
                mask, score = m.segment(
                    np.ascontiguousarray(bgr[:, :, ::-1]), corners, view[camera]
                )
                if mask is not None:
                    cv2.imwrite(str(folder / f'{camera}_mask.png'), mask)
                    found += 1
                else:
                    (folder / f'{camera}_mask.png').unlink(missing_ok=True)
                view[camera].update(mask=mask is not None, sam_score=score)
            (folder / 'view.json').write_text(json.dumps(view, indent=1))
        print(f'{ladder}: {found} of {2 * len(views)} masks', flush=True)
    finish(root)
    m.destroy_node()


def main() -> None:
    root = Path(sys.argv[1]).resolve() / 'ladder_dataset'
    rest = [arg for arg in sys.argv[2:] if arg != '--masks']
    rclpy.init()
    if '--masks' in sys.argv[2:]:
        mask_all(root)
    else:
        capture_all(root, [x for x in ','.join(rest).split(',') if x])
    rclpy.shutdown()


def readme(views: dict[str, list[dict]], truth: list[dict], notes: list[str]) -> str:
    """Return the dataset's README."""
    rows = '\n'.join(
        f"| {lad['id']} | {lad['type']} | {lad['placement']} | "
        f"{len(views.get(lad['id'], []))} | "
        f"{', '.join(sorted({v['role'] for v in views.get(lad['id'], [])})) or '-'} |"
        for lad in truth
    )
    gaps = '\n'.join(f'- {n}' for n in notes) or '- none'
    return f"""# Ladder views for 3D reconstruction (simulated B2)

Every ladder of the site seen from the stations the robot's inspection walks: an upright ladder
from its front, left, back and right, each looking down, level and up, and from a station further
back looking up so its top is in view; a lying ladder from both long sides, level and looking
down. The stations follow the inspection's rule round each ladder's true footprint (8 bearings,
0.8 m from it and at the top-in-view standoff, where the robot's footprint is free and the view
clear on the saved map), and the robot was placed at each in the simulator. Three datasets hold
the same views:

| Folder | Per view | Depth |
|---|---|---|
| `A_realsense_rgbd/` | `rgb.jpg`, `depth.png`, `mask.png`, `camera.json` | The RealSense's stereo \
depth: dense, 0.3 to about 3 m; the camera points 45 deg down, so it sees the lower part of a \
ladder |
| `C_rgb_lidar/` | `rgb.jpg`, `lidar_depth.png`, `mask.png`, `lidar_world.ply`, `camera.json` | \
The level camera (1280 x 720) with the 3D lidar projected into it: sparse rings, but the whole \
ladder |
| `B_rgbd_plus_rgb_lidar/` | Both cameras' files (`realsense_*`, `level_*`) and `lidar_world.ply` \
| Both, in one world frame; `fused_<ladder>.ply` is every view's RealSense depth (coloured by its \
image) and lidar points (coloured by the level camera) near the ladder on a 1 cm grid |

- `depth.png` and `lidar_depth.png`: 16-bit, millimetres, 0 where there is none; aligned to the
  colour image of the same camera.
- `mask.png`: SAM 3.1's mask of the ladder (255 inside), run on the saved colour image after the
  capture, from the phrases the robot uses ("ladder", "step ladder", "stepladder", "extension
  ladder", score 0.6 or more), the instance whose box overlaps the ladder's true box most. Missing
  where SAM found no ladder there.
- `camera.json`: intrinsics (fx, fy, cx, cy, size; no distortion) and `world_from_camera`, the 4 x 4
  pose of the camera's optical frame in the world (metres; x right, y down, z forward), with the
  station, its role (front, left, back, right, top: round the ladder's climbing face; a lying
  ladder's long sides are left and right), the posture and SAM's score.
- `transforms.json` per ladder: the same views in nerfstudio's layout (OpenGL camera axes,
  per-frame intrinsics, depth in millimetres, masks), ready for nerfstudio, instant-ngp or
  Gaussian-splatting tools.
- `lidar_world.ply`: the lidar scan taken at that view, in the world frame.
- `views.csv`: every view and camera with its pose; `ladders.json`: the simulator's ground truth
  (type, placement, footprint, box, label, defects, expected verdict).
- `evidence/<index id>/`: what the robot's evidence recorder saved at the same views, as the
  inspection files it (frame, JSON sidecar with the camera's pose and the codes read);
  `index_ids.json` gives each ladder's id on `/ladders`, and each view's `view.json` in
  `B_rgbd_plus_rgb_lidar/` its evidence ids and the code read there.
- `bags/overview` (the whole run without images: TF, map, odometry, `/ladders`, the inspection
  events) and `bags/<ladder>` (the same and the two front cameras and the lidar, while that
  ladder was recorded): ROS 2 bags (MCAP, zstd) stamped in simulation time, so
  `ros2 bag play bags/<name> --clock` replays them at the simulator's own pace whatever speed
  the simulator ran at.
- `tools/backproject.py <view folder>`: turns a view's depth (and mask) into a world-frame PLY.

| Ladder | Type | Placement | Views | Stations |
|---|---|---|---|---|
{rows}

Views not taken:
{gaps}
"""


if __name__ == '__main__':
    main()
