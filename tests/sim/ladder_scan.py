"""Can the standing B2 see a ladder from its feet to its top? It is placed in front of each
standing ladder (teleported, facing the climbing side), and the adapter's SetPosture points its
front colour camera low, level and high (nose down and crouched, neutral, nose up and raised);
each posture's frame is kept, the ladder's height is projected into it from the simulator's
truth, and the three frames together must see all of it: inside a frame, with none of the world's
boxes (walls, columns, slabs, stacked timber) in between. Run in the stack container while the
simulator and the adapter run (tests/sim/run.sh <world> <seconds> ladder_scan; WORLD names the
world's file). LADDER_REACH=navigate walks it to each ladder with Nav2 on a live map instead
(the whole stack running), nearest ladder first:

    python3 tests/sim/ladder_scan.py data/sim/runs/<name> [ladder id ...]

Writes ladder_scan.json and, per ladder, <id>.ppm: the three frames side by side, the front
RealSense's below, the ladder's top (red) and feet (green) marked where they project. Sim-only
tooling, so Python.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose2D, PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from sighthound_msgs.action import SetPosture
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gatekit.geometry import yaw_of  # noqa: E402
from nav_gate import turn_once  # noqa: E402

URDF = Path('ros_ws/src/sighthound_description/urdf/b2.urdf')
WORLDS = Path('sim/config/worlds')
#: The cameras: topic namespace and optical frame. The colour camera does the scan; the
#: RealSense on top is shown for reference.
CAMERAS = {
    'colour': ('/camera/front_optical/color', 'f_oc_link'),
    'realsense': ('/camera_depth/head/color', 'head_color_optical_frame'),
}
#: The three postures, as SetPosture goals: the adapter's limits (pitch 0.3 rad, height -0.10
#: to +0.05 m), nose down to see the feet and nose up to see the top.
POSTURES = [
    ('low', {'pitch_rad': 0.3, 'height_offset_m': -0.10}),
    ('level', {'preset': 'neutral'}),
    ('high', {'pitch_rad': -0.3, 'height_offset_m': 0.05}),
]
#: Standing back from the ladder, m: at least this close (labels stay readable), and far enough
#: that the top falls inside the high posture's view with this much to spare, rad.
MIN_STANDOFF_M = 2.0
MAX_STANDOFF_M = 6.0
TOP_MARGIN_RAD = math.radians(3.0)
#: A ladder counts as seen top to bottom when this share of its height is in some frame.
MIN_COVERAGE = 0.98
#: teleport: the simulator places the robot (the adapter alone runs); navigate: Nav2 walks it.
REACH = os.environ.get('LADDER_REACH', 'teleport')
#: Walking to a spot may take this long, simulated seconds.
WALK_TIMEOUT_S = 150.0
#: After a walk the gait winds down: a posture waits for the trunk to move slower than these
#: (m/s, rad/s) for STILL_S, at most STILL_TIMEOUT_S, simulated seconds; a refused posture is
#: sent again for POSTURE_RETRY_S.
STILL_MPS, STILL_RPS, STILL_S, STILL_TIMEOUT_S = 0.03, 0.05, 1.0, 15.0
POSTURE_RETRY_S = 5.0
#: Walking, the robot turns to face the ladder when it stands further off than this, rad.
FACE_TOLERANCE_RAD = math.radians(4.0)


def origin_matrix(joint: ET.Element) -> np.ndarray:
    """Return a URDF joint's origin as a 4 x 4 transform (rpy: roll, then pitch, then yaw)."""
    origin = joint.find('origin')
    x, y, z = (float(v) for v in origin.get('xyz', '0 0 0').split())
    r, p, w = (float(v) for v in origin.get('rpy', '0 0 0').split())
    cr, sr, cp, sp, cw, sw = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(w),
        math.sin(w),
    )
    T = np.eye(4)
    T[:3, :3] = np.array(
        [
            [cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
            [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    T[:3, 3] = (x, y, z)
    return T


def camera_in_base(link: str) -> np.ndarray:
    """Return a camera's optical frame in base_link, from the URDF's fixed joints."""
    joints = {j.find('child').get('link'): j for j in ET.parse(URDF).getroot().findall('joint')}
    T = np.eye(4)
    while link in joints:
        T = origin_matrix(joints[link]) @ T
        link = joints[link].find('parent').get('link')
    return T


def world_boxes(world: str) -> list[tuple[np.ndarray, np.ndarray]]:
    """Return the world's boxes (all axis-aligned) as their lower and upper corners, m."""
    cfg = yaml.safe_load((WORLDS / f'{world}.yaml').read_text())
    return [
        (
            np.asarray(b['centre'], float) - np.asarray(b['size'], float) / 2,
            np.asarray(b['centre'], float) + np.asarray(b['size'], float) / 2,
        )
        for b in cfg.get('boxes') or []
    ]


def occluded(eye: np.ndarray, point: np.ndarray, boxes: list) -> bool:
    """Whether a box stands between the eye and a point, more than 5 cm short of the point."""
    d = point - eye
    stop = 1.0 - 0.05 / float(np.linalg.norm(d))
    with np.errstate(divide='ignore', invalid='ignore'):
        for lo, hi in boxes:
            t1, t2 = (lo - eye) / d, (hi - eye) / d
            near, far = np.nanmax(np.minimum(t1, t2)), np.nanmin(np.maximum(t1, t2))
            if near <= far and far > 0.0 and near < stop:
                return True
    return False


def pose_matrix(odom: Odometry) -> np.ndarray:
    """Return the truth's trunk pose as a 4 x 4 transform in the world."""
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    T[:3, 3] = (p.x, p.y, p.z)
    return T


def project(points: np.ndarray, T_world_cam: np.ndarray, info: CameraInfo) -> np.ndarray:
    """Return pixel (u, v) per world point, NaN behind the camera."""
    p = (np.linalg.inv(T_world_cam) @ np.c_[points, np.ones(len(points))].T)[:3].T
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    with np.errstate(divide='ignore', invalid='ignore'):
        uv = np.c_[cx + fx * p[:, 0] / p[:, 2], cy + fy * p[:, 1] / p[:, 2]]
    uv[p[:, 2] <= 0.05] = np.nan
    return uv


def rgb(msg: Image) -> np.ndarray:
    """Return an image message's pixels as H x W x 3 RGB."""
    channels = 4 if msg.encoding.endswith('a8') else 3
    pixels = (
        np.frombuffer(msg.data, dtype=np.uint8)
        .reshape(msg.height, msg.step)[:, : msg.width * channels]
        .reshape(msg.height, msg.width, channels)[..., :3]
    )
    return pixels[..., ::-1] if msg.encoding.startswith('bgr') else pixels.copy()


def mark(pixels: np.ndarray, uv: np.ndarray, colour: tuple[int, int, int]) -> None:
    """Draw a 9 px cross at a pixel, when it lies in the image."""
    if not np.all(np.isfinite(uv)):
        return
    u, v = int(round(uv[0])), int(round(uv[1]))
    h, w = pixels.shape[:2]
    for du in range(-12, 13):
        for dv in (-1, 0, 1):
            if 0 <= v + dv < h and 0 <= u + du < w:
                pixels[v + dv, u + du] = colour
            if 0 <= v + du < h and 0 <= u + dv < w:
                pixels[v + du, u + dv] = colour


def fit(pixels: np.ndarray, width: int, height: int) -> np.ndarray:
    """Return pixels resized to width x height by nearest neighbour."""
    rows = (np.arange(height) * pixels.shape[0] / height).astype(int)
    cols = (np.arange(width) * pixels.shape[1] / width).astype(int)
    return pixels[rows][:, cols]


class Scan(Node):
    """The ladders' truth, the trunk's truth, the cameras, the teleport and the posture action."""

    def __init__(self) -> None:
        super().__init__(
            'ladder_scan',
            parameter_overrides=[
                rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)
            ],
        )
        self.ladders: list[dict] | None = None
        self.truth: Odometry | None = None
        self.sim_s: float | None = None
        self.images: dict[str, Image] = {}
        self.infos: dict[str, CameraInfo] = {}
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String,
            '/sim/ladders',
            lambda m: setattr(self, 'ladders', json.loads(m.data)['ladders']),
            latched,
        )
        self.create_subscription(
            Odometry, '/sim/ground_truth/odom', lambda m: setattr(self, 'truth', m), 10
        )
        self.create_subscription(
            Clock,
            '/clock',
            lambda m: setattr(self, 'sim_s', m.clock.sec + m.clock.nanosec * 1e-9),
            10,
        )
        for name, (ns, _) in CAMERAS.items():
            self.create_subscription(
                Image,
                f'{ns}/image_raw',
                lambda m, n=name: self.images.__setitem__(n, m),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                CameraInfo,
                f'{ns}/camera_info',
                lambda m, n=name: self.infos.__setitem__(n, m),
                qos_profile_sensor_data,
            )
        self.teleport = self.create_publisher(Pose2D, '/sim/teleport', 10)
        self.posture = ActionClient(self, SetPosture, '/adapter/set_posture')
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin = ActionClient(self, Spin, 'spin')
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        #: The world in the live map: rotation (rad), the robot's map and world x, y when taken.
        self.map_from_world: tuple[float, np.ndarray, np.ndarray] | None = None

    def spin_until(self, done, wall_limit_s: float) -> bool:
        start = time.monotonic()
        while not done() and time.monotonic() - start < wall_limit_s:
            rclpy.spin_once(self, timeout_sec=0.05)
        return done()

    def wait_sim(self, seconds: float) -> None:
        until = self.sim_s + seconds
        self.spin_until(lambda: self.sim_s >= until, 10.0 * seconds + 5.0)

    def set_posture(self, goal_fields: dict) -> bool:
        goal = SetPosture.Goal()
        for key, value in goal_fields.items():
            setattr(goal, key, value)
        # The adapter refuses a posture until the robot has stood still for a moment.
        until = self.sim_s + POSTURE_RETRY_S
        while True:
            sent = self.posture.send_goal_async(goal)
            self.spin_until(lambda: sent.done(), 10.0)
            if sent.done() and sent.result().accepted:
                break
            if self.sim_s > until:
                return False
            self.wait_sim(0.5)
        result = sent.result().get_result_async()
        self.spin_until(lambda: result.done(), 60.0)
        return result.done() and result.result().result.settled

    def align_map(self) -> None:
        """Take how the world lies in the live map: both hold the robot now."""
        t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        rotation = yaw_of(t.transform.rotation) - yaw_of(self.truth.pose.pose.orientation)
        p = self.truth.pose.pose.position
        self.map_from_world = (
            rotation,
            np.array([t.transform.translation.x, t.transform.translation.y]),
            np.array([p.x, p.y]),
        )

    def walk(self, xy: np.ndarray, yaw: float) -> bool:
        """Walk to a world pose with Nav2; return whether it got there."""
        rotation, map0, world0 = self.map_from_world
        c, s = math.cos(rotation), math.sin(rotation)
        d = xy - world0
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(map0[0] + c * d[0] - s * d[1])
        goal.pose.pose.position.y = float(map0[1] + s * d[0] + c * d[1])
        goal.pose.pose.orientation.z = math.sin((yaw + rotation) / 2.0)
        goal.pose.pose.orientation.w = math.cos((yaw + rotation) / 2.0)
        sent = self.nav.send_goal_async(goal)
        self.spin_until(lambda: sent.done(), 30.0)
        if not sent.done() or not sent.result().accepted:
            return False
        result = sent.result().get_result_async()
        until = self.sim_s + WALK_TIMEOUT_S
        self.spin_until(lambda: result.done() or self.sim_s > until, 4.0 * WALK_TIMEOUT_S)
        if not result.done():
            sent.result().cancel_goal_async()
            return False
        self.wait_still()
        return result.result().status == 4

    def wait_still(self) -> None:
        """Wait until the truth says the trunk has stopped for STILL_S (or STILL_TIMEOUT_S)."""
        since, give_up = None, self.sim_s + STILL_TIMEOUT_S
        while self.sim_s < give_up:
            rclpy.spin_once(self, timeout_sec=0.05)
            v, w = self.truth.twist.twist.linear, self.truth.twist.twist.angular
            still = math.hypot(v.x, v.y) < STILL_MPS and abs(w.z) < STILL_RPS
            since = (since or self.sim_s) if still else None
            if since is not None and self.sim_s - since >= STILL_S:
                return

    def reach(self, xy: np.ndarray, yaw: float) -> bool:
        return self.walk(xy, yaw) if REACH == 'navigate' else self.place(xy, yaw)

    def place(self, xy: np.ndarray, yaw: float) -> bool:
        """Teleport the robot; return whether it stands there (the simulator refuses a spot
        that is not free)."""
        self.teleport.publish(Pose2D(x=float(xy[0]), y=float(xy[1]), theta=float(yaw)))
        self.wait_sim(3.0)
        p = self.truth.pose.pose.position
        return math.hypot(p.x - xy[0], p.y - xy[1]) < 0.3


def turn_by(g: Scan, angle_rad: float) -> None:
    """Turn in place by an angle with Nav2's Spin (positive counter-clockwise)."""
    goal = Spin.Goal()
    goal.target_yaw = float(angle_rad)
    goal.time_allowance.sec = 30
    sent = g.spin.send_goal_async(goal)
    g.spin_until(lambda: sent.done(), 10.0)
    if sent.done() and sent.result().accepted:
        finished = sent.result().get_result_async()
        g.spin_until(lambda: finished.done(), 120.0)


def standoff(top_m: float, cam_height_m: float, half_vfov_rad: float) -> float:
    """Return the distance from the ladder at which its top fits the high posture's view, m."""
    reach = half_vfov_rad + abs(POSTURES[2][1]['pitch_rad']) - TOP_MARGIN_RAD
    # The camera sits about 0.39 m ahead of the trunk's centre (URDF f_oc_link).
    return min(max((top_m - cam_height_m) / math.tan(reach) + 0.39, MIN_STANDOFF_M), MAX_STANDOFF_M)


def scan_ladder(g: Scan, ladder: dict, out: Path, cams: dict[str, np.ndarray], boxes: list) -> dict:
    lo, hi = np.array(ladder['box_m'][0]), np.array(ladder['box_m'][1])
    centre = (lo[:2] + hi[:2]) / 2.0
    # The ladder's height, sampled up its middle; the feet and the top are the ends.
    line = np.c_[np.tile(centre, (40, 1)), np.linspace(lo[2], hi[2], 40)]
    info = g.infos['colour']
    half_vfov = math.atan2(info.k[5], info.k[4])
    entry: dict = {'id': ladder['id'], 'type': ladder['type'], 'height_m': round(hi[2] - lo[2], 2)}
    nearest = standoff(hi[2], 0.59, half_vfov)
    # Straight in front first, then further back and further round, until a spot is free.
    spots = [
        (nearest + back, turn)
        for back in (0.0, 0.5, 1.0)
        for turn in (0.0, 25.0, -25.0, 50.0, -50.0, 75.0, -75.0)
    ]
    # A walk that fails costs a minute: walking, only the nearer spots are tried.
    for distance, turn in spots if REACH != 'navigate' else spots[:5]:
        bearing = math.radians(ladder['face_deg'] + turn)
        xy = centre + distance * np.array([math.cos(bearing), math.sin(bearing)])
        if g.reach(xy, bearing + math.pi):
            break
    else:
        entry['result'] = 'no free spot in front'
        return entry
    entry['standoff_m'], entry['bearing_deg'] = round(distance, 2), turn
    if REACH == 'navigate':
        # The live map's pose against the truth's here, in world terms: localization's error.
        t = g.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        rotation, map0, world0 = g.map_from_world
        c, s_ = math.cos(-rotation), math.sin(-rotation)
        d = np.array([t.translation.x, t.translation.y]) - map0
        believed = world0 + np.array([c * d[0] - s_ * d[1], s_ * d[0] + c * d[1]])
        p, q = g.truth.pose.pose.position, g.truth.pose.pose.orientation
        heading = yaw_of(t.rotation) - rotation - yaw_of(q)
        entry['map_heading_error_deg'] = round(
            math.degrees(math.atan2(math.sin(heading), math.cos(heading))), 1
        )
        entry['map_position_error_m'] = round(float(np.hypot(*(believed - [p.x, p.y]))), 2)
        # Nav2 stops within 0.3 rad of the goal's heading: turn to face the ladder exactly.
        error = math.atan2(centre[1] - p.y, centre[0] - p.x) - yaw_of(q)
        error = math.atan2(math.sin(error), math.cos(error))
        if abs(error) > FACE_TOLERANCE_RAD:
            turn_by(g, error)
            g.wait_still()
        entry['faced_by_deg'] = round(math.degrees(error), 1)
    # Where it was sent and where it stands (world frame): a walk ends within Nav2's tolerances.
    here = g.truth.pose.pose
    entry['goal_xy_yaw'] = [
        round(float(xy[0]), 2),
        round(float(xy[1]), 2),
        round(math.degrees(bearing + math.pi) % 360.0, 1),
    ]
    entry['stood_xy_yaw'] = [
        round(here.position.x, 2),
        round(here.position.y, 2),
        round(math.degrees(yaw_of(here.orientation)) % 360.0, 1),
    ]
    seen = np.zeros(len(line), dtype=bool)
    rows = {name: [] for name in CAMERAS}
    entry['postures'] = []
    for name, goal in POSTURES:
        settled = g.set_posture(goal)
        g.wait_sim(0.5)
        T = pose_matrix(g.truth)
        shot = {'posture': name, 'settled': settled}
        for cam, T_base_cam in cams.items():
            image, cam_info = g.images[cam], g.infos[cam]
            uv = project(line, T @ T_base_cam, cam_info)
            inside = (
                np.isfinite(uv).all(axis=1)
                & (uv[:, 0] >= 0)
                & (uv[:, 0] < cam_info.width)
                & (uv[:, 1] >= 0)
                & (uv[:, 1] < cam_info.height)
            )
            eye = (T @ T_base_cam)[:3, 3]
            inside &= np.array([not occluded(eye, p, boxes) for p in line])
            pixels = rgb(image)
            mark(pixels, uv[-1], (255, 40, 40))  # the top
            mark(pixels, uv[0], (40, 230, 40))  # the feet
            rows[cam].append(fit(pixels, 640, 360))
            if cam == 'colour':
                seen |= inside
                shot['seen_from_m'] = (
                    round(float(line[inside, 2].min()), 2) if inside.any() else None
                )
                shot['seen_to_m'] = round(float(line[inside, 2].max()), 2) if inside.any() else None
        entry['postures'].append(shot)
    g.set_posture({'preset': 'neutral'})
    entry['coverage'] = round(float(seen.mean()), 3)
    entry['feet_seen'], entry['top_seen'] = bool(seen[0]), bool(seen[-1])
    entry['result'] = 'top to bottom' if entry['coverage'] >= MIN_COVERAGE else 'partly'
    sheet = np.vstack([np.hstack(rows['colour']), np.hstack(rows['realsense'])])
    (out / f'{ladder["id"]}.ppm').write_bytes(
        f'P6 {sheet.shape[1]} {sheet.shape[0]} 255\n'.encode() + sheet.tobytes()
    )
    return entry


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/sim/runs/latest')
    out.mkdir(parents=True, exist_ok=True)
    wanted = set(sys.argv[2:])
    rclpy.init()
    g = Scan()
    up = g.spin_until(
        lambda: g.ladders is not None
        and g.truth is not None
        and g.sim_s is not None
        and len(g.images) == len(CAMERAS)
        and len(g.infos) == len(CAMERAS)
        and g.posture.wait_for_server(timeout_sec=0.1),
        600.0,
    )
    if not up:
        raise SystemExit('No ladders, truth, cameras or adapter within 10 min')
    if REACH == 'navigate':
        up = g.spin_until(
            lambda: g.nav.wait_for_server(timeout_sec=0.1)
            and g.spin.wait_for_server(timeout_sec=0.1)
            and g.tf.can_transform('map', 'base_footprint', rclpy.time.Time()),
            600.0,
        )
        if not up:
            raise SystemExit('No Nav2 or map -> base_footprint within 10 min')
        turn_once(g)
        g.align_map()
    cams = {name: camera_in_base(link) for name, (_, link) in CAMERAS.items()}
    boxes = world_boxes(os.environ.get('WORLD', 'site_flat'))
    standing = [
        lad
        for lad in g.ladders
        if lad['face_deg'] is not None and (not wanted or lad['id'] in wanted)
    ]
    report = {'ladders': [], 'reach': REACH}
    if REACH == 'navigate':
        # Nearest ladder next, from wherever the robot stands.
        order, here = [], np.array([g.truth.pose.pose.position.x, g.truth.pose.pose.position.y])
        todo = list(standing)
        while todo:
            nxt = min(todo, key=lambda lad: np.linalg.norm(np.array(lad['xyz'][:2]) - here))
            order.append(nxt)
            todo.remove(nxt)
            here = np.array(nxt['xyz'][:2])
    else:
        order = sorted(standing, key=lambda lad: -lad['box_m'][1][2])
    for ladder in order:
        entry = scan_ladder(g, ladder, out, cams, boxes)
        report['ladders'].append(entry)
        print(json.dumps(entry))
    scanned = [e for e in report['ladders'] if 'coverage' in e]
    report['pass'] = {
        'all_postures_settled': all(s['settled'] for e in scanned for s in e['postures']),
        'all_top_to_bottom': bool(scanned) and all(e['result'] == 'top to bottom' for e in scanned),
    }
    (out / 'ladder_scan.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report['pass']))
    g.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all(report['pass'].values()) else 1)


if __name__ == '__main__':
    main()
