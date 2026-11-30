"""Drives the simulated B2 through Unitree's sport API only, as our stack will drive the robot, and
checks what happens; saves camera and overview frames and a JSON report.

Run in the stack container while the simulator runs (python3 with ROS 2 Jazzy and Unitree's
messages sourced):

    python3 tests/sim/scenario.py data/sim/runs/<name>

Steps: BalanceStand, Move 0.5 m/s for 7 s, StopMove, Euler pitch -0.3 rad (look up), Euler back,
BodyHeight -0.05 m, turn on the spot, StandDown, StandUp, BalanceStand. Times are simulation
seconds (/clock), so a slow simulator only makes the run longer. Sim-only test tooling, so Python.
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from unitree_api.msg import Request, Response
from unitree_go.msg import LowState, SportModeState

# The sensors' topics come from the sensor profile (sim.yaml), as the stack's will.
SENSORS = yaml.safe_load(
    (
        Path(__file__).resolve().parents[2] / 'ros_ws/src/sighthound_description'
        '/config/sensors.yaml'
    ).read_text()
)['sensors']
LIDAR_TOPIC = SENSORS['lidar']['topic']
CAMERA_TOPICS = [
    f'{c["namespace"]}/{stream}'
    for c in SENSORS['cameras']
    for stream in ('color/image_raw', 'aligned_depth_to_color/image_raw')
    if stream.startswith('color') or c['depth']
]
#: The B2's own topics and types (Unitree's B2 docs and unitree_ros2), the sensors' from the
#: profile.
MANIFEST = {
    '/lowstate': 'unitree_go/msg/LowState',
    '/sportmodestate': 'unitree_go/msg/SportModeState',
    '/lf/sportmodestate': 'unitree_go/msg/SportModeState',
    '/api/sport/request': 'unitree_api/msg/Request',
    '/api/sport/response': 'unitree_api/msg/Response',
    SENSORS['lidar']['topic']: 'sensor_msgs/msg/PointCloud2',
    **{
        topic: 'sensor_msgs/msg/Image'
        for topic in [
            f'{c["namespace"]}/{s}'
            for c in SENSORS['cameras']
            for s in ('color/image_raw', 'aligned_depth_to_color/image_raw')
            if s.startswith('color') or c['depth']
        ]
    },
    **{
        f'{c["namespace"]}/color/camera_info': 'sensor_msgs/msg/CameraInfo'
        for c in SENSORS['cameras']
    },
}
RATE_TOPICS = {
    '/lowstate': LowState,
    '/sportmodestate': SportModeState,
    '/lf/sportmodestate': SportModeState,
    LIDAR_TOPIC: PointCloud2,
    **{topic: Image for topic in CAMERA_TOPICS},
}


def save_bev(msg: PointCloud2, path: Path, half_m: float = 15.0, px_per_m: int = 20) -> dict:
    """Write a lidar scan as a top view (PGM, brighter is higher), lidar at the centre."""
    xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
    size = int(2 * half_m * px_per_m)
    image = np.zeros((size, size), dtype=np.uint8)
    keep = (np.abs(xyz[:, 0]) < half_m) & (np.abs(xyz[:, 1]) < half_m)
    rows = ((half_m - xyz[keep, 0]) * px_per_m).astype(int).clip(0, size - 1)
    cols = ((half_m - xyz[keep, 1]) * px_per_m).astype(int).clip(0, size - 1)
    image[rows, cols] = np.clip(128 + xyz[keep, 2] * 60, 30, 255).astype(np.uint8)
    path.with_suffix('.pgm').write_bytes(f'P5 {size} {size} 255\n'.encode() + image.tobytes())
    np.save(path.with_suffix('.npy'), xyz.astype(np.float32))
    return {'points': int(len(xyz)), 'frame_id': msg.header.frame_id}


def save_ppm(msg: Image, path: Path) -> dict:
    """Write an image message as PPM (colour) or a normalised PGM (depth); return its stats."""
    if msg.encoding in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
        channels = 4 if msg.encoding.endswith('a8') else 3
        pixels = (
            np.frombuffer(msg.data, dtype=np.uint8)
            .reshape(msg.height, msg.step // 1)[:, : msg.width * channels]
            .reshape(msg.height, msg.width, channels)[..., :3]
        )
        if msg.encoding.startswith('bgr'):
            pixels = pixels[..., ::-1]
        path.with_suffix('.ppm').write_bytes(
            f'P6 {msg.width} {msg.height} 255\n'.encode() + pixels.tobytes()
        )
        return {'encoding': msg.encoding, 'mean': float(pixels.mean())}
    if msg.encoding == '16UC1':  # millimetres, 0 for no data, as realsense2_camera sends
        depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width) / 1000.0
        depth = np.where(depth > 0, depth, np.nan)
    else:
        depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
    finite = depth[np.isfinite(depth) & (depth > 0)]
    scaled = np.clip(np.nan_to_num(depth, nan=0.0) / 6.0 * 255.0, 0, 255).astype(np.uint8)
    path.with_suffix('.pgm').write_bytes(
        f'P5 {msg.width} {msg.height} 255\n'.encode() + scaled.tobytes()
    )
    return {
        'encoding': msg.encoding,
        'valid': float(finite.size / depth.size),
        'median_m': float(np.median(finite)) if finite.size else None,
    }


class Scenario(Node):
    def __init__(self, out: Path) -> None:
        super().__init__('sim_scenario')
        self.out = out
        self.sim_s = None
        self.state: SportModeState | None = None
        self.odom: Odometry | None = None
        self.responses: dict[int, int] = {}
        self.images: dict[str, Image | PointCloud2] = {}
        self.counts = {t: [] for t in RATE_TOPICS}
        self.ladders = None
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(Request, '/api/sport/request', reliable)
        self.create_subscription(Response, '/api/sport/response', self.on_response, reliable)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_odom, 10)
        self.create_subscription(
            String,
            '/sim/ladders',
            self.on_ladders,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        for topic, msg_type in RATE_TOPICS.items():
            self.create_subscription(
                msg_type, topic, lambda m, t=topic: self.on_any(t, m), qos_profile_sensor_data
            )
        self.next_id = 1

    def on_clock(self, msg: Clock) -> None:
        self.sim_s = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def on_ladders(self, msg: String) -> None:
        self.ladders = json.loads(msg.data)

    def on_response(self, msg: Response) -> None:
        self.responses[msg.header.identity.id] = msg.header.status.code

    def on_any(self, topic: str, msg) -> None:
        self.counts.setdefault(topic, []).append(self.sim_s if self.sim_s is not None else 0.0)
        if topic == '/sportmodestate':
            self.state = msg
        if isinstance(msg, Image | PointCloud2):
            self.images[topic] = msg

    def spin_for(self, sim_seconds: float, wall_limit_s: float = 600.0) -> None:
        start_wall = time.monotonic()
        while self.sim_s is None and time.monotonic() - start_wall < wall_limit_s:
            rclpy.spin_once(self, timeout_sec=0.05)
        start = self.sim_s
        while self.sim_s - start < sim_seconds and time.monotonic() - start_wall < wall_limit_s:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, api_id: int, parameter: dict | None = None, noreply: bool = False) -> int | None:
        msg = Request()
        msg.header.identity.id = self.next_id
        msg.header.identity.api_id = api_id
        msg.header.policy.noreply = noreply
        msg.parameter = json.dumps(parameter) if parameter else ''
        self.next_id += 1
        self.pub.publish(msg)
        if noreply:
            return None
        start = time.monotonic()
        while msg.header.identity.id not in self.responses and time.monotonic() - start < 30:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.responses.get(msg.header.identity.id)

    def pose(self) -> tuple[np.ndarray, float]:
        p, o = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        return np.array([p.x, p.y, p.z]), yaw

    def watch_showcase(self) -> None:
        """Subscribe to the world's overview cameras (/sim/showcase/<name>/color/image_raw)."""
        for topic, _ in self.get_topic_names_and_types():
            if topic.startswith('/sim/showcase/') and topic.endswith('/color/image_raw'):
                self.create_subscription(
                    Image, topic, lambda m, t=topic: self.on_any(t, m), qos_profile_sensor_data
                )

    def snapshot(self, tag: str) -> dict:
        # The overview cameras publish once a second.
        self.spin_for(1.2)
        position, yaw = self.pose()
        stats = {'truth_xyz_yaw': [*np.round(position, 3).tolist(), round(yaw, 3)]}
        for topic in sorted(self.images):
            name = f'{tag}_{topic.strip("/").replace("/", "_")}'
            if topic == LIDAR_TOPIC:
                stats[topic] = save_bev(self.images[topic], self.out / name)
            else:
                stats[topic] = save_ppm(self.images[topic], self.out / name)
        return stats


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'data/sim/runs/latest')
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    s = Scenario(out)
    report: dict = {'checks': {}}
    s.spin_for(3.0)
    if s.state is None or s.odom is None:
        raise SystemExit('No /sportmodestate or ground truth: is the simulator running?')
    report['start'] = {'mode': s.state.mode, 'body_height': s.state.body_height}
    s.watch_showcase()
    report['snap_start'] = s.snapshot('start')
    report['checks']['balance_stand'] = s.call(1002)
    # Move 0.5 m/s, re-sent at 10 Hz as Unitree's docs advise, for 7 s; the speed is measured
    # over the last 5 s, once the B2 has got going.
    for k in range(70):
        if k == 20:
            p0, _ = s.pose()
        s.call(1008, {'x': 0.5, 'y': 0.0, 'z': 0.0}, noreply=True)
        s.spin_for(0.1)
    p1, _ = s.pose()
    report['checks']['walk_speed_mps'] = float(np.linalg.norm((p1 - p0)[:2]) / 5.0)
    report['checks']['walking_mode'] = s.state.mode
    report['checks']['stop_move'] = s.call(1003)
    s.spin_for(2.0)
    report['snap_after_walk'] = s.snapshot('walk')
    # Euler tilts the trunk relative to its stance, which on uneven ground is itself tilted.
    neutral_pitch = float(s.state.imu_state.rpy[1])
    report['checks']['neutral_pitch'] = neutral_pitch
    report['checks']['euler_code'] = s.call(1051, {'x': 0.0, 'y': -0.3, 'z': 0.0})
    s.spin_for(2.5)
    report['checks']['pitch_after_euler'] = float(s.state.imu_state.rpy[1])
    report['checks']['euler_mode'] = s.state.mode
    report['snap_look_up'] = s.snapshot('look_up')
    s.call(1051, {'x': 0.0, 'y': 0.3, 'z': 0.0})
    s.spin_for(3.0)
    report['checks']['pitch_look_down'] = float(s.state.imu_state.rpy[1])
    report['snap_look_down'] = s.snapshot('look_down')
    s.call(1051, {'x': 0.0, 'y': 0.0, 'z': 0.0})
    s.spin_for(2.0)
    h0 = s.state.body_height
    report['checks']['body_height_code'] = s.call(1013, {'data': -0.05})
    s.spin_for(2.0)
    report['checks']['body_height_change_m'] = float(s.state.body_height - h0)
    s.call(1013, {'data': 0.0})
    s.spin_for(1.5)
    # Turn at 0.6 rad/s for 4 s, measured over the last 3 s.
    for k in range(40):
        if k == 10:
            _, yaw_a = s.pose()
        s.call(1008, {'x': 0.0, 'y': 0.0, 'z': 0.6}, noreply=True)
        s.spin_for(0.1)
    _, yaw_b = s.pose()
    report['checks']['turn_rate_rad_s'] = float(
        math.atan2(math.sin(yaw_b - yaw_a), math.cos(yaw_b - yaw_a)) / 3.0
    )
    s.call(1003)
    s.spin_for(2.0)
    report['checks']['stand_down'] = s.call(1005)
    s.spin_for(2.5)
    report['checks']['lying_mode'] = s.state.mode
    report['checks']['move_while_lying'] = s.call(1008, {'x': 0.3})
    report['checks']['stand_up'] = s.call(1004)
    s.spin_for(2.5)
    report['checks']['standing_mode'] = s.state.mode
    report['checks']['balance_again'] = s.call(1002)
    s.spin_for(1.5)
    report['checks']['final_mode'] = s.state.mode
    for topic, stamps in s.counts.items():
        recent = [t for t in stamps if t is not None]
        span = (recent[-1] - recent[0]) if len(recent) > 1 else 0.0
        report.setdefault('rates_hz_sim', {})[topic] = round(len(recent) / span, 1) if span else 0.0
    report['ladders'] = s.ladders
    graph = dict(s.get_topic_names_and_types())
    report['manifest'] = {topic: (want in graph.get(topic, [])) for topic, want in MANIFEST.items()}
    report['snap_end'] = s.snapshot('end')
    c = report['checks']
    # Speeds within 15 %, pitch within 0.03 rad.
    report['pass'] = {
        'balance_stand': c['balance_stand'] == 0,
        'walks_0.5mps_within_15pct': abs(c['walk_speed_mps'] - 0.5) <= 0.075,
        'looks_up': abs(c['pitch_after_euler'] - c['neutral_pitch'] + 0.3) <= 0.03,
        'looks_down': abs(c['pitch_look_down'] - c['neutral_pitch'] - 0.3) <= 0.03,
        'body_height': c['body_height_code'] == 0 and abs(c['body_height_change_m'] + 0.05) <= 0.01,
        'turns_0.6rad_s_within_15pct': abs(c['turn_rate_rad_s'] - 0.6) <= 0.09,
        'lies_down': c['stand_down'] == 0 and c['lying_mode'] == 5,
        'refuses_move_while_lying': c['move_while_lying'] == -1,
        'stands_again': c['stand_up'] == 0 and c['balance_again'] == 0 and c['final_mode'] == 1,
        'topics_and_types': all(report['manifest'].values()),
    }
    (out / 'report.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report['checks'], indent=1))
    print(json.dumps(report.get('rates_hz_sim'), indent=1))
    print(json.dumps(report['pass'], indent=1))
    s.destroy_node()
    rclpy.shutdown()
    if not all(report['pass'].values()):
        raise SystemExit(f'Gate checks failed: {[k for k, v in report["pass"].items() if not v]}')


if __name__ == '__main__':
    main()
